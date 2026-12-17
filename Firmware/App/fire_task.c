#include "fire_task.h"
#include "fire_config.h"
#include "task1_board.h"
#include "chassis_motion.h"
#include "arm_action1.h"
#include "servo_pwm.h"
#include "zdt_x42s.h"
#include <math.h>
#include <string.h>

static FireStatus status;
static VisionAlign pid;
static uint32_t start_tick,phase_tick,align_tick,last_rx,hold_tick,encoder_tick;
static bool have_rx,approach_started;
static uint32_t last_loss_tick;
static int64_t encoder_previous[4];
static uint8_t encoder_mask,encoder_index,stable_sweeps;
static bool sweep_stable;

static void request_stop(void)
{
  chassis_motion_status_t motion;
  ChassisMotion_GetStatus(&motion);
  if(!motion.stop_pending && !motion.stop_confirmed) ChassisMotion_RequestStop();
}

static void fail(AlignError error)
{
  status.error=error;status.state=FIRE_FAULT;
  ChassisMotion_SetSpinMode(false);Task1Board_Fault(error);ArmAction1_Stop();request_stop();
  (void)ChassisMotion_Service(HAL_GetTick());
}

static void enter(FireState state,uint32_t now)
{ status.state=state;phase_tick=now; }

static bool set_jaw(uint16_t angle)
{
  if(ServoPWM_SetAngle(TIM_CHANNEL_2,angle)!=HAL_OK) {fail(ALIGN_ERROR_MOTOR);return false;}
  status.gripper_closed=angle==FIRE_JAW_CLOSED_DEG;
  return true;
}

static bool move(const int32_t pose[3],const uint16_t rpm[3])
{
  if(!ArmAction1_VerifyHold() || !ArmAction1_MoveToOffsetsCoordinatedCdeg(pose,rpm)) {
    fail(ALIGN_ERROR_MOTOR);return false;
  }
  return true;
}

static void reset_encoder_gate(uint32_t now)
{
  encoder_mask=encoder_index=stable_sweeps=0U;sweep_stable=true;encoder_tick=now;
}

/* Independent wheel positions: two complete stable sweeps AFTER stop dispatch.
 * Stop command transmission alone never authorizes the arm. */
static bool encoder_stopped(uint32_t now)
{
  int64_t position,delta;
  uint8_t bit;
  chassis_motion_status_t motion;
  ChassisMotion_GetStatus(&motion);
  if(!motion.stop_confirmed || motion.stop_pending || motion.motion_pending) {
    reset_encoder_gate(now);return false;
  }
  if(now-encoder_tick<FIRE_ENCODER_PERIOD_MS) return false;
  encoder_tick=now;bit=(uint8_t)(1U<<encoder_index);
  if(ZDT_WheelReadPosition((zdt_wheel_t)(encoder_index+1U),&position,20U)!=HAL_OK) {
    fail(ALIGN_ERROR_MOTOR);return false;
  }
  if((encoder_mask&bit)==0U) {encoder_mask|=bit;sweep_stable=false;}
  else {
    delta=position-encoder_previous[encoder_index];
    if(delta>FIRE_ENCODER_STABLE_UNITS || delta< -FIRE_ENCODER_STABLE_UNITS) sweep_stable=false;
  }
  encoder_previous[encoder_index]=position;
  ++encoder_index;
  if(encoder_index==4U) {
    encoder_index=0U;
    stable_sweeps=sweep_stable?(uint8_t)(stable_sweeps+1U):0U;
    sweep_stable=true;
  }
  return stable_sweeps>=FIRE_ENCODER_STABLE_SWEEPS;
}

static bool set_aux(uint16_t angle)
{
  if(ServoPWM_SetAngle(TIM_CHANNEL_1,angle)!=HAL_OK) {fail(ALIGN_ERROR_MOTOR);return false;}
  status.aux_angle=angle;return true;
}

static bool init_alignment(void)
{
  AlignConfig config={
    {FIRE_ALIGN_X_KP,0.0f,0.0f,20.0f,0.08f},{FIRE_ALIGN_Y_KP,0.0f,0.0f,20.0f,0.08f},
    1.0f,0.0f,0.0f,-1.0f,12.0f,30.0f,0.0f,FIRE_RX_TIMEOUT_MS,FIRE_ALIGN_TIMEOUT_MS};
  if(!VisionAlign_Init(&pid,&config)) return false;
  pid.qr_valid=true;pid.qr[0]=1U;
  return true;
}
void FireTask_Init(void)
{
  memset(&status,0,sizeof(status));status.x=status.y=status.bottom_distance=-1;
  status.aux_angle=FIRE_AUX_OBSERVE_DEG;status.gripper_closed=true;have_rx=approach_started=false;last_loss_tick=0U;
  if(FIRE_REFERENCE_X<0 || FIRE_REFERENCE_X>=VISION_FRAME_WIDTH ||
     FIRE_REFERENCE_Y!=VISION_FRAME_HEIGHT-1 ||
     FIRE_GRAB_REFERENCE_X<0 || FIRE_GRAB_REFERENCE_X>=VISION_FRAME_WIDTH ||
     FIRE_GRAB_REFERENCE_Y<0 || FIRE_GRAB_REFERENCE_Y>=VISION_FRAME_HEIGHT || !init_alignment()) {
    fail(ALIGN_ERROR_CONFIG);return;
  }
  pid.qr_valid=true;pid.qr[0]=1U; /* Internal generic PID channel, never a wire QR. */
}
bool FireTask_Start(uint32_t now)
{
  if(status.state!=FIRE_IDLE) return false;
  if(!Task1Board_StartSingle() || !set_aux(FIRE_AUX_OBSERVE_DEG)) {fail(ALIGN_ERROR_MOTOR);return false;}
  request_stop();
  if(ChassisMotion_Service(HAL_GetTick())!=HAL_OK) {fail(ALIGN_ERROR_MOTOR);return false;}
  if(!move(FIRE_VIEW_CDEG,FIRE_GRASP_RPM)) return false;
  start_tick=now;enter(FIRE_PREPARE,HAL_GetTick());return true;
}
void FireTask_Stop(void)
{
  if(status.state==FIRE_FAULT || status.state==FIRE_STOPPED) return;
  status.state=FIRE_STOPPED;ChassisMotion_SetSpinMode(false);Task1Board_Stop();ArmAction1_Stop();request_stop();
  (void)ChassisMotion_Service(HAL_GetTick());
}
static void begin_vision(uint32_t now)
{
  Task1Board_BeginTracking(VISION_TARGET_LID);approach_started=false;
  if(!VisionAlign_Start(&pid,now)) {fail(ALIGN_ERROR_CONFIG);return;}
  align_tick=now;enter(FIRE_APPROACH_BOTTOM,now);
}
static bool grab_vision_state(void)
{return status.state==FIRE_GRAB_ALIGN || status.state==FIRE_GRAB_STOP;}
static void begin_grab_vision(uint32_t now)
{
  /* Discard all pre-70-degree XY, partial lines, loss history and PID state. */
  Task1Board_BeginTracking(status.placing?VISION_TARGET_BOX:VISION_TARGET_LID);
  have_rx=approach_started=false;status.target_visible=status.occlusion_handoff=false;
  status.stable_frames=status.lost_frames=0U;status.x=status.y=status.bottom_distance=-1;
  status.dx=status.dy=0;
  if(!init_alignment() || !VisionAlign_Start(&pid,now)) {fail(ALIGN_ERROR_CONFIG);return;}
  align_tick=now;enter(FIRE_GRAB_ALIGN,now);
}
static void grab_vision(uint32_t now)
{
  VisionEvent event;uint8_t consumed=0U;bool centered_x,centered_y;
  while(consumed<2U && Task1Board_TakeSingleEvent(&event)) {
    ++consumed;
    if(event.tick-align_tick>=0x80000000U || now-event.tick>=FIRE_RX_TIMEOUT_MS) continue;
    if(event.type==VISION_XY && (!have_rx || event.tick!=last_rx)) {
      last_rx=event.tick;have_rx=true;status.target_visible=true;
      status.x=event.x;status.y=event.y;
      status.dx=(int16_t)(event.x-FIRE_GRAB_REFERENCE_X);
      status.dy=(int16_t)(FIRE_GRAB_REFERENCE_Y-event.y);
      centered_x=status.dx>=-FIRE_GRAB_X_TOL_PX && status.dx<=FIRE_GRAB_X_TOL_PX;
      centered_y=status.dy>=-FIRE_GRAB_Y_TOL_PX && status.dy<=FIRE_GRAB_Y_TOL_PX;
      if(centered_x && centered_y) {
        if(status.stable_frames<FIRE_STABLE_FRAMES) ++status.stable_frames;
      } else {
        status.stable_frames=0U;
        if(status.state==FIRE_GRAB_STOP) enter(FIRE_GRAB_ALIGN,now);
      }
      event.dx=centered_x?0:status.dx;event.dy=centered_y?0:status.dy;
      event.want=1U;VisionAlign_OnEvent(&pid,&event);
    } else if(event.type==VISION_LOST) {
      have_rx=status.target_visible=false;status.stable_frames=0U;status.x=status.y=-1;
      VisionAlign_OnEvent(&pid,&event);request_stop();enter(FIRE_GRAB_ALIGN,now);
    }
  }
  if(have_rx && now-last_rx>=FIRE_RX_TIMEOUT_MS) {
    have_rx=status.target_visible=false;status.stable_frames=0U;status.x=status.y=-1;
    request_stop();enter(FIRE_GRAB_ALIGN,now);
  }
  VisionAlign_Update(&pid,HAL_GetTick());
  if(pid.state==ALIGN_FAULT) fail(pid.error);
}
static void abort_loss_handoff(uint32_t now)
{
  status.occlusion_handoff=false;status.lost_frames=0U;approach_started=false;
  status.stable_frames=0U;enter(FIRE_APPROACH_BOTTOM,now);
}
static bool previous_context(const VisionEvent *event)
{
  return event->have_previous_xy &&
    event->previous_xy_tick-align_tick<0x80000000U &&
    event->tick-event->previous_xy_tick<FIRE_OCCLUSION_CONTEXT_MS;
}
static bool grab_gate_ready(uint32_t now)
{
  if(status.occlusion_handoff) return now-last_loss_tick<FIRE_RX_TIMEOUT_MS;
  return status.target_visible && status.stable_frames>=FIRE_STABLE_FRAMES && now-last_rx<FIRE_RX_TIMEOUT_MS;
}
static void vision(uint32_t now)
{
  VisionEvent event;uint8_t consumed=0U;bool centered_y,near_bottom,eligible;
  while(consumed<2U && Task1Board_TakeSingleEvent(&event)) {
    ++consumed;
    if(event.tick-align_tick>=0x80000000U || now-event.tick>=FIRE_RX_TIMEOUT_MS) continue;
    if(event.type==VISION_XY && (!have_rx || event.tick!=last_rx)) {
      if(status.occlusion_handoff || status.state==FIRE_OCCLUSION_WAIT) {
        status.occlusion_handoff=false;status.stable_frames=0U;approach_started=false;
        enter(FIRE_APPROACH_BOTTOM,now);
      }
      status.lost_frames=0U;
      last_rx=event.tick;have_rx=true;status.target_visible=true;
      status.x=event.x;status.y=event.y;
      status.dx=(int16_t)(event.x-FIRE_REFERENCE_X);
      status.dy=status.bottom_distance=(int16_t)(FIRE_REFERENCE_Y-event.y);
      centered_y=status.bottom_distance>=0 && status.bottom_distance<=FIRE_ALIGN_Y_TOL_PX;
      if(status.state==FIRE_STOPPING && !centered_y) {
        status.stable_frames=0U;approach_started=false;enter(FIRE_APPROACH_BOTTOM,now);
      }
      if(centered_y) {
        if(status.stable_frames<FIRE_STABLE_FRAMES) ++status.stable_frames;
      } else status.stable_frames=0U;
      event.dx=0; /* Candle finding ignores horizontal pixel position. */
      event.dy=centered_y?0:status.dy;
      event.want=1U;VisionAlign_OnEvent(&pid,&event);
    } else if(event.type==VISION_LOST) {
      near_bottom=event.have_previous_xy && event.previous_y>=FIRE_REFERENCE_Y-FIRE_ALIGN_Y_TOL_PX;
      eligible=event.camera_report &&
        ((status.state==FIRE_STOPPING && status.occlusion_handoff) ||
         (previous_context(&event) &&
          ((status.state==FIRE_APPROACH_BOTTOM && (approach_started || near_bottom)) ||
            status.state==FIRE_OCCLUSION_WAIT || (status.state==FIRE_STOPPING && near_bottom))));
      status.x=status.y=status.bottom_distance=-1;status.target_visible=false;
      status.stable_frames=0U;have_rx=false;
      VisionAlign_OnEvent(&pid,&event);request_stop(); /* First loss stops now. */
      if(eligible) {
        last_loss_tick=event.tick;status.lost_frames=event.lost_frames;
        if(event.lost_frames>=FIRE_OCCLUSION_LOST_FRAMES) {
          status.occlusion_handoff=true;
          if(status.state!=FIRE_STOPPING) {reset_encoder_gate(now);enter(FIRE_STOPPING,now);}
        } else if(status.state!=FIRE_OCCLUSION_WAIT) enter(FIRE_OCCLUSION_WAIT,now);
      } else abort_loss_handoff(now);
    }
  }
  if((have_rx && now-last_rx>=FIRE_RX_TIMEOUT_MS) ||
     ((status.occlusion_handoff || status.state==FIRE_OCCLUSION_WAIT) && now-last_loss_tick>=FIRE_RX_TIMEOUT_MS)) {
    have_rx=false;status.x=status.y=status.bottom_distance=-1;status.target_visible=false;
    abort_loss_handoff(now);
  }
  VisionAlign_Update(&pid,HAL_GetTick());
  if(pid.state==ALIGN_FAULT) fail(pid.error);
}
static void align_chassis(void)
{
  chassis_motion_status_t motion;HAL_StatusTypeDef result;
  float peak=0.0f,scale=1.0f,rpm[4];uint8_t i;
  ChassisMotion_GetStatus(&motion);
  if(pid.stop || !status.target_visible) {request_stop();return;}
  if(motion.stop_pending) return;
  for(i=0U;i<4U;++i) if(fabsf(pid.wheel_rpm[i])>peak) peak=fabsf(pid.wheel_rpm[i]);
  if(peak>0.0f && peak<1.0f) scale=1.0f/peak;
  for(i=0U;i<4U;++i) {
    float magnitude=floorf(fabsf(pid.wheel_rpm[i])*scale+0.5f);
    rpm[i]=pid.wheel_rpm[i]<0.0f?-magnitude:magnitude;
  }
  result=ChassisMotion_SubmitWheelRpm(rpm[0],rpm[1],rpm[2],rpm[3]);
  if(result!=HAL_OK && result!=HAL_BUSY) fail(ALIGN_ERROR_MOTOR);
  else if(result==HAL_OK && status.state==FIRE_APPROACH_BOTTOM &&
          status.bottom_distance>FIRE_ALIGN_Y_TOL_PX) approach_started=true;
}
static bool vision_state(void)
{return status.state==FIRE_ALIGN_X || status.state==FIRE_APPROACH_BOTTOM || status.state==FIRE_OCCLUSION_WAIT || status.state==FIRE_STOPPING || grab_vision_state();}
void FireTask_Update(uint32_t now)
{
  const ArmAction1Status *arm;chassis_motion_status_t motion;HAL_StatusTypeDef result;int32_t pose[3];
  Task1Board_PollRx();
  if(status.state==FIRE_FAULT || status.state==FIRE_STOPPED) {
    request_stop();(void)ChassisMotion_Service(HAL_GetTick());return;
  }
  if(Task1Board_Status()->state==ALIGN_FAULT) {
    fail(Task1Board_Status()->error);return;
  }
  if(status.state==FIRE_IDLE) {(void)ChassisMotion_Service(HAL_GetTick());return;}
  if(status.state!=FIRE_HOLD && now-start_tick>=FIRE_TASK_TIMEOUT_MS) {fail(ALIGN_ERROR_TIMEOUT);return;}
  if(status.state!=FIRE_HOLD && !vision_state() && now-phase_tick>=FIRE_ARM_TIMEOUT_MS) {fail(ALIGN_ERROR_TIMEOUT);return;}
  ArmAction1_Update(now);arm=ArmAction1_GetStatus();
  if(!arm->zero_valid || arm->state==ARM_ACTION_FAULT || arm->state==ARM_ACTION_STOPPED) {fail(ALIGN_ERROR_MOTOR);return;}
  if((arm->state==ARM_ACTION_DONE || arm->state==ARM_ACTION_READY) && now-hold_tick>=100U) {
    if(!ArmAction1_VerifyHold()) {fail(ALIGN_ERROR_MOTOR);return;}
    hold_tick=HAL_GetTick();
  }
  if(!ServoPWM_CommandMatchesAngle(TIM_CHANNEL_1,status.aux_angle) ||
     (status.gripper_closed && !ServoPWM_CommandMatchesAngle(TIM_CHANNEL_2,FIRE_JAW_CLOSED_DEG))) {
    fail(ALIGN_ERROR_MOTOR);return;
  }
  if(vision_state()) {
    if(grab_vision_state()) grab_vision(HAL_GetTick());else vision(HAL_GetTick());
    if(status.state==FIRE_FAULT) return;
    if(status.state!=FIRE_STOPPING && status.state!=FIRE_OCCLUSION_WAIT && status.state!=FIRE_GRAB_STOP) align_chassis();else request_stop();
  } else request_stop();
  if(status.state==FIRE_FAULT) return;
  if(ChassisMotion_Service(HAL_GetTick())!=HAL_OK) {fail(ALIGN_ERROR_MOTOR);return;}
  result=ChassisMotion_PollHealth(HAL_GetTick());
  if(result!=HAL_OK && result!=HAL_BUSY) {fail(ALIGN_ERROR_MOTOR);return;}
  ChassisMotion_GetStatus(&motion);if(motion.fault_latched) {fail(ALIGN_ERROR_MOTOR);return;}
  now=HAL_GetTick();
  switch(status.state) {
    case FIRE_PREPARE:
      if(arm->state==ARM_ACTION_DONE && motion.stop_confirmed && !motion.stop_pending) begin_vision(now);
      break;
    case FIRE_APPROACH_BOTTOM:
      if(status.target_visible && status.stable_frames>=FIRE_STABLE_FRAMES) {
        request_stop();reset_encoder_gate(now);enter(FIRE_STOPPING,now);
      }
      break;
    case FIRE_STOPPING:
      if(now-phase_tick>=FIRE_ENCODER_TIMEOUT_MS) {fail(ALIGN_ERROR_TIMEOUT);return;}
      if(encoder_stopped(now) && status.state!=FIRE_FAULT) {
        if(!ArmAction1_VerifyHold()) {fail(ALIGN_ERROR_MOTOR);return;}
        Task1Board_PollRx();
        if(Task1Board_Status()->state==ALIGN_FAULT) {fail(Task1Board_Status()->error);return;}
        vision(HAL_GetTick());
        if(status.state!=FIRE_STOPPING) return;
        if(!grab_gate_ready(HAL_GetTick())) {abort_loss_handoff(HAL_GetTick());return;}
        if(set_aux(FIRE_AUX_GRASP_DEG)) enter(FIRE_AUX_SETTLE,HAL_GetTick());
      }
      break;
    case FIRE_AUX_SETTLE:
      if(now-phase_tick>=FIRE_SERVO_SETTLE_MS && set_jaw(FIRE_JAW_OPEN_DEG)) begin_grab_vision(HAL_GetTick());
      break;
    case FIRE_GRAB_ALIGN:
      if(status.target_visible && status.stable_frames>=FIRE_STABLE_FRAMES) {
        request_stop();reset_encoder_gate(now);enter(FIRE_GRAB_STOP,now);
      }
      break;
    case FIRE_GRAB_STOP:
      if(now-phase_tick>=FIRE_ENCODER_TIMEOUT_MS) {fail(ALIGN_ERROR_TIMEOUT);return;}
      if(encoder_stopped(now) && status.state!=FIRE_FAULT) {
        if(!ArmAction1_VerifyHold()) {fail(ALIGN_ERROR_MOTOR);return;}
        Task1Board_PollRx();
        if(Task1Board_Status()->state==ALIGN_FAULT) {fail(Task1Board_Status()->error);return;}
        grab_vision(HAL_GetTick());
        if(status.state!=FIRE_GRAB_STOP) return;
        if(!grab_gate_ready(HAL_GetTick())) {status.stable_frames=0U;enter(FIRE_GRAB_ALIGN,HAL_GetTick());return;}
        Task1Board_EndTracking();
        enter(FIRE_OPEN,HAL_GetTick());
      }
      break;
    case FIRE_OPEN:
      if(now-phase_tick>=FIRE_SERVO_SETTLE_MS) {
        if(!status.placing) {
          if(move(FIRE_LID_PICK_CDEG,FIRE_GRASP_RPM)) enter(FIRE_LOWER,HAL_GetTick());
        } else {
          if(!Task1Taught_LowerPose(FIRE_GRASP_GOAL_CDEG,0U,pose)) {fail(ALIGN_ERROR_CONFIG);return;}
          if(move(pose,FIRE_GRASP_RPM)) enter(FIRE_LOWER,HAL_GetTick());
        }
      }
      break;
    case FIRE_LOWER:
      if(arm->state==ARM_ACTION_DONE) {
        if(status.placing) {
          if(set_jaw(FIRE_JAW_OPEN_DEG)) enter(FIRE_RELEASE,HAL_GetTick());
        } else if(set_jaw(FIRE_JAW_CLOSED_DEG)) enter(FIRE_CLOSE,HAL_GetTick());
      }
      break;
    case FIRE_CLOSE:
      if(now-phase_tick>=FIRE_SERVO_SETTLE_MS && move(FIRE_VIEW_CDEG,FIRE_GRASP_RPM)) enter(FIRE_LIFT,HAL_GetTick());
      break;
    case FIRE_LIFT:
      if(arm->state==ARM_ACTION_DONE) {
        status.placing=true;
        begin_grab_vision(HAL_GetTick());
      }
      break;
    case FIRE_RELEASE:
      if(now-phase_tick>=FIRE_SERVO_SETTLE_MS && move(FIRE_VIEW_CDEG,FIRE_GRASP_RPM))
        enter(FIRE_RETRACT,HAL_GetTick());
      break;
    case FIRE_RETRACT:
      if(arm->state==ARM_ACTION_DONE && move(FIRE_ZERO_CDEG,FIRE_GRASP_RPM))
        enter(FIRE_HOME,HAL_GetTick());
      break;
    case FIRE_HOME:
      if(arm->state==ARM_ACTION_DONE && set_aux(FIRE_AUX_OBSERVE_DEG)) enter(FIRE_AUX_RESET,HAL_GetTick());
      break;
    case FIRE_AUX_RESET:
      if(now-phase_tick>=FIRE_SERVO_SETTLE_MS) enter(FIRE_HOLD,now);
      break;
    default:break;
  }
}
const FireStatus *FireTask_GetStatus(void) {return &status;}
