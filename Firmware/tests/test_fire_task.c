/* Execute the real controller + UART parser + PID against deterministic I/O. */
#include "fire_task.h"
#include "fire_config.h"
#include "task1_board.h"
#include "chassis_motion.h"
#include "arm_action1.h"
#include "servo_pwm.h"
#include "usart.h"
#include "imu.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart5={.instance=5U};
static uint32_t now,move_tick;
static uint8_t *rx_address;
static chassis_motion_status_t chassis;
static ArmAction1Status arm;
static uint16_t jaw,aux;
static uint16_t move_aux[32];
static uint8_t move_kind[32];
static unsigned forearm_submits,shake_while_spinning;
static uint32_t shake_move_ms;
static float yaw,rate,peak_spin;
static uint32_t imu_tick,model_tick;
static bool imu_missing,imu_frozen,spin_stuck,spin_mode;
void ChassisMotion_SetSpinMode(bool enabled){spin_mode=enabled;}
static unsigned moves,submits,checks,encoder_reads,tx_calls,box_requests,spin_submits;
static bool defer_stop,hold_ok,encoder_moving,encoder_fail,servo_fail,move_fail,defer_position;
static unsigned post_spin_checks;
static HAL_StatusTypeDef health;
static int32_t poses[32][3];
static uint16_t move_jaw[32];
static int64_t raw[4];
static float sent[4];
#define CHECK(c) do {if(!(c)){fprintf(stderr,"FAIL line %d: %s state=%u tick=%lu\n",__LINE__,#c,(unsigned)FireTask_GetStatus()->state,(unsigned long)now);assert(c);}++checks;}while(0)
uint32_t HAL_GetTick(void){return now;}
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *u,uint8_t *p,uint16_t n)
{assert(u==&huart5 && n==1U);rx_address=p;u->ErrorCode=0U;u->RxState=HAL_UART_STATE_BUSY_RX;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *u){(void)u;return HAL_OK;}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *u,uint8_t *p,uint16_t n,uint32_t timeout)
{
  assert(u==&huart5 && n==8U && timeout==5U);
  if(memcmp(p,"SEL,BOX\n",8U)==0) {
    assert(FireTask_GetStatus()->placing && jaw==0U && arm.state==ARM_ACTION_DONE);
    ++box_requests;
  } else {
    assert(memcmp(p,"SEL,LID\n",8U)==0 && !FireTask_GetStatus()->placing);
  }
  ++tx_calls;
  return HAL_OK;
}
void test_clear_ore(UART_HandleTypeDef *u){(void)u;}
void HAL_NVIC_SetPriority(int irq,unsigned p,unsigned sub){(void)irq;(void)p;(void)sub;}
void HAL_NVIC_EnableIRQ(int irq){(void)irq;}
HAL_StatusTypeDef ChassisMotion_EnableAndVerify(void){return HAL_OK;}
HAL_StatusTypeDef ChassisMotion_SubmitSpinWheelRpm(float turn)
{
  assert(fabsf(turn)<=3000.0f && !chassis.stop_pending);
  sent[0]=sent[1]=-turn;sent[2]=sent[3]=turn;
  if(fabsf(turn)>peak_spin)peak_spin=fabsf(turn);
  assert(spin_mode);++spin_submits;chassis.stop_confirmed=false;return HAL_OK;
}
void ChassisMotion_GetStatus(chassis_motion_status_t *p){*p=chassis;}
void ChassisMotion_RequestStop(void){chassis.stop_pending=true;chassis.stop_confirmed=false;}
HAL_StatusTypeDef ChassisMotion_SubmitWheelRpm(float lf,float lr,float rf,float rr)
{
  float values[4]={lf,lr,rf,rr};unsigned i;
  assert(!chassis.stop_pending);
  for(i=0U;i<4U;++i){assert(fabsf(values[i])<=12.0f);sent[i]=values[i];}
  ++submits;chassis.stop_confirmed=false;return HAL_OK;
}
HAL_StatusTypeDef ChassisMotion_Service(uint32_t tick)
{assert(tick==now);if(chassis.stop_pending && !defer_stop){chassis.stop_pending=false;chassis.stop_confirmed=true;memset(sent,0,sizeof(sent));}return HAL_OK;}
HAL_StatusTypeDef ChassisMotion_PollHealth(uint32_t tick){assert(tick==now);return health;}
HAL_StatusTypeDef ChassisMotion_VerifyAfterSpin(void)
{
  assert(chassis.stop_confirmed && !encoder_moving && !defer_position);
  ++post_spin_checks;spin_mode=false;return health;
}
HAL_StatusTypeDef ZDT_WheelReadPosition(zdt_wheel_t wheel,int64_t *p,uint32_t timeout)
{unsigned i=(unsigned)wheel-1U;(void)timeout;++encoder_reads;if(encoder_fail)return HAL_ERROR;if(encoder_moving)raw[i]+=1000LL;*p=raw[i];return HAL_OK;}
const ArmAction1Status *ArmAction1_GetStatus(void){return &arm;}
bool ArmAction1_VerifyHold(void){return hold_ok || defer_position;}
void ArmAction1_DeferSpinPositionChecks(bool defer){defer_position=defer;}
void ArmAction1_Stop(void){arm.state=ARM_ACTION_STOPPED;defer_position=false;}
void ArmAction1_Update(uint32_t tick)
{assert(tick==now);if(arm.state==ARM_ACTION_MOVING && now-move_tick>=(move_kind[moves-1U]?shake_move_ms:100U)){arm.state=ARM_ACTION_DONE;memcpy(arm.current,arm.target,sizeof(arm.current));}}
bool ArmAction1_MoveToOffsetsCoordinatedCdeg(const int32_t pose[3],const uint16_t rpm[3])
{
  unsigned i;if(move_fail)return false;
  assert(ArmAction1_VerifyHold() && moves<32U && (arm.state==ARM_ACTION_DONE || arm.state==ARM_ACTION_READY));
  for(i=0U;i<3U;++i){assert(rpm[i]>0U && rpm[i]<=22U);poses[moves][i]=pose[i];arm.target[i]=arm.base[i]+(int64_t)pose[i]*65536LL/36000LL;}
  move_kind[moves]=0U;move_aux[moves]=aux;move_jaw[moves]=jaw;++moves;arm.state=ARM_ACTION_MOVING;move_tick=now;return true;
}
bool ArmAction1_MoveShakePairCdeg(int32_t offset,int32_t shoulder,uint16_t rpm)
{
  int32_t pose[3]={poses[moves-1U][0],offset,shoulder};
  assert(rpm==160U && jaw==0U && aux==70U && poses[moves-1U][0]==FIRE_VIEW_CDEG[0]);
  if(!ArmAction1_MoveToOffsetsCoordinatedCdeg(pose,FIRE_GRASP_RPM))return false;
  move_kind[moves-1U]=1U;++forearm_submits;
  if(spin_submits>0U && fabsf(sent[2])>=1.0f)++shake_while_spinning;
  return true;
}
HAL_StatusTypeDef ServoPWM_SetAngle(uint32_t channel,uint16_t angle)
{if(servo_fail)return HAL_ERROR;if(channel==TIM_CHANNEL_2)jaw=angle;else {assert(channel==TIM_CHANNEL_1);aux=angle;}return HAL_OK;}
bool ServoPWM_CommandMatchesAngle(uint32_t channel,uint16_t angle)
{return (channel==TIM_CHANNEL_1?aux:jaw)==angle;}

static void receive_bytes(const uint8_t *bytes,unsigned n)
{
  unsigned i;
  for(i=0U;i<n;++i){*rx_address=bytes[i];huart5.RxState=HAL_UART_STATE_READY;Task1Board_RxComplete(&huart5);}
}
static void text(const char *line)
{receive_bytes((const uint8_t *)line,(unsigned)strlen(line));}
static void packet(int16_t x,int16_t y)
{
  char line[32];int n=snprintf(line,sizeof(line),"%s,%d,%d\n",FireTask_GetStatus()->placing?"B1":"L1",(int)x,(int)y);
  assert(n>0 && (unsigned)n<sizeof(line));text(line);
}
static void step(unsigned ms,bool report,int16_t dx,int16_t dy)
{now+=ms;if(report)packet((int16_t)(FIRE_REFERENCE_X+dx),(int16_t)(FIRE_REFERENCE_Y-dy));FireTask_Update(now);}
void imu_update(void)
{
  float dt=(float)(now-model_tick)*0.001f;
  if(dt>0.0f) {
    float desired=spin_stuck?0.0f:sent[2]/(250.0f/40.0f/6.0f);
    rate+=(desired-rate)*fminf(1.0f,dt/0.04f);yaw+=rate*dt;
    while(yaw>=180.0f)yaw-=360.0f;
    while(yaw< -180.0f)yaw+=360.0f;
  }
  model_tick=now;if(!imu_missing && !imu_frozen)imu_tick=now;
}
bool imu_is_valid_at(uint32_t tick){return !imu_missing && tick-imu_tick<=250U;}
bool imu_has_gyro_z(void){return !imu_missing;}
float imu_get_yaw_deg(void){return yaw;}
float imu_get_gyro_z_dps(void){return rate;}
uint32_t imu_get_last_update_ms(void){return imu_tick;}
static void setup_base(void)
{
  now=100U;model_tick=imu_tick=now;yaw=rate=peak_spin=0.0f;aux=0U;
  moves=submits=encoder_reads=tx_calls=box_requests=spin_submits=0U;jaw=0U;health=HAL_OK;
  defer_stop=encoder_moving=encoder_fail=servo_fail=move_fail=false;hold_ok=true;
  defer_position=false;post_spin_checks=0U;
  imu_missing=imu_frozen=spin_stuck=spin_mode=false;
  forearm_submits=shake_while_spinning=0U;shake_move_ms=100U;
  memset(&chassis,0,sizeof(chassis));memset(&arm,0,sizeof(arm));memset(raw,0,sizeof(raw));memset(sent,0,sizeof(sent));
  arm.state=ARM_ACTION_READY;arm.zero_valid=1U;chassis.stop_confirmed=true;
  CHECK(Task1Board_Init());FireTask_Init();CHECK(FireTask_Start(now));
}
static void setup(void)
{
  setup_base();step(100U,false,0,0);step(10U,false,0,0);
  CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && aux==35U);
  text("\n");FireTask_Update(now);
}
static void reach(FireState wanted)
{
  unsigned i;
  for(i=0U;i<3000U && FireTask_GetStatus()->state!=wanted;++i){
    CHECK(FireTask_GetStatus()->state!=FIRE_FAULT);
    if(FireTask_GetStatus()->state==FIRE_GRAB_ALIGN || FireTask_GetStatus()->state==FIRE_GRAB_STOP) {
      now+=10U;packet(FIRE_GRAB_REFERENCE_X,FIRE_GRAB_REFERENCE_Y);FireTask_Update(now);
    } else step(10U,true,0,0);
  }
  CHECK(FireTask_GetStatus()->state==wanted);
}
static void start_edge_approach(void)
{
  unsigned i;setup();
  for(i=0U;i<5U;++i)step(40U,true,0,159);
  CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM);
  step(40U,true,0,39); /* Last fully recognized center Y=320 before clipping. */
  CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && aux==35U);
}
static void loss_step(unsigned ms)
{now+=ms;packet(-1,-1);FireTask_Update(now);}
static void occlusion_cases(void)
{
  unsigned i;
  start_edge_approach();loss_step(50U);
  CHECK(FireTask_GetStatus()->state==FIRE_OCCLUSION_WAIT && aux==35U && moves==1U && chassis.stop_confirmed);
  loss_step(50U);CHECK(FireTask_GetStatus()->state==FIRE_STOPPING && FireTask_GetStatus()->occlusion_handoff);
  defer_stop=true;chassis.stop_confirmed=false;chassis.stop_pending=true;
  for(i=0U;i<10U;++i)loss_step(40U);
  CHECK(aux==35U && moves==1U && FireTask_GetStatus()->state==FIRE_STOPPING);
  defer_stop=false;encoder_moving=true;
  for(i=0U;i<12U;++i)loss_step(40U);
  CHECK(aux==35U && moves==1U);
  encoder_moving=false;
  for(i=0U;i<50U && FireTask_GetStatus()->state==FIRE_STOPPING;++i)loss_step(40U);
  CHECK(FireTask_GetStatus()->state==FIRE_AUX_SETTLE && aux==70U && moves==1U);
  reach(FIRE_HOLD);CHECK(jaw==60U && aux==35U && moves==6U);

  setup();loss_step(50U);loss_step(50U);CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && aux==35U && moves==1U);
  setup();step(40U,true,0,100);loss_step(50U);loss_step(50U);
  CHECK(FireTask_GetStatus()->state==FIRE_STOPPING && moves==1U); /* No X prerequisite after actual approach. */
  setup();for(i=0U;i<5U;++i)step(40U,true,0,159);
  loss_step(50U);loss_step(50U);CHECK(FireTask_GetStatus()->state==FIRE_STOPPING && aux==35U);

  start_edge_approach();loss_step(50U);step(40U,true,0,50);
  CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && !FireTask_GetStatus()->occlusion_handoff && aux==35U);
  start_edge_approach();loss_step(50U);step(251U,false,0,0);
  CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && aux==35U && moves==1U);
  start_edge_approach();step(251U,false,0,0);CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && moves==1U);

  start_edge_approach();huart5.ErrorCode=HAL_UART_ERROR_ORE;huart5.RxState=HAL_UART_STATE_READY;
  Task1Board_RxError(&huart5);FireTask_Update(now);
  CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && !FireTask_GetStatus()->occlusion_handoff && aux==35U);
  start_edge_approach();loss_step(40U);loss_step(40U);
  huart5.ErrorCode=HAL_UART_ERROR_ORE;huart5.RxState=HAL_UART_STATE_READY;Task1Board_RxError(&huart5);FireTask_Update(now);
  CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && !FireTask_GetStatus()->occlusion_handoff && aux==35U);

  /* Off-center X no longer vetoes an actual candle-approach loss handoff. */
  start_edge_approach();now+=40U;packet(430,330);packet(-1,-1);packet(-1,-1);FireTask_Update(now);
  CHECK(FireTask_GetStatus()->state==FIRE_STOPPING && FireTask_GetStatus()->occlusion_handoff && aux==35U);
  start_edge_approach();now+=40U;packet(-1,-1);packet(-1,-1);FireTask_Update(now);
  CHECK(FireTask_GetStatus()->state==FIRE_STOPPING && FireTask_GetStatus()->occlusion_handoff && FireTask_GetStatus()->lost_frames==2U);
  start_edge_approach();now+=40U;packet(-1,-1);packet(-1,-1);packet(400,320);FireTask_Update(now);
  CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && !FireTask_GetStatus()->occlusion_handoff);

  start_edge_approach();packet(-1,-1);packet(-1,-1);now+=251U;FireTask_Update(now);
  CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && aux==35U && moves==1U);
  start_edge_approach();loss_step(40U);loss_step(40U);hold_ok=false;loss_step(100U);
  CHECK(FireTask_GetStatus()->state==FIRE_FAULT && aux==35U && moves==1U);
  start_edge_approach();loss_step(40U);loss_step(40U);encoder_fail=true;loss_step(40U);
  CHECK(FireTask_GetStatus()->state==FIRE_FAULT && aux==35U);
}
static void second_alignment_cases(void)
{
  unsigned i;
  setup();reach(FIRE_AUX_SETTLE);
  CHECK(jaw==0U && aux==70U);
  step(FIRE_SERVO_SETTLE_MS-1U,false,0,0);
  CHECK(FireTask_GetStatus()->state==FIRE_AUX_SETTLE && jaw==0U);
  /* Cached aligned coordinates queued during servo motion are discarded. */
  now+=FIRE_SERVO_SETTLE_MS;packet(400,82);FireTask_Update(now);
  CHECK(aux==70U && moves==1U && FireTask_GetStatus()->state==FIRE_GRAB_ALIGN);
  CHECK(!FireTask_GetStatus()->target_visible && FireTask_GetStatus()->stable_frames==0U);
  text("\n");FireTask_Update(now);
  for(i=0U;i<10U;++i)step(40U,true,0,0); /* Candle bottom point is NOT grasp point. */
  CHECK(moves==1U && FireTask_GetStatus()->state==FIRE_GRAB_ALIGN);
  loss_step(40U);loss_step(40U);
  CHECK(moves==1U && FireTask_GetStatus()->state==FIRE_GRAB_ALIGN && !FireTask_GetStatus()->occlusion_handoff);
  step(251U,false,0,0);CHECK(moves==1U && chassis.stop_confirmed);
  for(i=0U;i<6U;++i) {now+=40U;packet(400,92);FireTask_Update(now);}
  CHECK(FireTask_GetStatus()->dy==-10 && FireTask_GetStatus()->stable_frames==0U && moves==1U);
  for(i=0U;i<4U;++i) {now+=40U;packet(400,82);FireTask_Update(now);}
  CHECK(moves==1U && FireTask_GetStatus()->state==FIRE_GRAB_ALIGN);
  now+=40U;packet(407,82);FireTask_Update(now);CHECK(FireTask_GetStatus()->stable_frames==0U);
  reach(FIRE_GRAB_STOP);encoder_moving=true;
  for(i=0U;i<20U;++i){now+=40U;packet(400,82);FireTask_Update(now);}
  CHECK(moves==1U && FireTask_GetStatus()->state==FIRE_GRAB_STOP);
  loss_step(40U);loss_step(40U);
  CHECK(moves==1U && FireTask_GetStatus()->state==FIRE_GRAB_ALIGN);
  encoder_moving=false;reach(FIRE_GRAB_STOP);
  now+=40U;packet(400,88);FireTask_Update(now);
  CHECK(moves==1U && FireTask_GetStatus()->state==FIRE_GRAB_ALIGN);
  reach(FIRE_OPEN);CHECK(moves==1U && aux==70U && jaw==60U);
  reach(FIRE_HOLD);CHECK(moves==6U && jaw==60U && aux==35U);
  setup();reach(FIRE_GRAB_ALIGN);step(FIRE_ALIGN_TIMEOUT_MS,false,0,0);
  CHECK(FireTask_GetStatus()->state==FIRE_FAULT && moves==1U);

}
int main(void)
{
  unsigned i,prior;float first;
  setup();
  for(i=0U;i<5U;++i)step(40U,true,30,159);
  CHECK(submits>0U && aux==35U && FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM);
  CHECK(sent[0]==sent[3] && sent[1]==sent[2] && sent[0]==-sent[1]); /* Y only even with X offset. */
  for(i=0U;i<5U;++i)step(40U,true,0,159);
  CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && aux==35U);
  for(i=0U;i<5U;++i)step(40U,true,0,100);
  CHECK(aux==35U && sent[0]<sent[1] && FireTask_GetStatus()->bottom_distance==100);
  for(i=0U;i<5U;++i)step(40U,true,i%2U?200:-350,31);
  CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && FireTask_GetStatus()->stable_frames==0U);
  for(i=0U;i<5U;++i)step(40U,true,i%2U?200:-350,30); /* Y=329; X alternates 50/600. */
  CHECK(FireTask_GetStatus()->state==FIRE_STOPPING && FireTask_GetStatus()->bottom_distance==30);
  prior=moves;defer_stop=true;chassis.stop_confirmed=false;chassis.stop_pending=true;
  for(i=0U;i<20U;++i)step(40U,true,0,0);
  CHECK(FireTask_GetStatus()->state==FIRE_STOPPING && aux==35U && moves==prior);
  defer_stop=false;encoder_moving=true;
  for(i=0U;i<20U;++i)step(40U,true,0,0);
  CHECK(FireTask_GetStatus()->state==FIRE_STOPPING && aux==35U && moves==prior);
  encoder_moving=false;reach(FIRE_AUX_SETTLE);first=(float)now;
  CHECK(aux==70U && jaw==0U && moves==1U);
  for(i=0U;i<40U;++i)step(10U,false,0,0);
  CHECK((float)now-first<500.0f && jaw==0U && moves==1U);
  reach(FIRE_LIFT);
  CHECK(jaw==0U && aux==70U && moves==3U);
  CHECK(memcmp(poses[1],FIRE_LID_PICK_CDEG,sizeof(FIRE_LID_PICK_CDEG))==0);
  now+=100U;
  text("B1,400,82\n");
  FireTask_Update(now);
  CHECK(FireTask_GetStatus()->placing && FireTask_GetStatus()->state==FIRE_GRAB_ALIGN && box_requests==1U);
  for(i=0U;i<10U;++i) {
    now+=40U;
    text("L1,400,92\nLD,400,92\nBX,400,92\nXY,400,92\n");
    FireTask_Update(now);
  }
  CHECK(FireTask_GetStatus()->stable_frames==0U && moves==3U && jaw==0U && chassis.stop_confirmed);
  CHECK(box_requests>=2U && !Task1Board_CameraResponding());
  for(i=0U;i<6U;++i) {now+=40U;packet(400,92);FireTask_Update(now);}
  CHECK(FireTask_GetStatus()->dy==-10 && FireTask_GetStatus()->stable_frames==0U && moves==3U);
  reach(FIRE_GRAB_STOP);
  encoder_moving=true;
  for(i=0U;i<20U;++i) {
    now+=40U;packet(400,82);FireTask_Update(now);
  }
  CHECK(moves==3U && jaw==0U && FireTask_GetStatus()->state==FIRE_GRAB_STOP);
  encoder_moving=false;
  reach(FIRE_LOWER);
  CHECK(jaw==0U && moves==4U && chassis.stop_confirmed);
  {
    int32_t old_pose[3];
    CHECK(Task1Taught_LowerPose(FIRE_GRASP_GOAL_CDEG,0U,old_pose));
    CHECK(memcmp(poses[3],old_pose,sizeof(old_pose))==0);
  }
  reach(FIRE_RELEASE);CHECK(jaw==60U && moves==4U);
  reach(FIRE_HOLD);
  CHECK(moves==6U && aux==35U && jaw==60U && chassis.stop_confirmed && spin_submits==0U);
  CHECK(memcmp(poses[4],FIRE_VIEW_CDEG,sizeof(FIRE_VIEW_CDEG))==0);
  CHECK(memcmp(poses[5],FIRE_ZERO_CDEG,sizeof(FIRE_ZERO_CDEG))==0);
  step(300000U,false,0,0);CHECK(FireTask_GetStatus()->state==FIRE_HOLD);

  setup();reach(FIRE_STOPPING);step(40U,true,20,0);CHECK(FireTask_GetStatus()->state==FIRE_STOPPING && aux==35U);
  setup();reach(FIRE_STOPPING);step(40U,true,0,FIRE_ALIGN_Y_TOL_PX+1);CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && aux==35U);
  setup();reach(FIRE_STOPPING);packet(-1,-1);FireTask_Update(now);
  CHECK(FireTask_GetStatus()->state==FIRE_OCCLUSION_WAIT && chassis.stop_confirmed && aux==35U);
  setup();reach(FIRE_STOPPING);encoder_fail=true;step(40U,true,0,0);CHECK(FireTask_GetStatus()->state==FIRE_FAULT);
  setup();step(40U,true,30,100);step(251U,false,0,0);CHECK(chassis.stop_confirmed && !FireTask_GetStatus()->target_visible);
  setup();reach(FIRE_STOPPING);now+=40U;packet(-1,-1);packet(400,359);FireTask_Update(now);
  CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && FireTask_GetStatus()->stable_frames==1U && moves==1U);
  setup();packet(400,359);now+=251U;FireTask_Update(now);CHECK(!FireTask_GetStatus()->target_visible);
  setup();step(40U,true,30,100);huart5.ErrorCode=HAL_UART_ERROR_ORE;huart5.RxState=HAL_UART_STATE_READY;
  Task1Board_RxError(&huart5);FireTask_Update(now);CHECK(chassis.stop_confirmed && !FireTask_GetStatus()->target_visible);
  setup();health=HAL_ERROR;step(40U,false,0,0);CHECK(FireTask_GetStatus()->state==FIRE_FAULT);
  setup();reach(FIRE_LIFT);FireTask_Stop();step(40U,false,0,0);
  CHECK(moves==3U && chassis.stop_confirmed && jaw==0U);
  setup_base();imu_missing=true;step(100U,false,0,0);step(2000U,false,0,0);
  CHECK(FireTask_GetStatus()->state==FIRE_APPROACH_BOTTOM && moves==1U && aux==35U && tx_calls>=2U);
  setup();reach(FIRE_STOPPING);servo_fail=true;step(40U,true,0,0);
  while(FireTask_GetStatus()->state!=FIRE_FAULT)step(40U,true,0,0);
  CHECK(aux==35U && moves==1U);
  setup();step(FIRE_ALIGN_TIMEOUT_MS,false,0,0);CHECK(FireTask_GetStatus()->state==FIRE_FAULT);
  occlusion_cases();second_alignment_cases();
  printf("PASS: %u controller assertions; lid pickup, class handoff, box placement, stop gates and return.\n",checks);
  return 0;
}
