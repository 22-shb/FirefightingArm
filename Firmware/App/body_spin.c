#include "body_spin.h"
#include "fire_config.h"
#include <math.h>
#include <string.h>

static BodySpinStatus status;
static float previous_yaw,rate_dps,integral,command,rate_goal;
static uint32_t start_tick,last_tick,control_tick,final_tick;
static bool final_dwell,finish_allowed;
void BodySpin_SetFinishAllowed(bool allowed) {finish_allowed=allowed;}
static float clamp(float value,float limit)
{return value>limit?limit:(value< -limit?-limit:value);}
static float angle_delta(float value)
{while(value>=180.0f)value-=360.0f;while(value< -180.0f)value+=360.0f;return value;}
static void fail(BodySpinError error)
{status.state=SPIN_FAULT;status.error=error;status.turn_wheel_rpm=0.0f;}
static void begin_decel(BodySpinStopReason reason)
{
  status.state=SPIN_DECEL;status.stop_reason=reason;final_dwell=false;
}
void BodySpin_Init(void)
{
  memset(&status,0,sizeof(status));status.requested_body_rpm=FIRE_SPIN_BODY_RPM;
  integral=command=rate_goal=rate_dps=0.0f;finish_allowed=true;
}
bool BodySpin_Start(uint32_t now,float yaw,uint32_t tick,bool valid)
{
  float feedforward=FIRE_SPIN_BODY_RPM*FIRE_SPIN_ROTATION_RADIUS_MM*ROBOT_GEAR_RATIO/
    (ROBOT_WHEEL_DIAMETER_MM*0.5f);
  if(status.state!=SPIN_IDLE) return false;
  if(!isfinite(feedforward) || FIRE_SPIN_BODY_RPM<=0.0f ||
     FIRE_SPIN_ROTATION_RADIUS_MM<=0.0f || FIRE_SPIN_ANGLE_DEG<=0.0f ||
     feedforward>FIRE_SPIN_PROTOCOL_MAX_RPM ||
     (FIRE_SPIN_DIRECTION!=1 && FIRE_SPIN_DIRECTION!=-1)) {fail(SPIN_ERROR_CONFIG);return false;}
  if(!valid || !isfinite(yaw) || now-tick>ROBOT_IMU_TIMEOUT_MS) {fail(SPIN_ERROR_IMU);return false;}
  finish_allowed=true;previous_yaw=yaw;last_tick=tick;start_tick=control_tick=now;
  integral=command=rate_goal=rate_dps=0.0f;
  status.progress_deg=status.turn_wheel_rpm=0.0f;status.state=SPIN_RUNNING;return true;
}
void BodySpin_Update(uint32_t now,float yaw,uint32_t tick,bool valid)
{
  float delta,remaining,desired_rate,dt,error,candidate,raw,per_dps,change,magnitude;
  if(status.state==SPIN_IDLE || status.state==SPIN_FAULT) return;
  if(!valid || !isfinite(yaw) || now-tick>ROBOT_IMU_TIMEOUT_MS) {fail(SPIN_ERROR_IMU);return;}
  if(tick!=last_tick) {
    uint32_t gap=tick-last_tick;
    delta=angle_delta(yaw-previous_yaw);
    if(gap==0U || gap>ROBOT_IMU_TIMEOUT_MS || fabsf(delta)>120.0f ||
       fabsf(delta)*1000.0f/(float)gap>1200.0f) {fail(SPIN_ERROR_IMU);return;}
    status.progress_deg+=(float)FIRE_SPIN_DIRECTION*delta;
    rate_dps=0.5f*rate_dps+0.5f*delta*1000.0f/(float)gap;
    status.measured_body_rpm=rate_dps/6.0f;
    previous_yaw=yaw;last_tick=tick;
    if(status.progress_deg< -5.0f) {fail(SPIN_ERROR_DIRECTION);return;}
  }
  if(status.state==SPIN_BRAKING) {status.turn_wheel_rpm=0.0f;return;}
  remaining=FIRE_SPIN_ANGLE_DEG-status.progress_deg;
  if(status.state==SPIN_RUNNING) {
    if(remaining<=FIRE_SPIN_END_TOL_DEG) begin_decel(SPIN_STOP_ANGLE);
    else if(now-start_tick>=FIRE_SPIN_TIMEOUT_MS) begin_decel(SPIN_STOP_TIME_LIMIT);
  }
  dt=(float)(now-control_tick)*0.001f;
  if(dt<=0.0f) return;
  if(dt>0.1f) dt=0.1f;
  control_tick=now;
  if(status.state==SPIN_DECEL) {
    command=(float)FIRE_SPIN_DIRECTION*fmaxf(0.0f,fabsf(command)-FIRE_SPIN_STOP_DECEL_RPM_S*dt);
    magnitude=fmaxf(1.0f,floorf(fabsf(command)+0.5f));
    status.turn_wheel_rpm=(float)FIRE_SPIN_DIRECTION*magnitude;
    if(magnitude<=1.0f) {
      if(!final_dwell) {final_dwell=true;final_tick=now;}
      if(finish_allowed && now-final_tick>=FIRE_SPIN_STOP_FINAL_MS) {status.state=SPIN_BRAKING;status.turn_wheel_rpm=0.0f;}
    }
    return;
  }
  desired_rate=fminf(FIRE_SPIN_BODY_RPM*6.0f,
    sqrtf(2.0f*FIRE_SPIN_DECEL_DPS2*fmaxf(0.0f,remaining-FIRE_SPIN_END_TOL_DEG)));
  rate_goal+=clamp(desired_rate-rate_goal,FIRE_SPIN_ACCEL_DPS2*dt);
  desired_rate=(float)FIRE_SPIN_DIRECTION*rate_goal;
  per_dps=FIRE_SPIN_ROTATION_RADIUS_MM*ROBOT_GEAR_RATIO/
    ((ROBOT_WHEEL_DIAMETER_MM*0.5f)*6.0f);
  error=desired_rate-rate_dps;
  candidate=clamp(integral+FIRE_SPIN_RATE_KI*error*dt,FIRE_SPIN_INTEGRAL_LIMIT_RPM);
  raw=per_dps*desired_rate+FIRE_SPIN_RATE_KP*error+candidate;
  if(fabsf(raw)<=FIRE_SPIN_PROTOCOL_MAX_RPM || raw*error<=0.0f) integral=candidate;
  raw=clamp(per_dps*desired_rate+FIRE_SPIN_RATE_KP*error+integral,FIRE_SPIN_PROTOCOL_MAX_RPM);
  /* One-way revolution; do not reverse the whole vehicle near the endpoint. */
  if(raw*(float)FIRE_SPIN_DIRECTION<0.0f) raw=0.0f;
  change=(fabsf(raw)<fabsf(command)?FIRE_SPIN_STOP_DECEL_RPM_S:FIRE_SPIN_WHEEL_SLEW_RPM_S)*dt;
  command+=clamp(raw-command,change);
  magnitude=floorf(fabsf(command)+0.5f);
  if(magnitude<1.0f) magnitude=1.0f;
  status.turn_wheel_rpm=(float)FIRE_SPIN_DIRECTION*magnitude;
}
const BodySpinStatus *BodySpin_GetStatus(void) {return &status;}
