#include "body_spin.h"
#include "fire_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static unsigned checks;
#define CHECK(c) do{assert(c);++checks;}while(0)
int main(void)
{
  uint32_t now;unsigned i;float yaw,rate,peak,previous;const BodySpinStatus *s;
  for(unsigned wrap=0U;wrap<2U;++wrap) {
    now=wrap?0xffffff00U:100U;yaw=170.0f;rate=peak=previous=0.0f;BodySpin_Init();
    CHECK(BodySpin_Start(now,yaw,now,true));
    for(i=0U;i<2000U && BodySpin_GetStatus()->state!=SPIN_BRAKING;++i) {
      float desired=BodySpin_GetStatus()->turn_wheel_rpm/(250.0f/40.0f/6.0f);
      BodySpinState before=BodySpin_GetStatus()->state;
      rate+=(desired-rate)*0.25f;yaw+=rate*0.01f;
      while(yaw>=180.0f)yaw-=360.0f;
      while(yaw< -180.0f)yaw+=360.0f;
      now+=10U;BodySpin_Update(now,yaw,now,true);s=BodySpin_GetStatus();
      CHECK(s->state!=SPIN_FAULT && s->turn_wheel_rpm<=0.0f);
      CHECK(previous-fabsf(s->turn_wheel_rpm)<=ceilf(FIRE_SPIN_STOP_DECEL_RPM_S*.01f));
      if(before==SPIN_DECEL) CHECK(fabsf(s->turn_wheel_rpm)<=previous);
      if(s->state==SPIN_BRAKING) CHECK(previous<=1.0f);
      previous=fabsf(s->turn_wheel_rpm);if(previous>peak)peak=previous;
    }
    s=BodySpin_GetStatus();CHECK(s->state==SPIN_BRAKING && s->progress_deg>=FIRE_SPIN_ANGLE_DEG-1.0f && s->stop_reason==SPIN_STOP_ANGLE);
    CHECK(s->turn_wheel_rpm==0.0f && peak>120.0f && i<1500U && s->requested_body_rpm==75.0f);
  }
  BodySpin_Init();CHECK(BodySpin_Start(0U,0.0f,0U,true));BodySpin_Update(251U,0.0f,0U,true);
  CHECK(BodySpin_GetStatus()->state==SPIN_FAULT && BodySpin_GetStatus()->error==SPIN_ERROR_IMU);
  BodySpin_Init();CHECK(BodySpin_Start(0U,0.0f,0U,true));
  for(i=1U;i<12U && BodySpin_GetStatus()->state==SPIN_RUNNING;++i)BodySpin_Update(i*10U,(float)i,i*10U,true);
  CHECK(BodySpin_GetStatus()->error==SPIN_ERROR_DIRECTION);
  BodySpin_Init();CHECK(BodySpin_Start(0U,0.0f,0U,true));previous=0.0f;
  for(i=1U;i<2500U && BodySpin_GetStatus()->state!=SPIN_BRAKING;++i) {
    BodySpinState before=BodySpin_GetStatus()->state;
    BodySpin_Update(i*10U,0.0f,i*10U,true);s=BodySpin_GetStatus();
    CHECK(s->state!=SPIN_FAULT);
    if(i*10U<FIRE_SPIN_TIMEOUT_MS) CHECK(s->state==SPIN_RUNNING);
    if(before==SPIN_DECEL) CHECK(fabsf(s->turn_wheel_rpm)<=previous && previous-fabsf(s->turn_wheel_rpm)<=2.0f);
    previous=fabsf(s->turn_wheel_rpm);
  }
  CHECK(BodySpin_GetStatus()->state==SPIN_BRAKING && BodySpin_GetStatus()->stop_reason==SPIN_STOP_TIME_LIMIT);
  CHECK(BodySpin_GetStatus()->error==SPIN_ERROR_NONE);
  BodySpin_Init();CHECK(BodySpin_Start(0U,0.0f,0U,true));
  BodySpin_Update(10U,-1.0f,10U,true);BodySpin_Update(FIRE_SPIN_TIMEOUT_MS,-1.0f,FIRE_SPIN_TIMEOUT_MS,true);
  CHECK(BodySpin_GetStatus()->state==SPIN_FAULT); /* A missing IMU interval remains a fault. */
  BodySpin_Init();CHECK(BodySpin_Start(0U,0.0f,0U,true));BodySpin_SetFinishAllowed(false);
  now=0U;yaw=rate=0.0f;
  for(i=0U;i<3000U;++i) {
    float desired=BodySpin_GetStatus()->turn_wheel_rpm/(250.0f/40.0f/6.0f);
    rate+=(desired-rate)*.25f;yaw+=rate*.01f;
    while(yaw>=180.0f)yaw-=360.0f;
    while(yaw< -180.0f)yaw+=360.0f;
    now+=10U;BodySpin_Update(now,yaw,now,true);
    CHECK(BodySpin_GetStatus()->state!=SPIN_FAULT && BodySpin_GetStatus()->state!=SPIN_BRAKING);
    if(BodySpin_GetStatus()->state==SPIN_DECEL && fabsf(BodySpin_GetStatus()->turn_wheel_rpm)==1.0f)break;
  }
  CHECK(i<3000U && BodySpin_GetStatus()->stop_reason==SPIN_STOP_ANGLE);
  for(i=0U;i<30U;++i){now+=10U;BodySpin_Update(now,yaw,now,true);CHECK(BodySpin_GetStatus()->state==SPIN_DECEL && BodySpin_GetStatus()->turn_wheel_rpm==-1.0f);}
  BodySpin_SetFinishAllowed(true);now+=10U;BodySpin_Update(now,yaw,now,true);
  CHECK(BodySpin_GetStatus()->state==SPIN_BRAKING);
  BodySpin_Init();CHECK(!BodySpin_Start(0U,NAN,0U,true));
  printf("PASS: %u body-spin assertions; 75 RPM/540deg setpoint, concurrent finish permission, gradual same-direction stop, wraparound, diagnostic no-progress, IMU and direction faults.\n",checks);
  return 0;
}
