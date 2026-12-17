#include "arm_action1.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static uint32_t tick;
static int64_t position[3];
static bool enabled[3],freeze_m2;
static uint8_t injected_flags;
static unsigned checks,moves,stops[3],axis_moves[3];
static uint16_t last_rpm;static uint8_t last_accel;
static const int32_t view[3]={26000,-15300,37800},zero[3]={0,0,0};
static const uint16_t limits[3]={20,22,20};
#define CHECK(c) do {assert(c);++checks;}while(0)
uint32_t HAL_GetTick(void){return tick;}
void HAL_Delay(uint32_t ms){tick+=ms;}
HAL_StatusTypeDef ZDT_ReadPosition(zdt_bus_t bus,uint8_t addr,int64_t *p,uint32_t timeout)
{assert(bus==ZDT_BUS_ARM && addr>=1 && addr<=3 && timeout==20);*p=position[addr-1];return HAL_OK;}
HAL_StatusTypeDef ZDT_ReadStatusFlags(zdt_bus_t bus,uint8_t addr,uint8_t *p,uint32_t timeout)
{assert(bus==ZDT_BUS_ARM && timeout==20);*p=(enabled[addr-1]?ZDT_STATUS_ENABLED:0U)|((freeze_m2 && addr==2)?0U:ZDT_STATUS_IN_POSITION)|(addr==2?injected_flags:0U);return HAL_OK;}
HAL_StatusTypeDef ZDT_Enable(zdt_bus_t bus,uint8_t addr,bool on,zdt_sync_t sync)
{assert(bus==ZDT_BUS_ARM && sync==ZDT_SYNC_NOW);enabled[addr-1]=on;return HAL_OK;}
HAL_StatusTypeDef ZDT_Stop(zdt_bus_t bus,uint8_t addr,zdt_sync_t sync)
{assert(bus==ZDT_BUS_ARM && sync==ZDT_SYNC_NOW);++stops[addr-1];return HAL_OK;}
HAL_StatusTypeDef ZDT_TriggerSync(zdt_bus_t bus){assert(bus==ZDT_BUS_ARM);return HAL_OK;}
HAL_StatusTypeDef ZDT_MovePositionEmm(zdt_bus_t bus,uint8_t addr,zdt_dir_t dir,uint16_t rpm,uint8_t accel,uint32_t pulses,zdt_move_mode_t mode,zdt_sync_t sync)
{
  int64_t delta=((int64_t)pulses*65536+1600)/3200;
  assert(bus==ZDT_BUS_ARM && mode==ZDT_MOVE_REL_NOW && sync==ZDT_SYNC_NOW && addr>=1 && addr<=3 && rpm>0);
  ++moves;++axis_moves[addr-1];last_rpm=rpm;last_accel=accel;
  if(!(freeze_m2 && addr==2))position[addr-1]+=dir==ZDT_DIR_CW?delta:-delta;
  return HAL_OK;
}
static void done(void)
{
  unsigned i;for(i=0;i<100 && ArmAction1_GetStatus()->state==ARM_ACTION_MOVING;i++){tick+=30;ArmAction1_Update(tick);}
  CHECK(ArmAction1_GetStatus()->state==ARM_ACTION_DONE);
}
static void setup(void)
{
  tick=100;memset(enabled,0,sizeof(enabled));position[0]=1000;position[1]=2000;position[2]=3000;
  memset(stops,0,sizeof(stops));memset(axis_moves,0,sizeof(axis_moves));moves=0;freeze_m2=false;injected_flags=0;
  ArmAction1_Init();CHECK(ArmAction1_ConfirmZero());
  CHECK(ArmAction1_MoveToOffsetsCoordinatedCdeg(view,limits));done();
  memset(stops,0,sizeof(stops));memset(axis_moves,0,sizeof(axis_moves));moves=0;
}
int main(void)
{
  int64_t held1,held3,lower,upper;unsigned i;
  setup();held1=ArmAction1_GetStatus()->target[0];held3=ArmAction1_GetStatus()->target[2];
  CHECK(!ArmAction1_MoveForearmOffsetCdeg(-19300,0));CHECK(!ArmAction1_MoveForearmOffsetCdeg(-19300,81));
  CHECK(moves==0 && ArmAction1_MoveForearmOffsetCdeg(-19300,80));
  CHECK(last_rpm==80 && last_accel==220 && moves==1 && axis_moves[0]==0 && axis_moves[2]==0);
  CHECK(ArmAction1_GetStatus()->held_axes==5 && ArmAction1_GetStatus()->command_rpm[0]==0 && ArmAction1_GetStatus()->command_rpm[2]==0);
  CHECK(ArmAction1_GetStatus()->target[0]==held1 && ArmAction1_GetStatus()->target[2]==held3);
  lower=ArmAction1_GetStatus()->target[1];done();CHECK(stops[0]==0 && stops[1]==1 && stops[2]==0);
  for(i=0;i<3;i++) {
    CHECK(ArmAction1_MoveForearmOffsetCdeg(-11300,80));upper=ArmAction1_GetStatus()->target[1];done();
    CHECK(upper-lower>=14540 && upper-lower<=14585);
    CHECK(ArmAction1_MoveForearmOffsetCdeg(-19300,80));done();
    CHECK(ArmAction1_GetStatus()->target[0]==held1 && ArmAction1_GetStatus()->target[2]==held3);
  }
  CHECK(moves==7 && axis_moves[1]==7 && stops[1]==7 && stops[0]==0 && stops[2]==0);
  CHECK(ArmAction1_MoveToOffsetsCoordinatedCdeg(zero,limits));done();CHECK(moves==10);
  setup();CHECK(ArmAction1_MoveForearmOffsetCdeg(-19300,80));position[2]+=1000;tick+=30;ArmAction1_Update(tick);
  CHECK(ArmAction1_GetStatus()->state==ARM_ACTION_FAULT && ArmAction1_GetStatus()->fault_axis==3);
  setup();freeze_m2=true;CHECK(ArmAction1_MoveForearmOffsetCdeg(-19300,80));tick+=4000;ArmAction1_Update(tick);
  CHECK(ArmAction1_GetStatus()->fault==ARM_ACTION_FAULT_TIMEOUT);
  setup();CHECK(ArmAction1_MoveForearmOffsetCdeg(-19300,80));injected_flags=ZDT_STATUS_STALL_PROTECT;tick+=30;ArmAction1_Update(tick);
  CHECK(ArmAction1_GetStatus()->fault==ARM_ACTION_FAULT_STALL);
  setup();CHECK(ArmAction1_MoveForearmOffsetCdeg(-19300,80));ArmAction1_Stop();tick+=1000;ArmAction1_Update(tick);
  CHECK(ArmAction1_GetStatus()->state==ARM_ACTION_STOPPED && moves==1 && !ArmAction1_MoveForearmOffsetCdeg(-11300,80));
  setup();ArmAction1_DeferSpinPositionChecks(true);
  CHECK(ArmAction1_MoveForearmOffsetCdeg(-19300,80));position[2]+=1000;done();
  CHECK(!ArmAction1_GetStatus()->forearm_leg_timed && ArmAction1_VerifyHold());
  CHECK(ArmAction1_MoveForearmOffsetCdeg(-11300,80));done();
  ArmAction1_DeferSpinPositionChecks(false);
  CHECK(!ArmAction1_VerifyHold() && ArmAction1_GetStatus()->fault_axis==3);
  setup();ArmAction1_DeferSpinPositionChecks(true);freeze_m2=true;
  CHECK(ArmAction1_MoveForearmOffsetCdeg(-19300,80));done();
  CHECK(ArmAction1_GetStatus()->forearm_leg_timed && stops[1]==1);
  CHECK(ArmAction1_MoveForearmOffsetCdeg(-11300,80));done();
  CHECK(ArmAction1_GetStatus()->forearm_leg_timed && moves==2);
  setup();ArmAction1_DeferSpinPositionChecks(true);
  CHECK(ArmAction1_MoveForearmOffsetCdeg(-19300,80));injected_flags=ZDT_STATUS_STALL_PROTECT;tick+=30;ArmAction1_Update(tick);
  CHECK(ArmAction1_GetStatus()->fault==ARM_ACTION_FAULT_STALL);
  setup();ArmAction1_DeferSpinPositionChecks(true);
  CHECK(ArmAction1_MoveShakePairCdeg(-21300,43800,160));done();
  CHECK(axis_moves[0]==0 && axis_moves[1]==1 && axis_moves[2]==1);
  CHECK(stops[0]==0 && stops[1]==1 && stops[2]==1);
  int64_t down_elbow=ArmAction1_GetStatus()->target[1];
  int64_t down_shoulder=ArmAction1_GetStatus()->target[2];
  for(i=0;i<3;i++) {
    CHECK(ArmAction1_MoveShakePairCdeg(-9300,31800,160));done();
    CHECK(ArmAction1_GetStatus()->target[1]-down_elbow>=21820);
    CHECK(down_shoulder-ArmAction1_GetStatus()->target[2]>=21820);
    CHECK(ArmAction1_GetStatus()->command_rpm[1]==160 && ArmAction1_GetStatus()->command_rpm[2]==160 && last_accel==220);
    CHECK(ArmAction1_MoveShakePairCdeg(-21300,43800,160));done();
  }
  CHECK(axis_moves[0]==0 && axis_moves[1]==7 && axis_moves[2]==7);
  printf("PASS: %u actual-arm assertions; single-axis and paired shake travel, M1/M3 held, three cycles, settle, return, drift/protection/timeout and stop.\n",checks);
  return 0;
}
