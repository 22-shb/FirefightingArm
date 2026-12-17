#include "chassis_motion.h"
#include "zdt_x42s.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static uint32_t tick=1000U;static unsigned speeds,triggers;
static uint16_t expected_rpm=375U;
static uint8_t expected_accel=200U;
static uint8_t reported_flags=ZDT_STATUS_ENABLED|ZDT_STATUS_IN_POSITION;
static uint8_t wheels_read;
uint32_t HAL_GetTick(void){return tick;}
void HAL_Delay(uint32_t ms){tick+=ms;}
bool ZDT_WheelGetBusAddr(zdt_wheel_t wheel,zdt_bus_t *bus,uint8_t *addr)
{*bus=wheel<=ZDT_WHEEL_LR?ZDT_BUS_LEFT:ZDT_BUS_RIGHT;*addr=(uint8_t)wheel;return true;}
HAL_StatusTypeDef ZDT_SetSpeedEmm(zdt_bus_t bus,uint8_t addr,zdt_dir_t dir,uint16_t rpm,uint8_t accel,zdt_sync_t sync)
{(void)bus;(void)addr;assert(dir==ZDT_DIR_CW && rpm==expected_rpm && accel==expected_accel && sync==ZDT_SYNC_CACHE);++speeds;return HAL_OK;}
HAL_StatusTypeDef ZDT_TriggerSync(zdt_bus_t bus){(void)bus;++triggers;return HAL_OK;}
HAL_StatusTypeDef ZDT_Stop(zdt_bus_t bus,uint8_t addr,zdt_sync_t sync)
{(void)bus;(void)addr;(void)sync;return HAL_OK;}
HAL_StatusTypeDef ZDT_ChassisEnable(bool enabled){(void)enabled;return HAL_OK;}
HAL_StatusTypeDef ZDT_ChassisStop(void){return HAL_OK;}
HAL_StatusTypeDef ZDT_WheelReadStatusFlags(zdt_wheel_t wheel,uint8_t *flags,uint32_t timeout)
{(void)timeout;wheels_read|=(uint8_t)(1U<<((unsigned)wheel-1U));*flags=reported_flags;return HAL_OK;}
HAL_StatusTypeDef ZDT_ChassisForwardPositionEmm(uint16_t rpm,uint8_t accel,uint32_t pulse)
{(void)rpm;(void)accel;(void)pulse;return HAL_OK;}
HAL_StatusTypeDef ZDT_MovePositionEmm(zdt_bus_t bus,uint8_t addr,zdt_dir_t dir,uint16_t rpm,uint8_t accel,uint32_t pulse,zdt_move_mode_t mode,zdt_sync_t sync)
{(void)bus;(void)addr;(void)dir;(void)rpm;(void)accel;(void)pulse;(void)mode;(void)sync;return HAL_OK;}
int main(void)
{
  chassis_motion_status_t status;
  ChassisMotion_Init();
  assert(ChassisMotion_SubmitWheelRpm(121.0f,0.0f,0.0f,0.0f)==HAL_ERROR);
  assert(ChassisMotion_SubmitSpinWheelRpm(-375.0f)==HAL_OK);
  ChassisMotion_GetStatus(&status);
  assert(status.wheel_rpm[0]==375.0f && status.wheel_rpm[1]==375.0f);
  assert(status.wheel_rpm[2]==-375.0f && status.wheel_rpm[3]==-375.0f);
  assert(ChassisMotion_Service(tick)==HAL_OK && speeds==4U && triggers==2U);
  expected_rpm=10U;expected_accel=40U;tick+=30U;
  assert(ChassisMotion_SubmitWheelRpm(10.0f,10.0f,-10.0f,-10.0f)==HAL_OK);
  assert(ChassisMotion_Service(tick)==HAL_OK && speeds==8U && triggers==4U);
  expected_rpm=375U;expected_accel=200U;tick+=30U;
  assert(ChassisMotion_SubmitSpinWheelRpm(-375.0f)==HAL_OK);
  assert(ChassisMotion_Service(tick)==HAL_OK && speeds==12U && triggers==6U);
  assert(ChassisMotion_SubmitSpinWheelRpm(3000.0f)==HAL_OK);
  assert(ChassisMotion_SubmitSpinWheelRpm(3001.0f)==HAL_ERROR);
  assert(ChassisMotion_SubmitSpinWheelRpm(NAN)==HAL_ERROR);
  assert(ChassisMotion_SubmitSpinWheelRpm(0.0f)==HAL_OK);
  assert(ChassisMotion_SubmitSpinWheelRpm(375.0f)==HAL_BUSY);
  ChassisMotion_Init();ChassisMotion_SetSpinMode(true);
  reported_flags=ZDT_STATUS_ENABLED|ZDT_STATUS_STALL;
  assert(ChassisMotion_PollHealth(tick)==HAL_OK);
  ChassisMotion_GetStatus(&status);assert(!status.fault_latched);
  reported_flags|=ZDT_STATUS_STALL_PROTECT;tick+=100U;
  assert(ChassisMotion_PollHealth(tick)==HAL_ERROR);
  ChassisMotion_Init();ChassisMotion_SetSpinMode(true);reported_flags=0U;tick+=100U;
  assert(ChassisMotion_PollHealth(tick)==HAL_ERROR);
  ChassisMotion_Init();reported_flags=ZDT_STATUS_ENABLED|ZDT_STATUS_STALL;tick+=100U;
  assert(ChassisMotion_PollHealth(tick)==HAL_ERROR);
  ChassisMotion_Init();ChassisMotion_SetSpinMode(true);
  assert(ChassisMotion_VerifyAfterSpin()==HAL_ERROR);
  ChassisMotion_Init();ChassisMotion_SetSpinMode(true);
  reported_flags=ZDT_STATUS_ENABLED;wheels_read=0U;
  assert(ChassisMotion_VerifyAfterSpin()==HAL_OK && wheels_read==15U);
  reported_flags|=ZDT_STATUS_STALL;tick+=100U;
  assert(ChassisMotion_PollHealth(tick)==HAL_ERROR);
  ChassisMotion_Init();reported_flags=ZDT_STATUS_ENABLED|ZDT_STATUS_STALL_PROTECT;
  assert(ChassisMotion_EnableAndVerify()==HAL_ERROR);
  ChassisMotion_GetStatus(&status);
  assert(status.fault_latched && status.fault_detail==CHASSIS_DETAIL_DRIVER_FLAGS &&
         status.fault_wheel==0U && (status.fault_flags & ZDT_STATUS_STALL_PROTECT)!=0U);
  puts("PASS: actual dispatch switches spin acceleration 200 / normal 40; spin stall is diagnostic; disabled/protected drivers still fault; actual chassis dispatch accepts 375 RPM spin, keeps low-speed API cap, rejects malformed/protocol overflow and pending-stop movement.");
  return 0;
}
