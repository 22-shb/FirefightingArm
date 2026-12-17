#include "imu.h"
#include "bno085_uart.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
static uint32_t now,tick;static int16_t raw;static bool pending;
uint32_t HAL_GetTick(void){return now;}
HAL_StatusTypeDef BNO085_UART_Init(void){return HAL_OK;}
bool BNO085_UART_Update(void){return pending;}
bool BNO085_UART_GetLatestWithTick(bno085_rvc_data_t *data,uint32_t *sample_tick)
{if(!pending)return false;data->yaw_cdeg=raw;*sample_tick=tick;pending=false;return true;}
static void sample(int16_t yaw,uint32_t received)
{raw=yaw;tick=received;pending=true;imu_update();}
int main(void)
{
  assert(imu_init());assert(!imu_is_valid_at(0U));
  now=1000U;sample(17000,100U);assert(!imu_is_valid_at(now));
  sample(-17000,200U);assert(fabsf(imu_get_yaw_deg()+20.0f)<0.01f);
  assert(imu_has_gyro_z() && fabsf(imu_get_gyro_z_dps()+200.0f)<0.01f);
  assert(imu_get_last_update_ms()==200U && imu_is_valid_at(450U) && !imu_is_valid_at(451U));
  sample(-16000,300U);assert(fabsf(imu_get_yaw_deg()+30.0f)<0.01f);
  imu_zero_yaw();assert(fabsf(imu_get_yaw_deg())<0.01f);
  sample(-15000,700U);assert(!imu_has_gyro_z());
  puts("PASS: actual IMU adapter preserves RX timestamps, original sign, yaw wrap and stale/rate-gap behavior.");
  return 0;
}
