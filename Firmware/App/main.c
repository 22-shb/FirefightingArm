/* FirefightingArm: explicit zero -> vision -> grasp -> body spin -> original zero. */
#include "main.h"
#include "gpio.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "arm_button.h"
#include "chassis_motion.h"
#include "zdt_x42s.h"
#include "task1_board.h"
#include "fire_task.h"
#include "arm_motor_release.h"
#include "arm_action1.h"
#include "servo_pwm.h"
#include "fire_config.h"
#include "bno085_uart.h"
#include "oled.h"
#include <stdio.h>
#define TASK1_DISPLAY_TITLE "FIRE ARM LID V23"
static IWDG_HandleTypeDef watchdog;
static bool motor_bus_ready, oled_ready, boot_ok, watchdog_ready;
static bool arm_bus_ready;
static ArmMotorReleaseStatus release_status;
static HAL_StatusTypeDef boot_status;
static uint32_t show_tick;
static FireState shown_state=FIRE_FAULT;
/* Passive UART evidence: count the IRQ independently of HAL's byte callback. */
volatile uint32_t task1_uart5_irq_count;
volatile uint32_t task1_uart5_last_irq_sr;
volatile uint8_t task1_boot_stage;
void SystemClock_Config(void);

static void boot_page(uint8_t stage,char *message)
{
  task1_boot_stage=stage;
  if(!oled_ready) return;
  OLED_NewFrame();
  OLED_PrintASCIIString(0U,0U,TASK1_DISPLAY_TITLE,&afont8x6,OLED_COLOR_NORMAL);
  OLED_PrintASCIIString(0U,24U,message,&afont8x6,OLED_COLOR_NORMAL);
  OLED_ShowFrame();
}

void UART5_IRQHandler(void)
{
  ++task1_uart5_irq_count;
  task1_uart5_last_irq_sr = UART5->SR;
  HAL_UART_IRQHandler(&huart5);
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart)
{ Task1Board_RxComplete(uart); BNO085_UART_RxComplete(uart); }
void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{ Task1Board_RxError(uart); BNO085_UART_RxError(uart); }

static bool key_pressed(void)
{
  return (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_0) == GPIO_PIN_SET) ==
    (ARM_BUTTON_PRESSED_HIGH != 0);
}

static void show_fault_detail(char *line,size_t capacity)
{
  const ArmAction1Status *arm=ArmAction1_GetStatus();
  static const char *const wheel_names[]={"LF","LR","RF","RR"};
  chassis_motion_status_t motion;
  ChassisMotion_GetStatus(&motion);
  if(arm->fault==ARM_ACTION_FAULT_STALL && arm->fault_axis>=1U && arm->fault_axis<=ARM_MOTOR_COUNT) {
    const char *fault=(arm->flags[arm->fault_axis-1U] & ZDT_STATUS_STALL_PROTECT)?"PROTECT":"STALL";
    (void)snprintf(line,capacity,"ARM M%u %s",(unsigned)arm->fault_axis,fault);
  } else if(motion.fault_detail==CHASSIS_DETAIL_DRIVER_FLAGS && motion.fault_wheel<4U &&
            (motion.fault_flags & (ZDT_STATUS_STALL|ZDT_STATUS_STALL_PROTECT))) {
    const char *fault=(motion.fault_flags & ZDT_STATUS_STALL_PROTECT)?"PROTECT":"STALL";
    (void)snprintf(line,capacity,"WHEEL %s %s",wheel_names[motion.fault_wheel],fault);
  } else if(arm->fault==ARM_ACTION_FAULT_POSITION) {
    (void)snprintf(line,capacity,"ARM M%u POSITION",(unsigned)arm->fault_axis);
  }
}

static void show(void)
{
  static const char *const names[]={"PA0 ZERO / START","PREPARE VIEW",
    "ALIGN X LINE","APPROACH Y ONLY","CHECK TARGET LOST","VERIFY STOP","CH1 TO 70",
    "ALIGN GRAB XY","GRAB VERIFY STOP","READY TO LOWER","LOWER","CLAMP","LIFT","RELEASE LID",
    "LIFT EMPTY ARM","ARM TO ZERO","CH1 TO 35","DONE ZERO HOLD","STOPPED / RESET","FAULT / RESET"};
  const FireStatus *s=FireTask_GetStatus();
  char line[25];
  OLED_NewFrame();
  OLED_PrintASCIIString(0U,0U,TASK1_DISPLAY_TITLE,&afont8x6,OLED_COLOR_NORMAL);
  const char *phase=names[s->state];
  if(s->state==FIRE_APPROACH_BOTTOM || s->state==FIRE_GRAB_ALIGN) {
    if(!Task1Board_CameraResponding()) phase=s->placing?"WAIT CAM BOX":"WAIT CAM LID";
    else if(!s->target_visible) phase=s->placing?"BOX NOT SEEN":"LID NOT SEEN";
    else if(s->placing) phase="ALIGN BOX XY";
  } else if(s->state==FIRE_STOPPING && s->occlusion_handoff) phase="LID LOST STOP";
  OLED_PrintASCIIString(0U,12U,(char *)phase,&afont8x6,OLED_COLOR_NORMAL);
  (void)snprintf(line,sizeof(line),"X:%d Y:%d N:%u",(int)task1_last_x,(int)task1_last_y,(unsigned)s->stable_frames);
  OLED_PrintASCIIString(0U,24U,line,&afont8x6,OLED_COLOR_NORMAL);
  (void)snprintf(line,sizeof(line),"DX:%d DY:%d E:%u",(int)s->dx,(int)s->dy,(unsigned)s->error);
  OLED_PrintASCIIString(0U,36U,line,&afont8x6,OLED_COLOR_NORMAL);
  (void)snprintf(line,sizeof(line),"A:%u B:%d J:%u",(unsigned)s->aux_angle,(int)s->bottom_distance,(unsigned)s->gripper_closed);
  if(s->state==FIRE_FAULT) show_fault_detail(line,sizeof(line));
  shown_state=s->state;
  OLED_PrintASCIIString(0U,48U,line,&afont8x6,OLED_COLOR_NORMAL);
  OLED_ShowFrame();
}

int main(void)
{
  GPIO_InitTypeDef key = {0};
  HAL_StatusTypeDef result;
  zdt_wheel_t wheel;
  bool watchdog_reset;
  HAL_Init(); SystemClock_Config();
  watchdog_reset = __HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  MX_GPIO_Init();
  /* Clear a retained teaching screen before any motor UART transactions. */
  MX_I2C1_Init();
  oled_ready=HAL_I2C_IsDeviceReady(&hi2c1,0x78U,2U,30U)==HAL_OK;
  if(oled_ready) OLED_Init();
  boot_page(1U,"INIT UART / PWM");
  MX_TIM1_Init(); MX_TIM2_Init();
  MX_USART2_UART_Init(); MX_USART3_UART_Init(); MX_UART4_Init();
  MX_UART5_Init(); MX_USART6_UART_Init(); MX_USART1_UART_Init();
  ChassisMotion_Init();
  boot_status = Task1Board_Init() ? HAL_OK : HAL_ERROR;
  Task1Board_PollRx();
  boot_page(2U,"INIT MOTOR BUS");
  result = ArmMotor_Init();
  if (result == HAL_OK) motor_bus_ready = arm_bus_ready = true;
  else boot_status = result;
  boot_page(3U,"STOP CHASSIS");
  ChassisMotion_RequestStop();
  if (ChassisMotion_Service(HAL_GetTick()) != HAL_OK) boot_status = HAL_ERROR;
  Task1Board_PollRx();
  if (watchdog_reset) boot_status = HAL_ERROR; /* Never auto-release on watchdog reset. */
  if (boot_status == HAL_OK) {
    for (wheel=ZDT_WHEEL_LF;wheel<=ZDT_WHEEL_RR;wheel=(zdt_wheel_t)((uint8_t)wheel+1U)) {
      result=ZDT_WheelStop(wheel);
      if (result!=HAL_OK) boot_status=result;
      result=ZDT_WheelEnable(wheel,false);
      if (result!=HAL_OK) boot_status=result;
    }
  }
  if (!watchdog_reset) {
    result=ServoPWM_InitAtAngles(FIRE_AUX_OBSERVE_DEG,0U);
    if (result!=HAL_OK) boot_status=result;
  }
  Task1Board_PollRx();
  if (boot_status==HAL_OK) {
    if (oled_ready) {
      OLED_NewFrame();
      OLED_PrintASCIIString(0U,0U,TASK1_DISPLAY_TITLE,&afont8x6,OLED_COLOR_NORMAL);
      OLED_PrintASCIIString(0U,24U,"SUPPORT ARM / RELEASE",&afont8x6,OLED_COLOR_NORMAL);
      OLED_ShowFrame();
    }
    {
      uint32_t prepare_tick=HAL_GetTick();
      while(HAL_GetTick()-prepare_tick<500U) {
        Task1Board_PollRx(); HAL_Delay(1U);
      }
    }
    boot_page(4U,"CHECK ARM RELEASE");
    result=ArmMotorRelease_All(&release_status);
    if (result!=HAL_OK || release_status.released_mask!=7U)
      boot_status=result==HAL_OK?HAL_ERROR:result;
  }
  Task1Board_PollRx();
  boot_page(5U,"INIT TASK / WAIT PA0");
  ArmAction1_Init();
  if (watchdog_reset && arm_bus_ready) ArmAction1_Stop();
  FireTask_Init();
  boot_ok=boot_status==HAL_OK && FireTask_GetStatus()->state==FIRE_IDLE;
  if (!boot_ok) Task1Board_Fault(ALIGN_ERROR_MOTOR);
  /* Enable after the original bounded boot-release sequence. */
  watchdog.Instance = IWDG;
  watchdog.Init.Prescaler = IWDG_PRESCALER_64;
  watchdog.Init.Reload = 1999U; /* Approximately 4 s; reset never auto-releases arm. */
  if (HAL_IWDG_Init(&watchdog) != HAL_OK) Error_Handler();
  watchdog_ready = true;
  __HAL_RCC_GPIOA_CLK_ENABLE();
  key.Pin = GPIO_PIN_0; key.Mode = GPIO_MODE_INPUT;
  key.Pull = ARM_BUTTON_PRESSED_HIGH ? GPIO_PULLDOWN : GPIO_PULLUP;
  HAL_GPIO_Init(GPIOA, &key);
  ArmButton_Init(key_pressed(), HAL_GetTick());
  task1_boot_stage=6U;
  for (;;) {
    Task1Board_PollRx();
    if (ArmButton_Update(key_pressed(), HAL_GetTick())) {
      if (boot_ok && FireTask_GetStatus()->state==FIRE_IDLE) {
        if (!ArmAction1_ConfirmZero() || ServoPWM_SetAngle(TIM_CHANNEL_1,FIRE_AUX_OBSERVE_DEG)!=HAL_OK ||
            ServoPWM_SetAngle(TIM_CHANNEL_2,FIRE_JAW_CLOSED_DEG)!=HAL_OK) {
          boot_ok=false; boot_status=HAL_ERROR; Task1Board_Fault(ALIGN_ERROR_MOTOR);
        } else {
          Task1Board_PollRx();
          if (!FireTask_Start(HAL_GetTick())) { boot_ok=false; boot_status=HAL_ERROR; }
        }
      } else if (FireTask_GetStatus()->state!=FIRE_IDLE) FireTask_Stop();
    }
    FireTask_Update(HAL_GetTick());
    if (oled_ready && ((HAL_GetTick()-show_tick>=250U) ||
        FireTask_GetStatus()->state!=shown_state)) {
      show(); show_tick = HAL_GetTick();
    }
    (void)HAL_IWDG_Refresh(&watchdog);
    HAL_Delay(1U);
  }
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef osc = {0};
  RCC_ClkInitTypeDef clock = {0};
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  osc.HSEState = RCC_HSE_ON; osc.PLL.PLLState = RCC_PLL_ON;
  osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  osc.PLL.PLLM = 8U; osc.PLL.PLLN = 336U;
  osc.PLL.PLLP = RCC_PLLP_DIV2; osc.PLL.PLLQ = 4U;
  if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();
  clock.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
    RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  clock.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  clock.AHBCLKDivider = RCC_SYSCLK_DIV1;
  clock.APB1CLKDivider = RCC_HCLK_DIV4; clock.APB2CLKDivider = RCC_HCLK_DIV2;
  if (HAL_RCC_ClockConfig(&clock, FLASH_LATENCY_5) != HAL_OK) Error_Handler();
}

void Error_Handler(void)
{
  /* Keep SysTick/interrupts available for bounded UART stop retries.
   * Watchdog reset returns to boot stop and requires a new PA0 start. */
  boot_page(0xFFU,"BOOT ERROR");
  if (arm_bus_ready) ArmAction1_Stop();
  for (;;) {
    if (motor_bus_ready) {
      ChassisMotion_RequestStop();
      (void)ChassisMotion_Service(HAL_GetTick());
    }
    if (!watchdog_ready) __NOP();
  }
}
#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{ (void)file; (void)line; Error_Handler(); }
#endif
