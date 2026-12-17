#ifndef TASK1_BOARD_H
#define TASK1_BOARD_H
#include "stm32f4xx_hal.h"
#include "vision_align.h"

/* Target selection and class-specific UART coordinates. */
bool Task1Board_Init(void);
bool Task1Board_StartSingle(void);
void Task1Board_BeginTracking(VisionTarget target);
void Task1Board_EndTracking(void);
bool Task1Board_CameraResponding(void);
bool Task1Board_TakeSingleEvent(VisionEvent *event);
void Task1Board_Stop(void);
void Task1Board_Fault(AlignError error);
void Task1Board_PollRx(void);
void Task1Board_RxComplete(UART_HandleTypeDef *uart);
void Task1Board_RxError(UART_HandleTypeDef *uart);
const VisionAlign *Task1Board_Status(void);
extern volatile uint32_t task1_rx_bytes,task1_uart_errors,task1_queue_overflows;
extern volatile uint32_t task1_xy_frames,task1_no_target_frames,task1_bad_frames;
extern volatile int16_t task1_last_x,task1_last_y;
#define TASK1_UART_DIAG_REARM 0x100U
#define TASK1_UART_DIAG_UNKNOWN 0x400U
extern volatile uint32_t task1_uart_error_bits,task1_uart_rearm_errors;
#endif
