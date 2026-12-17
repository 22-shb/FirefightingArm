#include "task1_board.h"
#include "usart.h"
#include "chassis_motion.h"
#include <string.h>

/* Bounded ISR queue: UART parsing and motor work are foreground-only. */
#define RX_CAPACITY 2048U
#define RX_RECOVERABLE_ERRORS (HAL_UART_ERROR_PE | HAL_UART_ERROR_NE | HAL_UART_ERROR_FE | HAL_UART_ERROR_ORE)
#define RX_ERROR_BURST_MS 1000U
#define RX_ERROR_BURST_LIMIT 3U
typedef struct {uint32_t tick;uint8_t byte;} RxEntry;
static volatile RxEntry queue[RX_CAPACITY];
static volatile uint16_t head,tail;
static volatile bool uart_failed,overflow,rx_gap;
static uint32_t rx_error_window_tick;
static uint8_t rx_error_burst,rx_byte;
static VisionProtocol parser;
static VisionTarget tracked_target;
static uint32_t select_tick,last_target_frame_tick;
static bool have_target_frame;
#define CAMERA_SELECT_RETRY_MS 250U
#define CAMERA_SELECT_TIMEOUT_MS 5U

static void request_camera_target(uint32_t now)
{
  uint8_t command[]="SEL,LID\n";
  if(tracked_target==VISION_TARGET_BOX) memcpy(command,"SEL,BOX\n",sizeof(command));
  select_tick=now;
  (void)HAL_UART_Transmit(&huart5,command,sizeof(command)-1U,CAMERA_SELECT_TIMEOUT_MS);
}

bool Task1Board_CameraResponding(void)
{
  return have_target_frame && HAL_GetTick()-last_target_frame_tick<CAMERA_SELECT_RETRY_MS;
}
static VisionAlign align; /* Board lifecycle/fault status, not a second PID. */
static VisionEvent single_event,loss_event;
static bool single_pending,loss_pending,initialized,started;
static bool have_previous_xy;
static int16_t previous_x,previous_y;
static uint32_t previous_xy_tick;
static uint8_t lost_run;
volatile uint32_t task1_rx_bytes,task1_uart_errors,task1_queue_overflows;
volatile uint32_t task1_uart_error_bits,task1_uart_rearm_errors;
volatile uint32_t task1_xy_frames,task1_no_target_frames,task1_bad_frames;
volatile int16_t task1_last_x,task1_last_y;

static uint32_t lock(void)
{ uint32_t mask = __get_PRIMASK(); __disable_irq(); return mask; }
static void unlock(uint32_t mask) { __set_PRIMASK(mask); }

static void rearm_failed(void)
{
  uart_failed=true; ++task1_uart_errors; ++task1_uart_rearm_errors;
  task1_uart_error_bits |= TASK1_UART_DIAG_REARM;
}

void Task1Board_RxComplete(UART_HandleTypeDef *uart)
{
  uint16_t next;
  if (uart != &huart5) return;
  ++task1_rx_bytes;
  /* HAL invokes RxComplete before ErrorCallback for RXNE plus an error.
   * Receive_IT clears ErrorCode: do not erase ORE before HAL tests it, and
   * never enqueue the errored byte. ErrorCallback rearms after HAL cleanup. */
  if (uart->ErrorCode != HAL_UART_ERROR_NONE) return;
  next = (uint16_t)((head+1U) & (RX_CAPACITY-1U));
  if (next == tail) { overflow = true; ++task1_queue_overflows; }
  else {
    queue[head].tick = HAL_GetTick(); queue[head].byte = rx_byte;
    __DMB(); head = next;
  }
  if (HAL_UART_Receive_IT(&huart5, &rx_byte, 1U) != HAL_OK) {
    rearm_failed();
  }
}

void Task1Board_RxError(UART_HandleTypeDef *uart)
{
  uint32_t error, now;
  if (uart != &huart5) return;
  error=uart->ErrorCode; now=HAL_GetTick();
  ++task1_uart_errors;
  task1_uart_error_bits |= error!=HAL_UART_ERROR_NONE ? error : TASK1_UART_DIAG_UNKNOWN;
  rx_gap=true;
  if (error==HAL_UART_ERROR_NONE || (error & ~RX_RECOVERABLE_ERRORS)!=0U) {
    uart_failed=true; return;
  }
  if (rx_error_burst==0U || now-rx_error_window_tick>=RX_ERROR_BURST_MS) {
    rx_error_window_tick=now; rx_error_burst=0U;
  }
  if (rx_error_burst<RX_ERROR_BURST_LIMIT) ++rx_error_burst;
  if (rx_error_burst>=RX_ERROR_BURST_LIMIT) uart_failed=true;
  /* HAL has now finished its ORE cleanup. Rearm here, not after the main
   * loop's blocking motor/OLED work. No TX, waits or parsing in the ISR. */
  __HAL_UART_CLEAR_OREFLAG(&huart5);
  if (uart->RxState==HAL_UART_STATE_READY) {
    if (HAL_UART_Receive_IT(&huart5,&rx_byte,1U)!=HAL_OK) rearm_failed();
  } else if (uart->RxState!=HAL_UART_STATE_BUSY_RX) rearm_failed();
}

static bool pop(RxEntry *entry)
{
  uint32_t mask = lock();
  if (tail == head) { unlock(mask); return false; }
  entry->tick = queue[tail].tick; entry->byte = queue[tail].byte;
  tail = (uint16_t)((tail+1U) & (RX_CAPACITY-1U));
  unlock(mask); return true;
}

bool Task1Board_Init(void)
{
  head=tail=0U;uart_failed=overflow=rx_gap=false;
  initialized=started=single_pending=loss_pending=have_previous_xy=false;lost_run=0U;
  rx_error_burst=0U;rx_error_window_tick=0U;
  task1_rx_bytes=task1_uart_errors=task1_queue_overflows=0U;
  task1_uart_error_bits=task1_uart_rearm_errors=0U;
  task1_xy_frames=task1_no_target_frames=task1_bad_frames=0U;
  task1_last_x=task1_last_y=-1;
  memset(&align,0,sizeof(align));align.stop=true;
  VisionProtocol_Init(&parser);tracked_target=VISION_TARGET_UNTAGGED;have_target_frame=false;
  HAL_NVIC_SetPriority(UART5_IRQn,1U,0U);HAL_NVIC_EnableIRQ(UART5_IRQn);
  if(HAL_UART_Receive_IT(&huart5,&rx_byte,1U)!=HAL_OK) {
    VisionAlign_Fault(&align,ALIGN_ERROR_UART);return false;
  }
  initialized=true;return true;
}

bool Task1Board_StartSingle(void)
{
  if(!initialized || started || align.state!=ALIGN_IDLE || uart_failed || overflow) return false;
  if(ChassisMotion_EnableAndVerify()!=HAL_OK) {
    VisionAlign_Fault(&align,ALIGN_ERROR_MOTOR);return false;
  }
  started=true;single_pending=loss_pending=false;return true;
}

void Task1Board_BeginTracking(VisionTarget target)
{
  uint32_t mask=lock();
  tracked_target=target;
  tail=head;single_pending=loss_pending=have_previous_xy=false;lost_run=0U;
  unlock(mask);
  /* Camera is free-running: do not accept a line spanning preparation/start. */
  VisionProtocol_DiscardPartial(&parser);
  have_target_frame=false;
  request_camera_target(HAL_GetTick());
}

bool Task1Board_TakeSingleEvent(VisionEvent *event)
{
  if(event==0) return false;
  if(loss_pending) {*event=loss_event;loss_pending=false;return true;}
  if(!single_pending) return false;
  *event=single_event;single_pending=false;return true;
}

void Task1Board_EndTracking(void)
{
  tracked_target=VISION_TARGET_UNTAGGED;
  single_pending=loss_pending=have_target_frame=false;
}

void Task1Board_Stop(void) {Task1Board_EndTracking();VisionAlign_Stop(&align);}
void Task1Board_Fault(AlignError error) {Task1Board_EndTracking();VisionAlign_Fault(&align,error);}
const VisionAlign *Task1Board_Status(void) {return &align;}

static void on_event(const VisionEvent *event)
{
  task1_last_x=event->x;task1_last_y=event->y;
  if(event->type==VISION_LOST) {
    loss_event=*event;
    if(event->camera_report) {
      if(lost_run<255U) ++lost_run;
      loss_event.have_previous_xy=have_previous_xy;
      loss_event.previous_x=previous_x;loss_event.previous_y=previous_y;
      loss_event.previous_xy_tick=previous_xy_tick;loss_event.lost_frames=lost_run;
    } else {lost_run=0U;have_previous_xy=false;}
    loss_pending=true;single_pending=false;++task1_no_target_frames;
  } else {
    previous_x=event->x;previous_y=event->y;previous_xy_tick=event->tick;
    have_previous_xy=true;lost_run=0U;
    single_event=*event;single_pending=true;++task1_xy_frames;
  }
}

void Task1Board_PollRx(void)
{
  RxEntry entry;VisionEvent event;uint16_t count=0U;
  uint32_t mask=lock();
  bool failed=uart_failed,full=overflow,gap=rx_gap;
  uart_failed=overflow=rx_gap=false;
  if(failed || full || gap) tail=head;
  unlock(mask);
  if(failed || full || gap) {
    single_pending=loss_pending=false;
    if(failed || full) VisionAlign_Fault(&align,full?ALIGN_ERROR_OVERFLOW:ALIGN_ERROR_UART);
    else {
      memset(&event,0,sizeof(event));event.type=VISION_LOST;
      event.tick=HAL_GetTick();event.x=event.y=-1;on_event(&event);
    }
    VisionProtocol_DiscardPartial(&parser);
    if(failed) {
      if(HAL_UART_AbortReceive(&huart5)!=HAL_OK) rearm_failed();
      __HAL_UART_CLEAR_OREFLAG(&huart5);
      if(HAL_UART_Receive_IT(&huart5,&rx_byte,1U)!=HAL_OK) rearm_failed();
    }
  }
  while(count<RX_CAPACITY && pop(&entry)) {
    if(VisionProtocol_Feed(&parser,entry.byte,entry.tick,&event) &&
       tracked_target!=VISION_TARGET_UNTAGGED && event.target==tracked_target) {
      last_target_frame_tick=event.tick;
      have_target_frame=true;
      on_event(&event);
    }
    ++count;
  }
  task1_bad_frames=parser.bad_frames;
  if(align.state!=ALIGN_FAULT && tracked_target!=VISION_TARGET_UNTAGGED &&
     !Task1Board_CameraResponding() && HAL_GetTick()-select_tick>=CAMERA_SELECT_RETRY_MS)
    request_camera_target(HAL_GetTick());
}
