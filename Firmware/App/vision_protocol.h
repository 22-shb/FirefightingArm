#ifndef VISION_PROTOCOL_H
#define VISION_PROTOCOL_H
#include <stdbool.h>
#include <stdint.h>

#define VISION_FRAME_WIDTH 640
#define VISION_FRAME_HEIGHT 360
#define VISION_LINE_CAPACITY 32U
#define VISION_LINE_GAP_MS 100U
/* QR/POSITION remain internal generic PID events, never decoded from UART. */
typedef enum {VISION_NONE,VISION_QR,VISION_XY,VISION_LOST,VISION_POSITION} VisionEventType;
typedef enum {VISION_TARGET_UNTAGGED,VISION_TARGET_LID,VISION_TARGET_BOX} VisionTarget;
typedef struct {
  VisionTarget target;
  VisionEventType type;
  uint32_t tick; /* First byte RX timestamp, never foreground parse time. */
  int16_t x,y;
  bool camera_report; /* True only for a complete valid XY line, not UART gap. */
  bool have_previous_xy;
  int16_t previous_x,previous_y;
  uint32_t previous_xy_tick;
  uint8_t lost_frames; /* Consecutive camera (-1,-1), set by board adapter. */
  int16_t dx,dy;
  uint16_t size;
  uint8_t qr[3],want,position;
} VisionEvent;
typedef struct {
  uint8_t line[VISION_LINE_CAPACITY],used;
  bool discard,have_byte;
  uint32_t line_tick,last_byte_tick,frames,bad_frames;
} VisionProtocol;
void VisionProtocol_Init(VisionProtocol *p);
/* Require a new LF boundary after UART errors and task handoffs. */
void VisionProtocol_DiscardPartial(VisionProtocol *p);
bool VisionProtocol_Feed(VisionProtocol *p,uint8_t byte,uint32_t tick,VisionEvent *event);
#endif
