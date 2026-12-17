#ifndef FIRE_TASK_H
#define FIRE_TASK_H
#include "vision_align.h"
typedef enum {
  FIRE_IDLE,FIRE_PREPARE,FIRE_ALIGN_X,FIRE_APPROACH_BOTTOM,FIRE_OCCLUSION_WAIT,FIRE_STOPPING,
  FIRE_AUX_SETTLE,FIRE_GRAB_ALIGN,FIRE_GRAB_STOP,FIRE_OPEN,FIRE_LOWER,FIRE_CLOSE,FIRE_LIFT,FIRE_RELEASE,FIRE_RETRACT,
  FIRE_HOME,FIRE_AUX_RESET,FIRE_HOLD,FIRE_STOPPED,FIRE_FAULT
} FireState;
typedef struct {
  FireState state;
  AlignError error;
  uint8_t stable_frames;
  uint16_t aux_angle;
  int16_t bottom_distance;
  int16_t x,y; /* Latest absolute camera center; -1 when absent. */
  int16_t dx,dy; /* Current-resolution pixel errors before deadbands. */
  bool target_visible,gripper_closed,occlusion_handoff;
  uint8_t lost_frames;
  bool placing;
} FireStatus;
void FireTask_Init(void);
bool FireTask_Start(uint32_t now);
void FireTask_Update(uint32_t now);
void FireTask_Stop(void);
const FireStatus *FireTask_GetStatus(void);
#endif
