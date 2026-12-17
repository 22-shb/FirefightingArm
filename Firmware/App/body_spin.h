#ifndef BODY_SPIN_H
#define BODY_SPIN_H
#include <stdbool.h>
#include <stdint.h>
typedef enum {SPIN_IDLE,SPIN_RUNNING,SPIN_DECEL,SPIN_BRAKING,SPIN_FAULT} BodySpinState;
typedef enum {SPIN_ERROR_NONE,SPIN_ERROR_CONFIG,SPIN_ERROR_IMU,SPIN_ERROR_DIRECTION,
  SPIN_ERROR_STALL,SPIN_ERROR_TIMEOUT} BodySpinError;
typedef enum {SPIN_STOP_NONE,SPIN_STOP_ANGLE,SPIN_STOP_TIME_LIMIT} BodySpinStopReason;
typedef struct {
  BodySpinState state;
  BodySpinError error;
  BodySpinStopReason stop_reason;
  float requested_body_rpm,measured_body_rpm,progress_deg,turn_wheel_rpm;
} BodySpinStatus;
void BodySpin_Init(void);
bool BodySpin_Start(uint32_t now,float yaw_deg,uint32_t sample_tick,bool valid);
/* Default true; a concurrent arm action may hold the final 1RPM crawl until done. */
void BodySpin_SetFinishAllowed(bool allowed);
void BodySpin_Update(uint32_t now,float yaw_deg,uint32_t sample_tick,bool valid);
const BodySpinStatus *BodySpin_GetStatus(void);
#endif
