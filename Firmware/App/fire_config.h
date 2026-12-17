#ifndef FIRE_CONFIG_H
#define FIRE_CONFIG_H
#include "task1_taught_path.h"
#include "robot_config.h"

/* Camera transmits absolute pixels in XY,x,y\n at 640x360.
 * Candle stage ignores X; the second-stage grab line is 400px. Raw Y=359 is bottom.
 * Camera alone selects box/lid; no label or token is transmitted. */
#define FIRE_REFERENCE_X 400
#define FIRE_REFERENCE_Y 359
#define FIRE_ALIGN_X_TOL_PX 6
#define FIRE_ALIGN_Y_TOL_PX 30 /* Candle stage: Y only, stop within 30px. */
#define FIRE_AUX_OBSERVE_DEG 35U
#define FIRE_AUX_GRASP_DEG 70U
/* Shared fine alignment point for lid pickup and box placement. */
#define FIRE_GRAB_REFERENCE_X 400
#define FIRE_GRAB_REFERENCE_Y 82
#define FIRE_GRAB_X_TOL_PX 6
#define FIRE_GRAB_Y_TOL_PX 5
/* Preserve original physical-pixel tuning for 2x horizontal / 1.5x vertical. */
#define FIRE_ALIGN_X_KP 0.15f
#define FIRE_ALIGN_Y_KP 0.20f
#define FIRE_STABLE_FRAMES 5U
#define FIRE_RX_TIMEOUT_MS 250U
/* During an actual bottom approach, camera loss can indicate edge occlusion.
 * Serial silence and UART-error invalidation are never grab authorization. */
#define FIRE_OCCLUSION_LOST_FRAMES 2U
#define FIRE_OCCLUSION_CONTEXT_MS 750U
#define FIRE_ALIGN_TIMEOUT_MS 60000U
#define FIRE_ARM_TIMEOUT_MS 60000U
#define FIRE_TASK_TIMEOUT_MS 240000U
#define FIRE_ENCODER_PERIOD_MS 40U
#define FIRE_ENCODER_STABLE_UNITS 80LL
#define FIRE_ENCODER_STABLE_SWEEPS 2U
#define FIRE_ENCODER_TIMEOUT_MS 5000U
#define FIRE_SERVO_SETTLE_MS 500U
#define FIRE_JAW_OPEN_DEG 60U
#define FIRE_JAW_CLOSED_DEG 0U

/* MOTOR SHAFT centidegrees from the original manually confirmed PA0 zero.
 * The lower endpoint is computed by the inherited taught interpolation. */
static const int32_t FIRE_VIEW_CDEG[3]=TASK1_TAUGHT_VIEW_CDEG;
static const int32_t FIRE_LID_PICK_CDEG[3]={TASK1_TAUGHT_VIEW_M1_CDEG,-51191L,76448L};
static const int32_t FIRE_GRASP_GOAL_CDEG[3]={TASK1_TAUGHT_VIEW_M1_CDEG,-54085L,69611L};
static const uint16_t FIRE_GRASP_RPM[3]={20U,22U,20U};

/* Vehicle angular rate, NOT wheel speed. Original mecanum rotation radius.
 * Current target75 vehicle RPM / 540deg; old 120 wheel-RPM cap remains removed. */
#define FIRE_SPIN_BODY_RPM 75.0f
#define FIRE_SPIN_ANGLE_DEG 540.0f
/* Each shaft swings this far on either side of its observation position. */
#define FIRE_SHAKE_AMPLITUDE_CDEG 6000L
#define FIRE_SHAKE_CYCLES 3U
#define FIRE_SHAKE_RPM 160U
#define FIRE_SPIN_DIRECTION (-1) /* Left-positive IMU convention: -1 is clockwise. */
#define FIRE_SPIN_ROTATION_RADIUS_MM 250.0f
#define FIRE_SPIN_PROTOCOL_MAX_RPM 3000.0f /* Existing Emm wire/driver range. */
#define FIRE_SPIN_RATE_KP 0.45f
#define FIRE_SPIN_RATE_KI 0.50f
#define FIRE_SPIN_INTEGRAL_LIMIT_RPM 100.0f
#define FIRE_SPIN_ACCEL_DPS2 2000.0f
#define FIRE_SPIN_DECEL_DPS2 80.0f
#define FIRE_SPIN_WHEEL_SLEW_RPM_S 2200.0f
#define FIRE_SPIN_STOP_DECEL_RPM_S 120.0f
#define FIRE_SPIN_STOP_FINAL_MS 100U
#define FIRE_SPIN_END_TOL_DEG 1.0f
#define FIRE_SPIN_STOP_RATE_DPS 3.0f
#define FIRE_SPIN_STOP_STABLE_MS 300U
#define FIRE_SPIN_TIMEOUT_MS 15000U
#define FIRE_IMU_WAIT_MS 2000U
static const int32_t FIRE_ZERO_CDEG[3]={0L,0L,0L};
#endif
