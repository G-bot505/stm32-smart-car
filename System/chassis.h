#ifndef CHASSIS_H
#define CHASSIS_H

/* Effective rolling diameter and x4 counts per wheel revolution. */
#define LEFT_DIAMETER_M       0.065f
#define RIGHT_DIAMETER_M      0.065f
#define COUNTS_PER_WHEEL_REV  1320.0f
#define TRACK_WIDTH_M         0.150f
#define LEFT_ENCODER_SIGN     1
#define RIGHT_ENCODER_SIGN    1
#define LEFT_MOTOR_SIGN       1
#define RIGHT_MOTOR_SIGN      1
#define PI_F                  3.14159265f
#define MAX_V_MPS             0.60f
#define MAX_W_DPS             180.0f
/* Navigation speed setting shared with the ground station, in cm/s. */
#define CRUISE_MIN_CMPS       6
#define CRUISE_DEFAULT_CMPS   22
#define CRUISE_MAX_CMPS       40
#define CRUISE_STEP_CMPS      2
#endif
