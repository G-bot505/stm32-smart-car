#include "control.h"
#include "motor.h"
#include "odometry.h"
#include "chassis.h"
#include <math.h>

static float target_v, target_w, heading, goto_x, goto_y;
static unsigned cruise_cmps = CRUISE_DEFAULT_CMPS;
static float drive_speed;
static uint8_t hold_heading, goto_mode, aligning;
static float left_i, right_i;
static float stopped_time;
/* Waypoints are in the odometry frame, whose origin and initial yaw are zero. */
typedef struct { float x, y; } Waypoint;
static Waypoint line_origin, line_direction;
#define PATH_CAPACITY 256
#define HOME_RADIUS_M 0.005f
#define HOME_YAW_DEG 0.8f
#define RETURN_CRUISE_MPS 0.08f
static Waypoint path[PATH_CAPACITY];
static unsigned path_count = 1;
static uint8_t returning;
static float sample_spacing = 0.03f;

static void record_position(void)
{
    float dx = odom.x - path[path_count - 1].x;
    float dy = odom.y - path[path_count - 1].y;
    if (dx * dx + dy * dy < sample_spacing * sample_spacing) return;
    if (path_count == PATH_CAPACITY) {
        unsigned i;
        for (i = 1; i < PATH_CAPACITY / 2; ++i) path[i] = path[2 * i];
        path_count = PATH_CAPACITY / 2;
        sample_spacing *= 2.0f;
    }
    path[path_count].x = odom.x;
    path[path_count++].y = odom.y;
}

/* PWM units are thousandths of full duty. Tune under load. */
#define WHEEL_FF 1500.0f
#define WHEEL_KP 550.0f
#define WHEEL_KI 1400.0f
#define STRAIGHT_WHEEL_KI 7000.0f
#define HEADING_KP 7.0f
#define ACCEL_MPS2 0.50f
#define ARRIVAL_RADIUS_M 0.008f
#define SETTLE_SECONDS 0.20f
#define ALIGN_TOLERANCE_DEG 1.0f

static float limit(float value, float bound)
{
    if (value > bound) return bound;
    if (value < -bound) return -bound;
    return value;
}

static float angle_error(float goal)
{
    float error = goal - odom.yaw;
    if (error > 180.0f) error -= 360.0f;
    if (error < -180.0f) error += 360.0f;
    return error;
}

void Control_SetCruiseCmps(unsigned speed)
{
    if (speed >= CRUISE_MIN_CMPS && speed <= CRUISE_MAX_CMPS)
        cruise_cmps = speed;
}

unsigned Control_GetCruiseCmps(void)
{
    return cruise_cmps;
}

static void start_line(float radians)
{
    line_origin.x = odom.x;
    line_origin.y = odom.y;
    line_direction.x = cosf(radians);
    line_direction.y = sinf(radians);
    heading = radians * 180.0f / PI_F;
}

/* Correct lateral displacement relative to the original line. Aiming only
   at a distant endpoint gives very little correction early in a long run. */
static float straight_error(float speed, float lateral, float lookahead)
{
    float correction = atan2f(lateral, lookahead) * 180.0f / PI_F;
    if (speed < 0) correction = -correction;
    return angle_error(heading - limit(correction, 15.0f));
}

void Control_SetTarget(float v, float w)
{
    uint8_t straight = (v != 0 && w == 0);
    if (straight && !hold_heading) start_line(odom.yaw * PI_F / 180.0f);
    hold_heading = straight;
    goto_mode = 0;
    returning = 0;
    target_v = limit(v, MAX_V_MPS);
    target_w = limit(w, MAX_W_DPS);
    if (v == 0 && w == 0) {
        left_i = right_i = 0;
        Motor_Stop();
    }
}

void Control_Goto(float x, float y)
{
    if (returning && x == 0 && y == 0) return;
    returning = (x == 0 && y == 0);
    aligning = !returning;
    stopped_time = 0;
    left_i = right_i = 0;
    goto_x = x;
    goto_y = y;
    drive_speed = 0;
    if (!returning) start_line(atan2f(y - odom.y, x - odom.x));
    goto_mode = 1;
    hold_heading = 0;
}

static int16_t wheel_pwm(float target, float measured, float ki_dt, float *integral)
{
    float error = target - measured;
    float base = WHEEL_FF * target + WHEEL_KP * error;
    float candidate = limit(*integral + ki_dt * error, 1000.0f);
    float output = base + candidate;
    if (!((output > 1000 && error > 0) || (output < -1000 && error < 0)))
        *integral = candidate;
    return (int16_t)limit(base + *integral, 1000.0f);
}

void Control_Update(float dt)
{
    float v = target_v, w = target_w;
    float half_difference;
    float ki = WHEEL_KI;
    if (!returning) record_position();
    if (goto_mode) {
        float dx, dy, dist;
        for (;;) {
            float x = returning ? path[path_count - 1].x : goto_x;
            float y = returning ? path[path_count - 1].y : goto_y;
            dx = x - odom.x;
            dy = y - odom.y;
            dist = sqrtf(dx * dx + dy * dy);
            if (!returning || path_count == 1 || dist > 0.02f) break;
            --path_count;
        }
        float bearing = atan2f(dy, dx) * 180.0f / PI_F;
        float error = angle_error(bearing);
        uint8_t reverse = returning && fabsf(error) > 90.0f;
        if (returning && path_count == 1 && dist <= HOME_RADIUS_M &&
            fabsf(angle_error(0)) > HOME_YAW_DEG) {
            float yaw_error = angle_error(0);
            stopped_time = 0;
            v = 0;
            w = copysignf(fmaxf(5.0f, fabsf(yaw_error) * 2.0f), yaw_error);
            w = limit(w, 45.0f);
        } else if (dist <= (returning ? HOME_RADIUS_M : ARRIVAL_RADIUS_M)) {
            Motor_Stop();
            drive_speed = 0;
            left_i = right_i = 0;
            if (fabsf(odom.v_left) < 0.01f && fabsf(odom.v_right) < 0.01f)
                stopped_time += dt;
            else
                stopped_time = 0;
            if (stopped_time >= SETTLE_SECONDS) {
                if (returning) sample_spacing = 0.03f;
                Control_SetTarget(0, 0);
            }
            return;
        } else if (aligning) {
            v = 0;
            if (fabsf(error) > ALIGN_TOLERANCE_DEG) {
                stopped_time = 0;
                w = limit(copysignf(fmaxf(5.0f, 2.0f * fabsf(error)), error), 75.0f);
            } else {
                Motor_Stop();
                left_i = right_i = 0;
                if (fabsf(odom.v_left) < 0.01f && fabsf(odom.v_right) < 0.01f)
                    stopped_time += dt;
                else
                    stopped_time = 0;
                if (stopped_time >= SETTLE_SECONDS) {
                    aligning = 0;
                    stopped_time = 0;
                }
                return;
            }
        } else {
            stopped_time = 0;
            float cruise = cruise_cmps * 0.01f;
            float steering_gain = 2.0f;
            if (!returning) {
                float along = dx * line_direction.x + dy * line_direction.y;
                float lateral = dx * line_direction.y - dy * line_direction.x;
                float lookahead = 0.12f + 0.45f * cruise;
                /* Within the arrival corridor keep the heading stable instead
                   of chasing tiny bearing changes at the end of the line. */
                if (along > lookahead || (along > 0 && fabsf(lateral) < 0.75f * ARRIVAL_RADIUS_M)) {
                    error = straight_error(cruise, lateral, lookahead);
                    steering_gain = HEADING_KP;
                    ki = STRAIGHT_WHEEL_KI;
                }
            }
            /* A short overshoot needs a small correction, not a half turn. */
            if (dist < 0.06f) reverse = fabsf(error) > 90.0f;
            if (reverse) error = angle_error(bearing > 0 ? bearing - 180 : bearing + 180);
            v = fminf(dist * 0.85f, reverse ? fminf(cruise, 0.12f) : cruise);
            /* Keep speed through closely spaced return points on a straight.
               Use the normal approach speed at bends and the final point. */
            if (returning && path_count > 1) {
                Waypoint current = path[path_count - 1];
                Waypoint next = path[path_count - 2];
                float sx = next.x - current.x;
                float sy = next.y - current.y;
                float length = sqrtf(sx * sx + sy * sy);
                if (dx * sx + dy * sy > 0.866f * dist * length)  /* bend < 30 deg */
                    v = fmaxf(v, RETURN_CRUISE_MPS * cruise_cmps / CRUISE_DEFAULT_CMPS);
            }
            if (v < 0.025f) v = 0.025f;
            v *= limit((35.0f - fabsf(error)) / 25.0f, 1.0f);
            if (v < 0) v = 0;
            if (reverse) v = -v;
            if (!returning) {
                drive_speed += limit(v - drive_speed, ACCEL_MPS2 * dt);
                v = drive_speed;
            }
            w = limit(steering_gain * error, 75.0f);
        }
    } else if (hold_heading) {
        float lateral = (odom.y - line_origin.y) * line_direction.x
                      - (odom.x - line_origin.x) * line_direction.y;
        w = limit(HEADING_KP * straight_error(v, lateral, 0.12f + 0.45f * fabsf(v)), 45.0f);
        ki = STRAIGHT_WHEEL_KI;
    } else if (v == 0 && w == 0) {
        return;
    }
    half_difference = w * (PI_F / 180.0f) * TRACK_WIDTH_M * 0.5f;
    Motor_SetBoth(LEFT_MOTOR_SIGN * wheel_pwm(v - half_difference, odom.v_left, ki * dt, &left_i),
                  RIGHT_MOTOR_SIGN * wheel_pwm(v + half_difference, odom.v_right, ki * dt, &right_i));
}
