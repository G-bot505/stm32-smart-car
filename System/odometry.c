#include "odometry.h"
#include "encoder.h"
#include "chassis.h"
#include "MPU6050.h"
#include <math.h>

Odom_t odom;
static uint8_t gyro_ready;
static float stationary_time, gyro_offset;

void Odom_Init(void)
{
    gyro_ready = (MPU6050_Init() == 0);
    gyro_offset = 0;
    Odom_Reset();
}

void Odom_Update(float dt)
{
    float left = LEFT_ENCODER_SIGN * Encoder_GetLeftDelta() *
                 (PI_F * LEFT_DIAMETER_M / COUNTS_PER_WHEEL_REV);
    float right = RIGHT_ENCODER_SIGN * Encoder_GetRightDelta() *
                  (PI_F * RIGHT_DIAMETER_M / COUNTS_PER_WHEEL_REV);
    float distance = (right + left) * 0.5f;
    float turn = (right - left) / TRACK_WIDTH_M;
    float yaw_rate;
    odom.gyro_used = gyro_ready && MPU6050_ReadYawRate(&yaw_rate);
    if (odom.gyro_used) {
        yaw_rate -= gyro_offset;
        /* Learn slow changes in zero rate only while the chassis is still. */
        if (left == 0 && right == 0 && fabsf(yaw_rate) < 0.5f) {
            stationary_time += dt;
            if (stationary_time >= 0.5f) gyro_offset += yaw_rate * dt / (1.5f + dt);
            yaw_rate = 0;
        } else {
            stationary_time = 0;
        }
        turn = yaw_rate * dt * (PI_F / 180.0f);
    } else {
        stationary_time = 0;
    }
    float mid = odom.yaw * PI_F / 180.0f + turn * 0.5f;

    /* Project the chord, keeping the arc length for speed. */
    float half_turn = turn * 0.5f;
    float chord = distance * (fabsf(half_turn) < 0.001f
        ? 1.0f - half_turn * half_turn / 6.0f : sinf(half_turn) / half_turn);

    odom.v_left = left / dt;
    odom.v_right = right / dt;
    odom.v = distance / dt;
    odom.x += chord * cosf(mid);
    odom.y += chord * sinf(mid);
    odom.yaw = fmodf(odom.yaw + turn * 180.0f / PI_F, 360.0f);
    if (odom.yaw > 180.0f) odom.yaw -= 360.0f;
    if (odom.yaw < -180.0f) odom.yaw += 360.0f;
}

void Odom_Reset(void)
{
    Odom_t origin = {0};
    Encoder_Reset();
    stationary_time = 0;
    odom = origin;
}
