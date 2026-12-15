#ifndef __ODOMETRY_H
#define __ODOMETRY_H

typedef struct {
    float x, y;
    float yaw;
    float v_left, v_right, v;
    unsigned char gyro_used;
} Odom_t;

extern Odom_t odom;

void Odom_Update(float dt);
void Odom_Init(void);
void Odom_Reset(void);

#endif
