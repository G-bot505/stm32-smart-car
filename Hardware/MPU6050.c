#include "MPU6050.h"
#include "MPU6050_Reg.h"
#include "MyI2C.h"
#include "Delay.h"
#include <math.h>

static uint8_t address;
static float vertical[3], bias[3];

static int16_t word(const uint8_t *bytes)
{
    return (int16_t)((bytes[0] << 8) | bytes[1]);
}

uint8_t MPU6050_Init(void)
{
    enum { samples = 100 };
    float accel_sum[3] = {0}, gyro_sum[3] = {0};
    int16_t first[3];
    uint8_t raw[14];
    MyI2C_Init();
    Delay_ms(100);
    for (address = 0xD0; address <= 0xD2; address += 2) {
        if (MyI2C_ReadReg(address, MPU6050_WHO_AM_I) == 0x68) break;
    }
    if (address > 0xD2) return 1;
    MyI2C_WriteReg(address, MPU6050_PWR_MGMT_1, 0x80);
    Delay_ms(100);
    MyI2C_WriteReg(address, MPU6050_PWR_MGMT_1, 1);
    MyI2C_WriteReg(address, MPU6050_GYRO_CONFIG, 0);
    MyI2C_WriteReg(address, MPU6050_ACCEL_CONFIG, 0);
    MyI2C_WriteReg(address, MPU6050_CONFIG, 3);
    MyI2C_WriteReg(address, MPU6050_SMPLRT_DIV, 4);
    Delay_ms(100);
    if (MyI2C_ReadReg(address, MPU6050_PWR_MGMT_1) != 1 ||
        MyI2C_ReadReg(address, MPU6050_GYRO_CONFIG) != 0) return 1;

    /* Stationary on level ground: acceleration points along world up,
       including when the sensor is mounted upside down or on its side. */
    for (int n = 0; n < samples; ++n) {
        if (!MyI2C_ReadRegs(address, MPU6050_ACCEL_XOUT_H, raw, sizeof raw)) return 1;
        for (int i = 0; i < 3; ++i) {
            int16_t rate = word(raw + 8 + 2*i);
            if (n == 0) first[i] = rate;
            if (fabsf((float)(rate - first[i])) > 393.0f) return 1;
            accel_sum[i] += word(raw + 2*i);
            gyro_sum[i] += rate;
        }
        Delay_ms(10);
    }
    float norm = sqrtf(accel_sum[0]*accel_sum[0] + accel_sum[1]*accel_sum[1] +
                       accel_sum[2]*accel_sum[2]);
    if (norm < samples * 14746.0f || norm > samples * 18022.0f) return 1;
    for (int i = 0; i < 3; ++i) {
        vertical[i] = accel_sum[i] / norm;
        bias[i] = gyro_sum[i] / samples;
    }
    return 0;
}

uint8_t MPU6050_ReadYawRate(float *dps)
{
    uint8_t raw[6];
    float sum = 0;
    if (!MyI2C_ReadRegs(address, MPU6050_GYRO_XOUT_H, raw, sizeof raw)) return 0;
    for (int i = 0; i < 3; ++i) {
        int16_t rate = word(raw + 2*i);
        if (rate < -32700 || rate > 32700) return 0;
        sum += vertical[i] * (rate - bias[i]);
    }
    *dps = sum / 131.0f;
    return 1;
}
