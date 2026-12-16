#include "protocol.h"
#include "usart.h"
#include "odometry.h"
#include "control.h"
#include "chassis.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

static uint8_t Checksum(const char *s, uint16_t len)
{
    uint8_t cs = 0;
    for (uint16_t i = 0; i < len; i++) cs ^= s[i];
    return cs;
}

static void send_cruise(void)
{
    char frame[32];
    snprintf(frame, sizeof(frame), "$SPEED_CMPS,%u\r\n", Control_GetCruiseCmps());
    USART_SendStringC(frame);
}

void Protocol_SendOdom(void)
{
    char frame[192];
    send_cruise();
    USART_SendStringC(odom.gyro_used ? "$YAW,GYRO\r\n" : "$YAW,ENCODER\r\n");
    int n = snprintf(frame, sizeof(frame),
        "$ODOM,x_m=%.3f,y_m=%.3f,yaw_deg=%.1f,speed_mps=%.2f,"
        "left_mps=%.2f,right_mps=%.2f",
        odom.x, odom.y, odom.yaw, odom.v, odom.v_left, odom.v_right);
    if (n < 0 || n > (int)sizeof(frame) - 6) return;
    uint8_t cs = Checksum(frame, (uint16_t)n);
    if (snprintf(frame + n, sizeof(frame) - n, "*%02X\r\n", (unsigned)cs) == 5)
        USART_SendString(frame, (uint16_t)(n + 5));
}

/* Accept one complete command per line. */
void Protocol_Parse(const char *line)
{
    char *end;
    float first, second;
    int is_goto = strncmp(line, "GOTO,", 5) == 0;
    if (strcmp(line, "STOP") == 0) {
        Control_SetTarget(0, 0);
        return;
    }
    if (strncmp(line, "SPEED_CMPS,", 11) == 0) {
        const char *value = line + 11;
        long speed = strtol(value, &end, 10);
        if (end != value && *end == '\0' && speed >= CRUISE_MIN_CMPS && speed <= CRUISE_MAX_CMPS) {
            Control_SetCruiseCmps((unsigned)speed);
            send_cruise();
        }
        return;
    }
    if (!is_goto && strncmp(line, "CMD,", 4) != 0) return;
    line += is_goto ? 5 : 4;
    first = (float)strtod(line, &end);
    if (end == line || *end != ',') return;
    line = end + 1;
    second = (float)strtod(line, &end);
    if (end == line || *end != '\0') return;
    if (is_goto) {
        if (first >= -10000 && first <= 10000 && second >= -10000 && second <= 10000) {
            Control_Goto(first, second);
            USART_SendStringC("$ACK,GOTO\r\n");
        }
    } else if (first >= -MAX_V_MPS && first <= MAX_V_MPS &&
               second >= -MAX_W_DPS && second <= MAX_W_DPS) {
        Control_SetTarget(first, second);
    }
}
