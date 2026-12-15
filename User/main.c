#include "stm32f10x.h"
#include "Delay.h"
#include "usart.h"
#include "motor.h"
#include "encoder.h"
#include "odometry.h"
#include "control.h"
#include "protocol.h"

#define ODOM_REPORT_PERIOD_MS 500U

int main(void)
{
    uint32_t last_control, last_report;
    static char line[RX_BUF_SIZE];

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    Delay_Init();
    Motor_Init();
    Encoder_Init();
    Odom_Init();
    USART1_Init(115200);
    last_report = last_control = SysTick_GetTick();

    for (;;) {
        uint32_t now, elapsed;
        if (USART_ReadLine(line)) Protocol_Parse(line);
        now = SysTick_GetTick();
        elapsed = now - last_control;
        if (elapsed >= 10) {
            float dt = elapsed * 0.001f;
            last_control = now;
            Odom_Update(dt);
            Control_Update(dt);
        }
        if (now - last_report >= ODOM_REPORT_PERIOD_MS) {
            last_report = now;
            Protocol_SendOdom();
        }
    }
}
