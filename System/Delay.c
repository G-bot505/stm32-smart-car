#include "Delay.h"

/* 用 TIM1 产生 1ms 中断来计时，彻底避开 SysTick 冲突 */
static volatile uint32_t sys_tick_ms = 0;

void Delay_Init(void)
{
    TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    // 1. 开启 TIM1 时钟
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    // 2. 配置 TIM1 (72MHz / 72 = 1MHz 计数，计 1000 次为 1ms)
    TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
    TIM_TimeBaseStructure.TIM_Period = 1000 - 1;
    TIM_TimeBaseStructure.TIM_Prescaler = 72 - 1;
    TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
    TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure);

    // 3. 开启 TIM1 更新中断
    TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);

    // 4. 配置 NVIC
    NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    // 5. 启动定时器
    TIM_Cmd(TIM1, ENABLE);
}

// TIM1 的中断服务函数
void TIM1_UP_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET)
    {
        sys_tick_ms++; // 全局毫秒计数加一
        TIM_ClearITPendingBit(TIM1, TIM_IT_Update);
    }
}

uint32_t SysTick_GetTick(void)
{
    return sys_tick_ms;
}

// 微秒级延时 (基于 72MHz，利用简单循环)
void Delay_us(uint32_t us)
{
    uint32_t i;
    for (i = 0; i < us; i++) {
        uint8_t j;
        for (j = 0; j < 72; j++) __NOP();
    }
}

// 毫秒级延时 (非阻塞等待)
void Delay_ms(uint32_t ms)
{
    uint32_t start = sys_tick_ms;
    while (sys_tick_ms - start < ms);
}
