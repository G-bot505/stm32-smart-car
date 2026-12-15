#include "usart.h"
#include <string.h>

/* The ISR owns the current slot until a complete line is published. */
#define RX_SLOTS 4
static char lines[RX_SLOTS][RX_BUF_SIZE];
static volatile uint8_t head, tail;
static uint8_t length, discard;

uint8_t USART_ReadLine(char *out)
{
    if (head == tail) return 0;
    strcpy(out, lines[tail]);
    __DMB();
    tail = (tail + 1) % RX_SLOTS;
    return 1;
}


void USART1_Init(uint32_t baud)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = baud;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &USART_InitStructure);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    USART_Cmd(USART1, ENABLE);
}

void USART_SendByte(uint8_t byte)
{
    USART_SendData(USART1, byte);
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
}

void USART_SendString(const char *str, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) USART_SendByte((uint8_t)str[i]);
}

void USART_SendStringC(const char *str)
{
    while (*str) USART_SendByte((uint8_t)*str++);
}

int fputc(int ch, FILE *f)
{
    USART_SendByte((uint8_t)ch);
    return ch;
}

void USART1_IRQHandler(void)
{
    uint32_t status = USART1->SR;
    uint8_t ch = (uint8_t)USART1->DR;
    if (status & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) {
        discard = 1;
        return;
    }
    if (!(status & USART_SR_RXNE)) return;
    if (ch == '\r' || ch == '\n') {
        uint8_t next = (head + 1) % RX_SLOTS;
        if (!discard && length && next != tail) {
            lines[head][length] = '\0';
            __DMB();
            head = next;
        }
        length = discard = 0;
    } else if (length == RX_BUF_SIZE - 1 || ch < ' ' || ch > '~') {
        discard = 1;
    } else if (!discard) {
        lines[head][length++] = (char)ch;
    }
}
