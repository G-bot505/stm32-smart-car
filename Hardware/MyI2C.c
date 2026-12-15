#include "MyI2C.h"
#include "Delay.h"

#define SCL_PIN   GPIO_Pin_10
#define SDA_PIN   GPIO_Pin_11
#define I2C_PORT  GPIOB

static void SCL_W(uint8_t v) { GPIO_WriteBit(I2C_PORT, SCL_PIN, v ? Bit_SET : Bit_RESET); }
static void SDA_W(uint8_t v) { GPIO_WriteBit(I2C_PORT, SDA_PIN, v ? Bit_SET : Bit_RESET); }
static uint8_t SDA_R(void)   { return GPIO_ReadInputDataBit(I2C_PORT, SDA_PIN); }

static void I2C_Delay(void)
{
    /* Delay_Init runs TIM1 at 1 MHz with a 1000-count period. */
    int start = TIM1->CNT;
    int elapsed;
    do {
        elapsed = (int)TIM1->CNT - start;
        if (elapsed < 0) elapsed += 1000;
    } while (elapsed < 5);
}

void MyI2C_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Pin = SCL_PIN | SDA_PIN;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    GPIO_SetBits(GPIOB, SCL_PIN | SDA_PIN);
}

void MyI2C_Start(void)
{
    SDA_W(1); SCL_W(1); I2C_Delay();
    SDA_W(0); I2C_Delay();
    SCL_W(0);
}

void MyI2C_Stop(void)
{
    SDA_W(0); SCL_W(1); I2C_Delay();
    SDA_W(1); I2C_Delay();
}

void MyI2C_SendByte(uint8_t byte)
{
    for (uint8_t i = 0; i < 8; i++) {
        SDA_W((byte & 0x80) ? 1 : 0);
        byte <<= 1;
        SCL_W(1); I2C_Delay();
        SCL_W(0); I2C_Delay();
    }
}

uint8_t MyI2C_ReceiveByte(void)
{
    uint8_t byte = 0;
    SDA_W(1);
    for (uint8_t i = 0; i < 8; i++) {
        SCL_W(1); I2C_Delay();
        byte = (byte << 1) | (SDA_R() ? 1 : 0);
        SCL_W(0); I2C_Delay();
    }
    return byte;
}

void MyI2C_SendAck(uint8_t ack)
{
    SDA_W(ack ? 1 : 0);
    SCL_W(1); I2C_Delay();
    SCL_W(0); I2C_Delay();
    SDA_W(1);
}

uint8_t MyI2C_ReceiveAck(void)
{
    uint8_t ack;
    SDA_W(1);
    SCL_W(1); I2C_Delay();
    ack = SDA_R();
    SCL_W(0); I2C_Delay();
    return ack;
}

void MyI2C_WriteReg(uint8_t addr, uint8_t reg, uint8_t data)
{
    MyI2C_Start();
    MyI2C_SendByte(addr & 0xFE);
    MyI2C_ReceiveAck();
    MyI2C_SendByte(reg);
    MyI2C_ReceiveAck();
    MyI2C_SendByte(data);
    MyI2C_ReceiveAck();
    MyI2C_Stop();
}

uint8_t MyI2C_ReadReg(uint8_t addr, uint8_t reg)
{
    uint8_t data;
    MyI2C_Start();
    MyI2C_SendByte(addr & 0xFE);
    MyI2C_ReceiveAck();
    MyI2C_SendByte(reg);
    MyI2C_ReceiveAck();
    MyI2C_Start();
    MyI2C_SendByte(addr | 0x01);
    MyI2C_ReceiveAck();
    data = MyI2C_ReceiveByte();
    MyI2C_SendAck(1);
    MyI2C_Stop();
    return data;
}

uint8_t MyI2C_ReadRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (!SDA_R() || !GPIO_ReadInputDataBit(I2C_PORT, SCL_PIN)) return 0;
    MyI2C_Start();
    MyI2C_SendByte(addr & 0xFE);
    if (MyI2C_ReceiveAck()) goto failed;
    MyI2C_SendByte(reg);
    if (MyI2C_ReceiveAck()) goto failed;
    MyI2C_Start();
    MyI2C_SendByte(addr | 0x01);
    if (MyI2C_ReceiveAck()) goto failed;
    for (uint16_t i = 0; i < len; i++) {
        buf[i] = MyI2C_ReceiveByte();
        MyI2C_SendAck(i == (len - 1) ? 1 : 0);
    }
    MyI2C_Stop();
    return 1;
failed:
    MyI2C_Stop();
    return 0;
}
