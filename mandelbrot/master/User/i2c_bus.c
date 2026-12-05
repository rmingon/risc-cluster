#include "debug.h"
#include "i2c_bus.h"

#define I2C_MASTER_ADDRESS  0x3F
#define I2C_TIMEOUT         100000

uint8_t bus_slaves[BUS_MAX_SLAVES];
uint8_t bus_slave_count = 0;

static uint32_t bus_speed = 100000;

static void bus_config(void)
{
    I2C_InitTypeDef i2c = {0};

    i2c.I2C_Mode = I2C_Mode_I2C;
    i2c.I2C_DutyCycle = I2C_DutyCycle_2;
    i2c.I2C_OwnAddress1 = I2C_MASTER_ADDRESS;
    i2c.I2C_Ack = I2C_Ack_Enable;
    i2c.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    i2c.I2C_ClockSpeed = bus_speed;
    I2C_Init(I2C2, &i2c);
    I2C_Cmd(I2C2, ENABLE);
}

void I2C_Bus_Init(uint32_t speed)
{
    GPIO_InitTypeDef gpio = {0};

    bus_speed = speed;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_I2C2, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11;
    gpio.GPIO_Mode = GPIO_Mode_AF_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    bus_config();
}

// bus stay BUSY if a slave reset in the middle of a transfert
static void bus_recover(void)
{
    I2C_SoftwareResetCmd(I2C2, ENABLE);
    I2C_SoftwareResetCmd(I2C2, DISABLE);
    bus_config();
}

static int wait_event(uint32_t event)
{
    uint32_t to = I2C_TIMEOUT;

    while (!I2C_CheckEvent(I2C2, event)) {
        if (I2C_GetFlagStatus(I2C2, I2C_FLAG_AF)) {
            I2C_ClearFlag(I2C2, I2C_FLAG_AF);
            return -1;
        }
        if (--to == 0)
            return -1;
    }
    return 0;
}

static int start(uint8_t addr, uint8_t dir)
{
    uint32_t to = I2C_TIMEOUT;

    I2C_GenerateSTART(I2C2, ENABLE);
    while (!I2C_CheckEvent(I2C2, I2C_EVENT_MASTER_MODE_SELECT))
        if (--to == 0)
            return -1;

    I2C_Send7bitAddress(I2C2, addr << 1, dir);
    if (dir == I2C_Direction_Transmitter)
        return wait_event(I2C_EVENT_MASTER_TRANSMITTER_MODE_SELECTED);
    return 0;
}

static int wait_idle(void)
{
    uint32_t to = I2C_TIMEOUT;

    while (I2C_GetFlagStatus(I2C2, I2C_FLAG_BUSY))
        if (--to == 0) {
            bus_recover();
            return I2C_GetFlagStatus(I2C2, I2C_FLAG_BUSY) ? -1 : 0;
        }
    return 0;
}

static int fail(void)
{
    I2C_GenerateSTOP(I2C2, ENABLE);
    I2C_AcknowledgeConfig(I2C2, ENABLE);
    return -1;
}

int I2C_WriteRegs(uint8_t addr, uint8_t reg, const uint8_t *data, uint16_t len)
{
    if (wait_idle() || start(addr, I2C_Direction_Transmitter))
        return fail();

    I2C_SendData(I2C2, reg);
    if (wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED))
        return fail();

    for (uint16_t i = 0; i < len; i++) {
        I2C_SendData(I2C2, data[i]);
        if (wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED))
            return fail();
    }

    I2C_GenerateSTOP(I2C2, ENABLE);
    return 0;
}

int I2C_ReadRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    uint32_t to;

    if (len == 0)
        return 0;

    if (wait_idle() || start(addr, I2C_Direction_Transmitter))
        return fail();
    I2C_SendData(I2C2, reg);
    if (wait_event(I2C_EVENT_MASTER_BYTE_TRANSMITTED))
        return fail();

    if (start(addr, I2C_Direction_Receiver))
        return fail();

    to = I2C_TIMEOUT;
    while (!I2C_GetFlagStatus(I2C2, I2C_FLAG_ADDR)) {
        if (I2C_GetFlagStatus(I2C2, I2C_FLAG_AF)) {
            I2C_ClearFlag(I2C2, I2C_FLAG_AF);
            return fail();
        }
        if (--to == 0)
            return fail();
    }

    if (len == 1)
        I2C_AcknowledgeConfig(I2C2, DISABLE);
    (void)I2C2->STAR1;
    (void)I2C2->STAR2;

    for (uint16_t i = 0; i < len; i++) {
        if (i == len - 1) {
            I2C_AcknowledgeConfig(I2C2, DISABLE);
            I2C_GenerateSTOP(I2C2, ENABLE);
        }
        to = I2C_TIMEOUT;
        while (!I2C_GetFlagStatus(I2C2, I2C_FLAG_RXNE))
            if (--to == 0)
                return fail();
        buf[i] = I2C_ReceiveData(I2C2);
    }

    I2C_AcknowledgeConfig(I2C2, ENABLE);
    return 0;
}

int I2C_Probe(uint8_t addr)
{
    int ret = 0;

    if (wait_idle() || start(addr, I2C_Direction_Transmitter))
        ret = -1;
    I2C_GenerateSTOP(I2C2, ENABLE);
    return ret;
}

uint8_t I2C_Scan(void)
{
    bus_slave_count = 0;
    for (uint8_t a = 0x08; a < 0x78; a++) {
        if (I2C_Probe(a) == 0 && bus_slave_count < BUS_MAX_SLAVES)
            bus_slaves[bus_slave_count++] = a;
    }
    return bus_slave_count;
}

int Slave_Command(uint8_t addr, uint8_t cmd, const uint8_t *params, uint8_t plen, uint16_t timeout_ms)
{
    uint8_t v;

    if (plen && I2C_WriteRegs(addr, REG_ARGS, params, plen))
        return SLAVE_ERR_I2C;
    if (I2C_WriteRegs(addr, REG_CMD, &cmd, 1))
        return SLAVE_ERR_I2C;

    for (uint16_t t = 0; t <= timeout_ms; t++) {
        if (I2C_ReadRegs(addr, REG_CMD, &v, 1) == 0 && v == 0)
            return 0;
        Delay_Ms(1);
    }
    return SLAVE_ERR_TIMEOUT;
}
