#include "debug.h"
#include "i2c_regs.h"
#include "mandel.h"

#define APP_VERSION    0x0105
#define WORK_LED_MS    300

volatile uint8_t i2c_registers[I2C_REG_COUNT];
volatile uint8_t i2c_reg_addr = 0;
volatile uint8_t i2c_have_reg = 0;
volatile uint8_t i2c_rx_count = 0;
volatile uint8_t i2c_rx_complete = 0;

static uint8_t my_address;
static uint16_t work_led;   // ms left before the led goes off

extern void FLASH_OptionBytePR(u32 *pbuf);

void I2C_Slave_Config(uint8_t addr)
{
    GPIO_InitTypeDef GPIO_InitStructure = {0};
    I2C_InitTypeDef  I2C_InitStructure = {0};
    NVIC_InitTypeDef NVIC_InitStructure = {0};

    RCC_PB2PeriphClockCmd(RCC_PB2Periph_GPIOC | RCC_PB2Periph_AFIO, ENABLE);
    RCC_PB1PeriphClockCmd(RCC_PB1Periph_I2C1, ENABLE);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_2;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_OD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_30MHz;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    I2C_InitStructure.I2C_Mode = I2C_Mode_I2C;
    I2C_InitStructure.I2C_DutyCycle = I2C_DutyCycle_2;
    I2C_InitStructure.I2C_OwnAddress1 = addr << 1;
    I2C_InitStructure.I2C_Ack = I2C_Ack_Enable;
    I2C_InitStructure.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    I2C_InitStructure.I2C_ClockSpeed = 400000;

    I2C_Init(I2C1, &I2C_InitStructure);
    I2C_ITConfig(I2C1, I2C_IT_EVT | I2C_IT_BUF | I2C_IT_ERR, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel = I2C1_EV_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = I2C1_ER_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_Init(&NVIC_InitStructure);

    I2C_Cmd(I2C1, ENABLE);
    I2C_AcknowledgeConfig(I2C1, ENABLE);
}

void I2C1_EV_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void I2C1_EV_IRQHandler(void)
{
    if (I2C_GetFlagStatus(I2C1, I2C_FLAG_ADDR) != RESET) {
        (void)I2C1->STAR1;
        (void)I2C1->STAR2;
        i2c_have_reg = 0;
        i2c_rx_count = 0;
    }

    if (I2C_GetFlagStatus(I2C1, I2C_FLAG_RXNE) != RESET) {
        uint8_t b = I2C_ReceiveData(I2C1);
        if (!i2c_have_reg) {
            i2c_reg_addr = b;
            i2c_have_reg = 1;
        } else {
            i2c_registers[i2c_reg_addr++] = b;
            i2c_rx_count++;
        }
    }

    if (I2C_GetFlagStatus(I2C1, I2C_FLAG_TXE) != RESET) {
        I2C_SendData(I2C1, i2c_registers[i2c_reg_addr++]);
    }

    if (I2C_GetFlagStatus(I2C1, I2C_FLAG_STOPF) != RESET) {
        (void)I2C1->STAR1;
        I2C1->CTLR1 |= I2C_CTLR1_PE;

        // only pointer write before a read, not a command
        if (i2c_rx_count)
            i2c_rx_complete = 1;
        i2c_have_reg = 0;
        i2c_rx_count = 0;
    }
}

void I2C1_ER_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void I2C1_ER_IRQHandler(void)
{
    if (I2C_GetITStatus(I2C1, I2C_IT_AF))   I2C_ClearITPendingBit(I2C1, I2C_IT_AF);
    if (I2C_GetITStatus(I2C1, I2C_IT_BERR)) I2C_ClearITPendingBit(I2C1, I2C_IT_BERR);
    if (I2C_GetITStatus(I2C1, I2C_IT_OVR))  I2C_ClearITPendingBit(I2C1, I2C_IT_OVR);
}

static void led(int on)
{
    if (on)
        GPIO_ResetBits(GPIOD, GPIO_Pin_3);
    else
        GPIO_SetBits(GPIOD, GPIO_Pin_3);
}

static void save_address(uint8_t addr)
{
    uint32_t ob[4];

    for (int i = 0; i < 4; i++)
        ob[i] = *(volatile uint32_t *)(OB_BASE + 4 * i);

    ob[1] = (ob[1] & 0xFFFF0000) | addr | ((uint32_t)(uint8_t)~addr << 8);

    __disable_irq();
    FLASH_OptionBytePR(ob);
    __enable_irq();
}

void I2C_ProcessCommand(void)
{
    volatile uint8_t *args = &i2c_registers[REG_ARGS];
    uint8_t cmd = i2c_registers[REG_CMD];

    i2c_registers[REG_ERROR] = ERR_NONE;

    switch (cmd) {
    case CMD_RESET:
        printf("reset\r\n");
        Delay_Ms(10);
        NVIC_SystemReset();
        break;

    case CMD_GET_STATUS:
        i2c_registers[REG_STATUS] = STATUS_APP;
        break;

    case CMD_ENTER_BOOT:
    case 0x30:
        // bootloader wait 500ms after reset, master catch it there
        printf("rebooting into bootloader\r\n");
        Delay_Ms(10);
        NVIC_SystemReset();
        break;

    case CMD_INFO:
        args[0] = 0x06;
        args[1] = 0x01;
        args[2] = 62;
        args[3] = 8;
        args[4] = APP_VERSION >> 8;
        args[5] = APP_VERSION & 0xFF;
        args[6] = my_address;
        break;

    case CMD_SET_ADDR:
        if (args[0] < 0x08 || args[0] > 0x77) {
            i2c_registers[REG_ERROR] = ERR_RANGE;
            break;
        }
        printf("new address 0x%02X, rebooting\r\n", args[0]);
        save_address(args[0]);
        NVIC_SystemReset();
        break;

    case CMD_LED:
        led(args[0] & 0x01);
        break;

    case CMD_GPIO:
        args[0] = GPIO_ReadOutputDataBit(GPIOD, GPIO_Pin_3) ? 0 : 1;
        break;

    case CMD_BLINK: {
        uint8_t n = args[0] ? args[0] : 3;
        for (uint8_t i = 0; i < n; i++) {
            led(1);
            Delay_Ms(200);
            led(0);
            Delay_Ms(200);
        }
        break;
    }

    case CMD_MANDEL_ROW:
        // toggle on each row so the led blinks while the node is busy
        led(GPIO_ReadOutputDataBit(GPIOD, GPIO_Pin_3));
        work_led = WORK_LED_MS;
        Mandel_Row(i2c_registers);
        break;

    default:
        printf("unknown command 0x%02X\r\n", cmd);
        i2c_registers[REG_ERROR] = ERR_BAD_CMD;
        break;
    }

    i2c_registers[REG_CMD] = 0;
}

int main(void)
{
    uint32_t ticks = 0;

    SystemCoreClockUpdate();
    Delay_Init();
    USART_Printf_Init(115200);

    my_address = i2c_own_address();

    i2c_registers[REG_STATUS] = STATUS_APP;
    i2c_registers[REG_VERSION_H] = APP_VERSION >> 8;
    i2c_registers[REG_VERSION_L] = APP_VERSION & 0xFF;
    i2c_registers[REG_MODE] = 1;

    RCC_PB2PeriphClockCmd(RCC_PB2Periph_GPIOD, ENABLE);
    GPIO_InitTypeDef gpio = {0};
    gpio.GPIO_Pin = GPIO_Pin_3;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_30MHz;
    GPIO_Init(GPIOD, &gpio);
    led(0);

    I2C_Slave_Config(my_address);

    printf("\r\nslave app v%d.%02d, i2c 0x%02X\r\n", APP_VERSION >> 8, APP_VERSION & 0xFF, my_address);

    while (1) {
        if (i2c_rx_complete) {
            i2c_rx_complete = 0;
            if (i2c_registers[REG_CMD] != 0)
                I2C_ProcessCommand();
        }

        Delay_Ms(1);
        if (work_led && --work_led == 0)
            led(0);
        if (++ticks >= 1000) {
            ticks = 0;
            i2c_registers[REG_HEARTBEAT]++;
        }
    }
}
