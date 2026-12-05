// I2C bootloader, 0x0000-0x1FFF. waits 500ms then start the app at 0x2000
// any command in that time keep it here. no printf, must fit in 8K

#include <string.h>
#include "debug.h"
#include "../../slave/User/i2c_regs.h"

#define BOOT_VERSION   0x0200
#define BOOT_WAIT_MS   500

volatile uint8_t i2c_registers[I2C_REG_COUNT];
volatile uint8_t i2c_reg_addr = 0;
volatile uint8_t i2c_have_reg = 0;
volatile uint8_t i2c_rx_count = 0;
volatile uint8_t i2c_rx_complete = 0;

static uint8_t page_buf[FLASH_PAGE];
static int     page_num = -1;
static uint8_t page0[FLASH_PAGE];
static uint8_t page0_ok = 0;
static uint8_t updating = 0;
static uint8_t stay = 0;
static uint8_t reboot = 0;

static void i2c_init(uint8_t addr)
{
    GPIO_InitTypeDef gpio = {0};
    I2C_InitTypeDef  i2c = {0};

    RCC_PB2PeriphClockCmd(RCC_PB2Periph_GPIOC | RCC_PB2Periph_AFIO, ENABLE);
    RCC_PB1PeriphClockCmd(RCC_PB1Periph_I2C1, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_2;
    gpio.GPIO_Mode = GPIO_Mode_AF_OD;
    gpio.GPIO_Speed = GPIO_Speed_30MHz;
    GPIO_Init(GPIOC, &gpio);

    i2c.I2C_Mode = I2C_Mode_I2C;
    i2c.I2C_DutyCycle = I2C_DutyCycle_2;
    i2c.I2C_OwnAddress1 = addr << 1;
    i2c.I2C_Ack = I2C_Ack_Enable;
    i2c.I2C_AcknowledgedAddress = I2C_AcknowledgedAddress_7bit;
    i2c.I2C_ClockSpeed = 400000;
    I2C_Init(I2C1, &i2c);
    I2C_ITConfig(I2C1, I2C_IT_EVT | I2C_IT_BUF | I2C_IT_ERR, ENABLE);

    NVIC_EnableIRQ(I2C1_EV_IRQn);
    NVIC_EnableIRQ(I2C1_ER_IRQn);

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

    if (I2C_GetFlagStatus(I2C1, I2C_FLAG_TXE) != RESET)
        I2C_SendData(I2C1, i2c_registers[i2c_reg_addr++]);

    if (I2C_GetFlagStatus(I2C1, I2C_FLAG_STOPF) != RESET) {
        (void)I2C1->STAR1;
        I2C1->CTLR1 |= I2C_CTLR1_PE;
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

static uint16_t crc16(const uint8_t *p, uint16_t len)
{
    uint16_t crc = 0xFFFF;

    while (len--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++)
            crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
    return crc;
}

// same as zlib.crc32
static uint32_t crc32_update(uint32_t crc, const uint8_t *p, uint32_t len)
{
    crc = ~crc;
    while (len--) {
        crc ^= *p++;
        for (int i = 0; i < 8; i++)
            crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320 : crc >> 1;
    }
    return ~crc;
}

static void flash_erase(uint32_t addr)
{
    FLASH_Unlock_Fast();
    FLASH_ErasePage_Fast(addr);
    FLASH_Lock_Fast();
}

static int flash_write(uint32_t addr, const uint8_t *data)
{
    uint32_t w;

    FLASH_Unlock_Fast();
    FLASH_ErasePage_Fast(addr);
    FLASH_BufReset();
    for (int i = 0; i < FLASH_PAGE; i += 4) {
        memcpy(&w, data + i, 4);
        FLASH_BufLoad(addr + i, w);
    }
    FLASH_ProgramPage_Fast(addr);
    FLASH_Lock_Fast();

    return memcmp((const void *)addr, data, FLASH_PAGE) == 0;
}

// page 0 is writen last in cmd_finish, so a broken update never boot
static int flush_page(void)
{
    int ok = 1;

    if (page_num < 0)
        return 1;
    if (page_num == 0) {
        memcpy(page0, page_buf, FLASH_PAGE);
        page0_ok = 1;
    } else {
        ok = flash_write(APP_FLASH_ADDR + page_num * FLASH_PAGE, page_buf);
    }
    page_num = -1;
    return ok;
}

// app start with "j handle_reset"
static int app_valid(void)
{
    uint32_t first = *(volatile uint32_t *)APP_FLASH_ADDR;
    return (first & 0xFFF) == 0x06F;
}

static void jump_to_app(void)
{
    __disable_irq();
    NVIC_DisableIRQ(I2C1_EV_IRQn);
    NVIC_DisableIRQ(I2C1_ER_IRQn);
    RCC_PB1PeriphResetCmd(RCC_PB1Periph_I2C1, ENABLE);
    RCC_PB1PeriphResetCmd(RCC_PB1Periph_I2C1, DISABLE);
    SysTick->CTLR = 0;

    ((void (*)(void))APP_ADDR)();
    while (1);
}

static uint8_t cmd_chunk(void)
{
    volatile uint8_t *a = &i2c_registers[REG_ARGS];
    uint16_t off = (a[0] << 8) | a[1];
    uint8_t len = a[2];
    uint16_t crc = (a[3] << 8) | a[4];
    uint8_t data[BOOT_CHUNK_MAX];
    int page;

    if (!updating)
        return ERR_STATE;
    if (len == 0 || len > BOOT_CHUNK_MAX)
        return ERR_LEN;
    if ((uint32_t)off + len > APP_MAX_SIZE || (off % FLASH_PAGE) + len > FLASH_PAGE)
        return ERR_RANGE;

    for (int i = 0; i < len; i++)
        data[i] = i2c_registers[REG_DATA + i];
    if (crc16(data, len) != crc)
        return ERR_CRC;

    page = off / FLASH_PAGE;
    if (page != page_num) {
        if (!flush_page())
            return ERR_FLASH;
        memset(page_buf, 0xFF, FLASH_PAGE);
        page_num = page;
    }
    memcpy(page_buf + off % FLASH_PAGE, data, len);

    if ((off % FLASH_PAGE) + len == FLASH_PAGE && !flush_page())
        return ERR_FLASH;
    return ERR_NONE;
}

static uint8_t cmd_finish(void)
{
    volatile uint8_t *a = &i2c_registers[REG_ARGS];
    uint32_t size = ((uint32_t)a[0] << 24) | ((uint32_t)a[1] << 16) | (a[2] << 8) | a[3];
    uint32_t want = ((uint32_t)a[4] << 24) | ((uint32_t)a[5] << 16) | (a[6] << 8) | a[7];
    uint32_t crc;

    if (!updating)
        return ERR_STATE;
    if (!flush_page())
        return ERR_FLASH;
    if (!page0_ok)
        return ERR_STATE;
    if (size == 0 || size > APP_MAX_SIZE)
        return ERR_LEN;

    if (size <= FLASH_PAGE) {
        crc = crc32_update(0, page0, size);
    } else {
        crc = crc32_update(0, page0, FLASH_PAGE);
        crc = crc32_update(crc, (const uint8_t *)(APP_FLASH_ADDR + FLASH_PAGE), size - FLASH_PAGE);
    }
    if (crc != want)
        return ERR_CRC;

    if (!flash_write(APP_FLASH_ADDR, page0))
        return ERR_FLASH;

    updating = 0;
    return ERR_NONE;
}

static void process_command(void)
{
    uint8_t cmd = i2c_registers[REG_CMD];
    uint8_t err = ERR_NONE;

    stay = 1;

    switch (cmd) {
    case CMD_RESET:
        reboot = 1;
        break;

    case CMD_GET_STATUS:
    case CMD_ENTER_BOOT:
        break;

    case CMD_BOOT_START:
        flash_erase(APP_FLASH_ADDR);
        page_num = -1;
        page0_ok = 0;
        updating = 1;
        break;

    case CMD_BOOT_CHUNK:
        err = cmd_chunk();
        break;

    case CMD_BOOT_FINISH:
        err = cmd_finish();
        if (err == ERR_NONE)
            reboot = 1;
        break;

    case CMD_BOOT_RUN:
        if (app_valid())
            reboot = 1;
        else
            err = ERR_NO_APP;
        break;

    default:
        err = ERR_BAD_CMD;
        break;
    }

    i2c_registers[REG_ERROR] = err;
    if (updating)
        i2c_registers[REG_STATUS] = STATUS_UPDATING;
    else
        i2c_registers[REG_STATUS] = err ? STATUS_ERROR : STATUS_BOOT;
    i2c_registers[REG_CMD] = 0;
}

int main(void)
{
    uint32_t ms = 0;

    SystemCoreClockUpdate();
    Delay_Init();

    i2c_registers[REG_STATUS] = STATUS_BOOT;
    i2c_registers[REG_VERSION_H] = BOOT_VERSION >> 8;
    i2c_registers[REG_VERSION_L] = BOOT_VERSION & 0xFF;
    i2c_registers[REG_MODE] = 0;

    i2c_init(i2c_own_address());

    while (1) {
        if (i2c_rx_complete) {
            i2c_rx_complete = 0;
            if (i2c_registers[REG_CMD] != 0)
                process_command();
        }

        if (reboot) {
            Delay_Ms(20);
            NVIC_SystemReset();
        }

        if (!stay && ms >= BOOT_WAIT_MS) {
            if (app_valid())
                jump_to_app();
            stay = 1;
            i2c_registers[REG_STATUS] = STATUS_ERROR;
            i2c_registers[REG_ERROR] = ERR_NO_APP;
        }

        Delay_Ms(1);
        ms++;
        if (ms % 1000 == 0)
            i2c_registers[REG_HEARTBEAT]++;
    }
}
