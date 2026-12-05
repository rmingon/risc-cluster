// shared with the bootloader and the master
// write params at 0x10 first, then the cmd at 0x00. slave put 0x00 back to 0 when done

#ifndef __I2C_REGS_H
#define __I2C_REGS_H

#define I2C_DEFAULT_ADDRESS    0x10
#define I2C_REG_COUNT          256

#define FLASH_PAGE             256
#define BOOT_ADDR              0x00000000
#define APP_ADDR               0x00002000
#define APP_FLASH_ADDR         0x08002000
#define APP_FLASH_END          0x0800F800
#define APP_MAX_SIZE           (APP_FLASH_END - APP_FLASH_ADDR)

#define REG_CMD                0x00
#define REG_STATUS             0x01
#define REG_VERSION_H          0x02
#define REG_VERSION_L          0x03
#define REG_MODE               0x04    // 0 = boot, 1 = app
#define REG_HEARTBEAT          0x05
#define REG_ERROR              0x0B
#define REG_ARGS               0x10
#define REG_DATA               0x20
#define REG_EXT                0x80

#define STATUS_APP             0xAA
#define STATUS_BOOT            0xBB
#define STATUS_UPDATING        0xDD
#define STATUS_ERROR           0xEE

#define CMD_RESET              0x01
#define CMD_GET_STATUS         0x02

#define CMD_ENTER_BOOT         0x03
#define CMD_INFO               0x40
#define CMD_SET_ADDR           0x41
#define CMD_LED                0x50
#define CMD_GPIO               0x51
#define CMD_BLINK              0x52

#define CMD_BOOT_START         0x30
#define CMD_BOOT_CHUNK         0x32    // off(2) len crc16(2), data at 0x20
#define CMD_BOOT_FINISH        0x31    // size(4) crc32(4)
#define CMD_BOOT_RUN           0x33

#define BOOT_CHUNK_MAX         64

#define ERR_NONE               0x00
#define ERR_BAD_CMD            0x01
#define ERR_FLASH              0x02
#define ERR_CRC                0x03
#define ERR_RANGE              0x04
#define ERR_STATE              0x05
#define ERR_LEN                0x06
#define ERR_NO_APP             0x10

// i2c address is in option byte Data0 so all slaves run the same binary
static inline uint8_t i2c_own_address(void)
{
    uint16_t d = OB->Data0;
    uint8_t addr = d & 0xFF;

    if (((d >> 8) & 0xFF) != (uint8_t)~addr)
        return I2C_DEFAULT_ADDRESS;
    if (addr < 0x08 || addr > 0x77)
        return I2C_DEFAULT_ADDRESS;
    return addr;
}

#endif
