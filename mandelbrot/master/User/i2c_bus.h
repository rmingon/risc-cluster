#ifndef __I2C_BUS_H
#define __I2C_BUS_H

#include "ch32v30x.h"
#include "../../slave/User/i2c_regs.h"

#define BUS_MAX_SLAVES  32

extern uint8_t bus_slaves[BUS_MAX_SLAVES];
extern uint8_t bus_slave_count;

// I2C2 PB10/PB11, return 0 if ok
void    I2C_Bus_Init(uint32_t speed);
int     I2C_WriteRegs(uint8_t addr, uint8_t reg, const uint8_t *data, uint16_t len);
int     I2C_ReadRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len);
int     I2C_Probe(uint8_t addr);
uint8_t I2C_Scan(void);

#define SLAVE_ERR_I2C       -1
#define SLAVE_ERR_TIMEOUT   -2

int Slave_Command(uint8_t addr, uint8_t cmd, const uint8_t *params, uint8_t plen, uint16_t timeout_ms);

#endif
