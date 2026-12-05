#ifndef __MANDEL_H
#define __MANDEL_H

#include <stdint.h>

#define CMD_MANDEL_ROW   0x60

// params: 0x10 x0, 0x14 y, 0x18 step (Q4.28), 0x1C width, 0x1E max iter
// result: 0x20 time us, 0x24 total iters, row at 0x80 (4bit per pixel, high nibble first)
#define MANDEL_REG_PARAMS  0x10
#define MANDEL_REG_RESULT  0x20
#define MANDEL_REG_ROW     0x80
#define MANDEL_MAX_W       256

void Mandel_Row(volatile uint8_t *regs);

#endif
