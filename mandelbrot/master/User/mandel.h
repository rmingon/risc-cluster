#ifndef __MANDEL_H
#define __MANDEL_H

#include <stdint.h>

#define MANDEL_W        224
#define MANDEL_H        168
#define MANDEL_MAX_NODES 32

typedef struct {
    uint8_t  addr;
    int16_t  row;
    uint16_t gen;
    uint32_t t0;
    uint32_t rows;
    uint32_t us;
    uint32_t iters;
    uint16_t errors;
    uint8_t  fails;
} mandel_node_t;

extern uint8_t mandel_img[MANDEL_H][MANDEL_W / 2];
extern char mandel_owner[MANDEL_H + 1];  // '.' todo, '+' running, 'a'+node when done

void Mandel_Init(const uint8_t *addrs, uint8_t count);
void Mandel_Start(int32_t x0, int32_t y0, int32_t d, uint8_t max_iter);
void Mandel_Task(void);
int  Mandel_Status(char *buf, int size);

#endif
