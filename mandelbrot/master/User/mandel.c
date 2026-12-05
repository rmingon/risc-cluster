#include <stdio.h>
#include <string.h>
#include "mandel.h"
#include "i2c_bus.h"

#define CMD_MANDEL_ROW  0x60
#define ROW_TIMEOUT_MS  3000
#define POLL_MS         2
#define MAX_FAILS       5

extern volatile uint32_t g_ms;

uint8_t mandel_img[MANDEL_H][MANDEL_W / 2];
char mandel_owner[MANDEL_H + 1];

static mandel_node_t nodes[MANDEL_MAX_NODES];
static uint8_t node_count;

static int32_t view_x0, view_y0, view_d;
static uint8_t view_iter = 64;
static uint16_t gen;
static uint16_t rows_done;
static uint8_t running;
static uint32_t t_start, t_end;
static uint32_t last_poll;

static void put32(uint8_t *p, uint32_t v)
{
    p[0] = v;
    p[1] = v >> 8;
    p[2] = v >> 16;
    p[3] = v >> 24;
}

static uint32_t get32(const uint8_t *p)
{
    return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24);
}

void Mandel_Init(const uint8_t *addrs, uint8_t count)
{
    if (count > MANDEL_MAX_NODES)
        count = MANDEL_MAX_NODES;
    node_count = count;
    memset(nodes, 0, sizeof(nodes));
    for (uint8_t i = 0; i < count; i++) {
        nodes[i].addr = addrs[i];
        nodes[i].row = -1;
    }
    memset(mandel_owner, '.', MANDEL_H);
    mandel_owner[MANDEL_H] = 0;
}

void Mandel_Start(int32_t x0, int32_t y0, int32_t d, uint8_t max_iter)
{
    view_x0 = x0;
    view_y0 = y0;
    view_d = d;
    view_iter = max_iter ? max_iter : 64;
    gen++;
    rows_done = 0;
    memset(mandel_owner, '.', MANDEL_H);
    for (uint8_t i = 0; i < node_count; i++) {
        nodes[i].rows = 0;
        nodes[i].us = 0;
        nodes[i].iters = 0;
        nodes[i].fails = 0;
    }
    t_start = g_ms;
    running = 1;
    printf("mandel: start x0=%ld y0=%ld d=%ld it=%d\r\n", (long)x0, (long)y0, (long)d, view_iter);
}

static int next_row(void)
{
    for (int y = 0; y < MANDEL_H; y++)
        if (mandel_owner[y] == '.')
            return y;
    return -1;
}

static void node_failed(mandel_node_t *n)
{
    if (n->row >= 0 && n->gen == gen && mandel_owner[n->row] == '+')
        mandel_owner[n->row] = '.';
    n->row = -1;
    n->errors++;
    if (n->fails < 255)
        n->fails++;
    if (n->fails == MAX_FAILS)
        printf("mandel: giving up on 0x%02X\r\n", n->addr);
}

static void send_row(mandel_node_t *n, int y)
{
    uint8_t p[15];
    uint8_t cmd = CMD_MANDEL_ROW;

    put32(p, view_x0);
    put32(p + 4, view_y0 + y * view_d);
    put32(p + 8, view_d);
    p[12] = MANDEL_W & 0xFF;
    p[13] = MANDEL_W >> 8;
    p[14] = view_iter;

    n->row = y;
    n->gen = gen;
    n->t0 = g_ms;
    mandel_owner[y] = '+';

    if (I2C_WriteRegs(n->addr, 0x10, p, sizeof(p)) < 0 ||
        I2C_WriteRegs(n->addr, 0x00, &cmd, 1) < 0)
        node_failed(n);
}

static void check_node(mandel_node_t *n, uint8_t idx)
{
    uint8_t cmd, res[8];

    if (I2C_ReadRegs(n->addr, 0x00, &cmd, 1) < 0) {
        node_failed(n);
        return;
    }
    if (cmd == CMD_MANDEL_ROW) {
        if (g_ms - n->t0 > ROW_TIMEOUT_MS)
            node_failed(n);
        return;
    }

    // row from a previus render, drop it
    if (n->gen != gen || !running) {
        n->row = -1;
        return;
    }

    if (I2C_ReadRegs(n->addr, 0x20, res, sizeof(res)) < 0 ||
        I2C_ReadRegs(n->addr, 0x80, mandel_img[n->row], MANDEL_W / 2) < 0) {
        node_failed(n);
        return;
    }

    n->us += get32(res);
    n->iters += get32(res + 4);
    n->rows++;
    n->fails = 0;
    mandel_owner[n->row] = 'a' + idx;
    n->row = -1;

    if (++rows_done == MANDEL_H) {
        running = 0;
        t_end = g_ms;
        printf("mandel: done in %lu ms\r\n", (unsigned long)(t_end - t_start));
    }
}

void Mandel_Task(void)
{
    if (g_ms - last_poll < POLL_MS)
        return;
    last_poll = g_ms;

    for (uint8_t i = 0; i < node_count; i++) {
        mandel_node_t *n = &nodes[i];

        if (n->row >= 0) {
            check_node(n, i);
            continue;
        }
        if (!running || n->fails >= MAX_FAILS)
            continue;
        int y = next_row();
        if (y >= 0)
            send_row(n, y);
    }
}

int Mandel_Status(char *buf, int size)
{
    uint32_t ms = running ? g_ms - t_start : t_end - t_start;
    int len;

    len = snprintf(buf, size,
        "{\"w\":%d,\"h\":%d,\"gen\":%u,\"running\":%d,\"done\":%u,\"ms\":%lu,"
        "\"x0\":%ld,\"y0\":%ld,\"d\":%ld,\"it\":%u,\"rows\":\"%s\",\"nodes\":[",
        MANDEL_W, MANDEL_H, gen, running, rows_done, (unsigned long)ms,
        (long)view_x0, (long)view_y0, (long)view_d, view_iter, mandel_owner);

    for (uint8_t i = 0; i < node_count && len < size; i++) {
        mandel_node_t *n = &nodes[i];
        len += snprintf(buf + len, size - len,
            "%s{\"addr\":%u,\"rows\":%lu,\"us\":%lu,\"iters\":%lu,\"err\":%u,\"ok\":%d}",
            i ? "," : "", n->addr, (unsigned long)n->rows, (unsigned long)n->us,
            (unsigned long)n->iters, n->errors, n->fails < MAX_FAILS);
    }
    if (len < size)
        len += snprintf(buf + len, size - len, "]}");
    return len < size ? len : size - 1;
}
