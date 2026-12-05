#include "debug.h"
#include "mandel.h"

#define FRAC 28

static int32_t rd32(volatile uint8_t *p)
{
    return (int32_t)(p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24));
}

static void wr32(volatile uint8_t *p, uint32_t v)
{
    p[0] = v;
    p[1] = v >> 8;
    p[2] = v >> 16;
    p[3] = v >> 24;
}

static uint8_t point(int32_t cx, int32_t cy, uint8_t max_iter)
{
    int32_t x = 0, y = 0;
    uint8_t n;

    for (n = 0; n < max_iter; n++) {
        int64_t x2 = (int64_t)x * x;
        int64_t y2 = (int64_t)y * y;
        if (x2 + y2 > ((int64_t)4 << (2 * FRAC)))
            break;
        // |z| <= 2 here so no overflow in Q4.28
        int32_t xy = (int32_t)(((int64_t)x * y) >> (FRAC - 1));
        x = (int32_t)((x2 - y2) >> FRAC) + cx;
        y = xy + cy;
    }
    return n;
}

#define ONE ((int32_t)1 << FRAC)

// main cardioid and period 2 bulb: every point in there is in the set,
// and those are the points that run to max_iter, so skip them
static int in_main_bulbs(int32_t cx, int32_t cy)
{
    if (cx < -(ONE + ONE / 4) || cx > ONE / 8 * 3 || cy > ONE / 3 * 2 || cy < -(ONE / 3 * 2))
        return 0;

    int64_t y2 = (int64_t)cy * cy;      // Q8.56

    // bulb: (x + 1)^2 + y^2 < 1/16
    int64_t xb = (int64_t)cx + ONE;
    if (xb * xb + y2 < ((int64_t)1 << (2 * FRAC - 4)))
        return 1;

    // cardioid: q (q + x - 1/4) < y^2 / 4, with q = (x - 1/4)^2 + y^2
    int64_t xq = (int64_t)cx - ONE / 4;
    int64_t q = (xq * xq + y2) >> FRAC; // back to Q4.28
    return q * (q + xq) < (y2 >> 2);
}

void Mandel_Row(volatile uint8_t *regs)
{
    volatile uint8_t *p = regs + MANDEL_REG_PARAMS;
    int32_t cx = rd32(p);
    int32_t cy = rd32(p + 4);
    int32_t dx = rd32(p + 8);
    uint16_t w = p[12] | (p[13] << 8);
    uint8_t max_iter = p[14];
    uint32_t total = 0;
    volatile uint8_t *row = regs + MANDEL_REG_ROW;

    if (w > MANDEL_MAX_W)
        w = MANDEL_MAX_W;
    if (max_iter == 0)
        max_iter = 64;

    // systick at HCLK/8, dont call Delay_ in here
    SysTick->SR = 0;
    SysTick->CMP = 0xFFFFFFFF;
    SysTick->CNT = 0;
    SysTick->CTLR |= 1;

    for (uint16_t i = 0; i < w; i++) {
        uint8_t c = 0;

        // total only counts iterations really run, so Miter/s stays honest
        if (!in_main_bulbs(cx, cy)) {
            uint8_t n = point(cx, cy, max_iter);
            total += n;
            if (n < max_iter)
                c = 1 + n % 15;
        }

        if (i & 1)
            row[i >> 1] = (row[i >> 1] & 0xF0) | c;
        else
            row[i >> 1] = c << 4;
        cx += dx;
    }

    uint32_t ticks = SysTick->CNT;
    SysTick->CTLR &= ~1;

    wr32(regs + MANDEL_REG_RESULT, ticks / (SystemCoreClock / 8000000));
    wr32(regs + MANDEL_REG_RESULT + 4, total);
}
