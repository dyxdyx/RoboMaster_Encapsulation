#ifndef DEVICE_WS2812_H
#define DEVICE_WS2812_H

#include "bsp.h"

/*
 * 灯带的数据层：颜色顺序、亮度、像素数组。
 * 比特怎么变成 PWM 是 bsp_ws2812 的事，这里只管“第几颗灯什么颜色”。
 *
 * 为什么要分两层：WS2812 的线上顺序是 GRB，SK6812 有 RGBW，不同批次还不一样。
 * 把顺序做成参数，换灯带只改一个枚举，不用动 BSP。
 *
 * 缓冲区（3 字节 × 灯数）由调用方给，同样是因为 H7 的 DMA 访问不到 DTCM。
 */

typedef enum {
    DEV_WS_ORDER_RGB = 0,
    DEV_WS_ORDER_GRB,
    DEV_WS_ORDER_BGR
} DevWsOrder_t;

/* 单条灯带最多多少颗。亮度缩放的临时区按这个开静态数组。 */
#define DEV_WS_MAX_PIXELS 128

typedef struct {
    BspWs2812_t *strip;
    uint8_t *pixels; /* 3 字节/颗，按 wire order 存 */
    uint16_t count;
    DevWsOrder_t order;
} DevWs2812_t;

int DevWs2812_init(DevWs2812_t *self, BspWs2812_t *strip, uint8_t *pixels, uint16_t led_count,
                   DevWsOrder_t order);

/* 设一颗灯。index 越界直接忽略。 */
void DevWs2812_set(DevWs2812_t *self, uint16_t index, uint8_t r, uint8_t g, uint8_t b);

/* 全部设成同一颜色。 */
void DevWs2812_setAll(DevWs2812_t *self, uint8_t r, uint8_t g, uint8_t b);

/* 按当前亮度系数缩放后整条刷出去。brightness 0~255，0 全灭。 */
int DevWs2812_show(DevWs2812_t *self, uint8_t brightness);

#endif
