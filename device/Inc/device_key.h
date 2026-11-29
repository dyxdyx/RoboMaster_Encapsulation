#ifndef DEVICE_KEY_H
#define DEVICE_KEY_H

#include "bsp.h"

/*
 * 一个按键的软件消抖。硬件上就是 GPIO 直连，低电平按下。
 *
 * 消抖规则：原始电平连续稳定 debounce_ms 才认，认了之后给一次“变化”标志。
 * 电平型接口（is_down）给状态机用，边沿型接口（take_pressed / take_released）给动作触发用。
 */

#define DEV_KEY_DEBOUNCE_MS 20

typedef struct {
    BspGpio_t *gpio;
    uint32_t debounce_ms;
    uint8_t active_low;

    uint8_t stable;      /* 消抖后的电平，1 = 按下 */
    uint8_t raw;         /* 上一次采样 */
    uint8_t changed;     /* 消抖后的电平这周期变了 */
    uint32_t stable_since;
    uint32_t press_count;
    uint32_t release_count;
} DevKey_t;

/* active_low 传 1 表示按下为低电平（板载按键基本都是）。 */
int DevKey_init(DevKey_t *self, BspGpio_t *gpio, uint32_t debounce_ms, uint8_t active_low);

void DevKey_service(DevKey_t *self, uint32_t now_ms);

/* 当前是否按住。 */
uint8_t DevKey_isDown(const DevKey_t *self);

/* 取一次“本周期刚按下”，取完清除。 */
uint8_t DevKey_takePressed(DevKey_t *self);

/* 取一次“本周期刚松开”，取完清除。 */
uint8_t DevKey_takeReleased(DevKey_t *self);

#endif
