#include "device_ws2812.h"

/* 三个通道按线序写进 pixel 缓冲。亮度归一化时用 (v * brightness + 127) / 255 四舍五入。 */
static void ws_put(DevWs2812_t *self, uint16_t index, uint8_t r, uint8_t g, uint8_t b) {
    uint8_t *p = &self->pixels[(uint32_t)index * 3u];

    switch (self->order) {
    case DEV_WS_ORDER_GRB:
        p[0] = g;
        p[1] = r;
        p[2] = b;
        break;
    case DEV_WS_ORDER_BGR:
        p[0] = b;
        p[1] = g;
        p[2] = r;
        break;
    case DEV_WS_ORDER_RGB:
    default:
        p[0] = r;
        p[1] = g;
        p[2] = b;
        break;
    }
}

int DevWs2812_init(DevWs2812_t *self, BspWs2812_t *strip, uint8_t *pixels, uint16_t led_count,
                   DevWsOrder_t order) {
    uint32_t i;

    if (self == NULL || strip == NULL || pixels == NULL || led_count == 0u) {
        return -1;
    }
    for (i = 0; i < (uint32_t)sizeof(*self); i++) {
        ((uint8_t *)self)[i] = 0u;
    }
    self->strip = strip;
    self->pixels = pixels;
    self->count = led_count;
    self->order = order;
    return 0;
}

void DevWs2812_set(DevWs2812_t *self, uint16_t index, uint8_t r, uint8_t g, uint8_t b) {
    if (self == NULL || index >= self->count || self->pixels == NULL) {
        return;
    }
    ws_put(self, index, r, g, b);
}

void DevWs2812_setAll(DevWs2812_t *self, uint8_t r, uint8_t g, uint8_t b) {
    uint16_t i;

    if (self == NULL) {
        return;
    }
    for (i = 0; i < self->count; i++) {
        ws_put(self, i, r, g, b);
    }
}

/* 亮度缩放用的临时区。它不是 DMA 缓冲，放普通 RAM 就行；上限见 DEV_WS_MAX_PIXELS。 */
static uint8_t s_scratch[DEV_WS_MAX_PIXELS * 3u];

int DevWs2812_show(DevWs2812_t *self, uint8_t brightness) {
    uint32_t bytes;
    uint16_t i;

    if (self == NULL || self->strip == NULL || self->pixels == NULL) {
        return -1;
    }
    if (self->count > DEV_WS_MAX_PIXELS) {
        return -1;
    }

    bytes = (uint32_t)self->count * 3u;
    if (bytes > (uint32_t)self->strip->entries) {
        return -1; /* 灯数超过 BSP 层登记时给的槽位 */
    }

    for (i = 0; i < bytes; i++) {
        s_scratch[i] = (uint8_t)(((uint32_t)self->pixels[i] * brightness + 127u) / 255u);
    }
    return BspWs2812_show(self->strip, s_scratch, (uint16_t)bytes);
}
