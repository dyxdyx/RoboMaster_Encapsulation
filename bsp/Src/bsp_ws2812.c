#include "bsp_ws2812.h"

#if defined(HAL_TIM_MODULE_ENABLED)

#define BSP_WS2812_MAX_STRIPS 4 /* 同时登记的灯带条数。一条灯带占一个定时器通道。 */

static BspWs2812_t *s_strips[BSP_WS2812_MAX_STRIPS];

/* 按定时器句柄反查灯带对象。回调用得上。 */
static BspWs2812_t *ws_find(TIM_HandleTypeDef *htim) {
    uint32_t i;

    for (i = 0; i < BSP_WS2812_MAX_STRIPS; i++) {
        if (s_strips[i] != NULL && s_strips[i]->htim == htim) {
            return s_strips[i];
        }
    }
    return NULL;
}

/* 纳秒换成定时器计数。用 64 位中间量，避免 240 MHz 下溢出。 */
static uint32_t ws_ticks_ns(uint32_t timer_hz, uint32_t ns) {
    uint64_t ticks = ((uint64_t)timer_hz * (uint64_t)ns) / 1000000000ull;

    if (ticks == 0u) {
        ticks = 1u; /* 至少一个计数，否则 1 码会退化成常低 */
    }
    return (uint32_t)ticks;
}

/* 微秒换成定时器计数。复位间隙用这个。 */
static uint32_t ws_ticks_us(uint32_t timer_hz, uint32_t us) {
    uint64_t ticks = ((uint64_t)timer_hz * (uint64_t)us) / 1000000ull;

    return (uint32_t)ticks;
}

int BspWs2812_init(BspWs2812_t *self, TIM_HandleTypeDef *htim, uint32_t channel,
                   uint32_t *buf, uint16_t entries, uint32_t timer_hz,
                   uint32_t zero_ns, uint32_t one_ns, uint32_t reset_us) {
    uint32_t slot;
    uint16_t reset_ticks;

    if (self == NULL || htim == NULL || buf == NULL || entries == 0u || timer_hz == 0u) {
        return -1;
    }
    if (zero_ns == 0u || one_ns <= zero_ns || one_ns >= 2000u) {
        return -1; /* 1 码必须比 0 码宽，且不能宽到吃掉整个周期 */
    }

    reset_ticks = (uint16_t)ws_ticks_us(timer_hz, (reset_us == 0u) ? 80u : reset_us);
    if ((uint32_t)reset_ticks + 8u > entries) {
        return -1; /* 复位间隙都放不下，后面更不用谈 */
    }

    for (slot = 0; slot < BSP_WS2812_MAX_STRIPS; slot++) {
        if (s_strips[slot] == NULL) {
            break;
        }
    }
    if (slot == BSP_WS2812_MAX_STRIPS) {
        return -1; /* 登记表满 */
    }

    self->htim = htim;
    self->channel = channel;
    self->buf = buf;
    self->entries = entries;
    self->zero_ticks = (uint16_t)ws_ticks_ns(timer_hz, zero_ns);
    self->one_ticks = (uint16_t)ws_ticks_ns(timer_hz, one_ns);
    self->reset_ticks = reset_ticks;
    self->busy = 0;
    s_strips[slot] = self;

    /* 先把线拉低，避免上电瞬间灯带闪一下随机颜色。 */
    __HAL_TIM_SET_COMPARE(self->htim, self->channel, 0u);
    return 0;
}

int BspWs2812_show(BspWs2812_t *self, const uint8_t *bytes, uint16_t len) {
    uint32_t need;
    uint32_t index = 0;
    uint16_t i;
    uint8_t bit;

    if (self == NULL || self->htim == NULL || self->buf == NULL) {
        return -1;
    }
    if (bytes == NULL && len != 0u) {
        return -1;
    }
    if (self->busy) {
        return -2; /* 上一帧还在搬，别覆盖缓冲区 */
    }

    need = (uint32_t)len * 8u + (uint32_t)self->reset_ticks;
    if (need > self->entries) {
        return -1;
    }

    /* 高位先出：WS2812 的每个字节都是 MSB first。 */
    for (i = 0; i < len; i++) {
        for (bit = 0u; bit < 8u; bit++) {
            if (bytes[i] & (uint8_t)(0x80u >> bit)) {
                self->buf[index++] = self->one_ticks;
            } else {
                self->buf[index++] = self->zero_ticks;
            }
        }
    }
    while (index < need) {
        self->buf[index++] = 0u; /* 帧尾低电平，让灯带锁存数据 */
    }

    self->busy = 1;
    if (HAL_TIM_PWM_Start_DMA(self->htim, self->channel, self->buf, (uint16_t)need) != HAL_OK) {
        self->busy = 0;
        return -1;
    }
    return 0;
}

void BspWs2812_onPulseFinished(TIM_HandleTypeDef *htim) {
    BspWs2812_t *self = ws_find(htim);

    if (self == NULL) {
        return;
    }
    /* DMA 搬完最后一个比较值，通道还停在 1 码的高电平上，先写 0 再停，收尾才是低。 */
    __HAL_TIM_SET_COMPARE(self->htim, self->channel, 0u);
    (void)HAL_TIM_PWM_Stop(self->htim, self->channel);
    self->busy = 0;
}

#endif
