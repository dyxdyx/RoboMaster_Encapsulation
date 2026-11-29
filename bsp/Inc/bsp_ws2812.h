#ifndef BSP_WS2812_H
#define BSP_WS2812_H

#include "bsp_port.h"

/*
 * WS2812 / SK6812 这类单线归零码灯带的比特搬运层。
 *
 * 它只认“字节流”，不认颜色顺序：RGB、GRB、RGBW 怎么排由设备层决定。
 * 原理是一个定时器通道输出固定频率 PWM，每一位占一个完整周期：
 *   0 码 = 高电平窄，1 码 = 高电平宽，最后一个字节之后补一段全 0 当复位间隙。
 * 一帧的比特用 DMA 连续写 CCR，CPU 不用参与，写完在回调里停掉通道。
 *
 * CubeMX 要做的：
 *   1. 定时器配 PWM Generation CHx，周期按 1.25 us 算。
 *      例：TIM8 时钟 240 MHz，Prescaler = 0，Period = 299 → 240 MHz / 300 = 800 kHz。
 *   2. 打开该通道的 DMA（Memory→Peripheral，Normal 模式，数据宽度 Word），
 *      并打开 DMA 中断。
 *   3. 定时器时钟要在 init 里传进来，0 码/1 码的比较值由它算。
 *
 * H7 注意：DMA 访问不到 DTCM（0x2000_0000）。缓冲区要放在 RAM_D1/RAM_D2，
 * 或者用链接段 .dma_buffer。所以缓冲区由调用方提供，本库不自己开数组。
 *
 * 本库不定义 HAL_TIM_PWM_PulseFinishedCallback，在 main.c 的 USER CODE 里转接：
 *   void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim) {
 *       BspWs2812_onPulseFinished(htim);
 *   }
 */

#if defined(HAL_TIM_MODULE_ENABLED)

/* 一帧最多搬多少位（含复位间隙）。64 颗灯 x 24 位 = 1536，留点余量。 */
#define BSP_WS2812_MAX_BITS 4096

typedef struct {
    TIM_HandleTypeDef *htim; /* PWM 定时器。 */
    uint32_t channel;        /* TIM_CHANNEL_x。 */
    uint32_t *buf;           /* DMA 缓冲，调用方提供，必须 DMA 可达且 32 位对齐。 */
    uint16_t entries;        /* buf 能放多少个 32 位比较值。 */
    uint16_t zero_ticks;     /* 0 码的高电平计数，约 0.3 us。 */
    uint16_t one_ticks;      /* 1 码的高电平计数，约 0.6~0.9 us。 */
    uint16_t reset_ticks;    /* 帧尾低电平槽数，约 80 us。 */
    volatile uint8_t busy;   /* 1 表示 DMA 还在搬。 */
} BspWs2812_t;

/*
 * 登记一条灯带。频率参数由 timer_hz 和期望波形算出来，不用你手算：
 *   zero_ns / one_ns 是 0 码、1 码的高电平宽度，reset_us 是帧尾低电平。
 *   典型 WS2812B：zero 350 ns，one 700 ns，reset 80 us，周期 1.25 us。
 * 返回 0 成功。参数不合法、缓冲太小、定时器为空都返回 -1。
 */
int BspWs2812_init(BspWs2812_t *self, TIM_HandleTypeDef *htim, uint32_t channel,
                   uint32_t *buf, uint16_t entries, uint32_t timer_hz,
                   uint32_t zero_ns, uint32_t one_ns, uint32_t reset_us);

/*
 * 把 len 个字节按高位先出搬上灯带。len 字节 = 8*len 个比特。
 * 调用前 busy 必须为 0；还在搬时返回 -2，等回调。
 * 缓冲放不下这一帧返回 -1，不会截断（宁可整帧不发，也不要点亮半条）。
 */
int BspWs2812_show(BspWs2812_t *self, const uint8_t *bytes, uint16_t len);

/* 在 HAL_TIM_PWM_PulseFinishedCallback 里调用。清 busy，停通道，把线拉低。 */
void BspWs2812_onPulseFinished(TIM_HandleTypeDef *htim);

#endif /* HAL_TIM_MODULE_ENABLED */

#endif
