#ifndef DEVICE_BUZZER_H
#define DEVICE_BUZZER_H

#include "bsp.h"

/*
 * 无源蜂鸣器，靠 PWM 频率定音高。
 *
 * 定时器时钟（timer_hz）和通道由调用方给，ARR 按 freq 算：
 *   周期计数 = timer_hz / freq - 1，占空比固定 50%。
 * 频率范围挡在 20 Hz ~ 20 kHz，超了当非法参数丢弃，避免超声波或者低频轰隆。
 *
 * 用法：init → tone(440) → 想停就 off()。本模块自己不排旋律，
 * 旋律节拍交给上层任务（或 device_buzzer_play 那种表驱动，看需要）。
 */

typedef struct {
    BspPwm_t *pwm;
    uint32_t timer_hz;
    uint32_t freq_hz;
    uint8_t on;
} DevBuzzer_t;

int DevBuzzer_init(DevBuzzer_t *self, BspPwm_t *pwm, uint32_t timer_hz);

/* 发一个音。freq_hz 非法返回 -1。 */
int DevBuzzer_tone(DevBuzzer_t *self, uint32_t freq_hz);

/* 关掉输出（占空比 0，通道还开着，随时能再响）。 */
void DevBuzzer_off(DevBuzzer_t *self);

#endif
