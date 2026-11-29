#ifndef BSP_PWM_H
#define BSP_PWM_H

#include "bsp_port.h"

#if defined(HAL_TIM_MODULE_ENABLED)

typedef struct {
    TIM_HandleTypeDef *htim; /* CubeMX 的定时器句柄。PWM 模式和引脚在 CubeMX 里配。 */
    uint32_t channel;        /* TIM_CHANNEL_1 到 TIM_CHANNEL_4。 */
} BspPwm_t;

/* 只记住定时器和通道，不启动输出。 */
void BspPwm_init(BspPwm_t *self, TIM_HandleTypeDef *htim, uint32_t channel);

/* 启动该通道的 PWM。返回 0 成功，失败返回 -1、-2 或 -3。 */
int BspPwm_start(BspPwm_t *self);

/* 停止该通道的 PWM。 */
int BspPwm_stop(BspPwm_t *self);

/*
 * 改周期（ARR）。蜂鸣器换音调、灯带换刷新率都靠它。
 * ticks 是计数个数，占空比按 ticks + 1 算一个完整周期。
 * 只写寄存器，不产生更新事件；如果要频率立刻生效，调用方自己等一个周期或触发 EGR。
 */
void BspPwm_setPeriod(BspPwm_t *self, uint32_t ticks);

/* 直接写比较值。大于 ARR 时截成 ARR。范围是 0 到自动重装值。 */
void BspPwm_setCompare(BspPwm_t *self, uint32_t compare);

/* 按占空比写比较值。duty 是 0 到 1，不是 0 到 100。超出范围会被夹住。 */
void BspPwm_setDuty(BspPwm_t *self, float duty);

#endif /* HAL_TIM_MODULE_ENABLED */

#endif
