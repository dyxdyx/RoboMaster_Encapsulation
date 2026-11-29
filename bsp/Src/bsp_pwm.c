#include "bsp_pwm.h"

#if defined(HAL_TIM_MODULE_ENABLED)

void BspPwm_init(BspPwm_t *self, TIM_HandleTypeDef *htim, uint32_t channel) {
    if (self == NULL) {
        return;
    }
    self->htim = htim; /* 定时器和 PWM 模式已经由 CubeMX 配好 */
    self->channel = channel; /* TIM_CHANNEL_1 到 TIM_CHANNEL_4 */
}

int BspPwm_start(BspPwm_t *self) {
    if (self == NULL || self->htim == NULL) {
        return -1;
    }
    return Bsp_fromHal(HAL_TIM_PWM_Start(self->htim, self->channel)); /* 使能这个通道的比较输出 */
}

int BspPwm_stop(BspPwm_t *self) {
    if (self == NULL || self->htim == NULL) {
        return -1;
    }
    return Bsp_fromHal(HAL_TIM_PWM_Stop(self->htim, self->channel)); /* 关闭这个通道的比较输出 */
}

void BspPwm_setPeriod(BspPwm_t *self, uint32_t ticks) {
    if (self == NULL || self->htim == NULL || ticks == 0u) {
        return;
    }
    if (ticks > 0xFFFFu) { /* 16 位定时器的 ARR 装不下，直接夹住 */
        ticks = 0xFFFFu;
    }
    __HAL_TIM_SET_AUTORELOAD(self->htim, ticks);
}

void BspPwm_setCompare(BspPwm_t *self, uint32_t compare) {
    uint32_t arr; /* 自动重装值，比较值不能超过它 */

    if (self == NULL || self->htim == NULL) {
        return;
    }
    arr = __HAL_TIM_GET_AUTORELOAD(self->htim); /* 读 ARR */
    if (compare > arr) { /* 超过 ARR 时截断，避免比较值无效 */
        compare = arr;
    }
    __HAL_TIM_SET_COMPARE(self->htim, self->channel, compare); /* 写 CCRx，占空比立刻按新比较值变化 */
}

void BspPwm_setDuty(BspPwm_t *self, float duty) {
    uint32_t arr;
    uint32_t compare;

    if (self == NULL || self->htim == NULL) {
        return;
    }
    if (duty < 0.0f) { /* 小于 0 当成 0 */
        duty = 0.0f;
    }
    if (duty > 1.0f) { /* 大于 1 当成满占空比。这里的 1 不是 100 */
        duty = 1.0f;
    }

    arr = __HAL_TIM_GET_AUTORELOAD(self->htim);
    compare = (uint32_t)(duty * (float)(arr + 1u)); /* 占空比乘上一个完整周期的计数。ARR+1 才是周期长度 */
    if (compare > arr) { /* duty 为 1 时乘积可能是 ARR+1，写寄存器前截回 ARR */
        compare = arr;
    }
    __HAL_TIM_SET_COMPARE(self->htim, self->channel, compare);
}

#endif
