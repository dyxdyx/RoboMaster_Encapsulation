#include "device_buzzer.h"

#define BUZZER_FREQ_MIN 20u
#define BUZZER_FREQ_MAX 20000u

int DevBuzzer_init(DevBuzzer_t *self, BspPwm_t *pwm, uint32_t timer_hz) {
    uint32_t i;

    if (self == NULL || pwm == NULL || timer_hz == 0u) {
        return -1;
    }
    for (i = 0; i < (uint32_t)sizeof(*self); i++) {
        ((uint8_t *)self)[i] = 0u;
    }
    self->pwm = pwm;
    self->timer_hz = timer_hz;
    self->on = 0u;
    return 0;
}

int DevBuzzer_tone(DevBuzzer_t *self, uint32_t freq_hz) {
    uint32_t ticks;
    uint32_t compare;

    if (self == NULL || self->pwm == NULL) {
        return -1;
    }
    if (freq_hz < BUZZER_FREQ_MIN || freq_hz > BUZZER_FREQ_MAX) {
        return -1;
    }

    ticks = self->timer_hz / freq_hz;
    if (ticks == 0u) {
        return -1; /* 定时器太慢，打不出这个音 */
    }
    ticks -= 1u;
    compare = ticks / 2u; /* 50% 占空比，无源蜂鸣器最响 */

    BspPwm_setPeriod(self->pwm, ticks);
    BspPwm_setCompare(self->pwm, compare);

    if (self->on == 0u) {
        if (BspPwm_start(self->pwm) != 0) {
            return -1;
        }
        self->on = 1u;
    }
    self->freq_hz = freq_hz;
    return 0;
}

void DevBuzzer_off(DevBuzzer_t *self) {
    if (self == NULL || self->pwm == NULL) {
        return;
    }
    BspPwm_setCompare(self->pwm, 0u);
    (void)BspPwm_stop(self->pwm);
    self->on = 0u;
    self->freq_hz = 0u;
}
