#include "device_key.h"

static uint8_t key_level(const DevKey_t *self, uint8_t gpio_high) {
    return self->active_low ? (uint8_t)(gpio_high ? 0u : 1u) : (uint8_t)(gpio_high ? 1u : 0u);
}

int DevKey_init(DevKey_t *self, BspGpio_t *gpio, uint32_t debounce_ms, uint8_t active_low) {
    uint32_t i;

    if (self == NULL || gpio == NULL) {
        return -1;
    }
    for (i = 0; i < (uint32_t)sizeof(*self); i++) {
        ((uint8_t *)self)[i] = 0u;
    }
    self->gpio = gpio;
    self->debounce_ms = (debounce_ms == 0u) ? DEV_KEY_DEBOUNCE_MS : debounce_ms;
    self->active_low = (active_low != 0u) ? 1u : 0u;
    self->raw = key_level(self, BspGpio_read(gpio));
    self->stable = self->raw;
    return 0;
}

void DevKey_service(DevKey_t *self, uint32_t now_ms) {
    uint8_t level;

    if (self == NULL || self->gpio == NULL) {
        return;
    }

    level = key_level(self, BspGpio_read(self->gpio));
    if (level != self->raw) {
        /* 电平抖了，重新计时，不算数。 */
        self->raw = level;
        self->stable_since = now_ms;
        return;
    }

    if (level == self->stable) {
        return; /* 已经一致，什么都不用做 */
    }

    if ((uint32_t)(now_ms - self->stable_since) < self->debounce_ms) {
        return; /* 还没稳够时间 */
    }

    self->stable = level;
    self->changed = 1u;
    if (level != 0u) {
        self->press_count++;
    } else {
        self->release_count++;
    }
}

uint8_t DevKey_isDown(const DevKey_t *self) {
    return (self == NULL) ? 0u : self->stable;
}

uint8_t DevKey_takePressed(DevKey_t *self) {
    uint8_t value;

    if (self == NULL || self->changed == 0u || self->stable == 0u) {
        return 0u;
    }
    value = 1u;
    self->changed = 0u;
    return value;
}

uint8_t DevKey_takeReleased(DevKey_t *self) {
    uint8_t value;

    if (self == NULL || self->changed == 0u || self->stable != 0u) {
        return 0u;
    }
    value = 1u;
    self->changed = 0u;
    return value;
}
