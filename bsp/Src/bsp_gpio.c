#include "bsp_gpio.h"

#if defined(HAL_GPIO_MODULE_ENABLED)

typedef struct {
    BspExtiFn callback; /* 这一条 EXTI 线的回调 */
    void *context; /* 回调的用户指针 */
} BspExtiSlot_t;

static BspExtiSlot_t s_exti[16]; /* 下标 0 到 15 对应 EXTI0 到 EXTI15。同一条线全芯片只有一个回调 */

/* 打开端口时钟。已经开过再开一次没有影响。时钟没开时 HAL_GPIO_Init 不会生效。 */
static int gpio_clock_on(GPIO_TypeDef *port) {
    if (port == GPIOA) {
        __HAL_RCC_GPIOA_CLK_ENABLE();
        return 0;
    }
    if (port == GPIOB) {
        __HAL_RCC_GPIOB_CLK_ENABLE();
        return 0;
    }
    if (port == GPIOC) {
        __HAL_RCC_GPIOC_CLK_ENABLE();
        return 0;
    }
    if (port == GPIOD) {
        __HAL_RCC_GPIOD_CLK_ENABLE();
        return 0;
    }
#ifdef GPIOE
    if (port == GPIOE) { /* F103 的小封装可能没有 GPIOE 以后的端口 */
        __HAL_RCC_GPIOE_CLK_ENABLE();
        return 0;
    }
#endif
#ifdef GPIOF
    if (port == GPIOF) {
        __HAL_RCC_GPIOF_CLK_ENABLE();
        return 0;
    }
#endif
#ifdef GPIOG
    if (port == GPIOG) {
        __HAL_RCC_GPIOG_CLK_ENABLE();
        return 0;
    }
#endif
#ifdef GPIOH
    if (port == GPIOH) { /* F407 的灯在 GPIOH */
        __HAL_RCC_GPIOH_CLK_ENABLE();
        return 0;
    }
#endif
#ifdef GPIOI
    if (port == GPIOI) {
        __HAL_RCC_GPIOI_CLK_ENABLE();
        return 0;
    }
#endif
    return -1; /* 不认识的端口 */
}

/* GPIO_PIN_x 是单一位掩码。把它换成 0 到 15 的线号。不是单一位就返回 -1。 */
static int pin_index(uint16_t pin) {
    for (int i = 0; i < 16; i++) {
        if (pin == (uint16_t)(1u << i)) {
            return i;
        }
    }
    return -1;
}

void BspGpio_bind(BspGpio_t *self, GPIO_TypeDef *port, uint16_t pin) {
    if (self == NULL) {
        return;
    }
    self->port = port; /* 只记住，不改 CubeMX 已经配好的硬件 */
    self->pin = pin;
}

int BspGpio_init(BspGpio_t *self, GPIO_TypeDef *port, uint16_t pin, BspGpioMode_t mode) {
    GPIO_InitTypeDef cfg = {0};

    if (self == NULL || port == NULL || pin == 0 || gpio_clock_on(port) != 0) { /* pin 为 0 表示没有选中任何引脚 */
        return -1;
    }

    self->port = port;
    self->pin = pin;
    cfg.Pin = pin;
    cfg.Speed = GPIO_SPEED_FREQ_HIGH; /* 输出翻转速度。输入时硬件不使用这个字段 */

    switch (mode) {
    case BSP_GPIO_IN_FLOAT: /* 浮空输入 */
        cfg.Mode = GPIO_MODE_INPUT;
        cfg.Pull = GPIO_NOPULL;
        break;
    case BSP_GPIO_IN_UP: /* 上拉输入 */
        cfg.Mode = GPIO_MODE_INPUT;
        cfg.Pull = GPIO_PULLUP;
        break;
    case BSP_GPIO_IN_DOWN: /* 下拉输入 */
        cfg.Mode = GPIO_MODE_INPUT;
        cfg.Pull = GPIO_PULLDOWN;
        break;
    case BSP_GPIO_OUT_PP: /* 推挽输出 */
        cfg.Mode = GPIO_MODE_OUTPUT_PP;
        cfg.Pull = GPIO_NOPULL;
        HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET); /* 先把输出锁存写成低，再切换成输出，避免毛刺 */
        break;
    case BSP_GPIO_OUT_OD: /* 开漏输出 */
        cfg.Mode = GPIO_MODE_OUTPUT_OD;
        cfg.Pull = GPIO_NOPULL;
        HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
        break;
    default:
        return -1;
    }

    HAL_GPIO_Init(port, &cfg); /* 写入模式、上下拉和速度 */
    return 0;
}

void BspGpio_write(const BspGpio_t *self, uint8_t high) {
    if (self == NULL || self->port == NULL) {
        return;
    }
    HAL_GPIO_WritePin(self->port, self->pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET); /* 非 0 写高 */
}

uint8_t BspGpio_read(const BspGpio_t *self) {
    if (self == NULL || self->port == NULL) {
        return 0;
    }
    return HAL_GPIO_ReadPin(self->port, self->pin) == GPIO_PIN_SET ? 1u : 0u; /* 高电平返回 1 */
}

void BspGpio_toggle(const BspGpio_t *self) {
    if (self == NULL || self->port == NULL) {
        return;
    }
    HAL_GPIO_TogglePin(self->port, self->pin); /* 翻转输出数据寄存器 */
}

int BspGpio_attachExti(uint16_t pin, BspExtiFn callback, void *context) {
    int index = pin_index(pin); /* 把 GPIO_PIN_x 换成线号 */

    if (index < 0 || callback == NULL) {
        return -1;
    }
    s_exti[index].callback = callback; /* 同一条线后来的登记覆盖前面的 */
    s_exti[index].context = context;
    return 0;
}

void BspGpio_onExti(uint16_t pin) {
    for (int i = 0; i < 16; i++) { /* HAL 可能一次送来好几条线的掩码 */
        if ((pin & (uint16_t)(1u << i)) == 0 || s_exti[i].callback == NULL) { /* 这一位没置位，或没登记回调 */
            continue;
        }
        s_exti[i].callback(s_exti[i].context);
    }
}

#endif
