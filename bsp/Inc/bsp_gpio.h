#ifndef BSP_GPIO_H
#define BSP_GPIO_H

#include "bsp_port.h"

#if defined(HAL_GPIO_MODULE_ENABLED)

typedef enum {
    BSP_GPIO_IN_FLOAT = 0, /* 浮空输入。 */
    BSP_GPIO_IN_UP,        /* 上拉输入。 */
    BSP_GPIO_IN_DOWN,      /* 下拉输入。 */
    BSP_GPIO_OUT_PP,       /* 推挽输出。init 结束后是低电平。 */
    BSP_GPIO_OUT_OD,       /* 开漏输出。init 结束后是低电平。 */
} BspGpioMode_t;

typedef struct {
    GPIO_TypeDef *port; /* GPIOA、GPIOB 这种端口。 */
    uint16_t pin;       /* GPIO_PIN_0 这种引脚掩码。一次一个引脚。 */
} BspGpio_t;

/* 外部中断回调。context 是 attachExti 时传入的指针。运行在中断里。 */
typedef void (*BspExtiFn)(void *context);

/* CubeMX 已经配好的引脚用这个，只记住端口和引脚，不改硬件。 */
void BspGpio_bind(BspGpio_t *self, GPIO_TypeDef *port, uint16_t pin);

/*
 * 打开端口时钟并配置这个引脚。
 * 输出模式在切换成输出之前先把电平写成低，避免毛刺。
 * 外部中断不要用这个函数。中断线、上下沿和 NVIC 仍在 CubeMX 里配置，然后用 attachExti。
 * 返回 0 成功。端口不认识或 mode 非法返回 -1。
 */
int BspGpio_init(BspGpio_t *self, GPIO_TypeDef *port, uint16_t pin, BspGpioMode_t mode);

/* high 非 0 写高电平，0 写低电平。 */
void BspGpio_write(const BspGpio_t *self, uint8_t high);

/* 读到高电平返回 1，低电平返回 0。self 无效时返回 0。 */
uint8_t BspGpio_read(const BspGpio_t *self);

/* 翻转输出电平。 */
void BspGpio_toggle(const BspGpio_t *self);

/*
 * 给一条 EXTI 线登记回调。pin 用 GPIO_PIN_0 到 GPIO_PIN_15 里的一个。
 * 同一条线全芯片只有一个回调，例如 PA5 和 PB5 不能各有一个。
 * 返回 0 成功。pin 不是单一位，或 callback 为空，返回 -1。
 */
int BspGpio_attachExti(uint16_t pin, BspExtiFn callback, void *context);

/* 在 HAL_GPIO_EXTI_Callback 里调用。pin 里置位的每一条线都会触发已登记的回调。 */
void BspGpio_onExti(uint16_t pin);

#endif /* HAL_GPIO_MODULE_ENABLED */

#endif
