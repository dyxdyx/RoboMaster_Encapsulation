#ifndef BSP_TIME_H
#define BSP_TIME_H

#include "bsp_port.h"

/*
 * 使用内核的 DWT 周期计数器，不占用 TIM。
 * SystemClock_Config() 之后调用一次 BspDwt_init。
 * 计数频率是 HCLK。F407 在 168 MHz 时，1 微秒是 168 个周期。
 */

/* 打开跟踪并清零周期计数器。 */
void BspDwt_init(void);

/* 忙等 us 微秒。us 为 0，或时钟还没配好时直接返回。 */
void BspDwt_delayUs(uint32_t us);

/* 从上一次 init 到现在经过的微秒。计数器约 25 秒回绕一次（168 MHz）。只适合短间隔。 */
uint32_t BspDwt_micros(void);

/* 周期计数器原值。做间隔时用两次读数相减，回绕仍然正确。 */
uint32_t BspDwt_cycles(void);

/*
 * 延时 ms 毫秒。
 * 编译时定义了 BSP_USE_FREERTOS，并且调度器已经在跑，则调用 osDelay。
 * 否则调用 HAL_Delay。HAL_Delay 依赖 SysTick，要在 HAL_Init 之后使用。
 */
void BspDelay_ms(uint32_t ms);

#endif
