#ifndef BSP_PORT_H
#define BSP_PORT_H

/* 按芯片宏选 HAL 头。F407 工程编译时带 -DSTM32F407xx，就会包含 stm32f4xx_hal.h。 */
#if defined(STM32F405xx) || defined(STM32F415xx) || defined(STM32F407xx) || defined(STM32F417xx) \
    || defined(STM32F427xx) || defined(STM32F437xx) || defined(STM32F429xx) || defined(STM32F439xx) \
    || defined(STM32F446xx) || defined(STM32F469xx) || defined(STM32F479xx)
#include "stm32f4xx_hal.h"
#elif defined(STM32F103x6) || defined(STM32F103xB) || defined(STM32F103xE) || defined(STM32F103xG)
#include "stm32f1xx_hal.h"
#elif defined(STM32H723xx) || defined(STM32H725xx) || defined(STM32H730xx) || defined(STM32H730xxQ) \
    || defined(STM32H733xx) || defined(STM32H735xx) || defined(STM32H742xx) || defined(STM32H743xx) \
    || defined(STM32H745xx) || defined(STM32H747xx) || defined(STM32H750xx) || defined(STM32H753xx) \
    || defined(STM32H755xx) || defined(STM32H757xx) || defined(STM32H7A3xx) || defined(STM32H7A3xxQ) \
    || defined(STM32H7B0xx) || defined(STM32H7B0xxQ) || defined(STM32H7B3xx) || defined(STM32H7B3xxQ)
#include "stm32h7xx_hal.h"
#else
#include "main.h"
#endif

/* 记下当前中断开关，然后关中断。返回值交给 Bsp_unlock。只包几行赋值，不要在里面调用会阻塞的 HAL。 */
static inline uint32_t Bsp_lock(void) {
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    return primask;
}

/* 恢复 Bsp_lock 之前的中断开关。primask 必须是同一次 Bsp_lock 的返回值。 */
static inline void Bsp_unlock(uint32_t primask) {
    __set_PRIMASK(primask);
}

/*
 * 把 HAL 状态收成整数。
 * HAL_OK -> 0，HAL_BUSY -> -2，HAL_TIMEOUT -> -3，其余 -> -1。
 * CAN 发送失败时 HAL 只给 HAL_ERROR，所以这里也是 -1，区分不出邮箱满和未启动。
 */
static inline int Bsp_fromHal(HAL_StatusTypeDef status) {
    if (status == HAL_OK) {
        return 0;
    }
    if (status == HAL_BUSY) {
        return -2;
    }
    if (status == HAL_TIMEOUT) {
        return -3;
    }
    return -1;
}

#endif
