#include "bsp_time.h"

#if defined(BSP_USE_FREERTOS)
#include "cmsis_os.h" /* 只有打开 RTOS 封装时才用 osDelay */
#endif

void BspDwt_init(void) {
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; /* 打开跟踪单元，否则 DWT 计数器不走 */
    DWT->CYCCNT = 0; /* 周期计数从 0 开始 */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk; /* 使能周期计数。计数频率等于 HCLK */
}

uint32_t BspDwt_cycles(void) {
    return DWT->CYCCNT; /* 原始周期数。两次相减可以跨过 32 位回绕 */
}

uint32_t BspDwt_micros(void) {
    uint32_t cycles_per_us = HAL_RCC_GetHCLKFreq() / 1000000u; /* 每微秒多少个 HCLK 周期 */

    if (cycles_per_us == 0u) { /* 时钟还没配好 */
        return 0;
    }
    return DWT->CYCCNT / cycles_per_us; /* 从 init 到现在的微秒。168 MHz 下大约 25 秒回绕 */
}

void BspDwt_delayUs(uint32_t us) {
    uint32_t cycles_per_us = HAL_RCC_GetHCLKFreq() / 1000000u;
    uint32_t start = DWT->CYCCNT; /* 记下起始周期 */

    if (cycles_per_us == 0u || us == 0u) {
        return;
    }
    while ((DWT->CYCCNT - start) < us * cycles_per_us) { /* 忙等。无符号相减在计数器回绕后仍然正确 */
    }
}

void BspDelay_ms(uint32_t ms) {
#if defined(BSP_USE_FREERTOS)
    if (osKernelRunning()) { /* 调度器已经跑起来，不能再占着 CPU 空转 */
        /* CMSIS v1 的 osDelay 参数直接就是毫秒，内部自己换算成 tick，不用像 v2 那样手动换 */
        osDelay(ms); /* 把 CPU 让给别的任务 */
        return;
    }
#endif
    HAL_Delay(ms); /* 调度器还没启动时用 SysTick 忙等 */
}
