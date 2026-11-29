#include "device.h"

/*
 * 默认时基。
 *
 * HAL_GetTick 在 CubeMX 工程里就是 1 ms 递增，不管时基是 SysTick 还是 TIM。
 * 想换成 RTOS 时基，在自己的 .c 里写一个同名的强符号覆盖这个 weak 定义：
 *
 *   uint32_t Dev_millis(void) { return osKernelGetTickCount(); }
 *
 * 覆盖后本文件编不编进来都行，链接器会选强符号。
 */
__attribute__((weak)) uint32_t Dev_millis(void) {
    return HAL_GetTick();
}
