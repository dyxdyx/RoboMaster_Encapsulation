#ifndef DEVICE_H
#define DEVICE_H

/*
 * 设备层。
 *
 *   bsp     只知道句柄和外设，不知道一帧里装的是什么。
 *   device  知道每一帧的字节含义，不知道车怎么控制。
 *   app     只知道电流、转速、角度，不知道 CAN 字典。
 *
 * 依赖方向只有一条：app -> device -> bsp -> HAL。反过来一律不做。
 *
 * 本层遵守 bsp 的三条约定，一个都不破：
 *   1. 收帧回调在中断里跑，只做拷贝和置标志，不阻塞、不调延时、不碰 Flash。
 *   2. 发送失败不重发。周期指令丢在下一拍，比积压过期指令安全。
 *   3. 不定义 HAL 回调。中断转接仍写在工程 main.c 的 USER CODE 里。
 *
 * 另外本层不创建任务、不调用 osDelay、不依赖 RTOS。什么时候跑 service 由上层决定。
 *
 * 返回值沿用 bsp：0 成功，-2 忙，-3 超时，-1 其它失败。
 */

#include "bsp.h"

/*
 * 单调毫秒。默认走 HAL_GetTick()，CubeMX 工程里就是 1 ms 递增的 tick。
 *
 * 想换成 RTOS 时基，在任意 .c 里写一个同名强符号即可，本库自带的是 weak 定义：
 *   uint32_t Dev_millis(void) { return osKernelGetTickCount(); }
 *
 * 只要求单调递增；回绕时用无符号相减，超过 49 天才会绕回。
 */
uint32_t Dev_millis(void);

#include "device_dji.h"
#include "device_dm.h"
#include "device_bm.h"
#include "device_lk.h"
#include "device_ch040.h"
#include "device_remote.h"
#include "device_autoaim.h"
#include "device_referee.h"
#include "device_supercap.h"
#include "device_ina226.h"
#include "device_key.h"
#include "device_buzzer.h"
#include "device_ws2812.h"

#endif
