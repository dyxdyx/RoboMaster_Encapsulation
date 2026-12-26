#ifndef BSP_H
#define BSP_H

/*
 * 用法：
 * 1. CubeMX 先生成并调用 MX_xxx_Init()。本库不初始化时钟、引脚复用和 DMA。
 * 2. 工程 CMake 在 add_subdirectory(cmake/stm32cubemx) 之后：
 *      add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../bsp ${CMAKE_BINARY_DIR}/bsp)
 *      target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE bsp)
 *    STM32_F4 工程到本目录的相对路径就是 ../../bsp。
 * 3. 对象放全局或 static。中断里拿到的缓冲区，回调返回后就不能再读。
 * 4. 本库不定义 HAL 回调，避免和 main.c 重复。在 USER CODE 里转接：
 *
 *    F103/F407：
 *    void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
 *        BspCan_onRxFifo0(hcan);
 *    }
 *    H7：
 *    void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
 *        BspFdcan_onRxFifo0(hfdcan);
 *    }
 *    void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs) {
 *        BspFdcan_onRxFifo1(hfdcan);
 *    }
 *    void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
 *        BspUart_onRxEvent(huart, Size);
 *    }
 *    USART：在 it.c 里、HAL_UART_IRQHandler 之前调用。发送完成和错误仍走 HAL 回调。
 *    void USART1_IRQHandler(void) {
 *        Usart_onIdle(&huart1);
 *        HAL_UART_IRQHandler(&huart1);
 *    }
 *    void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
 *        BspUart_onTxCplt(huart);
 *        Usart_onTxCplt(huart);
 *    }
 *    void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
 *        BspUart_onError(huart);
 *        Usart_onError(huart);
 *    }
 *    void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
 *        BspGpio_onExti(GPIO_Pin);
 *    }
 *
 * 返回值约定：0 成功，-2 忙，-3 超时，-1 其它失败。CAN 发送也是这套，不是 HAL_StatusTypeDef。
 */

#include "bsp_can.h"    /* F103/F407 经典 CAN */
#include "bsp_fdcan.h"  /* H7 FDCAN。没打开 FDCAN 模块时这个头文件是空的 */
#include "bsp_gpio.h"  /* 引脚读写和外部中断分发 */
#include "bsp_uart.h"  /* DMA 乒乓收发，HAL 名叫 UART 的那套回调 */
#include "bsp_usart.h" /* 一路 USART 一帧 DMA。空闲中断交长度，不解析协议 */
#include "bsp_i2c.h"   /* 阻塞的寄存器读写。CubeMX 打开 I2C 后才有这些函数 */
#include "bsp_spi.h"   /* 软件片选的一次传输。CubeMX 打开 SPI 后才有这些函数 */
#include "bsp_pwm.h"   /* 定时器 PWM 比较值和占空比 */
#include "bsp_ws2812.h" /* 单线归零码灯带：PWM + DMA 搬比特 */
#include "bsp_dma.h"   /* DMA 段宏与 D-Cache 维护 */
#include "bsp_usb_cdc.h" /* USB CDC 虚拟串口薄传输层 */
#include "bsp_time.h"  /* DWT 微秒延时和毫秒延时 */

#ifdef BSP_USE_FREERTOS
#include "bsp_rtos.h"  /* 任务、锁、信号量、队列。CMake 里先 set(BSP_USE_FREERTOS ON) */
#endif

#endif
