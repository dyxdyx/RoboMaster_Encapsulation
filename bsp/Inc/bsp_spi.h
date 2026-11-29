#ifndef BSP_SPI_H
#define BSP_SPI_H

#include "bsp_port.h"

#if defined(HAL_SPI_MODULE_ENABLED)

typedef struct {
    SPI_HandleTypeDef *hspi; /* CubeMX 的句柄。NSS 选 Software。 */
    GPIO_TypeDef *cs_port;   /* 片选引脚的端口。由 CubeMX 配成推挽输出。 */
    uint16_t cs_pin;         /* 片选引脚，例如 GPIO_PIN_4。 */
    uint32_t timeout_ms;     /* 阻塞传输的超时，单位毫秒。 */
} BspSpi_t;

/*
 * 软件片选，空闲为高。init 会把片选拉高。
 * 一次 transact 期间片选保持低，返回前拉高。不要把一次器件读拆成两次调用。
 * BMI088 读寄存器时，把地址和后面的 dummy 字节放进同一个 tx。
 * tx 和 rx 可以有一个是 NULL：只有 tx 就是只发，只有 rx 就是只收。
 * 返回 0 成功，-2 忙，-3 超时，-1 其它失败。
 * CubeMX 没打开 SPI 时这些函数不会参与编译。
 */
int BspSpi_init(BspSpi_t *self, SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin, uint32_t timeout_ms);

int BspSpi_transact(BspSpi_t *self, const uint8_t *tx, uint8_t *rx, uint16_t len);

#endif /* HAL_SPI_MODULE_ENABLED */

#endif
