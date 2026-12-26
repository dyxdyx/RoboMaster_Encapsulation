#ifndef BSP_I2C_H
#define BSP_I2C_H

#include "bsp_port.h"

#if defined(HAL_I2C_MODULE_ENABLED)

/*
 * 寄存器地址宽度。这是 BSP 自己的枚举，不直接等于 HAL 的宏：
 * F1 的 I2C_MEMADD_SIZE_16BIT 是 0x10，H7 的是 2，源码里做映射。
 */
typedef enum {
    BSP_I2C_REG_8BIT = 0x01,   /* 多数传感器的寄存器地址是 8 位。 */
    BSP_I2C_REG_16BIT = 0x10,  /* EEPROM 一类器件常用 16 位地址。 */
} BspI2cRegSize_t;

typedef struct {
    I2C_HandleTypeDef *hi2c; /* CubeMX 的句柄，例如 &hi2c1。 */
    uint32_t timeout_ms;     /* 每次阻塞读写的超时，单位毫秒。 */
} BspI2c_t;

/*
 * 只保存句柄和超时。总线本身由 MX_I2C_Init() 配好。
 * 这些函数是阻塞的，放在初始化里读传感器。不要在中断里调用。
 * addr_7bit 是 7 位地址，函数内部会左移 1 位给 HAL。
 * CubeMX 没打开 I2C 时本头文件没有这些声明，源文件也是空的。
 * 返回 0 成功，-2 忙，-3 超时，-1 其它失败。
 */
int BspI2c_init(BspI2c_t *self, I2C_HandleTypeDef *hi2c, uint32_t timeout_ms);

/* 探测设备是否应答。trials 是尝试次数。 */
int BspI2c_ready(BspI2c_t *self, uint16_t addr_7bit, uint32_t trials);

/* 从 reg 开始读 len 个字节到 data。 */
int BspI2c_readReg(BspI2c_t *self, uint16_t addr_7bit, uint16_t reg, BspI2cRegSize_t reg_size,
                   uint8_t *data, uint16_t len);

/* 从 reg 开始写 len 个字节。 */
int BspI2c_writeReg(BspI2c_t *self, uint16_t addr_7bit, uint16_t reg, BspI2cRegSize_t reg_size,
                    const uint8_t *data, uint16_t len);

#endif /* HAL_I2C_MODULE_ENABLED */

#endif
