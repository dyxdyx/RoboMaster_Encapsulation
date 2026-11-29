#include "bsp_i2c.h"

#if defined(HAL_I2C_MODULE_ENABLED)

_Static_assert((int)BSP_I2C_REG_8BIT == (int)I2C_MEMADD_SIZE_8BIT, "I2C 8-bit register size"); /* 枚举值必须和 HAL 的 8 位地址宏相同 */
_Static_assert((int)BSP_I2C_REG_16BIT == (int)I2C_MEMADD_SIZE_16BIT, "I2C 16-bit register size"); /* 16 位地址宏是 0x10，不是 2 */

int BspI2c_init(BspI2c_t *self, I2C_HandleTypeDef *hi2c, uint32_t timeout_ms) {
    if (self == NULL || hi2c == NULL) {
        return -1;
    }
    self->hi2c = hi2c; /* 总线本身已经由 MX_I2C_Init 配好 */
    self->timeout_ms = timeout_ms; /* 后面每次阻塞读写都用这个超时 */
    return 0;
}

int BspI2c_ready(BspI2c_t *self, uint16_t addr_7bit, uint32_t trials) {
    if (self == NULL || self->hi2c == NULL) {
        return -1;
    }
    /* HAL 要 8 位地址，所以 7 位地址左移 1 位。trials 是探测次数。 */
    return Bsp_fromHal(HAL_I2C_IsDeviceReady(self->hi2c, (uint16_t)(addr_7bit << 1), trials, self->timeout_ms));
}

int BspI2c_readReg(BspI2c_t *self, uint16_t addr_7bit, uint16_t reg, BspI2cRegSize_t reg_size,
                   uint8_t *data, uint16_t len) {
    if (self == NULL || self->hi2c == NULL || data == NULL || len == 0) {
        return -1;
    }
    return Bsp_fromHal(HAL_I2C_Mem_Read(self->hi2c, (uint16_t)(addr_7bit << 1), reg, (uint16_t)reg_size,
                                        data, len, self->timeout_ms)); /* 从 reg 连续读 len 字节，调用会阻塞到完成或超时 */
}

int BspI2c_writeReg(BspI2c_t *self, uint16_t addr_7bit, uint16_t reg, BspI2cRegSize_t reg_size,
                    const uint8_t *data, uint16_t len) {
    if (self == NULL || self->hi2c == NULL || data == NULL || len == 0) {
        return -1;
    }
    return Bsp_fromHal(HAL_I2C_Mem_Write(self->hi2c, (uint16_t)(addr_7bit << 1), reg, (uint16_t)reg_size,
                                         (uint8_t *)data, len, self->timeout_ms)); /* HAL 的写接口要非 const 指针 */
}

#endif
