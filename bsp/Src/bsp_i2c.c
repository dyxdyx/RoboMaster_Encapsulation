#include "bsp_i2c.h"

#if defined(HAL_I2C_MODULE_ENABLED)

/* BSP 枚举 -> 当前编译系列 HAL 的 I2C_MEMADD_SIZE 宏（F1=0x10，H7=2）。 */
static uint16_t bsp_i2c_mem_size(BspI2cRegSize_t reg_size) {
    return (reg_size == BSP_I2C_REG_16BIT) ? (uint16_t)I2C_MEMADD_SIZE_16BIT
                                            : (uint16_t)I2C_MEMADD_SIZE_8BIT;
}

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
    return Bsp_fromHal(HAL_I2C_Mem_Read(self->hi2c, (uint16_t)(addr_7bit << 1), reg,
                                        bsp_i2c_mem_size(reg_size), data, len, self->timeout_ms)); /* 从 reg 连续读 len 字节，调用会阻塞到完成或超时 */
}

int BspI2c_writeReg(BspI2c_t *self, uint16_t addr_7bit, uint16_t reg, BspI2cRegSize_t reg_size,
                    const uint8_t *data, uint16_t len) {
    if (self == NULL || self->hi2c == NULL || data == NULL || len == 0) {
        return -1;
    }
    return Bsp_fromHal(HAL_I2C_Mem_Write(self->hi2c, (uint16_t)(addr_7bit << 1), reg,
                                         bsp_i2c_mem_size(reg_size), (uint8_t *)data, len,
                                         self->timeout_ms)); /* HAL 的写接口要非 const 指针 */
}

#endif
