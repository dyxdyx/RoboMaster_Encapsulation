#include "bsp_spi.h"

#if defined(HAL_SPI_MODULE_ENABLED)

/* 片选拉低，开始一次传输。空闲电平是高。 */
static void cs_select(const BspSpi_t *self) {
    HAL_GPIO_WritePin(self->cs_port, self->cs_pin, GPIO_PIN_RESET);
}

/* 片选拉高，结束一次传输。 */
static void cs_release(const BspSpi_t *self) {
    HAL_GPIO_WritePin(self->cs_port, self->cs_pin, GPIO_PIN_SET);
}

int BspSpi_init(BspSpi_t *self, SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port, uint16_t cs_pin, uint32_t timeout_ms) {
    if (self == NULL || hspi == NULL || cs_port == NULL || cs_pin == 0) {
        return -1;
    }
    self->hspi = hspi; /* SPI 外设由 CubeMX 初始化，NSS 选软件 */
    self->cs_port = cs_port;
    self->cs_pin = cs_pin;
    self->timeout_ms = timeout_ms;
    cs_release(self); /* 空闲时片选为高，器件不被选中 */
    return 0;
}

int BspSpi_transact(BspSpi_t *self, const uint8_t *tx, uint8_t *rx, uint16_t len) {
    HAL_StatusTypeDef status;

    if (self == NULL || self->hspi == NULL || len == 0 || (tx == NULL && rx == NULL)) { /* 没有要搬的数据 */
        return -1;
    }

    cs_select(self); /* 整次调用期间片选保持低 */
    if (tx != NULL && rx != NULL) { /* 同时发和收，读寄存器常用这一支 */
        status = HAL_SPI_TransmitReceive(self->hspi, (uint8_t *)tx, rx, len, self->timeout_ms);
    } else if (tx != NULL) { /* 只发 */
        status = HAL_SPI_Transmit(self->hspi, (uint8_t *)tx, len, self->timeout_ms);
    } else { /* 只收，主机仍然输出时钟 */
        status = HAL_SPI_Receive(self->hspi, rx, len, self->timeout_ms);
    }
    cs_release(self); /* 无论成功失败都放开片选 */
    return Bsp_fromHal(status);
}

#endif
