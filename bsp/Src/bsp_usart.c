//
// Created by mobius on 2026/11/26.
//

#include "bsp_usart.h"

#if defined(HAL_UART_MODULE_ENABLED)

static Usart_t *s_ports[USART_MAX]; /* 已登记的串口，中断里靠句柄找回 */

static int usart_register(Usart_t *self) {
    int free_slot = -1; /* 第一个空槽 */

    for (int i = 0; i < USART_MAX; i++) {
        if (s_ports[i] == self) { /* 这个对象已经登记过 */
            return 0;
        }
        if (s_ports[i] != NULL && s_ports[i]->huart == self->huart) { /* 同一句柄换了新对象 */
            s_ports[i] = self;
            return 0;
        }
        if (s_ports[i] == NULL && free_slot < 0) {
            free_slot = i;
        }
    }
    if (free_slot < 0) { /* 表满了 */
        return -1;
    }
    s_ports[free_slot] = self;
    return 0;
}

static Usart_t *usart_find(UART_HandleTypeDef *huart) {
    for (int i = 0; i < USART_MAX; i++) {
        if (s_ports[i] != NULL && s_ports[i]->huart == huart) {
            return s_ports[i];
        }
    }
    return NULL;
}

/* 空闲中断加上从缓冲头开始的 DMA 接收。 */
static int usart_arm(Usart_t *self) {
    if (self == NULL || self->huart == NULL || self->rx_buf == NULL || self->rx_size == 0u) {
        return -1;
    }
    if (self->huart->RxState != HAL_UART_STATE_READY) { /* 上次接收停在半截：先 Abort，再重新武装 */
        if (HAL_UART_AbortReceive(self->huart) != HAL_OK) {
            self->abort_fail++;
            self->arm_fail++;
            self->rx_armed = 0u;
            return -1;
        }
        self->huart->ErrorCode = HAL_UART_ERROR_NONE;
    }
    __HAL_UART_ENABLE_IT(self->huart, UART_IT_IDLE); /* 线路空闲表示这一帧结束 */
    if (HAL_UART_Receive_DMA(self->huart, self->rx_buf, self->rx_size) != HAL_OK) {
        self->arm_fail++;
        self->rx_armed = 0u;
        return -1;
    }
    __HAL_DMA_DISABLE_IT(self->huart->hdmarx, DMA_IT_HT); /* 半传输不代表一帧 */
    self->rx_armed = 1u;
    return 0;
}

int Usart_init(Usart_t *self, UART_HandleTypeDef *huart, uint8_t *rx_buf, uint16_t rx_size) {
    UsartRxFn rx;
    void *context;

    if (self == NULL || huart == NULL || huart->hdmarx == NULL || rx_buf == NULL || rx_size == 0) {
        return -1;
    }

    rx = self->rx; /* 允许先 bind 再 init，清字段前把回调留住 */
    context = self->context;
    self->huart = huart;
    self->rx_buf = rx_buf;
    self->rx_size = rx_size;
    self->tx_busy = 0;
    self->rx_armed = 0u;
    self->arm_fail = 0u;
    self->abort_fail = 0u;
    self->rx_dropped = 0u;
    self->error_count = 0u;
    self->rx = rx;
    self->context = context;

    if (usart_register(self) != 0) {
        return -1;
    }
    return usart_arm(self);
}

int Usart_bind(Usart_t *self, void *context, UsartRxFn rx) {
    if (self == NULL || rx == NULL) {
        return -1;
    }
    self->context = context;
    self->rx = rx;
    return 0;
}

HAL_StatusTypeDef Usart_send(Usart_t *self, const uint8_t *data, uint16_t len) {
    HAL_StatusTypeDef status;

    if (self == NULL || self->huart == NULL || data == NULL || len == 0) {
        return HAL_ERROR;
    }
    if (self->tx_busy) { /* 一次只发一帧，发完由发送完成回调清掉 */
        return HAL_BUSY;
    }

    self->tx_busy = 1;
    if (self->huart->hdmatx != NULL) {
        status = HAL_UART_Transmit_DMA(self->huart, (uint8_t *)data, len);
    } else {
        status = HAL_UART_Transmit_IT(self->huart, (uint8_t *)data, len);
    }
    if (status != HAL_OK) { /* 没启动成功，不能一直占着忙标志 */
        self->tx_busy = 0;
    }
    return status;
}

void Usart_onIdle(UART_HandleTypeDef *huart) {
    Usart_t *self;
    uint16_t remain;
    uint16_t len;

    self = usart_find(huart);
    if (self == NULL) {
        return;
    }
    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) == RESET) { /* 这次中断不是空闲 */
        return;
    }
    __HAL_UART_CLEAR_IDLEFLAG(huart);

    remain = (uint16_t)__HAL_DMA_GET_COUNTER(huart->hdmarx); /* 还没写入缓冲的字节数 */
    if (remain > self->rx_size) {
        len = 0;
    } else {
        len = (uint16_t)(self->rx_size - remain); /* 本帧实际长度 */
    }

    self->rx_armed = 0u;
    if (HAL_UART_AbortReceive(huart) != HAL_OK) { /* 停 DMA。先读完计数再停，否则长度不准 */
        self->abort_fail++;
        huart->ErrorCode = HAL_UART_ERROR_NONE;
        if (HAL_UART_AbortReceive(huart) != HAL_OK) {
            self->abort_fail++;
        }
    }
    if (len > 0 && self->rx != NULL) {
        self->rx(self->rx_buf, len, self->context); /* 解析必须在重新开 DMA 之前做完 */
    }
    (void)usart_arm(self); /* 下一帧从缓冲第一个字节重新收 */
}

void Usart_onTxCplt(UART_HandleTypeDef *huart) {
    Usart_t *self = usart_find(huart);

    if (self == NULL) {
        return;
    }
    self->tx_busy = 0; /* 用户缓冲可以复用了 */
}

void Usart_onError(UART_HandleTypeDef *huart) {
    Usart_t *self = usart_find(huart);

    if (self == NULL) {
        return;
    }
    self->error_count++;
    self->rx_dropped++; /* 当前半包作废 */
    self->rx_armed = 0u;
    if (HAL_UART_AbortReceive(huart) != HAL_OK) {
        self->abort_fail++;
    }
    huart->ErrorCode = HAL_UART_ERROR_NONE; /* 溢出之后不清除，下一次 DMA 起不来 */
    (void)usart_arm(self);
}

void Usart_service(Usart_t *self) {
    if (self == NULL || self->huart == NULL) {
        return;
    }
    if (self->rx_armed == 0u) { /* 上一次 arm 失败，任务里补一次 */
        (void)usart_arm(self);
    }
}

#endif
