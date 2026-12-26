#include "bsp_uart.h"

#if defined(HAL_UART_MODULE_ENABLED)

static BspUart_t *s_uarts[BSP_UART_MAX]; /* 已登记的串口，中断里靠 huart 找回 */

static int uart_register(BspUart_t *self) {
    int free_slot = -1;

    for (int i = 0; i < BSP_UART_MAX; i++) {
        if (s_uarts[i] == self) { /* 这个对象已经登记 */
            return 0;
        }
        if (s_uarts[i] != NULL && s_uarts[i]->huart == self->huart) { /* 同一串口句柄换了新对象 */
            s_uarts[i] = self;
            return 0;
        }
        if (s_uarts[i] == NULL && free_slot < 0) {
            free_slot = i;
        }
    }
    if (free_slot < 0) {
        return -1;
    }
    s_uarts[free_slot] = self;
    return 0;
}

static BspUart_t *uart_find(UART_HandleTypeDef *huart) {
    for (int i = 0; i < BSP_UART_MAX; i++) {
        if (s_uarts[i] != NULL && s_uarts[i]->huart == huart) {
            return s_uarts[i];
        }
    }
    return NULL;
}

/* 环形缓冲里还没发出去的字节数。head 追上 tail 表示绕回了一圈。 */
static uint16_t ring_used(uint16_t head, uint16_t tail, uint16_t size) {
    if (head >= tail) {
        return (uint16_t)(head - tail);
    }
    return (uint16_t)(size - tail + head);
}

/* 还能写入的字节数。留一个空位区分“满”和“空”。 */
static uint16_t ring_free(uint16_t head, uint16_t tail, uint16_t size) {
    return (uint16_t)(size - 1u - ring_used(head, tail, size));
}

/* 在当前这半缓冲上重新启动 DMA。半传输中断关掉，回调只表示空闲或这一半收满。 */
static int uart_arm_rx(BspUart_t *self) {
    HAL_StatusTypeDef status;

    if (self == NULL || self->huart == NULL) {
        return -1;
    }
    if (self->huart->RxState != HAL_UART_STATE_READY) { /* 接收停在半截：先停掉，再重新武装 */
        if (HAL_UART_AbortReceive(self->huart) != HAL_OK) {
            self->abort_fail++;
            self->arm_fail++;
            self->rx_armed = 0u;
            return -1;
        }
        self->huart->ErrorCode = HAL_UART_ERROR_NONE;
    }

    status = HAL_UARTEx_ReceiveToIdle_DMA(self->huart, self->rx_buf[self->rx_index], self->rx_half); /* 收到空闲或收满 self->rx_half 就回调 */
    if (status != HAL_OK) {
        self->arm_fail++;
        self->rx_armed = 0u;
        return -1;
    }

    __HAL_DMA_DISABLE_IT(self->huart->hdmarx, DMA_IT_HT); /* 关掉半传输，避免一包被切成两段 */
    self->rx_armed = 1u;
    return 0;
}

/* 调用前必须已经关中断。从环里拷一段连续字节到 tx_dma，再交给 DMA。 */
static void uart_kick_locked(BspUart_t *self) {
    uint16_t tail;
    uint16_t count = 0;

    if (self->tx_ring == NULL || self->tx_busy || self->huart->hdmatx == NULL) { /* 只收不发、DMA 正忙、或没配发送 DMA */
        return;
    }
    if (self->tx_tail == self->tx_head) { /* 环是空的 */
        return;
    }

    tail = self->tx_tail; /* 从上次发完的位置继续 */
    while (tail != self->tx_head && count < BSP_UART_DMA_CHUNK) { /* 最多搬 128 字节，遇到环的折返就停 */
        self->tx_dma[count] = self->tx_ring[tail]; /* DMA 需要一段连续内存 */
        tail = (uint16_t)((tail + 1u) % self->tx_ring_size); /* 读指针在环里前进 */
        count++;
    }

    self->tx_tail_next = tail; /* 这包 DMA 完成后，tail 才真正前进到这里 */
    self->tx_busy = 1; /* 标记 DMA 占用，避免两路同时启动 */
    if (HAL_UART_Transmit_DMA(self->huart, self->tx_dma, count) != HAL_OK) { /* 启动失败就清除忙标志，数据仍留在环里 */
        self->tx_busy = 0;
    }
}

int BspUart_init(BspUart_t *self, UART_HandleTypeDef *huart,
                 uint8_t *rx_storage, uint16_t rx_capacity,
                 uint8_t *tx_storage, uint16_t tx_capacity,
                 BspUartRxFn rx_callback, void *rx_context) {
    if (self == NULL || huart == NULL || huart->hdmarx == NULL || rx_storage == NULL || rx_capacity < 2u) { /* 接收 DMA 和缓冲是必须的 */
        return -1;
    }
    if (tx_storage != NULL && (tx_capacity < 2u || huart->hdmatx == NULL)) { /* 要发送就必须有发送 DMA，环至少 2 字节 */
        return -1;
    }

    self->huart = huart;
    self->rx_half = (uint16_t)(rx_capacity / 2u); /* 数组对半，每一半是一帧的上限 */
    self->rx_buf[0] = rx_storage; /* 前一半 */
    self->rx_buf[1] = rx_storage + self->rx_half; /* 后一半 */
    self->rx_index = 0; /* DMA 先写前一半 */
    self->rx_armed = 0u;
    self->arm_fail = 0u;
    self->abort_fail = 0u;
    self->rx_dropped = 0u;
    self->error_count = 0u;
    self->tx_ring = tx_storage; /* NULL 表示只收不发 */
    self->tx_ring_size = tx_storage == NULL ? 0u : tx_capacity;
    self->tx_head = 0; /* 写入位置 */
    self->tx_tail = 0; /* 已发送位置 */
    self->tx_tail_next = 0;
    self->tx_busy = 0;
    self->rx_callback = rx_callback;
    self->rx_context = rx_context;

    if (uart_register(self) != 0) { /* 登记表满了 */
        return -1;
    }
    return uart_arm_rx(self); /* 立刻开始收 */
}

int BspUart_send(BspUart_t *self, const uint8_t *data, uint16_t len) {
    uint32_t primask; /* 保存关中断前的 PRIMASK */
    uint16_t accepted = 0; /* 实际放进环里的字节数 */
    uint16_t space;
    uint16_t head;

    if (self == NULL || self->tx_ring == NULL) { /* 没配发送缓冲 */
        return -1;
    }
    if (len == 0) {
        return 0;
    }
    if (data == NULL) {
        return -1;
    }

    primask = Bsp_lock(); /* 发送环会被完成中断改 tail */
    space = ring_free(self->tx_head, self->tx_tail, self->tx_ring_size);
    if (len > space) { /* 环不够就只写能放下的部分 */
        len = space;
    }

    head = self->tx_head;
    while (accepted < len) { /* 逐字节写入，遇到末尾绕回 0 */
        self->tx_ring[head] = data[accepted];
        head = (uint16_t)((head + 1u) % self->tx_ring_size);
        accepted++;
    }
    self->tx_head = head; /* 写完再一次更新 head，中断里看到的是完整结果 */
    uart_kick_locked(self); /* 如果当前没有 DMA 在发，就启动 */
    Bsp_unlock(primask);
    return (int)accepted;
}

void BspUart_onRxEvent(UART_HandleTypeDef *huart, uint16_t size) {
    BspUart_t *self = uart_find(huart);
    uint8_t done; /* 刚收完的那一半 */

    if (self == NULL || HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT) { /* 半传输不是一包结束 */
        return;
    }

    done = self->rx_index; /* 记下刚写满或遇到空闲的那一半 */
    self->rx_armed = 0u;
    if (size > self->rx_half) { /* 长度不超过这一半缓冲 */
        size = self->rx_half;
    }
    self->rx_index ^= 1u; /* 下一次 DMA 写另一半 */
    (void)uart_arm_rx(self); /* 先重新武装，再把旧的一半交给用户；失败时任务里的 BspUart_service 会重试 */

    if (size > 0 && self->rx_callback != NULL) {
        self->rx_callback(self->rx_buf[done], size, self->rx_context); /* 回调返回后这一半会被下一次接收覆盖 */
    }
}

void BspUart_onTxCplt(UART_HandleTypeDef *huart) {
    BspUart_t *self = uart_find(huart);
    uint32_t primask;

    if (self == NULL) {
        return;
    }

    primask = Bsp_lock();
    self->tx_tail = self->tx_tail_next; /* 这包已经发完，读指针跟上 */
    self->tx_busy = 0; /* 允许启动下一次 DMA */
    uart_kick_locked(self); /* 环里还有数据就继续发 */
    Bsp_unlock(primask);
}

void BspUart_onError(UART_HandleTypeDef *huart) {
    BspUart_t *self = uart_find(huart);

    if (self == NULL) {
        return;
    }

    self->error_count++;
    self->rx_dropped++; /* 当前半包作废 */
    self->rx_armed = 0u;
    huart->ErrorCode = HAL_UART_ERROR_NONE; /* 清掉溢出、帧错误等标志，否则下一次启动可能失败 */
    if (huart->RxState != HAL_UART_STATE_READY) { /* 接收停在半截 */
        (void)HAL_UART_AbortReceive(huart); /* 停掉 DMA，把状态拉回 READY */
    }
    (void)uart_arm_rx(self); /* 用当前这一半重新开始收，半包丢掉 */
}

void BspUart_service(BspUart_t *self) {
    if (self == NULL || self->huart == NULL) {
        return;
    }
    if (self->rx_armed == 0u) { /* 上一次 arm 失败，任务里补一次 */
        (void)uart_arm_rx(self);
    }
}

#endif
