/*
 * bsp_uart.c —— rmbsp 通用 UART 收发机制库（乒乓接收 + 环形发送）
 *
 * 【接收】HAL_UARTEx_ReceiveToIdle_DMA + 双缓冲乒乓
 *   DMA 交替写两半缓冲；收到 IDLE（一帧结束）或写满一半时进回调。
 *   先重新武装另一半继续收，再把刚收完的一半交给用户 —— 解析期间不丢新数据。
 *
 * 【发送】环形缓冲 + DMA 分包续发
 *   BspUart_send 把数据拷进环立即返回（不阻塞）；TxCplt 回调里自动续发下一包，
 *   最多 128 字节一包（BSP_UART_DMA_CHUNK），直到环空。
 *   适合 UI 图传这种连续长数据流。
 *
 * 【中断归属】本库不定义 HAL 回调，工程必须转接（见 Bsp/bsp_usart.c）：
 *   HAL_UARTEx_RxEventCallback → BspUart_onRxEvent（半传输事件被忽略）
 *   HAL_UART_TxCpltCallback    → BspUart_onTxCplt
 *   HAL_UART_ErrorCallback     → BspUart_onError
 *
 * 【硬件前提（CubeMX 配置）】RX DMA 必须是 Normal 模式 —— CIRCULAR 模式下 HAL
 * 收满后不停 DMA、RxState 不回 READY，乒乓换向会错位；单帧上限 = 接收缓冲一半。
 * 本工程 USART3（裁判系统 RX + UI 图传 TX）走这里。
 */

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

/* 把 RDR/FIFO 里残留的字节读掉。溢出后不排空，下一包会从半截开始。 */
static void uart_drain_rx(UART_HandleTypeDef *huart) {
    uint32_t guard = 64u; /* FIFO 异常时防止死循环 */

    while (guard-- > 0u && __HAL_UART_GET_FLAG(huart, UART_FLAG_RXNE) != RESET) {
        (void)READ_REG(huart->Instance->RDR);
    }
}

/* 把 HAL/DMA 状态强制拉回 READY。AbortReceive 不保证一定复位干净，这里兜底。 */
static void uart_force_ready(UART_HandleTypeDef *huart) {
    huart->RxState = HAL_UART_STATE_READY;
    huart->ErrorCode = HAL_UART_ERROR_NONE;
    if (huart->hdmarx != NULL) {
        huart->hdmarx->State = HAL_DMA_STATE_READY;
        huart->hdmarx->ErrorCode = HAL_DMA_ERROR_NONE;
        huart->hdmarx->Lock = HAL_UNLOCKED;
    }
}

/*
 * 在当前这半缓冲上重新启动 DMA。半传输中断关掉，回调只表示空闲或这一半收满。
 *
 * 健壮性约定（与 bsp_usart.c 一致）：不信任"上一次接收已经结束"。
 * 旧版在这里 `if (RxState != READY) return 0;` —— 失败了却上报成功，
 * caller 以为已经武装好，实际上 DMA 根本没跑，然后靠 IDLE/半传输永远等不到，
 * 整条链路静默死掉。现在改为：先 Abort 拉回状态，失败再硬复位重试一次，
 * 仍失败才计 arm_fail_cnt 并返回 -1。
 */
static int uart_arm_rx(BspUart_t *self) {
    UART_HandleTypeDef *huart = self->huart;
    HAL_StatusTypeDef status;

    if (huart->RxState != HAL_UART_STATE_READY) { /* 上一次接收停在半截 */
        (void)HAL_UART_AbortReceive(huart);
    }

    status = HAL_UARTEx_ReceiveToIdle_DMA(huart, self->rx_buf[self->rx_index], self->rx_half); /* 收到空闲或收满 self->rx_half 就回调 */
    if (status != HAL_OK) { /* 兜底：硬复位后重试一次 */
        (void)HAL_UART_AbortReceive(huart);
        uart_force_ready(huart);
        status = HAL_UARTEx_ReceiveToIdle_DMA(huart, self->rx_buf[self->rx_index], self->rx_half);
        if (status != HAL_OK) {
            self->arm_fail_cnt++;
            return -1;
        }
    }

    __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT); /* 关掉半传输，避免一包被切成两段 */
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
    self->tx_ring = tx_storage; /* NULL 表示只收不发 */
    self->tx_ring_size = tx_storage == NULL ? 0u : tx_capacity;
    self->tx_head = 0; /* 写入位置 */
    self->tx_tail = 0; /* 已发送位置 */
    self->tx_tail_next = 0;
    self->tx_busy = 0;
    self->rx_callback = rx_callback;
    self->rx_context = rx_context;
    self->rx_cnt = 0;
    self->arm_fail_cnt = 0;
    self->err_cnt = 0;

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
    if (size > self->rx_half) { /* 长度不超过这一半缓冲 */
        size = self->rx_half;
    }
    self->rx_index ^= 1u; /* 下一次 DMA 写另一半 */
    (void)uart_arm_rx(self); /* 先重新武装，再把旧的一半交给用户 */

    if (size > 0 && self->rx_callback != NULL) {
        self->rx_cnt++;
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

    self->err_cnt++;
    huart->ErrorCode = HAL_UART_ERROR_NONE; /* 清掉溢出、帧错误等标志，否则下一次启动可能失败 */
    if (huart->RxState != HAL_UART_STATE_READY) { /* 接收停在半截 */
        (void)HAL_UART_AbortReceive(huart); /* 停掉 DMA，把状态拉回 READY */
    }
    __HAL_UART_CLEAR_PEFLAG(huart); /* 清 FE/NE/ORE/PE 标志，否则会反复进错误中断 */
    uart_drain_rx(huart); /* 排空溢出残留，否则下一次启动立即再溢出 */
    (void)uart_arm_rx(self); /* 用当前这一半重新开始收，半包丢掉 */
}

#endif
