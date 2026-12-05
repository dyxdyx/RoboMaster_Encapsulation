/*
 * bsp_usart.c —— rmbsp 通用 USART 单帧接收机制库
 *
 * 与 bsp_uart.c 的区别：这里是最简单的"一帧一停"模式 ——
 *   IDLE 中断表示一帧结束 → 用 DMA 剩余计数算出帧长 → 回调 → 从缓冲头重新收。
 * 没有乒乓双缓冲，发送也是一次一帧的阻塞式 DMA/IT（忙时返回 HAL_BUSY）。
 * 适合帧长固定、帧率不高的设备；本工程 USART10（CH040 陀螺仪，164 字节定长帧）走这里。
 *
 * 中断约定：Usart_onIdle 必须在 USARTx_IRQHandler 里、HAL_UART_IRQHandler 之前
 * 调用（bsp.h 有样例）；错误恢复和发送完成仍走 HAL 回调转接（见 Bsp/bsp_usart.c）。
 */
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

/* 把 RDR/FIFO 里残留的字节读掉。溢出后不排空，下一帧会从半截开始。 */
static void usart_drain_rx(UART_HandleTypeDef *huart) {
    uint32_t guard = 64u; /* FIFO 异常时防止死循环 */

    while (guard-- > 0u && __HAL_UART_GET_FLAG(huart, UART_FLAG_RXNE) != RESET) {
        (void)READ_REG(huart->Instance->RDR);
    }
}

/*
 * 把 HAL/DMA 状态强制拉回 READY。
 * AbortReceive 在多数情况下够用，但它不保证一定把状态机复位干净；
 * 中断、任务、HAL 错误处理都可能留下中间态，所以这里再兜一层硬复位。
 */
static void usart_force_ready(UART_HandleTypeDef *huart) {
    huart->RxState = HAL_UART_STATE_READY;
    huart->ErrorCode = HAL_UART_ERROR_NONE;
    if (huart->hdmarx != NULL) {
        huart->hdmarx->State = HAL_DMA_STATE_READY;
        huart->hdmarx->ErrorCode = HAL_DMA_ERROR_NONE;
        huart->hdmarx->Lock = HAL_UNLOCKED;
    }
}

/*
 * 空闲中断加上从缓冲头开始的 DMA 接收。
 *
 * 这里刻意"不信任状态是干净的" —— 这是本库最重要的一条健壮性约定：
 *   1) 状态不是 READY 就先 Abort，让 HAL 自己把状态机拉回去；
 *   2) 启动仍失败就物理复位状态、重试一次；
 *   3) 两次都失败才放弃，并且"关掉 IDLE 中断"。
 * 第 3 条是关键：DMA 没在跑时如果 IDLE 中断还开着，每一帧都会用冻结的
 * DMA 计数算出一个假长度，把上层拖进"永远收到半帧"的垃圾循环，且永不报错。
 * 失败次数记在 arm_fail_cnt，正常应恒为 0。
 */
static int usart_arm(Usart_t *self) {
    UART_HandleTypeDef *huart = self->huart;

    if (huart->RxState != HAL_UART_STATE_READY) {
        (void)HAL_UART_AbortReceive(huart);
    }

    if (HAL_UART_Receive_DMA(huart, self->rx_buf, self->rx_size) != HAL_OK) {
        (void)HAL_UART_AbortReceive(huart);
        usart_force_ready(huart);
        if (HAL_UART_Receive_DMA(huart, self->rx_buf, self->rx_size) != HAL_OK) {
            self->arm_fail_cnt++;
            __HAL_UART_DISABLE_IT(huart, UART_IT_IDLE); /* 别再制造假空闲中断 */
            return -1;
        }
    }

    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE); /* 线路空闲表示这一帧结束 */
    __HAL_DMA_DISABLE_IT(huart->hdmarx, DMA_IT_HT); /* 半传输不代表一帧 */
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
    self->rx = rx;
    self->context = context;
    self->rx_cnt = 0;
    self->arm_fail_cnt = 0;
    self->err_cnt = 0;
    self->drop_cnt = 0;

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
        self->drop_cnt++; /* 计数比缓冲还大，说明 DMA 没在跑，本帧作废 */
    } else {
        len = (uint16_t)(self->rx_size - remain); /* 本帧实际长度 */
    }

    (void)HAL_UART_AbortReceive(huart); /* 停 DMA。先读完计数再停，否则长度不准 */
    usart_drain_rx(huart); /* 排空残留，避免下一帧从半截开始 */
    if (len > 0 && self->rx != NULL) {
        self->rx_cnt++;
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
    self->err_cnt++;
    (void)HAL_UART_AbortReceive(huart);
    __HAL_UART_CLEAR_PEFLAG(huart); /* 清 FE/NE/ORE/PE 标志，否则会反复进错误中断 */
    usart_drain_rx(huart); /* 排空溢出残留，否则下一次启动立即再溢出 */
    huart->ErrorCode = HAL_UART_ERROR_NONE;
    (void)usart_arm(self); /* 错误之后必须立刻重新拉起接收，否则永久停摆 */
}

int Usart_rearm(UART_HandleTypeDef *huart) {
    Usart_t *self = usart_find(huart);

    if (self == NULL) {
        return -1;
    }
    (void)HAL_UART_AbortReceive(huart);
    usart_drain_rx(huart);
    huart->ErrorCode = HAL_UART_ERROR_NONE;
    return usart_arm(self);
}

#endif
