//
// Created by mobius on 2026/11/26.
//

#ifndef BSP_USART_H
#define BSP_USART_H

#include "bsp_port.h"

/*
 * 一路 USART 一个对象。CubeMX 先完成 MX_USARTx_UART_Init，并配好 RX DMA。
 * 接收用空闲中断判断一帧结束，长度用 DMA 剩余计数算出来，然后从头再收。
 * 这一层只交出字节。遥控器、裁判系统、陀螺仪的解析放在设备层。
 * 库不定义 USARTx_IRQHandler。
 */

#if defined(HAL_UART_MODULE_ENABLED)

#define USART_MAX 8 /* 同时登记的路数 */

/* 一帧到了。data 指向 init 给的缓冲，回调返回后会被下一帧覆盖。运行在中断里。 */
typedef void (*UsartRxFn)(uint8_t *data, uint16_t len, void *context);

typedef struct {
    UART_HandleTypeDef *huart; /* CubeMX 句柄。USART1 也是 &huart1。 */
    uint8_t *rx_buf;           /* DMA 接收缓冲。 */
    uint16_t rx_size;          /* 缓冲长度，也是一帧允许的最大字节数。 */
    volatile uint8_t tx_busy;  /* 1 表示上一帧还在发送。 */
    UsartRxFn rx;              /* 空闲后调用。NULL 则这帧丢掉。 */
    void *context;             /* 原样传给 rx。 */

    /* ── 运行期计数（库内部维护，只读诊断用）──
     * 出问题时先看这四个数，能直接区分"没数据"和"没搬运"：
     *   rx_cnt        在涨、arm_fail_cnt=0  → 链路健康
     *   rx_cnt        不涨、arm_fail_cnt 不涨 → 线上没有数据（查硬件/对端）
     *   arm_fail_cnt  在涨                   → DMA 起不来（查时钟/DMA 配置/缓冲地址）
     *   err_cnt       在涨                   → 有溢出/帧错误，但库会自动恢复，不必处理 */
    volatile uint32_t rx_cnt;       /* 成功交给 rx 回调的帧数 */
    volatile uint32_t arm_fail_cnt; /* 启动 DMA 连续失败两次的次数，正常恒为 0 */
    volatile uint32_t err_cnt;      /* 进入 Usart_onError 的次数 */
    volatile uint32_t drop_cnt;     /* 长度异常被丢弃的帧数 */
} Usart_t;

/* 登记、打开空闲中断、启动 DMA。缓冲要能装下最长的一帧。返回 0 成功。 */
int Usart_init(Usart_t *self, UART_HandleTypeDef *huart, uint8_t *rx_buf, uint16_t rx_size);

/* 绑定这一路的接收函数。一个串口一个设备，后绑定的覆盖前一个。 */
int Usart_bind(Usart_t *self, void *context, UsartRxFn rx);

/*
 * 发送一帧。有 TX DMA 就走 DMA，否则走中断。data 要保持到发送完成。
 * 上一帧还没发完返回 HAL_BUSY。
 */
HAL_StatusTypeDef Usart_send(Usart_t *self, const uint8_t *data, uint16_t len);

/* 在 USARTx_IRQHandler 里、HAL_UART_IRQHandler 之前调用。 */
void Usart_onIdle(UART_HandleTypeDef *huart);

/* 在 HAL_UART_TxCpltCallback 里调用。 */
void Usart_onTxCplt(UART_HandleTypeDef *huart);

/* 在 HAL_UART_ErrorCallback 里调用。排空残留、复位状态、重新打开接收。 */
void Usart_onError(UART_HandleTypeDef *huart);

/*
 * 强制重新启动接收 —— 工程侧看门狗用。
 * 任何时候调用都能把接收拉回正常（内部会中止、排空、复位状态再启动），
 * 不依赖"当前状态是否干净"。返回 0 表示已重新打开。
 * 典型用法：主循环发现"很久没收到帧"时调用一次，做保底恢复。
 */
int Usart_rearm(UART_HandleTypeDef *huart);

#endif

#endif
