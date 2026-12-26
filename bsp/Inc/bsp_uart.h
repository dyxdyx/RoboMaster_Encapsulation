#ifndef BSP_UART_H
#define BSP_UART_H

#include "bsp_port.h"

#if defined(HAL_UART_MODULE_ENABLED)

#define BSP_UART_MAX 6          /* 同时登记的串口个数。 */
#define BSP_UART_DMA_CHUNK 128  /* 每次 DMA 发送从环形缓冲里搬出的最大字节数。 */

/*
 * 收到一包时调用。data 指向刚收完的那一半缓冲。
 * 函数返回后这块缓冲会交给下一次 DMA，要留下就在回调里拷走。
 * 回调在中断里，不要在里面打印或做长时间计算。
 */
typedef void (*BspUartRxFn)(const uint8_t *data, uint16_t len, void *context);

typedef struct {
    UART_HandleTypeDef *huart;   /* CubeMX 的句柄，例如 &huart1。 */
    uint8_t *rx_buf[2];          /* 乒乓的两半。init 从你提供的数组里切开。 */
    uint16_t rx_half;            /* 每一半的长度，也就是单帧最大字节数。 */
    uint8_t rx_index;            /* 当前 DMA 正在写入的那一半，0 或 1。 */
    volatile uint8_t rx_armed;   /* 1 表示当前这一半的 DMA 接收已经启动。 */
    uint32_t arm_fail;           /* 启动接收失败次数（含 RxState 非 READY 且 Abort 失败）。 */
    uint32_t abort_fail;         /* HAL_UART_AbortReceive 失败次数。 */
    uint32_t rx_dropped;         /* 因错误丢掉半包的次数。 */
    uint32_t error_count;        /* HAL UART 错误回调次数。 */
    uint8_t *tx_ring;            /* 发送环形缓冲。NULL 表示这路只收不发。 */
    uint16_t tx_ring_size;       /* 环形缓冲长度。实际能存的字节是 size - 1。 */
    volatile uint16_t tx_head;   /* 写入位置。send 推进它。 */
    volatile uint16_t tx_tail;   /* 已经交给 DMA 发出去的位置。发送完成回调推进它。 */
    volatile uint16_t tx_tail_next; /* 这一次 DMA 发完后 tail 要变成的位置。 */
    volatile uint8_t tx_busy;    /* 1 表示 DMA 正在发送 tx_dma。 */
    uint8_t tx_dma[BSP_UART_DMA_CHUNK] __attribute__((aligned(4))); /* DMA 要的连续内存，从环里拷到这里再发。 */
    BspUartRxFn rx_callback;     /* 收包回调。可以是 NULL，那样收到的数据会被丢掉。 */
    void *rx_context;            /* 原样传给 rx_callback。 */
} BspUart_t;

/*
 * 挂上 DMA 收发。不调用 HAL_UART_Init。
 * CubeMX 里这条 UART 的 RX、TX DMA 都选 Normal，并打开 UART 和对应 DMA 的中断。
 * rx_storage 被对半切开。单帧上限是 rx_capacity / 2。
 * 遥控器 18 字节，rx_capacity 给 64。裁判系统一帧可能超过 128，给 512。
 * tx_storage 传 NULL、tx_capacity 传 0 表示只收不发。
 * 返回 0 成功。没有 RX DMA、缓冲太小、或启动接收失败，返回 -1。
 */
int BspUart_init(BspUart_t *self, UART_HandleTypeDef *huart,
                 uint8_t *rx_storage, uint16_t rx_capacity,
                 uint8_t *tx_storage, uint16_t tx_capacity,
                 BspUartRxFn rx_callback, void *rx_context);

/*
 * 把数据放进发送环，并在当前没有 DMA 在发时启动下一次发送。
 * 返回放进环里的字节数，环满时会小于 len。
 * 没配发送缓冲，或 data 为空且 len 不为 0，返回 -1。len 为 0 时返回 0。
 */
int BspUart_send(BspUart_t *self, const uint8_t *data, uint16_t len);

/* 在 HAL_UARTEx_RxEventCallback 里调用。半传输事件忽略。空闲或收满后换另一半缓冲继续收。 */
void BspUart_onRxEvent(UART_HandleTypeDef *huart, uint16_t size);

/* 在 HAL_UART_TxCpltCallback 里调用。推进发送环，还有数据就继续 DMA。 */
void BspUart_onTxCplt(UART_HandleTypeDef *huart);

/* 在 HAL_UART_ErrorCallback 里调用。丢掉半包，重新启动接收。 */
void BspUart_onError(UART_HandleTypeDef *huart);

/*
 * 周期任务里调用：如果上一次 arm 失败导致接收停摆，重试启动接收。
 * 正常情况下 rx_armed 为 1，这个函数什么都不做。不要和中断回调抢着启动接收。
 */
void BspUart_service(BspUart_t *self);

#endif /* HAL_UART_MODULE_ENABLED */

#endif
