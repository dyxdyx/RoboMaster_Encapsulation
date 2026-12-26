#ifndef BSP_USB_CDC_H
#define BSP_USB_CDC_H

#include "bsp_port.h"

#include <stdint.h>

/*
 * USB CDC 虚拟串口的薄传输层。
 *
 * 本库不包含 USB 中间件头文件，也不定义 CDC_Receive_FS / CDC_TransmitCplt 等回调。
 * 工程在 usbd_cdc_if.c 里做两件事：
 *   1. 提供发送回调：内部调用 CDC_Transmit_HS，把 USBD_OK/BUSY/FAIL 转成本库约定；
 *   2. 在接收回调里调用 BspUsbCdc_onRx，在发送完成回调里调用 BspUsbCdc_onTxCplt。
 *
 * 约定：0 成功，-2 忙，-1 其它失败。
 * 发送数据会先拷进对象内部缓冲再交给 USB 栈；上一帧没发完时返回 -2，不覆盖缓冲。
 * CDC 一帧最大 64 字节，本对象只负责一帧，分片由上层或 USB 中间件处理。
 */

#define BSP_USB_CDC_TX_MAX 64

/* 发送回调：data 指向对象内部缓冲，在发送完成前不能被改写。0 成功，-2 忙，-1 失败。 */
typedef int (*BspUsbCdcTxFn)(const uint8_t *data, uint16_t len, void *context);

/* 接收回调：在中断里调用，data 只在返回前有效。 */
typedef void (*BspUsbCdcRxFn)(const uint8_t *data, uint16_t len, void *context);

typedef struct {
    BspUsbCdcTxFn tx_fn;
    void *tx_context;
    BspUsbCdcRxFn rx_cb;
    void *rx_context;

    uint8_t tx_buf[BSP_USB_CDC_TX_MAX];
    volatile uint8_t tx_busy; /* 1 表示 tx_buf 正在被 USB 栈使用 */

    uint32_t tx_count;      /* 成功交给 USB 栈的次数 */
    uint32_t tx_fail;       /* 发送失败次数 */
    uint32_t tx_busy_count; /* 因为上一帧未完成而返回 -2 的次数 */
    uint32_t rx_count;      /* 收到的回调次数 */
} BspUsbCdc_t;

/* 初始化对象。tx_fn 为 NULL 时只能收不能发。 */
int BspUsbCdc_init(BspUsbCdc_t *self, BspUsbCdcTxFn tx_fn, void *tx_context);

/* 绑定接收回调。可以在 init 前后调用。 */
int BspUsbCdc_bindRx(BspUsbCdc_t *self, BspUsbCdcRxFn rx_cb, void *rx_context);

/* 发送一帧。len 为 0 返回 0；超过 BSP_USB_CDC_TX_MAX 返回 -1；上一帧未完成返回 -2。 */
int BspUsbCdc_send(BspUsbCdc_t *self, const uint8_t *data, uint16_t len);

/* 在 CDC 接收回调里调用。data 只在本函数返回前有效。 */
void BspUsbCdc_onRx(BspUsbCdc_t *self, const uint8_t *data, uint16_t len);

/* 在 CDC 发送完成回调里调用，清掉 tx_busy。 */
void BspUsbCdc_onTxCplt(BspUsbCdc_t *self);

/* 1 表示上一帧还在发送。 */
int BspUsbCdc_busy(const BspUsbCdc_t *self);

#endif
