#ifndef BSP_CAN_H
#define BSP_CAN_H

/*
 * F103/F407 的经典 CAN（bxCAN，句柄是 CAN_HandleTypeDef）。
 * H7 用另一套库：bsp_fdcan.h。不要在 H7 工程里调用这里的函数。
 */

#include "bsp_port.h"

#if defined(HAL_CAN_MODULE_ENABLED)

#define BSP_CAN_MAX_BUS 2    /* 同时登记的 CAN 路数。F407 就是 CAN1 和 CAN2。 */
#define BSP_CAN_MAX_SUBS 16  /* 每一路软件订阅的上限。一台电机占一条。 */

/* 一帧标准帧。回调期间有效，函数返回后不要再保存这个指针。 */
typedef struct {
    uint32_t id;       /* 11 位标准 ID。 */
    uint8_t data[8];   /* 数据。有效长度看 len，后面的字节是 0。 */
    uint8_t len;       /* 0 到 8。 */
} BspCanMsg_t;

/* 收到一帧时调用。context 是订阅时传进去的指针，一般是设备自己。 */
typedef void (*BspCanRxFn)(const BspCanMsg_t *msg, void *context);

/* 软件订阅的一条。硬件过滤器决定帧进不进中断，这条表决定进了中断交给谁。 */
typedef struct {
    uint32_t id;          /* 要比对的 ID。 */
    uint32_t mask;        /* 0x7FF 表示 11 位都必须相等。0 表示这条订阅接收全部标准帧。 */
    BspCanRxFn callback;  /* 匹配成功后调用。 */
    void *context;        /* 原样传给 callback。 */
    uint8_t active;       /* 1 表示这个槽已被占用。 */
} BspCanSub_t;

typedef struct {
    CAN_HandleTypeDef *hcan;                 /* CubeMX 的句柄，例如 &hcan1。本库不调用 HAL_CAN_Init。 */
    uint32_t slave_start;                    /* CAN1/CAN2 分界的 bank 号。F407 两路都填 14。 */
    uint32_t next_bank;                      /* 下一个要分配的 filter bank。 */
    uint32_t bank_end;                       /* bank 区间的右边界，不含这个数。CAN1 填 14，CAN2 填 28。 */
    uint32_t filter_count;                   /* 已经装上的硬件过滤器个数。0 时 start 会装一个全收。 */
    BspCanSub_t subs[BSP_CAN_MAX_SUBS];      /* 软件订阅表。 */
} BspCan_t;

/*
 * 登记这一路 CAN，并清零订阅表。此时还没启动外设。
 * F407：CAN1 用 (0, 14, 14)，CAN2 用 (14, 28, 14)。两路的 slave_start 必须相同。
 * F103 只有一路，用 (0, 14, 14)。
 * 返回 0 成功。self、hcan 为空，或 bank_start >= bank_end，或两路都已登记，返回 -1。
 */
int BspCan_init(BspCan_t *self, CAN_HandleTypeDef *hcan, uint32_t bank_start, uint32_t bank_end, uint32_t slave_start);

/*
 * 追加一个标准帧硬件过滤器，占用下一个 bank，不覆盖已经装上的。
 * std_id 是 11 位 ID，mask 是这 11 位里哪些必须相等。mask 为 0 时这一路 bank 接收全部标准数据帧。
 * 扩展帧和远程帧会被挡在 FIFO 外面。
 * 返回 0 成功。bank 用完或 HAL 配置失败返回 -1。
 */
int BspCan_addStdFilter(BspCan_t *self, uint32_t std_id, uint32_t mask);

/*
 * 启动 CAN 并打开 FIFO0 接收中断。
 * 还没有调用 addStdFilter 时，这里会先装一个“全部标准数据帧”的过滤器。
 * 返回 0 成功，启动或开中断失败返回 -1。
 */
int BspCan_start(BspCan_t *self);

/*
 * 软件订阅。掩码 0x7FF 只收这一个标准 ID，掩码 0 收全部。
 * 匹配公式是 (报文 ID & mask) == (std_id & mask)。
 * context 会在回调里原样传回。callback 不能是 NULL。
 * 返回 0 成功。订阅表满了返回 -1。
 * 在 start 之前或之后调用都可以。回调运行在中断里。
 */
int BspCan_subscribe(BspCan_t *self, uint32_t std_id, uint32_t mask, void *context, BspCanRxFn callback);

/*
 * 发送一帧标准数据帧。len 大于 8 时截成 8。
 * 返回 0 成功，-1 失败。邮箱满和 CAN 还没启动都是 -1。
 * 周期电流发送失败就等下一拍用新值再发，不要把这一帧放进队列。
 */
int BspCan_sendStd(BspCan_t *self, uint32_t std_id, const uint8_t *data, uint8_t len);

/* 返回 HAL 累积的错误标志，例如总线关闭、邮箱参数错误。不是单次发送的结果。 */
uint32_t BspCan_error(const BspCan_t *self);

/*
 * 在 HAL_CAN_RxFifo0MsgPendingCallback 里调用。
 * 按 hcan 找到 init 时登记的那一路，把 FIFO0 里已经到达的帧读完，再按订阅表分发。
 * 扩展帧丢掉。
 */
void BspCan_onRxFifo0(CAN_HandleTypeDef *hcan);

#endif /* HAL_CAN_MODULE_ENABLED */

#endif
