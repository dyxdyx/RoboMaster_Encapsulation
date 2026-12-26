#ifndef BSP_FDCAN_H
#define BSP_FDCAN_H

#include "bsp_port.h"

/*
 * H7 的 CAN 外设。F103/F407 用 bsp_can.h，不要把两个库接到同一颗芯片上。
 * CubeMX 先调用 MX_FDCANx_Init()。Frame Format 选 Classic，才能和大疆电机、F4 板子互通。
 * 每一路 FDCAN 有自己的标准过滤器，不和另一路共用 bank。
 * 过滤器个数是 CubeMX 里的 Std Filters Number。只全收、不加硬件过滤时可以填 0。
 */

#if defined(HAL_FDCAN_MODULE_ENABLED)

#define BSP_FDCAN_MAX_BUS 3   /* 同时登记的路数。H743 有 2 路，H723 有 3 路。 */
#define BSP_FDCAN_MAX_SUBS 16 /* 每一路软件订阅的上限。一台电机占一条。 */

/* 一帧经典标准数据帧。回调期间有效，返回后不要再保存这个指针。 */
typedef struct {
    uint32_t id;     /* 11 位标准 ID。 */
    uint8_t data[8]; /* 有效长度看 len。 */
    uint8_t len;     /* 0 到 8。CAN FD 更长的帧在这里丢掉。 */
} BspFdcanMsg_t;

/* 收到一帧时调用。context 是订阅时传进去的指针。运行在中断里。 */
typedef void (*BspFdcanRxFn)(const BspFdcanMsg_t *msg, void *context);

typedef struct {
    uint32_t id;           /* 要比对的 ID。 */
    uint32_t mask;         /* 0x7FF 精确匹配。0 表示这条订阅接收全部标准帧。 */
    BspFdcanRxFn callback; /* 匹配成功后调用。 */
    void *context;         /* 原样传给 callback。 */
    uint8_t active;        /* 1 表示这个槽已被占用。 */
} BspFdcanSub_t;

typedef struct {
    FDCAN_HandleTypeDef *hfdcan;          /* CubeMX 句柄，例如 &hfdcan1。本库不调用 HAL_FDCAN_Init。 */
    uint32_t rx_location;                 /* 实际使用的 FIFO：FDCAN_RX_FIFO0 或 FDCAN_RX_FIFO1。 */
    uint32_t filter_to_fifo;              /* 过滤器命中后送进哪一个 FIFO。 */
    uint32_t accept_nonmatch;             /* 没有过滤器时，标准帧送进哪一个 FIFO。 */
    uint32_t rx_it;                       /* 要打开的新消息中断。 */
    uint32_t next_filter;                 /* 下一个标准过滤器下标。 */
    uint32_t filter_count;                /* 已经装上的硬件过滤器个数。 */
    volatile uint8_t running;             /* 1 表示已经成功启动（或恢复）过。 */
    volatile uint8_t recover_needed;      /* 1 表示检测到 Bus-Off，等待恢复。 */
    uint32_t recover_wait;                /* 恢复失败后的退避计数（service 调用次数）。 */
    uint32_t busoff_count;                /* 检测到 Bus-Off 的次数。 */
    uint32_t recover_count;               /* 恢复成功次数。 */
    uint32_t recover_fail;                /* 恢复失败次数。 */
    BspFdcanSub_t subs[BSP_FDCAN_MAX_SUBS];
} BspFdcan_t;

/*
 * 登记这一路并清零订阅表。不启动外设。
 * 用哪一个 FIFO 由 CubeMX 的 RxFifo0ElmtsNbr / RxFifo1ElmtsNbr 决定。
 * 两个都配了时用 FIFO0。两个都是 0 返回 -1。
 * 云台工程 H7_sentry/gimbal：FDCAN1 是 FIFO0，FDCAN2 和 FDCAN3 是 FIFO1。
 * 成功返回 0。句柄为空或登记表满了也返回 -1。
 */
int BspFdcan_init(BspFdcan_t *self, FDCAN_HandleTypeDef *hfdcan);

/*
 * 在 start 之前追加一个标准帧掩码过滤器，送到 init 时选定的那个 FIFO。
 * 匹配公式和订阅相同：(收到的 ID & mask) == (std_id & mask)。mask 为 0 时这一条过滤等于全收。
 * 下标超过 CubeMX 里的 Std Filters Number 时返回 -1。
 */
int BspFdcan_addStdFilter(BspFdcan_t *self, uint32_t std_id, uint32_t mask);

/*
 * 配置不匹配帧的去向，然后启动，并打开 FIFO0 新消息中断。
 * 还没有 addStdFilter 时，不匹配的标准数据帧也进入 FIFO0。
 * 已经加过过滤器时，不匹配的标准帧丢掉。扩展帧和远程帧都丢掉。
 * 返回 0 成功。
 */
int BspFdcan_start(BspFdcan_t *self);

/*
 * 软件订阅。可以在 start 之前或之后调用。
 * 返回 0 成功，表满返回 -1。callback 不能是 NULL。回调在中断里执行。
 */
int BspFdcan_subscribe(BspFdcan_t *self, uint32_t std_id, uint32_t mask, void *context, BspFdcanRxFn callback);

/*
 * 发送一帧经典 CAN 标准数据帧，不是 CAN FD。len 大于 8 时截成 8。
 * 返回 0 成功，-1 失败。发送 FIFO 满了也是 -1。周期电流失败就等下一拍。
 */
int BspFdcan_sendStd(BspFdcan_t *self, uint32_t std_id, const uint8_t *data, uint8_t len);

/*
 * 周期任务里调用，检查 Bus-Off 并尝试恢复。
 * 检测到 Bus-Off 后先 Stop 再 Start，并重新打开接收中断。
 * 恢复失败会退避 100 次 service 调用再重试。运行在任务上下文，不要放在中断里。
 */
void BspFdcan_service(BspFdcan_t *self);

/*
 * 立即执行一次 Bus-Off 恢复（Stop -> Start -> ActivateNotification）。
 * 成功返回 0，失败返回 -1。失败后 recover_needed 保持为 1，交给 service 重试。
 */
int BspFdcan_recover(BspFdcan_t *self);

/* HAL 累积的错误标志，不是这一次发送单独的结果。 */
uint32_t BspFdcan_error(const BspFdcan_t *self);

/*
 * 在 HAL_FDCAN_RxFifo0Callback 里调用。只处理登记为 FIFO0 的那几路。
 */
void BspFdcan_onRxFifo0(FDCAN_HandleTypeDef *hfdcan);

/* 在 HAL_FDCAN_RxFifo1Callback 里调用。云台工程的 FDCAN2、FDCAN3 走这里。 */
void BspFdcan_onRxFifo1(FDCAN_HandleTypeDef *hfdcan);

#endif /* HAL_FDCAN_MODULE_ENABLED */

#endif
