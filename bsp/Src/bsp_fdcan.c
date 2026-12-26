#include "bsp_fdcan.h"

#if defined(HAL_FDCAN_MODULE_ENABLED)

#include <string.h>

static BspFdcan_t *s_buses[BSP_FDCAN_MAX_BUS]; /* 已登记的 FDCAN 对象 */

/* 把这一路放进登记表。同一对象或同一句柄重复 init 时覆盖旧槽。 */
static int fdcan_register(BspFdcan_t *self) {
    int free_slot = -1;

    for (int i = 0; i < BSP_FDCAN_MAX_BUS; i++) {
        if (s_buses[i] == self) { /* 已经登记过这个对象 */
            return 0;
        }
        if (s_buses[i] != NULL && s_buses[i]->hfdcan == self->hfdcan) { /* 同一 HAL 句柄换了新对象 */
            s_buses[i] = self;
            return 0;
        }
        if (s_buses[i] == NULL && free_slot < 0) { /* 记下第一个空槽 */
            free_slot = i;
        }
    }
    if (free_slot < 0) { /* 三路都占满了 */
        return -1;
    }
    s_buses[free_slot] = self;
    return 0;
}

/* 中断里只有句柄，用它找回 BspFdcan_t。 */
static BspFdcan_t *fdcan_find(FDCAN_HandleTypeDef *hfdcan) {
    for (int i = 0; i < BSP_FDCAN_MAX_BUS; i++) {
        if (s_buses[i] != NULL && s_buses[i]->hfdcan == hfdcan) {
            return s_buses[i];
        }
    }
    return NULL;
}

/* 字节数换成 HAL 的 DLC 宏。经典帧只用 0 到 8。 */
static uint32_t fdcan_dlc(uint8_t len) {
    switch (len) {
    case 0: return FDCAN_DLC_BYTES_0;
    case 1: return FDCAN_DLC_BYTES_1;
    case 2: return FDCAN_DLC_BYTES_2;
    case 3: return FDCAN_DLC_BYTES_3;
    case 4: return FDCAN_DLC_BYTES_4;
    case 5: return FDCAN_DLC_BYTES_5;
    case 6: return FDCAN_DLC_BYTES_6;
    case 7: return FDCAN_DLC_BYTES_7;
    default: return FDCAN_DLC_BYTES_8; /* 大于 8 也按 8 字节发 */
    }
}

/* DLC 宏换回字节数。不是 0 到 8 的编码返回 0xFF，调用处会丢掉。 */
static uint8_t fdcan_len(uint32_t dlc) {
    switch (dlc) {
    case FDCAN_DLC_BYTES_0: return 0;
    case FDCAN_DLC_BYTES_1: return 1;
    case FDCAN_DLC_BYTES_2: return 2;
    case FDCAN_DLC_BYTES_3: return 3;
    case FDCAN_DLC_BYTES_4: return 4;
    case FDCAN_DLC_BYTES_5: return 5;
    case FDCAN_DLC_BYTES_6: return 6;
    case FDCAN_DLC_BYTES_7: return 7;
    case FDCAN_DLC_BYTES_8: return 8;
    default: return 0xFF;
    }
}

/* 按订阅表把一帧交给匹配的回调。 */
static void fdcan_dispatch(BspFdcan_t *self, const BspFdcanMsg_t *msg) {
    for (int i = 0; i < BSP_FDCAN_MAX_SUBS; i++) {
        BspFdcanSub_t *sub = &self->subs[i];
        if (!sub->active || sub->callback == NULL) { /* 空槽跳过 */
            continue;
        }
        if ((msg->id & sub->mask) == (sub->id & sub->mask)) { /* 掩码后的 ID 相等 */
            sub->callback(msg, sub->context);
        }
    }
}

int BspFdcan_init(BspFdcan_t *self, FDCAN_HandleTypeDef *hfdcan) {
    if (self == NULL || hfdcan == NULL) {
        return -1;
    }
    if (hfdcan->Init.RxFifo0ElmtsNbr == 0U && hfdcan->Init.RxFifo1ElmtsNbr == 0U) { /* CubeMX 没配接收 FIFO */
        return -1;
    }

    memset(self, 0, sizeof(*self)); /* 清订阅表和过滤器计数 */
    self->hfdcan = hfdcan; /* 记住句柄 */
    if (hfdcan->Init.RxFifo0ElmtsNbr > 0U) { /* FIFO0 有元素就用 FIFO0。云台工程的 FDCAN1 走这里 */
        self->rx_location = FDCAN_RX_FIFO0; /* 读接收消息时的 FIFO 编号 */
        self->filter_to_fifo = FDCAN_FILTER_TO_RXFIFO0; /* 过滤器命中后送进 FIFO0 */
        self->accept_nonmatch = FDCAN_ACCEPT_IN_RX_FIFO0; /* 全收时不匹配的标准帧也进 FIFO0 */
        self->rx_it = FDCAN_IT_RX_FIFO0_NEW_MESSAGE; /* 打开 FIFO0 新消息中断 */
    } else { /* 只有 FIFO1。云台工程的 FDCAN2、FDCAN3 走这里 */
        self->rx_location = FDCAN_RX_FIFO1;
        self->filter_to_fifo = FDCAN_FILTER_TO_RXFIFO1;
        self->accept_nonmatch = FDCAN_ACCEPT_IN_RX_FIFO1;
        self->rx_it = FDCAN_IT_RX_FIFO1_NEW_MESSAGE;
    }
    return fdcan_register(self);
}

int BspFdcan_addStdFilter(BspFdcan_t *self, uint32_t std_id, uint32_t mask) {
    FDCAN_FilterTypeDef filter = {0}; /* RxBufferIndex、IsCalibrationMsg 保持 0，普通消息 */

    if (self == NULL || self->hfdcan == NULL) {
        return -1;
    }
    if (self->next_filter >= self->hfdcan->Init.StdFiltersNbr) { /* 超过 CubeMX 里的标准过滤器个数 */
        return -1;
    }

    filter.IdType = FDCAN_STANDARD_ID; /* 只滤 11 位标准 ID */
    filter.FilterIndex = self->next_filter; /* 用下一个空下标 */
    filter.FilterType = FDCAN_FILTER_MASK; /* ID1 是比较值，ID2 是掩码 */
    filter.FilterConfig = self->filter_to_fifo; /* 命中后送进 init 选定的 FIFO */
    filter.FilterID1 = std_id & 0x7FFu; /* 11 位比较值 */
    filter.FilterID2 = mask & 0x7FFu; /* 掩码为 0 时这一条等于全收 */

    if (HAL_FDCAN_ConfigFilter(self->hfdcan, &filter) != HAL_OK) {
        return -1;
    }

    self->next_filter++; /* 下次用下一个下标 */
    self->filter_count++;
    return 0;
}

int BspFdcan_start(BspFdcan_t *self) {
    uint32_t non_matching_std; /* 没有命中任何过滤器的标准帧怎么处理 */

    if (self == NULL || self->hfdcan == NULL) {
        return -1;
    }

    non_matching_std = (self->filter_count == 0) ? self->accept_nonmatch : FDCAN_REJECT; /* 没加过滤器就全收，加过就丢掉不匹配的 */
    if (HAL_FDCAN_ConfigGlobalFilter(self->hfdcan, non_matching_std, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) { /* 扩展帧和远程帧都丢掉 */
        return -1;
    }
    if (HAL_FDCAN_Start(self->hfdcan) != HAL_OK) { /* 离开初始化，开始收发 */
        return -1;
    }
    if (HAL_FDCAN_ActivateNotification(self->hfdcan, self->rx_it, 0) != HAL_OK) { /* 打开对应 FIFO 的新消息中断，不用发送缓冲中断 */
        return -1;
    }
    self->running = 1u;
    return 0;
}

int BspFdcan_subscribe(BspFdcan_t *self, uint32_t std_id, uint32_t mask, void *context, BspFdcanRxFn callback) {
    if (self == NULL || callback == NULL) {
        return -1;
    }

    for (int i = 0; i < BSP_FDCAN_MAX_SUBS; i++) {
        if (!self->subs[i].active) { /* 找一个空槽 */
            self->subs[i].id = std_id;
            self->subs[i].mask = mask;
            self->subs[i].callback = callback;
            self->subs[i].context = context;
            self->subs[i].active = 1;
            return 0;
        }
    }
    return -1;
}

int BspFdcan_sendStd(BspFdcan_t *self, uint32_t std_id, const uint8_t *data, uint8_t len) {
    FDCAN_TxHeaderTypeDef header = {0};

    if (self == NULL || self->hfdcan == NULL || data == NULL) {
        return -1;
    }
    if (len > 8) { /* 经典 CAN 最多 8 字节 */
        len = 8;
    }

    header.Identifier = std_id & 0x7FFu; /* 11 位标准 ID */
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME; /* 数据帧 */
    header.DataLength = fdcan_dlc(len); /* 换成 HAL 的 DLC 宏 */
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE; /* 节点处于错误主动 */
    header.BitRateSwitch = FDCAN_BRS_OFF; /* 不切换数据段波特率 */
    header.FDFormat = FDCAN_CLASSIC_CAN; /* 经典帧，才能和 F4、大疆电机互通 */
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS; /* 不写发送事件 FIFO */
    header.MessageMarker = 0; /* 不用消息标记 */

    return Bsp_fromHal(HAL_FDCAN_AddMessageToTxFifoQ(self->hfdcan, &header, (uint8_t *)data)); /* 放进发送 FIFO */
}

int BspFdcan_recover(BspFdcan_t *self) {
    if (self == NULL || self->hfdcan == NULL) {
        return -1;
    }

    (void)HAL_FDCAN_Stop(self->hfdcan); /* 先停在初始化状态，清掉 Bus-Off */
    if (HAL_FDCAN_Start(self->hfdcan) != HAL_OK) {
        self->recover_fail++;
        self->recover_needed = 1u;
        return -1;
    }
    if (HAL_FDCAN_ActivateNotification(self->hfdcan, self->rx_it, 0) != HAL_OK) {
        self->recover_fail++;
        self->recover_needed = 1u;
        return -1;
    }
    self->recover_needed = 0u;
    self->running = 1u;
    self->recover_count++;
    return 0;
}

void BspFdcan_service(BspFdcan_t *self) {
    FDCAN_ProtocolStatusTypeDef status;

    if (self == NULL || self->hfdcan == NULL) {
        return;
    }
    if (self->recover_wait > 0u) {
        self->recover_wait--;
        return;
    }
    if (HAL_FDCAN_GetProtocolStatus(self->hfdcan, &status) == HAL_OK) {
        if (status.BusOff != 0u && self->recover_needed == 0u) {
            self->recover_needed = 1u;
            self->busoff_count++;
        }
    }
    if (self->recover_needed != 0u) {
        if (BspFdcan_recover(self) != 0) {
            self->recover_wait = 100u;
        }
    }
}

uint32_t BspFdcan_error(const BspFdcan_t *self) {
    if (self == NULL || self->hfdcan == NULL) {
        return 0xFFFFFFFFu;
    }
    return HAL_FDCAN_GetError(self->hfdcan); /* 累积错误，不是这一次发送的结果 */
}

/* 读空指定 FIFO，只把经典标准数据帧交给订阅表。 */
static void fdcan_on_rx(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_location) {
    BspFdcan_t *self = fdcan_find(hfdcan);

    if (self == NULL || self->rx_location != rx_location) { /* 不是这一路使用的 FIFO 就忽略 */
        return;
    }

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, rx_location) > 0U) { /* 队列里还有帧 */
        FDCAN_RxHeaderTypeDef header;
        BspFdcanMsg_t msg;
        uint8_t len;

        memset(&msg, 0, sizeof(msg));
        if (HAL_FDCAN_GetRxMessage(hfdcan, rx_location, &header, msg.data) != HAL_OK) { /* 读出一帧到 msg.data */
            break;
        }
        if (header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME) { /* 扩展帧或远程帧丢掉 */
            continue;
        }

        len = fdcan_len(header.DataLength); /* DLC 宏换回字节数 */
        if (len > 8) { /* CAN FD 长帧丢掉 */
            continue;
        }

        msg.id = header.Identifier;
        msg.len = len;
        fdcan_dispatch(self, &msg); /* 按订阅分发 */
    }
}

void BspFdcan_onRxFifo0(FDCAN_HandleTypeDef *hfdcan) {
    fdcan_on_rx(hfdcan, FDCAN_RX_FIFO0); /* 云台工程的 FDCAN1 走这里 */
}

void BspFdcan_onRxFifo1(FDCAN_HandleTypeDef *hfdcan) {
    fdcan_on_rx(hfdcan, FDCAN_RX_FIFO1); /* 云台工程的 FDCAN2、FDCAN3 走这里 */
}

#endif
