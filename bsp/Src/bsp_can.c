#include "bsp_can.h"

#if defined(HAL_CAN_MODULE_ENABLED)

#include <string.h>

static BspCan_t *s_buses[BSP_CAN_MAX_BUS]; /* 已登记的经典 CAN 对象，中断里靠句柄找回 */

/* 把这一路放进登记表。同一个对象或同一个句柄重复 init 时覆盖旧槽。 */
static int can_register(BspCan_t *self) {
    int free_slot = -1; /* 第一个空槽，-1 表示还没找到 */

    for (int i = 0; i < BSP_CAN_MAX_BUS; i++) { /* 扫完全部登记槽 */
        if (s_buses[i] == self) { /* 这个对象已经登记过 */
            return 0;
        }
        if (s_buses[i] != NULL && s_buses[i]->hcan == self->hcan) { /* 同一 HAL 句柄换了新对象 */
            s_buses[i] = self; /* 用新对象替换 */
            return 0;
        }
        if (s_buses[i] == NULL && free_slot < 0) { /* 记下第一个空位 */
            free_slot = i;
        }
    }
    if (free_slot < 0) { /* 表满了 */
        return -1;
    }
    s_buses[free_slot] = self; /* 放进空槽 */
    return 0;
}

/* 中断回调只带 HAL 句柄，用它找回对应的 BspCan_t。 */
static BspCan_t *can_find(CAN_HandleTypeDef *hcan) {
    for (int i = 0; i < BSP_CAN_MAX_BUS; i++) {
        if (s_buses[i] != NULL && s_buses[i]->hcan == hcan) { /* 句柄相等就是这一路 */
            return s_buses[i];
        }
    }
    return NULL; /* 这路还没 init */
}

int BspCan_init(BspCan_t *self, CAN_HandleTypeDef *hcan, uint32_t bank_start, uint32_t bank_end, uint32_t slave_start) {
    if (self == NULL || hcan == NULL || bank_start >= bank_end) { /* 对象、句柄或 bank 区间非法 */
        return -1;
    }

    memset(self, 0, sizeof(*self)); /* 清掉订阅表和过滤器计数 */
    self->hcan = hcan; /* 记住 CubeMX 的句柄 */
    self->slave_start = slave_start; /* CAN1/CAN2 的分界，两路必须填同一个值 */
    self->next_bank = bank_start; /* 下一个要占用的过滤器 bank */
    self->bank_end = bank_end; /* 这一路 bank 的右边界，不含这个数 */
    return can_register(self); /* 放进登记表，供中断查找 */
}

int BspCan_addStdFilter(BspCan_t *self, uint32_t std_id, uint32_t mask) {
    CAN_FilterTypeDef filter = {0}; /* 未写的字段保持 0 */

    if (self == NULL || self->hcan == NULL || self->next_bank >= self->bank_end) { /* 没有空 bank */
        return -1;
    }

    /*
     * 32 位掩码模式：标准 ID 放在 FilterIdHigh 的 [15:5]。
     * FilterIdLow 的 bit2 是 IDE，bit1 是 RTR。两个掩码都置 1，只要标准数据帧。
     * mask 为 0 时 11 位 ID 都不关心，这一 bank 收全部标准数据帧。
     */
    filter.FilterIdHigh = (std_id & 0x7FFu) << 5; /* 只留 11 位 ID，再挪到高半字 */
    filter.FilterIdLow = 0; /* IDE=0、RTR=0，即标准数据帧 */
    filter.FilterMaskIdHigh = (mask & 0x7FFu) << 5; /* ID 掩码，同样只留 11 位 */
    filter.FilterMaskIdLow = (1u << 2) | (1u << 1); /* 关心 IDE 和 RTR，挡住扩展帧和远程帧 */
    filter.FilterFIFOAssignment = CAN_RX_FIFO0; /* 命中的帧进 FIFO0 */
    filter.FilterBank = self->next_bank; /* 用当前空闲的那一个 bank */
    filter.FilterMode = CAN_FILTERMODE_IDMASK; /* 掩码模式，不是列表模式 */
    filter.FilterScale = CAN_FILTERSCALE_32BIT; /* 一个 bank 配成 32 位 */
    filter.FilterActivation = ENABLE; /* 立刻启用 */
    filter.SlaveStartFilterBank = self->slave_start; /* 告诉硬件从哪一号开始属于 CAN2 */

    if (HAL_CAN_ConfigFilter(self->hcan, &filter) != HAL_OK) { /* 硬件没接受这份配置 */
        return -1;
    }

    self->next_bank++; /* 下次用下一个 bank，不覆盖这一个 */
    self->filter_count++; /* 记下已经装了几个过滤器 */
    return 0;
}

int BspCan_start(BspCan_t *self) {
    if (self == NULL || self->hcan == NULL) {
        return -1;
    }
    if (self->filter_count == 0 && BspCan_addStdFilter(self, 0, 0) != 0) { /* 没加过过滤器就装一个全收标准帧的 */
        return -1;
    }
    if (HAL_CAN_Start(self->hcan) != HAL_OK) { /* 离开初始化模式，开始收发 */
        return -1;
    }
    if (HAL_CAN_ActivateNotification(self->hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) { /* FIFO0 有新帧就进中断 */
        return -1;
    }
    return 0;
}

int BspCan_subscribe(BspCan_t *self, uint32_t std_id, uint32_t mask, void *context, BspCanRxFn callback) {
    if (self == NULL || callback == NULL) { /* 没有对象或没有回调就不能订阅 */
        return -1;
    }

    for (int i = 0; i < BSP_CAN_MAX_SUBS; i++) { /* 找一个空的软件订阅槽 */
        if (!self->subs[i].active) {
            self->subs[i].id = std_id; /* 要比对的 ID */
            self->subs[i].mask = mask; /* 哪些位必须相等 */
            self->subs[i].callback = callback; /* 匹配后调用 */
            self->subs[i].context = context; /* 原样交回给回调，一般是设备自己 */
            self->subs[i].active = 1; /* 这个槽被占用 */
            return 0;
        }
    }
    return -1; /* 16 个槽都满了 */
}

int BspCan_sendStd(BspCan_t *self, uint32_t std_id, const uint8_t *data, uint8_t len) {
    CAN_TxHeaderTypeDef header = {0}; /* 发送头先清零 */
    uint32_t mailbox = 0; /* HAL 会把用到的邮箱号写回来，这里不用 */

    if (self == NULL || self->hcan == NULL || data == NULL) {
        return -1;
    }
    if (len > 8) { /* 经典 CAN 一帧最多 8 字节 */
        len = 8;
    }

    header.StdId = std_id & 0x7FFu; /* 只保留 11 位标准 ID */
    header.IDE = CAN_ID_STD; /* 标准帧，不是扩展帧 */
    header.RTR = CAN_RTR_DATA; /* 数据帧，不是远程帧 */
    header.DLC = len; /* 数据长度 */
    return Bsp_fromHal(HAL_CAN_AddTxMessage(self->hcan, &header, (uint8_t *)data, &mailbox)); /* 放进发送邮箱 */
}

uint32_t BspCan_error(const BspCan_t *self) {
    if (self == NULL || self->hcan == NULL) {
        return 0xFFFFFFFFu; /* 无效对象，返回一个明显的错误值 */
    }
    return HAL_CAN_GetError(self->hcan); /* 句柄上累积的错误标志，不是这一次发送的结果 */
}

void BspCan_onRxFifo0(CAN_HandleTypeDef *hcan) {
    BspCan_t *self = can_find(hcan); /* 由句柄找到这一路对象 */

    if (self == NULL) { /* 这路没登记 */
        return;
    }

    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0) { /* FIFO 里还有帧就继续读 */
        CAN_RxHeaderTypeDef header; /* HAL 的接收头 */
        BspCanMsg_t msg; /* 交给订阅回调的帧 */

        memset(&msg, 0, sizeof(msg)); /* 没收到的字节保持 0 */
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &header, msg.data) != HAL_OK) { /* 读出一帧 */
            break; /* 读失败就停止，避免死循环 */
        }
        if (header.IDE != CAN_ID_STD) { /* 扩展帧丢掉 */
            continue;
        }

        msg.id = header.StdId; /* 11 位标准 ID */
        msg.len = header.DLC > 8u ? 8u : (uint8_t)header.DLC; /* 长度限制在 8 以内 */

        for (int i = 0; i < BSP_CAN_MAX_SUBS; i++) { /* 和每一条订阅比对 */
            BspCanSub_t *sub = &self->subs[i];
            if (!sub->active || sub->callback == NULL) { /* 空槽跳过 */
                continue;
            }
            if ((msg.id & sub->mask) == (sub->id & sub->mask)) { /* 掩码后的 ID 相等就交给它 */
                sub->callback(&msg, sub->context); /* 回调期间 msg 才有效 */
            }
        }
    }
}

#endif
