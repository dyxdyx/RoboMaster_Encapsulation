#include "device_bm.h"

#include "device_util.h"

#if defined(BSP_FDCAN_H) /* 只有 H7 这种带 FDCAN 的工程才编这块 */

/* 控制 ID 到反馈基址：0x032 -> 0x097，0x033 -> 0x09B。 */
static uint32_t bm_rx_base(uint32_t tx_id) {
    return (tx_id == 0x033u) ? 0x09Bu : 0x097u;
}

/* 中断里只拷字节。解析放到 service，ISR 里不做浮点和除法。 */
static void bm_on_frame(const BspFdcanMsg_t *msg, void *context) {
    DevBmGroup_t *self = (DevBmGroup_t *)context;
    uint32_t index;
    uint8_t i;

    if (self == NULL || msg == NULL || msg->len < 8u) {
        return;
    }
    index = msg->id - self->rx_base;
    if (index >= DEV_BM_MOTORS) {
        return;
    }
    for (i = 0; i < 8u; i++) {
        self->mb[index].data[i] = msg->data[i];
    }
    self->mb[index].seq++; /* 最后再动 seq，读侧靠它判断这一份是否完整 */
}

int DevBm_init(DevBmGroup_t *self, BspFdcan_t *bus, uint32_t tx_id) {
    uint32_t i;

    if (self == NULL || bus == NULL) {
        return -1;
    }
    if (tx_id != 0x032u && tx_id != 0x033u) {
        return -1;
    }

    for (i = 0; i < (uint32_t)sizeof(*self); i++) {
        ((uint8_t *)self)[i] = 0u;
    }

    self->bus = bus;
    self->tx_id = tx_id;
    self->rx_base = bm_rx_base(tx_id);
    self->timeout_ms = DEV_BM_TIMEOUT_MS;

    for (i = 0; i < DEV_BM_MOTORS; i++) {
        if (BspFdcan_subscribe(bus, self->rx_base + i, 0x7FFu, self, bm_on_frame) != 0) {
            return -1;
        }
    }
    return 0;
}

void DevBm_setCurrent(DevBmGroup_t *self, uint8_t index, int16_t raw) {
    if (self == NULL || index >= DEV_BM_MOTORS) {
        return;
    }
    self->motor[index].cmd_raw = raw;
}

int DevBm_flush(DevBmGroup_t *self) {
    uint8_t data[8];
    uint8_t i;
    int result;

    if (self == NULL || self->bus == NULL) {
        return -1;
    }

    for (i = 0; i < DEV_BM_MOTORS; i++) {
        dev_put_i16_be(&data[i * 2u], self->motor[i].cmd_raw);
    }

    self->tx_count++;
    result = BspFdcan_sendStd(self->bus, self->tx_id, data, 8u);
    if (result != 0) {
        self->tx_fail++;
    }
    return result;
}

void DevBm_service(DevBmGroup_t *self, uint32_t now_ms) {
    uint8_t i;

    if (self == NULL) {
        return;
    }

    for (i = 0; i < DEV_BM_MOTORS; i++) {
        DevBmMotor_t *m = &self->motor[i];
        uint8_t seq = self->mb[i].seq;

        if (seq == m->seq_seen) {
            /* 没有新帧。离线判断仍然要做，否则拔线后永远显示在线。 */
            if (m->online != 0u && (uint32_t)(now_ms - m->last_rx_ms) > self->timeout_ms) {
                m->online = 0u;
            }
            continue;
        }

        /* seq 前后读两次：中间被中断改过说明这一份可能撕了，等下一轮。 */
        {
            const uint8_t *d = self->mb[i].data;
            int16_t speed = dev_i16_be(&d[0]);
            int16_t current = dev_i16_be(&d[2]);
            int16_t ecd = dev_i16_be(&d[4]);
            uint8_t fault = d[6];
            uint8_t mode = d[7];

            if (self->mb[i].seq != seq) {
                continue;
            }

            m->fb_speed_raw = speed;
            m->fb_speed_dps = (float)speed * DEV_BM_SPEED_SCALE;
            m->fb_current_raw = current;
            m->fb_ecd_raw = ecd;
            m->fb_ecd_deg = (float)ecd * DEV_BM_ECD_SCALE;
            m->error_code = fault;
            m->control_mode = mode;
            m->last_rx_ms = now_ms;
            m->online = 1u;
            m->seq_seen = seq;
        }
    }
}

/* 0x105：8 字节模式字，一次写 8 台。 */
int DevBm_setMode(DevBmGroup_t *self, const uint8_t mode[8]) {
    if (self == NULL || self->bus == NULL || mode == NULL) {
        return -1;
    }
    return BspFdcan_sendStd(self->bus, 0x105u, mode, 8u);
}

/* 0x108：第一个字节是新 ID。 */
int DevBm_setId(DevBmGroup_t *self, uint8_t new_id) {
    uint8_t data[8] = {0};

    if (self == NULL || self->bus == NULL) {
        return -1;
    }
    data[0] = new_id;
    return BspFdcan_sendStd(self->bus, 0x108u, data, 8u);
}

/* 0x109：第一个字节是 IO。 */
int DevBm_factoryReset(DevBmGroup_t *self, uint8_t io) {
    uint8_t data[8] = {0};

    if (self == NULL || self->bus == NULL) {
        return -1;
    }
    data[0] = io;
    return BspFdcan_sendStd(self->bus, 0x109u, data, 8u);
}

#endif /* BSP_FDCAN_H */
