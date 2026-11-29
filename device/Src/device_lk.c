#include "device_lk.h"

#include "device_util.h"

#if defined(BSP_FDCAN_H)

static uint32_t lk_rx_base_ok(uint32_t rx_base) {
    return (rx_base == 0x141u || rx_base == 0x145u) ? 1u : 0u;
}

static void lk_on_frame(const BspFdcanMsg_t *msg, void *context) {
    DevLkGroup_t *self = (DevLkGroup_t *)context;
    uint32_t index;
    uint8_t i;

    if (self == NULL || msg == NULL || msg->len < 8u) {
        return;
    }
    if (msg->data[0] != 0xA1u) {
        return; /* 帧头不对，直接丢。别把长度对但内容错的帧当反馈 */
    }
    index = msg->id - self->rx_base;
    if (index >= DEV_LK_MOTORS) {
        return;
    }
    for (i = 0; i < 8u; i++) {
        self->mb[index].data[i] = msg->data[i];
    }
    self->mb[index].seq++;
}

int DevLk_init(DevLkGroup_t *self, BspFdcan_t *bus, uint32_t rx_base) {
    uint32_t i;

    if (self == NULL || bus == NULL || lk_rx_base_ok(rx_base) == 0u) {
        return -1;
    }

    for (i = 0; i < (uint32_t)sizeof(*self); i++) {
        ((uint8_t *)self)[i] = 0u;
    }

    self->bus = bus;
    self->tx_id = 0x280u;
    self->rx_base = rx_base;
    self->timeout_ms = DEV_LK_TIMEOUT_MS;

    for (i = 0; i < DEV_LK_MOTORS; i++) {
        if (BspFdcan_subscribe(bus, rx_base + i, 0x7FFu, self, lk_on_frame) != 0) {
            return -1;
        }
    }
    return 0;
}

int DevLk_start(DevLkGroup_t *self) {
    uint8_t data[8] = {0};

    if (self == NULL || self->bus == NULL) {
        return -1;
    }
    /* 旧代码的使能序列：先 0x88 再 0x9C，中间不延时，靠 CAN 本身的排队顺序。 */
    data[0] = 0x88u;
    if (BspFdcan_sendStd(self->bus, self->rx_base, data, 8u) != 0) {
        return -1;
    }
    data[0] = 0x9Cu;
    return BspFdcan_sendStd(self->bus, self->rx_base, data, 8u);
}

void DevLk_setCurrent(DevLkGroup_t *self, uint8_t index, int16_t milli_amps) {
    if (self == NULL || index >= DEV_LK_MOTORS) {
        return;
    }
    self->motor[index].cmd_raw = milli_amps;
}

int DevLk_flush(DevLkGroup_t *self) {
    uint8_t data[8];
    uint8_t i;
    int result;

    if (self == NULL || self->bus == NULL) {
        return -1;
    }
    for (i = 0; i < DEV_LK_MOTORS; i++) {
        dev_put_i16_le(&data[i * 2u], self->motor[i].cmd_raw);
    }

    self->tx_count++;
    result = BspFdcan_sendStd(self->bus, 0x280u, data, 8u);
    if (result != 0) {
        self->tx_fail++;
    }
    return result;
}

void DevLk_service(DevLkGroup_t *self, uint32_t now_ms) {
    uint8_t i;

    if (self == NULL) {
        return;
    }

    for (i = 0; i < DEV_LK_MOTORS; i++) {
        DevLkMotor_t *m = &self->motor[i];
        uint8_t seq = self->mb[i].seq;

        if (seq == m->seq_seen) {
            if (m->online != 0u && (uint32_t)(now_ms - m->last_rx_ms) > self->timeout_ms) {
                m->online = 0u;
            }
            continue;
        }

        {
            const uint8_t *d = self->mb[i].data;
            uint8_t temperature = d[1];
            int16_t iq = dev_i16_le(&d[2]);
            int16_t vel = dev_i16_le(&d[4]);
            uint16_t ecd = dev_u16_le(&d[6]);
            float ecd_deg = (float)ecd * DEV_LK_ECD_SCALE;
            float delta;

            if (self->mb[i].seq != seq) {
                continue;
            }

            /* 跨圈：相邻两帧的单圈角度跳变超过 ±180 度，说明过零了。 */
            delta = ecd_deg - m->ecd_deg;
            if (m->online != 0u) {
                if (delta > 180.0f) {
                    m->turns--;
                } else if (delta < -180.0f) {
                    m->turns++;
                }
            }

            m->temperature = temperature;
            m->iq_raw = iq;
            m->iq_a = (float)iq * DEV_LK_IQ_SCALE;
            m->vel_raw = vel;
            m->vel_dps = (float)vel;
            m->ecd_raw = ecd;
            m->ecd_deg = ecd_deg;
            m->pos_deg = (float)m->turns * 360.0f + ecd_deg;
            m->last_rx_ms = now_ms;
            m->online = 1u;
            m->seq_seen = seq;
        }
    }
}

#endif
