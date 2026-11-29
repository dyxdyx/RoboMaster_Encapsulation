#include "device_remote.h"

#include "device_util.h"

#if defined(BSP_FDCAN_H)

static void remote_on_key(const BspFdcanMsg_t *msg, void *context) {
    DevRemote_t *self = (DevRemote_t *)context;
    uint8_t i;

    if (self == NULL || msg == NULL || msg->len < 8u) {
        return;
    }
    for (i = 0; i < 8u; i++) {
        self->mb_key.data[i] = msg->data[i];
    }
    self->mb_key.seq++;
}

static void remote_on_gimbal(const BspFdcanMsg_t *msg, void *context) {
    DevRemote_t *self = (DevRemote_t *)context;
    uint8_t i;

    if (self == NULL || msg == NULL || msg->len < 8u) {
        return;
    }
    for (i = 0; i < 8u; i++) {
        self->mb_gimbal.data[i] = msg->data[i];
    }
    self->mb_gimbal.seq++;
}

int DevRemote_init(DevRemote_t *self, BspFdcan_t *bus) {
    uint32_t i;

    if (self == NULL || bus == NULL) {
        return -1;
    }

    for (i = 0; i < (uint32_t)sizeof(*self); i++) {
        ((uint8_t *)self)[i] = 0u;
    }

    self->bus = bus;
    self->timeout_ms = DEV_REMOTE_TIMEOUT_MS;

    if (BspFdcan_subscribe(bus, 0x031u, 0x7FFu, self, remote_on_key) != 0) {
        return -1;
    }
    if (BspFdcan_subscribe(bus, 0x032u, 0x7FFu, self, remote_on_gimbal) != 0) {
        return -1;
    }
    return 0;
}

void DevRemote_service(DevRemote_t *self, uint32_t now_ms) {
    uint8_t seq_key;
    uint8_t seq_gimbal;
    uint8_t i;

    if (self == NULL) {
        return;
    }

    seq_key = self->mb_key.seq;
    if (seq_key != self->seq_key) {
        const uint8_t *d = self->mb_key.data;
        uint16_t key = dev_u16_be(&d[0]);
        int16_t ch2 = dev_i16_be(&d[2]);
        int16_t ch3 = dev_i16_be(&d[4]);
        uint8_t sw = (uint8_t)((d[6] >> 4) & 0x03u);
        uint8_t stop = (uint8_t)((d[6] >> 6) & 0x01u);
        uint8_t left = (uint8_t)((d[6] >> 7) & 0x01u);
        uint8_t state = d[7];

        if (self->mb_key.seq == seq_key) {
            self->state.key = key;
            self->state.ch2 = ch2;
            self->state.ch3 = ch3;
            self->state.s = sw;
            self->state.stop = stop;
            self->state.left = left;
            self->state.state = state;
            self->seq_key = seq_key;
            self->last_rx_ms = now_ms;
            self->online = 1u;
        }
    }

    seq_gimbal = self->mb_gimbal.seq;
    if (seq_gimbal != self->seq_gimbal) {
        const uint8_t *d = self->mb_gimbal.data;
        uint8_t right = d[0];
        uint8_t fire = d[1];
        uint8_t press_m = d[2];
        int16_t mouse_z = dev_i16_be(&d[3]);
        uint8_t frt = d[5];
        uint8_t df = d[6];
        uint8_t auto_back = (uint8_t)(d[7] & 0x01u);
        uint8_t aim = (uint8_t)((d[7] >> 1) & 0x01u);

        if (self->mb_gimbal.seq == seq_gimbal) {
            self->state.right = right;
            self->state.fire = fire;
            self->state.press_m = press_m;
            self->state.mouse_z = mouse_z;
            self->state.frt_state = frt;
            self->state.df_sta = df;
            self->state.auto_back = auto_back;
            self->state.auto_aim_found = aim;
            self->seq_gimbal = seq_gimbal;
            self->last_rx_ms = now_ms;
            self->online = 1u;
        }
    }

    /* 两路都没新帧时也要判离线。 */
    if (self->online != 0u && (uint32_t)(now_ms - self->last_rx_ms) > self->timeout_ms) {
        self->online = 0u;
        for (i = 0; i < (uint32_t)sizeof(self->state); i++) {
            ((uint8_t *)&self->state)[i] = 0u;
        }
    }
}

int DevRemote_sendToGimbal(DevRemote_t *self, uint16_t cooling_rate, uint16_t cooling_limit,
                           uint16_t barrel_heat, uint8_t aim_trg, uint8_t recovery_req,
                           uint8_t rotation_stopped) {
    uint8_t data[8];
    int result;

    if (self == NULL || self->bus == NULL) {
        return -1;
    }

    dev_put_u16_be(&data[0], cooling_rate);
    dev_put_u16_be(&data[2], cooling_limit);
    dev_put_u16_be(&data[4], barrel_heat);
    data[6] = aim_trg;
    data[7] = (uint8_t)(((recovery_req & 0x01u) << 1) | (rotation_stopped & 0x01u));

    result = BspFdcan_sendStd(self->bus, 0x035u, data, 8u);
    if (result != 0) {
        self->tx_fail++;
    }
    return result;
}

#endif
