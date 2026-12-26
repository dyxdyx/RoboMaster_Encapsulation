#include "device_remote.h"

#include <string.h>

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

static void remote_on_heat(const BspFdcanMsg_t *msg, void *context) {
    DevRemote_t *self = (DevRemote_t *)context;
    uint8_t i;

    if (self == NULL || msg == NULL || msg->len < 8u) {
        return;
    }
    for (i = 0; i < 8u; i++) {
        self->mb_heat.data[i] = msg->data[i];
    }
    self->mb_heat.seq++;
}

#if defined(BSP_USART_H)
static void remote_on_serial(uint8_t *data, uint16_t len, void *context) {
    DevRemote_t *self = (DevRemote_t *)context;
    uint16_t i;
    uint16_t copy_len;

    if (self == NULL || data == NULL || len < DEV_REMOTE_SERIAL_MIN_LEN) {
        return;
    }
    if (data[0] != 0xA9u || data[1] != 0x53u) {
        return;
    }
    copy_len = len;
    if (copy_len > DEV_REMOTE_SERIAL_MAX_LEN) {
        copy_len = DEV_REMOTE_SERIAL_MAX_LEN;
    }
    for (i = 0; i < copy_len; i++) {
        self->ser_data[i] = data[i];
    }
    self->ser_len = copy_len;
    self->ser_seq++;
}
#endif

static int remote_take(const DevRemoteMailbox_t *mb, uint8_t seq, uint8_t out[8]) {
    uint8_t i;

    for (i = 0; i < 8u; i++) {
        out[i] = mb->data[i];
    }
    return (mb->seq == seq) ? 0 : -1;
}

/* 串口遥控帧解析：字段含义和老云台 sbus_to_rc 完全一致。 */
static void remote_parse_serial(DevRemote_t *self, const uint8_t *b, uint16_t len, uint32_t now_ms) {
    int16_t v;

    if (self == NULL || b == NULL || len < DEV_REMOTE_SERIAL_MIN_LEN) {
        return;
    }
    if (b[0] != 0xA9u || b[1] != 0x53u) {
        return;
    }

    v = (int16_t)(((uint16_t)b[2] | ((uint16_t)b[3] << 8)) & 0x07FFu) - DEV_REMOTE_CH_OFFSET;
    if (v >= -DEV_REMOTE_CH_LIMIT && v <= DEV_REMOTE_CH_LIMIT) {
        self->state.ch0 = v;
    }
    v = (int16_t)((((uint16_t)b[3] >> 3) | ((uint16_t)b[4] << 5)) & 0x07FFu) - DEV_REMOTE_CH_OFFSET;
    if (v >= -DEV_REMOTE_CH_LIMIT && v <= DEV_REMOTE_CH_LIMIT) {
        self->state.ch1 = v;
    }
    v = (int16_t)((((uint16_t)b[4] >> 6) | ((uint16_t)b[5] << 2) |
                   ((uint16_t)b[6] << 10)) & 0x07FFu) - DEV_REMOTE_CH_OFFSET;
    if (v >= -DEV_REMOTE_CH_LIMIT && v <= DEV_REMOTE_CH_LIMIT) {
        self->state.ch2 = v;
    }
    v = (int16_t)((((uint16_t)b[6] >> 1) | ((uint16_t)b[7] << 7)) & 0x07FFu) - DEV_REMOTE_CH_OFFSET;
    if (v >= -DEV_REMOTE_CH_LIMIT && v <= DEV_REMOTE_CH_LIMIT) {
        self->state.ch3 = v;
    }
    v = (int16_t)((((uint16_t)b[8] >> 1) | ((uint16_t)b[9] << 7)) & 0x07FFu) - DEV_REMOTE_CH_OFFSET;
    if (v >= -DEV_REMOTE_CH_LIMIT && v <= DEV_REMOTE_CH_LIMIT) {
        self->state.ch4 = v;
    }

    self->state.s = (uint8_t)((b[7] >> 4) & 0x03u);
    self->state.stop = (uint8_t)((b[7] >> 6) & 0x01u);
    self->state.left = (uint8_t)((b[7] >> 7) & 0x01u);
    self->state.rc_key_pack = b[7];
    self->state.right = (uint8_t)(b[8] & 0x01u);
    self->state.fire = (uint8_t)((b[9] >> 4) & 0x01u);

    self->state.mouse_x = (int16_t)((uint16_t)b[10] | ((uint16_t)b[11] << 8));
    self->state.mouse_y = (int16_t)((uint16_t)b[12] | ((uint16_t)b[13] << 8));
    self->state.mouse_z = (int16_t)((uint16_t)b[14] | ((uint16_t)b[15] << 8));
    self->state.press_l = (uint8_t)(b[16] & 0x01u);
    self->state.press_r = (uint8_t)((b[16] >> 2) & 0x01u);
    self->state.press_m = (uint8_t)((b[16] >> 4) & 0x01u);
    self->state.key = (uint16_t)((uint16_t)b[17] | ((uint16_t)b[18] << 8));

    self->last_rx_ms = now_ms;
    self->online = 1u;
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
    if (BspFdcan_subscribe(bus, 0x035u, 0x7FFu, self, remote_on_heat) != 0) {
        return -1;
    }
    return 0;
}

#if defined(BSP_USART_H)
int DevRemote_bindSerial(DevRemote_t *self, Usart_t *uart) {
    if (self == NULL || uart == NULL) {
        return -1;
    }
    self->uart = uart;
    return Usart_bind(uart, self, remote_on_serial);
}
#endif

void DevRemote_service(DevRemote_t *self, uint32_t now_ms) {
    uint8_t seq;

    if (self == NULL) {
        return;
    }

    seq = self->mb_key.seq;
    if (seq != self->seq_key) {
        uint8_t d[8];
        if (remote_take(&self->mb_key, seq, d) == 0) {
            self->state.key = dev_u16_be(&d[0]);
            self->state.ch2 = dev_i16_be(&d[2]);
            self->state.ch3 = dev_i16_be(&d[4]);
            self->state.s = (uint8_t)((d[6] >> 4) & 0x03u);
            self->state.stop = (uint8_t)((d[6] >> 6) & 0x01u);
            self->state.left = (uint8_t)((d[6] >> 7) & 0x01u);
            self->state.rc_key_pack = d[6];
            self->state.state = d[7];
            self->last_rx_ms = now_ms;
            self->online = 1u;
        }
        self->seq_key = seq;
    }

    seq = self->mb_gimbal.seq;
    if (seq != self->seq_gimbal) {
        uint8_t d[8];
        if (remote_take(&self->mb_gimbal, seq, d) == 0) {
            self->state.right = d[0];
            self->state.fire = d[1];
            self->state.press_m = d[2];
            self->state.mouse_z = dev_i16_be(&d[3]);
            self->state.frt_state = d[5];
            self->state.df_sta = d[6];
            self->state.auto_back = (uint8_t)(d[7] & 0x01u);
            self->state.auto_aim_found = (uint8_t)((d[7] >> 1) & 0x01u);
            self->last_rx_ms = now_ms;
            self->online = 1u;
        }
        self->seq_gimbal = seq;
    }

    seq = self->mb_heat.seq;
    if (seq != self->seq_heat) {
        uint8_t d[8];
        if (remote_take(&self->mb_heat, seq, d) == 0) {
            self->heat.cooling_rate = dev_u16_be(&d[0]);
            self->heat.cooling_limit = dev_u16_be(&d[2]);
            self->heat.barrel_heat = dev_u16_be(&d[4]);
            self->heat.robot_id = d[6];
            self->heat.aim_trg = (d[6] == 3u || d[6] == 4u) ? 0u : 1u;
            self->heat.rotation_stopped = (uint8_t)(d[7] & 0x01u);
            self->heat.recovery_req = (uint8_t)((d[7] >> 1) & 0x01u);
            self->heat.last_rx_ms = now_ms;
            self->heat.online = 1u;
        }
        self->seq_heat = seq;
    }

#if defined(BSP_USART_H)
    seq = self->ser_seq;
    if (seq != self->seq_serial) {
        uint8_t d[DEV_REMOTE_SERIAL_MAX_LEN];
        uint16_t len = self->ser_len;
        uint16_t i;
        if (len > DEV_REMOTE_SERIAL_MAX_LEN) {
            len = DEV_REMOTE_SERIAL_MAX_LEN;
        }
        for (i = 0; i < len; i++) {
            d[i] = self->ser_data[i];
        }
        if (self->ser_seq == seq) {
            remote_parse_serial(self, d, len, now_ms);
        }
        self->seq_serial = seq;
    }
#endif

    if (self->online != 0u && (uint32_t)(now_ms - self->last_rx_ms) > self->timeout_ms) {
        self->online = 0u;
        memset(&self->state, 0, sizeof(self->state));
    }
    if (self->heat.online != 0u &&
        (uint32_t)(now_ms - self->heat.last_rx_ms) > DEV_REMOTE_HEAT_TIMEOUT_MS) {
        self->heat.online = 0u;
    }
}

int DevRemote_sendToGimbal(DevRemote_t *self, uint16_t cooling_rate, uint16_t cooling_limit,
                           uint16_t barrel_heat, uint8_t robot_id, uint8_t recovery_req,
                           uint8_t rotation_stopped) {
    uint8_t data[8];
    int result;

    if (self == NULL || self->bus == NULL) {
        return -1;
    }

    dev_put_u16_be(&data[0], cooling_rate);
    dev_put_u16_be(&data[2], cooling_limit);
    dev_put_u16_be(&data[4], barrel_heat);
    data[6] = robot_id;
    data[7] = (uint8_t)(((recovery_req & 0x01u) << 1) | (rotation_stopped & 0x01u));

    self->tx_count++;
    result = BspFdcan_sendStd(self->bus, 0x035u, data, 8u);
    if (result != 0) {
        self->tx_fail++;
    }
    return result;
}

int DevRemote_sendToChassisKey(DevRemote_t *self, const DevRemoteState_t *state) {
    uint8_t data[8];
    int result;

    if (self == NULL || self->bus == NULL || state == NULL) {
        return -1;
    }

    dev_put_u16_be(&data[0], state->key);
    dev_put_i16_be(&data[2], state->ch2);
    dev_put_i16_be(&data[4], state->ch3);
    data[6] = state->rc_key_pack;
    data[7] = state->state;

    self->tx_count++;
    result = BspFdcan_sendStd(self->bus, 0x031u, data, 8u);
    if (result != 0) {
        self->tx_fail++;
    }
    return result;
}

int DevRemote_sendToChassisButton(DevRemote_t *self, const DevRemoteState_t *state,
                                  uint8_t fri_sta, uint8_t df_io) {
    uint8_t data[8];
    int result;

    if (self == NULL || self->bus == NULL || state == NULL) {
        return -1;
    }

    data[0] = state->right;
    data[1] = state->fire;
    data[2] = state->press_m;
    dev_put_i16_be(&data[3], state->mouse_z);
    data[5] = fri_sta;
    data[6] = df_io;
    data[7] = (uint8_t)(((state->auto_aim_found & 0x01u) << 1) | (state->auto_back & 0x01u));

    self->tx_count++;
    result = BspFdcan_sendStd(self->bus, 0x032u, data, 8u);
    if (result != 0) {
        self->tx_fail++;
    }
    return result;
}

#endif
