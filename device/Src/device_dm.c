#include "device_dm.h"

#include "device_util.h"

#if defined(BSP_FDCAN_H)

static void dm_on_frame(const BspFdcanMsg_t *msg, void *context) {
    DevDm_t *self = (DevDm_t *)context;
    uint8_t i;

    if (self == NULL || msg == NULL || msg->len < 8u) {
        return;
    }
    for (i = 0; i < 8u; i++) {
        self->mb[i] = msg->data[i];
    }
    self->seq++;
}

/* 浮点量压成无符号位域。越界夹住，不做回绕 —— 回绕会让电机瞬间反转。 */
static uint16_t dm_float_to_uint(float value, float min, float max, uint8_t bits) {
    float span;
    float offset;
    float scaled;

    if (value != value) { /* NaN 当最小值处理，宁可不动 */
        return 0u;
    }
    if (value < min) {
        value = min;
    }
    if (value > max) {
        value = max;
    }
    span = max - min;
    offset = min;
    scaled = (value - offset) * ((float)((1u << bits) - 1u)) / span;
    return (uint16_t)scaled;
}

static float dm_uint_to_float(uint16_t value, float min, float max, uint8_t bits) {
    float span = max - min;

    return ((float)value) * span / ((float)((1u << bits) - 1u)) + min;
}

static int dm_send_special(DevDm_t *self, uint8_t code) {
    uint8_t data[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0u};
    int result;

    data[7] = code;
    self->tx_count++;
    result = BspFdcan_sendStd(self->bus, self->tx_id, data, 8u);
    if (result != 0) {
        self->tx_fail++;
    }
    return result;
}

int DevDm_init(DevDm_t *self, BspFdcan_t *bus, uint8_t motor_id) {
    return DevDm_initEx(self, bus, motor_id, motor_id, DEV_DM_J8009);
}

int DevDm_initEx(DevDm_t *self, BspFdcan_t *bus, uint8_t tx_id, uint8_t rx_id, DevDmModel_t model) {
    uint32_t i;

    if (self == NULL || bus == NULL || tx_id == 0u || rx_id == 0u) {
        return -1;
    }

    for (i = 0; i < (uint32_t)sizeof(*self); i++) {
        ((uint8_t *)self)[i] = 0u;
    }

    self->bus = bus;
    self->timeout_ms = DEV_DM_TIMEOUT_MS;
    self->tx_id = tx_id;
    self->rx_id = rx_id;
    self->motor.motor_id = rx_id;
    if (model == DEV_DM_4310) {
        self->t_min = DEV_DM_4310_T_MIN;
        self->t_max = DEV_DM_4310_T_MAX;
    } else {
        self->t_min = DEV_DM_T_MIN;
        self->t_max = DEV_DM_T_MAX;
    }

    if (BspFdcan_subscribe(bus, (uint32_t)rx_id, 0x7FFu, self, dm_on_frame) != 0) {
        return -1;
    }
    return 0;
}

int DevDm_enable(DevDm_t *self) {
    if (self == NULL || self->bus == NULL) {
        return -1;
    }
    return dm_send_special(self, 0xFCu);
}

int DevDm_disable(DevDm_t *self) {
    if (self == NULL || self->bus == NULL) {
        return -1;
    }
    return dm_send_special(self, 0xFDu);
}

int DevDm_clearError(DevDm_t *self) {
    if (self == NULL || self->bus == NULL) {
        return -1;
    }
    return dm_send_special(self, 0xFEu);
}

void DevDm_setMit(DevDm_t *self, float pos_rad, float vel_rad_s, float kp, float kd,
                  float torque_nm) {
    if (self == NULL) {
        return;
    }
    self->motor.cmd_pos = pos_rad;
    self->motor.cmd_vel = vel_rad_s;
    self->motor.cmd_kp = kp;
    self->motor.cmd_kd = kd;
    self->motor.cmd_torque = torque_nm;
}

void DevDm_setTorque(DevDm_t *self, float torque_nm) {
    DevDm_setMit(self, 0.0f, 0.0f, 0.0f, 0.0f, torque_nm);
}

int DevDm_flush(DevDm_t *self) {
    uint8_t data[8];
    uint16_t pos;
    uint16_t vel;
    uint16_t kp;
    uint16_t kd;
    uint16_t torque;
    int result;

    if (self == NULL || self->bus == NULL) {
        return -1;
    }

    pos = dm_float_to_uint(self->motor.cmd_pos, DEV_DM_P_MIN, DEV_DM_P_MAX, 16u);
    vel = dm_float_to_uint(self->motor.cmd_vel, DEV_DM_V_MIN, DEV_DM_V_MAX, 12u);
    kp = dm_float_to_uint(self->motor.cmd_kp, DEV_DM_KP_MIN, DEV_DM_KP_MAX, 12u);
    kd = dm_float_to_uint(self->motor.cmd_kd, DEV_DM_KD_MIN, DEV_DM_KD_MAX, 12u);
    torque = dm_float_to_uint(self->motor.cmd_torque, self->t_min, self->t_max, 12u);

    data[0] = (uint8_t)(pos >> 8);
    data[1] = (uint8_t)(pos & 0xFFu);
    data[2] = (uint8_t)(vel >> 4);
    data[3] = (uint8_t)(((vel & 0x0Fu) << 4) | (kp >> 8));
    data[4] = (uint8_t)(kp & 0xFFu);
    data[5] = (uint8_t)(kd >> 4);
    data[6] = (uint8_t)(((kd & 0x0Fu) << 4) | (torque >> 8));
    data[7] = (uint8_t)(torque & 0xFFu);

    self->tx_count++;
    result = BspFdcan_sendStd(self->bus, self->tx_id, data, 8u);
    if (result != 0) {
        self->tx_fail++;
    }
    return result;
}

void DevDm_service(DevDm_t *self, uint32_t now_ms) {
    uint8_t seq;

    if (self == NULL) {
        return;
    }

    seq = self->seq;
    if (seq == self->seq_seen) {
        if (self->motor.online != 0u &&
            (uint32_t)(now_ms - self->motor.last_rx_ms) > self->timeout_ms) {
            self->motor.online = 0u;
        }
        return;
    }

    {
        const uint8_t *d = self->mb;
        uint8_t state = (uint8_t)(d[0] >> 4);
        uint16_t p_int = (uint16_t)(((uint16_t)d[1] << 8) | d[2]);
        uint16_t v_int = (uint16_t)(((uint16_t)d[3] << 4) | (d[4] >> 4));
        uint16_t t_int = (uint16_t)((((uint16_t)d[4] & 0x0Fu) << 8) | d[5]);
        float pos = dm_uint_to_float(p_int, DEV_DM_P_MIN, DEV_DM_P_MAX, 16u);
        float vel = dm_uint_to_float(v_int, DEV_DM_V_MIN, DEV_DM_V_MAX, 12u);
        float torque = dm_uint_to_float(t_int, self->t_min, self->t_max, 12u);

        if (self->seq != seq) {
            return;
        }

        self->motor.state = state;
        self->motor.pos_rad = pos;
        self->motor.vel_rad_s = vel;
        self->motor.torque_nm = torque;
        self->motor.temp_mos = (float)d[6];
        self->motor.temp_coil = (float)d[7];
        self->motor.last_rx_ms = now_ms;
        self->motor.online = 1u;
        self->seq_seen = seq;
    }
}

#endif
