#include "device_autoaim.h"

#include <string.h>

static int32_t autoaim_u32_be(const uint8_t *p) {
    return (int32_t)(((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) | ((uint32_t)p[2] << 8) |
                     (uint32_t)p[3]);
}

static void autoaim_put_i32_be(uint8_t *p, int32_t v) {
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)(u >> 24);
    p[1] = (uint8_t)(u >> 16);
    p[2] = (uint8_t)(u >> 8);
    p[3] = (uint8_t)u;
}

/* 浮点 × 系数 -> int32，夹住范围，避免溢出变成反方向。 */
static int32_t autoaim_scale_to_i32(float value, double scale) {
    double v;

    if (value != value) { /* NaN 当 0 */
        return 0;
    }
    v = (double)value * scale;
    if (v > 2147483647.0) {
        v = 2147483647.0;
    }
    if (v < -2147483648.0) {
        v = -2147483648.0;
    }
    return (int32_t)v;
}

void DevAutoAim_init(DevAutoAim_t *self) {
    if (self == NULL) {
        return;
    }
    memset(self, 0, sizeof(*self));
}

void DevAutoAim_reset(DevAutoAim_t *self) {
    if (self == NULL) {
        return;
    }
    memset(self, 0, sizeof(*self));
}

int DevAutoAim_parse(DevAutoAim_t *self, const uint8_t *data, uint16_t len, uint32_t now_ms) {
    if (self == NULL || data == NULL || len != DEV_AUTO_AIM_FRAME_LEN) {
        return -1;
    }
    if (data[0] != 0xAAu || data[1] != 0xBBu || data[20] != 0xBBu) {
        return -1;
    }

    self->yaw = (float)autoaim_u32_be(&data[2]) / 10000.0f;
    self->pitch = (float)autoaim_u32_be(&data[6]) / 10000.0f;
    self->ui_yaw = (float)autoaim_u32_be(&data[10]) / 100.0f;
    self->ui_pitch = (float)autoaim_u32_be(&data[14]) / 100.0f;
    self->found = data[18];
    self->fire = data[19];
    self->last_rx_ms = now_ms;
    self->online = 1u;
    return 0;
}

void DevAutoAim_service(DevAutoAim_t *self, uint32_t now_ms) {
    if (self == NULL) {
        return;
    }
    if (self->online != 0u &&
        (uint32_t)(now_ms - self->last_rx_ms) > DEV_AUTO_AIM_TIMEOUT_MS) {
        self->online = 0u;
        self->found = 0u;
    }
}

int DevAutoAim_packGimbal(uint8_t out[DEV_AUTO_AIM_FRAME_LEN], float yaw, float pitch, float roll,
                          uint8_t shoot_trg, uint8_t df_io) {
    if (out == NULL) {
        return -1;
    }

    memset(out, 0, DEV_AUTO_AIM_FRAME_LEN);
    out[0] = 0xAAu;
    out[1] = 0xBBu;
    out[2] = 0u;
    autoaim_put_i32_be(&out[3], autoaim_scale_to_i32(yaw, 1000.0));
    autoaim_put_i32_be(&out[7], autoaim_scale_to_i32(pitch, 10000.0));
    autoaim_put_i32_be(&out[11], autoaim_scale_to_i32(roll, 10000.0));
    out[15] = shoot_trg;
    out[16] = df_io;
    return 0;
}

int DevAutoAim_packChassis(DevAutoAim_t *self, uint8_t out[DEV_AUTO_AIM_FRAME_LEN], float yaw,
                           float pitch) {
    if (self == NULL || out == NULL) {
        return -1;
    }

    memset(out, 0, DEV_AUTO_AIM_FRAME_LEN);
    out[0] = 0xAAu;
    out[1] = 0xBBu;
    out[2] = 0u;
    autoaim_put_i32_be(&out[3], autoaim_scale_to_i32(-yaw, 10000.0));
    autoaim_put_i32_be(&out[7], autoaim_scale_to_i32(pitch, 10000.0));
    out[11] = (uint8_t)self->tx_seq;
    self->tx_seq++;
    return 0;
}
