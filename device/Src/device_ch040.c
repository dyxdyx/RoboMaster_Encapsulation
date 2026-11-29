#include "device_ch040.h"

#include <math.h>

#include "device_util.h"

#define CH040_ACC_LIMIT 200.0f
#define CH040_GYRO_LIMIT 2500.0f
#define CH040_ANGLE_LIMIT 400.0f

static int ch040_value_ok(float value, float limit) {
    if (value != value) { /* NaN */
        return 0;
    }
    if (value < -limit || value > limit) {
        return 0;
    }
    return 1;
}

/* 普通轮询三帧里可能混进半帧，用 0x5A 0xA5 对齐再读。 */
static int ch040_find_header(const uint8_t *data, uint16_t len, uint16_t *offset) {
    uint16_t i;

    if (len < DEV_CH040_FRAME_MIN) {
        return -1;
    }
    for (i = 0; i + 1u < len; i++) {
        if (data[i] == DEV_CH040_HEAD0 && data[i + 1u] == DEV_CH040_HEAD1) {
            if ((uint32_t)i + DEV_CH040_FRAME_MIN <= (uint32_t)len) {
                *offset = i;
                return 0;
            }
            return -1; /* 头找到了但后面不够长，等下一帧 */
        }
    }
    return -1;
}

int DevCh040_init(DevCh040_t *self, Usart_t *port) {
    uint32_t i;

    if (self == NULL || port == NULL) {
        return -1;
    }
    for (i = 0; i < (uint32_t)sizeof(*self); i++) {
        ((uint8_t *)self)[i] = 0u;
    }
    self->port = port;
    self->timeout_ms = DEV_CH040_TIMEOUT_MS;
    return 0;
}

int DevCh040_config(DevCh040_t *self) {
    static const char cmd_log[] = "LOG HI91 ONTIME 0.002\n";
    static const char cmd_save[] = "SAVECONFIG\n";

    if (self == NULL || self->port == NULL) {
        return -1;
    }
    if (Usart_send(self->port, (const uint8_t *)cmd_log, (uint16_t)(sizeof(cmd_log) - 1u)) != HAL_OK) {
        return -1;
    }
    /* 模组要几十毫秒处理上一条命令，这里用 HAL 的阻塞延时，不依赖 RTOS。 */
    HAL_Delay(20);
    return (Usart_send(self->port, (const uint8_t *)cmd_save, (uint16_t)(sizeof(cmd_save) - 1u)) == HAL_OK)
               ? 0
               : -1;
}

void DevCh040_onFrame(DevCh040_t *self, const uint8_t *data, uint16_t len) {
    uint8_t idx;
    uint16_t copy_len;

    if (self == NULL || data == NULL || len == 0u) {
        return;
    }
    if (len > DEV_CH040_FRAME_MAX) {
        len = DEV_CH040_FRAME_MAX; /* 模组只会更短，超了说明串口收到脏数据 */
    }

    /* 双缓冲：ISR 写另一块，service 读当前块，不会互相踩。 */
    idx = (uint8_t)(self->bank_idx ^ 1u);
    copy_len = len;
    for (uint16_t i = 0; i < copy_len; i++) {
        self->bank[idx][i] = data[i];
    }
    self->bank_len[idx] = copy_len;
    self->bank_idx = idx;
    self->seq++;
}

void DevCh040_service(DevCh040_t *self, uint32_t now_ms) {
    uint8_t idx;
    uint16_t len;
    uint16_t offset;
    uint8_t seq;
    const uint8_t *frame;
    float acc[3];
    float gyro[3];
    float roll;
    float pitch;
    float yaw;

    if (self == NULL) {
        return;
    }

    seq = self->seq;
    if (seq != self->seq_seen) {
        idx = self->bank_idx;
        len = self->bank_len[idx];
        frame = self->bank[idx];

        if (ch040_find_header(frame, len, &offset) == 0) {
            const uint8_t *p = &frame[offset];

            acc[0] = dev_f32_le(&p[DEV_CH040_OFF_ACC]);
            acc[1] = dev_f32_le(&p[DEV_CH040_OFF_ACC + 4u]);
            acc[2] = dev_f32_le(&p[DEV_CH040_OFF_ACC + 8u]);
            gyro[0] = dev_f32_le(&p[DEV_CH040_OFF_GYRO]);
            gyro[1] = dev_f32_le(&p[DEV_CH040_OFF_GYRO + 4u]);
            gyro[2] = dev_f32_le(&p[DEV_CH040_OFF_GYRO + 8u]);
            roll = dev_f32_le(&p[DEV_CH040_OFF_ANGLE]);
            pitch = dev_f32_le(&p[DEV_CH040_OFF_ANGLE + 4u]);
            yaw = dev_f32_le(&p[DEV_CH040_OFF_ANGLE + 8u]);

            if (ch040_value_ok(acc[0], CH040_ACC_LIMIT) && ch040_value_ok(acc[1], CH040_ACC_LIMIT) &&
                ch040_value_ok(acc[2], CH040_ACC_LIMIT) && ch040_value_ok(gyro[0], CH040_GYRO_LIMIT) &&
                ch040_value_ok(gyro[1], CH040_GYRO_LIMIT) && ch040_value_ok(gyro[2], CH040_GYRO_LIMIT) &&
                ch040_value_ok(roll, CH040_ANGLE_LIMIT) && ch040_value_ok(pitch, CH040_ANGLE_LIMIT) &&
                ch040_value_ok(yaw, CH040_ANGLE_LIMIT)) {
                uint8_t i;

                if (self->seq != seq) {
                    return; /* 解析途中来了新帧，这一份作废 */
                }
                for (i = 0; i < 3u; i++) {
                    self->state.acc[i] = acc[i];
                    self->state.gyro[i] = gyro[i];
                }
                self->state.roll = roll;
                self->state.pitch = pitch;
                while (yaw < 0.0f) {
                    yaw += 360.0f;
                }
                while (yaw >= 360.0f) {
                    yaw -= 360.0f;
                }
                self->state.yaw = yaw;
                self->state.online = 1u;
                self->state.last_rx_ms = now_ms;
                self->state.frame_count++;
                self->seq_seen = seq;
            } else {
                self->state.bad_count++;
                self->seq_seen = seq;
            }
        } else {
            self->state.bad_count++;
            self->seq_seen = seq;
        }
    }

    if (self->state.online != 0u &&
        (uint32_t)(now_ms - self->state.last_rx_ms) > self->timeout_ms) {
        self->state.online = 0u;
    }
}
