#include "device_referee.h"

#include "device_util.h"

/* 裁判系统的两个 CRC：都是自左向右，不取反。115200 下逐位算也够快。 */
static uint8_t referee_crc8(const uint8_t *data, uint32_t len) {
    uint8_t crc = 0xFFu;
    uint32_t i;
    uint8_t bit;

    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (bit = 0u; bit < 8u; bit++) {
            if ((crc & 0x80u) != 0u) {
                crc = (uint8_t)((crc << 1) ^ 0x8Cu);
            } else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }
    return crc;
}

static uint16_t referee_crc16(const uint8_t *data, uint32_t len) {
    uint16_t crc = 0xFFFFu;
    uint32_t i;
    uint8_t bit;

    for (i = 0; i < len; i++) {
        crc ^= data[i];
        for (bit = 0u; bit < 8u; bit++) {
            if ((crc & 0x0001u) != 0u) {
                crc = (uint16_t)((crc >> 1) ^ 0x8408u);
            } else {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

/* 环形缓冲里按下标取一个字节。 */
static uint8_t rf_at(const DevReferee_t *self, uint16_t index) {
    return self->fifo[(uint16_t)((self->tail + index) % DEV_REFEREE_FIFO_SIZE)];
}

/* 把缓冲区里从 offset 开始的 n 个字节复制出来，给 CRC 和解析用。 */
static void rf_copy(const DevReferee_t *self, uint16_t offset, uint8_t *dst, uint16_t n) {
    uint16_t i;

    for (i = 0; i < n; i++) {
        dst[i] = rf_at(self, (uint16_t)(offset + i));
    }
}

int DevReferee_init(DevReferee_t *self, BspUart_t *port) {
    uint32_t i;

    if (self == NULL || port == NULL) {
        return -1;
    }
    for (i = 0; i < (uint32_t)sizeof(*self); i++) {
        ((uint8_t *)self)[i] = 0u;
    }
    self->port = port;
    self->timeout_ms = DEV_REFEREE_TIMEOUT_MS;
    return 0;
}

void DevReferee_onBytes(DevReferee_t *self, const uint8_t *data, uint16_t len) {
    uint16_t i;

    if (self == NULL || data == NULL) {
        return;
    }
    for (i = 0; i < len; i++) {
        uint16_t next = (uint16_t)((self->head + 1u) % DEV_REFEREE_FIFO_SIZE);

        if (next == self->tail) {
            /* 满了：丢最旧的一个字节。裁判帧有冗余，丢旧比丢新好。 */
            self->tail = (uint16_t)((self->tail + 1u) % DEV_REFEREE_FIFO_SIZE);
        }
        self->fifo[self->head] = data[i];
        self->head = next;
    }
    self->seq++;
}

/* 解析一帧（cmd 已知，data 指向 payload，len 是 payload 长度）。 */
static void rf_parse(DevRefereeState_t *s, uint16_t cmd, const uint8_t *data, uint16_t len) {
    switch (cmd) {
    case 0x0001u:
        if (len >= 11u) {
            s->game_type = (uint8_t)(data[0] & 0x0Fu);
            s->game_progress = (uint8_t)((data[0] >> 4) & 0x0Fu);
            s->stage_remain_time = dev_u16_le(&data[1]);
        }
        break;
    case 0x0201u:
        if (len >= 13u) {
            s->robot_id = data[0];
            s->level = data[1];
            s->remain_hp = dev_u16_le(&data[2]);
            s->max_hp = dev_u16_le(&data[4]);
            s->cooling_rate = dev_u16_le(&data[6]);
            s->cooling_limit = dev_u16_le(&data[8]);
            s->chassis_power_limit = dev_u16_le(&data[10]);
            s->gimbal_output = (uint8_t)(data[12] & 0x01u);
            s->chassis_output = (uint8_t)((data[12] >> 1) & 0x01u);
            s->shooter_output = (uint8_t)((data[12] >> 2) & 0x01u);
        }
        break;
    case 0x0202u:
        if (len >= 16u) {
            s->voltage_mv = dev_u16_le(&data[0]);
            s->current_ma = dev_u16_le(&data[2]);
            s->chassis_power_w = dev_f32_le(&data[4]);
            s->buffer_energy = dev_u16_le(&data[8]);
            s->heat_17mm_1 = dev_u16_le(&data[10]);
            s->heat_17mm_2 = dev_u16_le(&data[12]);
            s->heat_42mm = dev_u16_le(&data[14]);
        }
        break;
    case 0x0206u:
        if (len >= 1u) {
            s->armor_id = (uint8_t)(data[0] & 0x0Fu);
            s->armor_reason = (uint8_t)((data[0] >> 4) & 0x0Fu);
        }
        break;
    case 0x0207u:
        if (len >= 7u) {
            s->bullet_type = data[0];
            s->shooter_number = data[1];
            s->launching_frequency = data[2];
            s->initial_speed = dev_f32_le(&data[3]);
        }
        break;
    default:
        break;
    }
}

void DevReferee_service(DevReferee_t *self, uint32_t now_ms) {
    uint16_t avail;

    if (self == NULL) {
        return;
    }

    avail = (uint16_t)((self->head + DEV_REFEREE_FIFO_SIZE - self->tail) % DEV_REFEREE_FIFO_SIZE);

    while (avail >= 7u) {
        uint8_t header[7];
        uint16_t payload_len;
        uint16_t frame_len;
        uint16_t cmd;
        uint8_t frame[9 + DEV_REFEREE_MAX_LEN];

        if (rf_at(self, 0u) != DEV_REFEREE_HEAD) {
            self->tail = (uint16_t)((self->tail + 1u) % DEV_REFEREE_FIFO_SIZE);
            avail--;
            continue;
        }

        rf_copy(self, 0u, header, 7u);
        payload_len = dev_u16_le(&header[1]);
        if (payload_len > DEV_REFEREE_MAX_LEN) {
            self->tail = (uint16_t)((self->tail + 1u) % DEV_REFEREE_FIFO_SIZE);
            avail--;
            continue;
        }

        frame_len = (uint16_t)(payload_len + 9u);
        if (avail < frame_len) {
            break; /* 帧还没收全，等下一批字节 */
        }

        rf_copy(self, 0u, frame, frame_len);

        /* CRC8 覆盖 A5、len(2 字节)、seq 共 4 字节，校验字节本身在 frame[4]。 */
        if (referee_crc8(frame, 4u) != frame[4]) {
            self->tail = (uint16_t)((self->tail + 1u) % DEV_REFEREE_FIFO_SIZE);
            avail--;
            self->state.crc_fail++;
            continue;
        }
        if (referee_crc16(frame, (uint32_t)frame_len - 2u) != dev_u16_le(&frame[frame_len - 2u])) {
            self->tail = (uint16_t)((self->tail + 1u) % DEV_REFEREE_FIFO_SIZE);
            avail--;
            self->state.crc_fail++;
            continue;
        }

        cmd = dev_u16_le(&frame[5]);
        rf_parse(&self->state, cmd, &frame[7], payload_len);
        self->state.frame_count++;
        self->state.last_rx_ms = now_ms;
        self->state.online = 1u;

        self->tail = (uint16_t)((self->tail + frame_len) % DEV_REFEREE_FIFO_SIZE);
        avail = (uint16_t)(avail - frame_len);
    }

    if (self->state.online != 0u &&
        (uint32_t)(now_ms - self->state.last_rx_ms) > self->timeout_ms) {
        self->state.online = 0u;
    }
}
