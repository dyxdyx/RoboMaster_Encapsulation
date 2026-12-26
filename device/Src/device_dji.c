#include "device_dji.h"

#include <string.h>

/* 反馈帧只有 7 字节有效，第 8 字节保留。短于这个长度说明不是标准反馈帧。 */
#define DJI_FB_LEN 7

/* 反馈 ID 的编号规则：0x200 组从 0x201 起，0x1FF 组从 0x205 起。 */
static uint32_t dji_rx_base(uint32_t tx_id) {
    return (tx_id == 0x200u) ? 0x201u : 0x205u;
}

/*
 * 订阅回调。运行在 FDCAN 接收中断里。
 * 只把 8 字节搬进信箱再抬 seq，解析全部留到 service，中断里不做除法也不做判断。
 */
static void dji_on_frame(const BspFdcanMsg_t *msg, void *context) {
    DevDjiMailbox_t *mb = (DevDjiMailbox_t *)context;

    if (mb == NULL || msg->len < DJI_FB_LEN) {
        return; /* 长度不对就丢，宁可不更新也不要写半帧 */
    }

    /* 先写数据再抬 seq，任务侧看到 seq 变了就是完整的一帧新数据。 */
    for (uint8_t i = 0; i < 8; i++) {
        mb->data[i] = msg->data[i];
    }
    mb->seq++;
}

int DevDji_init(DevDjiGroup_t *self, BspFdcan_t *bus, uint32_t tx_id) {
    return DevDji_initEx(self, bus, tx_id, DEV_DJI_CURRENT_MAX_C620);
}

int DevDji_initEx(DevDjiGroup_t *self, BspFdcan_t *bus, uint32_t tx_id, float current_max) {
    if (self == NULL || bus == NULL) {
        return -1;
    }
    if (tx_id != 0x200u && tx_id != 0x1FFu) {
        return -1; /* 电调只认这两组，别的 ID 发出去也没人听 */
    }
    if (current_max <= 0.0f) {
        return -1;
    }

    memset(self, 0, sizeof(*self));
    self->bus = bus;
    self->tx_id = tx_id;
    self->rx_base = dji_rx_base(tx_id);
    self->timeout_ms = DEV_DJI_TIMEOUT_MS;
    self->current_max = current_max;

    for (uint8_t i = 0; i < DEV_DJI_MOTORS; i++) {
        /* 一条订阅对应一台，ID 精确匹配，回调拿到的就是这台自己的信箱 */
        if (BspFdcan_subscribe(bus, self->rx_base + i, 0x7FFu, &self->mb[i], dji_on_frame) != 0) {
            return -1; /* 订阅表满，或者总线对象还没 init */
        }
    }
    return 0;
}

void DevDji_setRaw(DevDjiGroup_t *self, uint8_t index, int16_t raw) {
    if (self == NULL || index >= DEV_DJI_MOTORS) {
        return;
    }
    /* 电调对超范围的值不报错，只会饱和，所以在这里先夹住，行为可预期 */
    if (raw > DEV_DJI_RAW_MAX) {
        raw = DEV_DJI_RAW_MAX;
    }
    if (raw < -DEV_DJI_RAW_MAX) {
        raw = -DEV_DJI_RAW_MAX;
    }
    self->motor[index].cmd_raw = raw;
}

void DevDji_setCurrent(DevDjiGroup_t *self, uint8_t index, float amps) {
    float raw;

    if (self == NULL || index >= DEV_DJI_MOTORS) {
        return;
    }

    /* 满量程对应 16384。先夹安培再转换，避免 float 转 int16 时溢出成反号 */
    if (self->current_max <= 0.0f) {
        return;
    }
    if (amps > self->current_max) {
        amps = self->current_max;
    }
    if (amps < -self->current_max) {
        amps = -self->current_max;
    }
    raw = amps * ((float)DEV_DJI_RAW_MAX / self->current_max);
    DevDji_setRaw(self, index, (int16_t)raw);
}

int DevDji_flush(DevDjiGroup_t *self) {
    uint8_t data[8];
    int result;

    if (self == NULL || self->bus == NULL) {
        return -1;
    }

    /* 一帧塞四台，高字节在前。端序由协议定，不依赖本机是小端还是大端。 */
    for (uint8_t i = 0; i < DEV_DJI_MOTORS; i++) {
        int16_t raw = self->motor[i].cmd_raw;
        data[i * 2] = (uint8_t)((uint16_t)raw >> 8);
        data[i * 2 + 1] = (uint8_t)((uint16_t)raw & 0xFFu);
    }

    result = BspFdcan_sendStd(self->bus, self->tx_id, data, 8);
    self->tx_count++;
    if (result != 0) {
        /* 按 bsp 的约定不重发：积压旧电流比丢一帧更危险 */
        self->tx_fail++;
    }
    return result;
}

void DevDji_service(DevDjiGroup_t *self, uint32_t now_ms) {
    if (self == NULL) {
        return;
    }

    for (uint8_t i = 0; i < DEV_DJI_MOTORS; i++) {
        DevDjiMotor_t *m = &self->motor[i];
        DevDjiMailbox_t *mb = &self->mb[i];
        uint8_t seq0;
        uint8_t seq1;
        uint8_t b[8];

        seq0 = mb->seq;
        if (seq0 == m->rx_seq_seen) {
            /* 这拍没有新帧，只需要判离线。无符号相减，回绕也成立。 */
            if (m->online != 0 && (uint32_t)(now_ms - m->last_rx_ms) > self->timeout_ms) {
                m->online = 0;
            }
            continue;
        }

        /* 单写单读，但拷贝期间可能被中断再覆盖一次，所以前后各读一次 seq */
        for (uint8_t k = 0; k < 8; k++) {
            b[k] = mb->data[k];
        }
        seq1 = mb->seq;
        if (seq0 != seq1) {
            continue; /* 拷到一半被新帧覆盖，下一拍再读，不献上半帧 */
        }

        /* 协议固定大端：角度、转速、电流、温度 */
        m->fb_angle = (int16_t)(((uint16_t)b[0] << 8) | b[1]);
        m->fb_speed = (int16_t)(((uint16_t)b[2] << 8) | b[3]);
        m->fb_current = (int16_t)(((uint16_t)b[4] << 8) | b[5]);
        m->fb_temp = b[6];
        m->last_rx_ms = now_ms;
        m->online = 1;
        m->rx_seq_seen = seq0;
    }
}
