#include "device_supercap.h"

#include "device_util.h"

#if defined(BSP_FDCAN_H)

static void supercap_on_frame(const BspFdcanMsg_t *msg, void *context) {
    DevSupercap_t *self = (DevSupercap_t *)context;
    uint8_t i;

    if (self == NULL || msg == NULL || msg->len < 8u) {
        return;
    }
    for (i = 0; i < 8u; i++) {
        self->mb[i] = msg->data[i];
    }
    self->seq++;
}

int DevSupercap_init(DevSupercap_t *self, BspFdcan_t *bus) {
    uint32_t i;

    if (self == NULL || bus == NULL) {
        return -1;
    }

    for (i = 0; i < (uint32_t)sizeof(*self); i++) {
        ((uint8_t *)self)[i] = 0u;
    }

    self->bus = bus;
    self->tx_id = 0x061u;
    self->timeout_ms = DEV_SUPERCAP_TIMEOUT_MS;
    self->cmd.charge_ratio = 250u; /* 旧代码的固定值，先保持一致 */

    if (BspFdcan_subscribe(bus, 0x300u, 0x7FFu, self, supercap_on_frame) != 0) {
        return -1;
    }
    return 0;
}

void DevSupercap_setLimits(DevSupercap_t *self, uint16_t power_limit_w, uint16_t buffer_energy) {
    if (self == NULL) {
        return;
    }
    self->cmd.power_limit_w = power_limit_w;
    self->cmd.buffer_energy = buffer_energy;
}

void DevSupercap_setFlags(DevSupercap_t *self, uint8_t flags) {
    if (self == NULL) {
        return;
    }
    self->cmd.flags = flags;
}

int DevSupercap_flush(DevSupercap_t *self) {
    uint8_t data[8];
    int result;

    if (self == NULL || self->bus == NULL) {
        return -1;
    }

    data[0] = self->cmd.flags;
    dev_put_u16_le(&data[1], self->cmd.power_limit_w);
    dev_put_u16_le(&data[3], self->cmd.buffer_energy);
    data[5] = self->cmd.charge_ratio;
    data[6] = 0u;
    data[7] = 0u;

    self->tx_count++;
    result = BspFdcan_sendStd(self->bus, self->tx_id, data, 8u);
    if (result != 0) {
        self->tx_fail++;
    }
    return result;
}

void DevSupercap_service(DevSupercap_t *self, uint32_t now_ms) {
    uint8_t seq;
    uint16_t chassis_raw;
    uint16_t referee_raw;
    uint16_t limit_raw;
    uint8_t status;

    if (self == NULL) {
        return;
    }

    seq = self->seq;
    if (seq == self->fb.seq) {
        if (self->fb.online != 0u &&
            (uint32_t)(now_ms - self->fb.last_rx_ms) > self->timeout_ms) {
            self->fb.online = 0u;
        }
        return;
    }

    status = self->mb[0];
    chassis_raw = dev_u16_le(&self->mb[1]);
    referee_raw = dev_u16_le(&self->mb[3]);
    limit_raw = dev_u16_le(&self->mb[5]);

    if (self->seq != seq) {
        return; /* 读的过程中被中断改了，下一轮再取 */
    }

    self->fb.err_state = (uint8_t)(status & 0x03u);
    self->fb.capacitor_state = (uint8_t)((status >> 2) & 0x03u);
    self->fb.recharge_state = (uint8_t)((status >> 4) & 0x03u);
    self->fb.received = (uint8_t)((status >> 6) & 0x01u);
    self->fb.power_on = (uint8_t)((status >> 7) & 0x01u);
    self->fb.chassis_power_w =
        ((float)chassis_raw - DEV_SUPERCAP_POWER_OFFSET) / DEV_SUPERCAP_POWER_SCALE;
    self->fb.referee_power_w =
        ((float)referee_raw - DEV_SUPERCAP_POWER_OFFSET) / DEV_SUPERCAP_POWER_SCALE;
    self->fb.power_limit_w =
        ((float)limit_raw - DEV_SUPERCAP_POWER_OFFSET) / DEV_SUPERCAP_POWER_SCALE;
    self->fb.energy_percent = self->mb[7];
    self->fb.last_rx_ms = now_ms;
    self->fb.online = 1u;
    self->fb.seq = seq;
}

#endif
