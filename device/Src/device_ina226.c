#include "device_ina226.h"

#include "device_util.h"

static int ina_write_u16(DevIna226_t *self, uint8_t reg, uint16_t value) {
    uint8_t data[2];

    dev_put_u16_be(data, value);
    return BspI2c_writeReg(self->bus, self->addr7, reg, BSP_I2C_REG_8BIT, data, 2u);
}

static int ina_read_u16(DevIna226_t *self, uint8_t reg, uint16_t *value) {
    uint8_t data[2];

    if (BspI2c_readReg(self->bus, self->addr7, reg, BSP_I2C_REG_8BIT, data, 2u) != 0) {
        return -1;
    }
    *value = dev_u16_be(data);
    return 0;
}

int DevIna226_init(DevIna226_t *self, BspI2c_t *bus, uint16_t addr7, float shunt_ohm,
                   float current_lsb_a) {
    uint32_t i;
    float cal;

    if (self == NULL || bus == NULL || shunt_ohm <= 0.0f || current_lsb_a <= 0.0f) {
        return -1;
    }

    cal = 0.00512f / (current_lsb_a * shunt_ohm);
    if (cal < 1.0f || cal > 65535.0f) {
        return -1; /* 校准寄存器装不下，说明分流电阻或 LSB 选得不合理 */
    }

    for (i = 0; i < (uint32_t)sizeof(*self); i++) {
        ((uint8_t *)self)[i] = 0u;
    }

    self->bus = bus;
    self->addr7 = (uint8_t)((addr7 == 0u) ? DEV_INA226_ADDR_DEFAULT : addr7);
    self->shunt_ohm = shunt_ohm;
    self->current_lsb_a = current_lsb_a;
    self->calib = (uint16_t)(cal + 0.5f);

    /*
     * 配置 0x4127：16 次平均、1.1 ms 转换、连续测量总线+分流。
     * 这个值在 5 V 总线上通用；要更快就把 AVG 位调小。
     */
    if (ina_write_u16(self, DEV_INA226_REG_CONFIG, 0x4127u) != 0) {
        self->online = 0;
        return -1;
    }
    if (ina_write_u16(self, DEV_INA226_REG_CALIB, self->calib) != 0) {
        self->online = 0;
        return -1;
    }
    self->online = 1;
    return 0;
}

int DevIna226_read(DevIna226_t *self, uint32_t now_ms) {
    uint16_t bus_raw;
    uint16_t shunt_raw;
    uint16_t current_raw;
    uint16_t power_raw;
    int16_t current_signed;

    if (self == NULL || self->bus == NULL) {
        return -1;
    }

    if (ina_read_u16(self, DEV_INA226_REG_BUS_V, &bus_raw) != 0 ||
        ina_read_u16(self, DEV_INA226_REG_SHUNT_V, &shunt_raw) != 0 ||
        ina_read_u16(self, DEV_INA226_REG_CURRENT, &current_raw) != 0 ||
        ina_read_u16(self, DEV_INA226_REG_POWER, &power_raw) != 0) {
        self->online = 0;
        self->error_count++;
        return -1;
    }

    self->bus_v = (float)bus_raw * DEV_INA226_BUS_LSB_V;
    /* 分流电压寄存器是 16 位无符号，实际电流方向靠电流寄存器判断 */
    self->shunt_v = (float)shunt_raw * DEV_INA226_SHUNT_LSB_V;
    current_signed = (int16_t)current_raw;
    self->current_a = (float)current_signed * self->current_lsb_a;
    self->power_w = (float)power_raw * 25.0f * self->current_lsb_a;
    self->online = 1;
    self->last_read_ms = now_ms;
    return 0;
}

int DevIna226_probe(DevIna226_t *self) {
    uint16_t manuf;
    uint16_t die;

    if (self == NULL || self->bus == NULL) {
        return -1;
    }
    if (ina_read_u16(self, DEV_INA226_REG_MANUF, &manuf) != 0) {
        return -1;
    }
    if (ina_read_u16(self, DEV_INA226_REG_DIE, &die) != 0) {
        return -1;
    }
    /* 厂商 ID 固定 0x5449（"TI"），芯片 ID 是 0x2260。对不上就不是 INA226。 */
    if (manuf != 0x5449u || die != 0x2260u) {
        return -1;
    }
    return 0;
}
