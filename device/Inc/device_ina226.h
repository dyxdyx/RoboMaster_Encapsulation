#ifndef DEVICE_INA226_H
#define DEVICE_INA226_H

#include "bsp.h"

/*
 * INA226 电压/电流监测。I2C 7 位地址 0x40（旧代码写成 0x80，那是把读写位算进去了）。
 *
 * 寄存器：0x00 配置、0x01 分流电压、0x02 总线电压、0x03 功率、0x04 电流、
 *         0x05 校准、0x06 报警掩码、0x07 报警值、0xFE 厂商 ID、0xFF 芯片 ID。
 * 读回两字节大端。
 *
 * 换算（固定 LSB，和校准值挂钩，所以校准值必须按分流电阻算）：
 *   总线电压 = raw × 1.25 mV
 *   分流电压 = raw × 2.5 µV
 *   电流     = raw × current_lsb（由校准寄存器决定）
 *   功率     = raw × 25 × current_lsb
 *
 * 校准：CAL = 0.00512 / (current_lsb × Rshunt)。例如 Rshunt=0.002 Ω、current_lsb=1 mA
 * → CAL = 0.00512 / (0.001 × 0.002) = 2560。
 *
 * 现在工程里没接这颗芯片，但库要能直接用：init 里写配置和校准，read 里取四个量。
 */

#define DEV_INA226_ADDR_DEFAULT 0x40u
#define DEV_INA226_REG_CONFIG 0x00u
#define DEV_INA226_REG_SHUNT_V 0x01u
#define DEV_INA226_REG_BUS_V 0x02u
#define DEV_INA226_REG_POWER 0x03u
#define DEV_INA226_REG_CURRENT 0x04u
#define DEV_INA226_REG_CALIB 0x05u
#define DEV_INA226_REG_MASK 0x06u
#define DEV_INA226_REG_ALERT 0x07u
#define DEV_INA226_REG_MANUF 0xFEu
#define DEV_INA226_REG_DIE 0xFFu

#define DEV_INA226_BUS_LSB_V 0.00125f
#define DEV_INA226_SHUNT_LSB_V 0.0000025f

typedef struct {
    BspI2c_t *bus;
    uint8_t addr7;
    float shunt_ohm;
    float current_lsb_a;
    uint16_t calib;

    float bus_v;
    float shunt_v;
    float current_a;
    float power_w;
    uint8_t online;
    uint32_t last_read_ms;
    uint32_t error_count;
} DevIna226_t;

/*
 * addr7 传 0 用默认 0x40。current_lsb_a 建议 1 mA 或 0.5 mA，太大精度差、太小溢出。
 * 返回 -1 表示 I2C 没应答或校准值超出 16 位。
 */
int DevIna226_init(DevIna226_t *self, BspI2c_t *bus, uint16_t addr7, float shunt_ohm,
                   float current_lsb_a);

/* 读四个量并换算。返回 0 成功。 */
int DevIna226_read(DevIna226_t *self, uint32_t now_ms);

/* 读厂商 ID / 芯片 ID（0x5449 / 0x2260），用来确认总线上真有这颗芯片。 */
int DevIna226_probe(DevIna226_t *self);

#endif
