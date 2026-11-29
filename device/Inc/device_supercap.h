#ifndef DEVICE_SUPERCAP_H
#define DEVICE_SUPERCAP_H

#include "bsp.h"

/*
 * 超级电容控制板（0x061 发 / 0x300 收）。
 *
 * 发 0x061，8 字节：
 *   [0] bit0 enableDCDC、bit1 systemRestart、bit5 clearError、
 *       bit6 enableActiveChargingLimit、bit7 useNewFeedbackMessage
 *   [1..2] 裁判系统功率上限，u16 小端
 *   [3..4] 缓冲能量，u16 小端
 *   [5]    主动充电限幅比（旧代码固定 250）
 *   [6..7] 保留
 *
 * 收 0x300，8 字节：
 *   [0] bit0..1 err_state、bit2..3 capacitor_state、bit4..5 recharge_state、
 *       bit6 received、bit7 power_on
 *   [1..2] 底盘功率原值 u16 小端
 *   [3..4] 裁判功率原值 u16 小端
 *   [5..6] 功率上限原值 u16 小端
 *   [7]    电容剩余能量百分比
 *   功率 = (raw - 16384) / 64，单位瓦。
 *
 * 旧代码里 `message[2] = limit << 8` 赋给 uint8_t 是截断写法，结果恒为 0；
 * 它能跑只是因为 limit 不超过 50（高字节本来就是 0）。这里统一用 (uint8_t)(v >> 8)。
 */

#define DEV_SUPERCAP_TIMEOUT_MS 200
#define DEV_SUPERCAP_POWER_OFFSET 16384.0f
#define DEV_SUPERCAP_POWER_SCALE 64.0f

#define DEV_SUPERCAP_FLAG_DCDC 0x01u
#define DEV_SUPERCAP_FLAG_RESTART 0x02u
#define DEV_SUPERCAP_FLAG_CLEAR_ERROR 0x20u
#define DEV_SUPERCAP_FLAG_CHARGE_LIMIT 0x40u
#define DEV_SUPERCAP_FLAG_NEW_FEEDBACK 0x80u

typedef struct {
    uint8_t flags;          /* 上面那几个 bit 的组合 */
    uint16_t power_limit_w; /* 裁判系统给的功率上限 */
    uint16_t buffer_energy; /* 缓冲能量 */
    uint8_t charge_ratio;   /* 主动充电限幅比 */
} DevSupercapCmd_t;

typedef struct {
    uint8_t err_state;
    uint8_t capacitor_state;
    uint8_t recharge_state;
    uint8_t received;
    uint8_t power_on;
    float chassis_power_w;
    float referee_power_w;
    float power_limit_w;
    uint8_t energy_percent;
    uint8_t seq;
    uint32_t last_rx_ms;
    uint8_t online;
} DevSupercapFb_t;

typedef struct {
    BspFdcan_t *bus;
    uint32_t tx_id; /* 0x061 */
    uint32_t timeout_ms;

    DevSupercapCmd_t cmd;
    DevSupercapFb_t fb;

    volatile uint8_t seq;
    uint8_t mb[8];

    uint32_t tx_count;
    uint32_t tx_fail;
} DevSupercap_t;

int DevSupercap_init(DevSupercap_t *self, BspFdcan_t *bus);

/* 设定本周期要发的功率上限与缓冲能量，同时把 flags 里的对应位保持有效。 */
void DevSupercap_setLimits(DevSupercap_t *self, uint16_t power_limit_w, uint16_t buffer_energy);

void DevSupercap_setFlags(DevSupercap_t *self, uint8_t flags);

/* 每个控制周期发一次。 */
int DevSupercap_flush(DevSupercap_t *self);

/* 取反馈、判离线。 */
void DevSupercap_service(DevSupercap_t *self, uint32_t now_ms);

#endif
