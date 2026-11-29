#ifndef DEVICE_LK_H
#define DEVICE_LK_H

#include "bsp.h"

/*
 * 瓴控 MF6010（LK）电机，电流模式。协议从旧工程反推，未实测。
 *
 * 帧格式：
 *   控制 0x280，8 字节 = 四路 int16 **小端**电流（-2000~2000 对应 -20~20 A）。
 *   反馈 0x141~0x144（第二组 0x145~0x148），8 字节：
 *     [0]    帧头，必须 0xA1，不是就当丢帧
 *     [1]    温度，摄氏度
 *     [2..3] iq，int16 小端，单位 0.01 A
 *     [4..5] 转速，int16 小端，单位 1 dps（度/秒）
 *     [6..7] 编码器，u16 小端，0~65535 对应 0~360 度
 *
 * 编码器是单圈绝对值：跨圈必须自己拼。本模块按相邻两帧的差跨越 ±180 度来累加圈数，
 * 这个做法在转速低于“半圈/帧周期”时成立。帧率 1 kHz 时约 180000 dps 才失效，够用。
 *
 * 使能：往 0x141 先发 0x88 再发 0x9C（首字节，其余填 0），旧代码就这么干的。
 */

#define DEV_LK_MOTORS 4
#define DEV_LK_TIMEOUT_MS 100
#define DEV_LK_ECD_SCALE 0.0054931640625f /* 360 / 65536 */
#define DEV_LK_IQ_SCALE 0.01f

typedef struct {
    int16_t cmd_raw;
    uint8_t temperature;
    int16_t iq_raw;
    float iq_a;
    int16_t vel_raw;
    float vel_dps;
    uint16_t ecd_raw;
    float ecd_deg;   /* 单圈 0~360 */
    float pos_deg;   /* 多圈累加后的绝对角度 */
    int32_t turns;   /* 已累计的圈数 */
    uint32_t last_rx_ms;
    uint8_t online;
    uint8_t seq_seen;
} DevLkMotor_t;

typedef struct {
    volatile uint8_t seq;
    uint8_t data[8];
} DevLkMailbox_t;

typedef struct {
    BspFdcan_t *bus;
    uint32_t tx_id;   /* 固定 0x280 */
    uint32_t rx_base; /* 0x141 或 0x145 */
    uint32_t timeout_ms;

    DevLkMotor_t motor[DEV_LK_MOTORS];
    DevLkMailbox_t mb[DEV_LK_MOTORS];

    uint32_t tx_count;
    uint32_t tx_fail;
} DevLkGroup_t;

/* rx_base 只接受 0x141 或 0x145。 */
int DevLk_init(DevLkGroup_t *self, BspFdcan_t *bus, uint32_t rx_base);

/* 使能序列：0x88 再 0x9C。上电后调一次。 */
int DevLk_start(DevLkGroup_t *self);

/* 毫安级电流指令，-2000~2000。 */
void DevLk_setCurrent(DevLkGroup_t *self, uint8_t index, int16_t milli_amps);

int DevLk_flush(DevLkGroup_t *self);

void DevLk_service(DevLkGroup_t *self, uint32_t now_ms);

#endif
