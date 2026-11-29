#ifndef DEVICE_REFEREE_H
#define DEVICE_REFEREE_H

#include "bsp.h"

/*
 * 裁判系统串口（USART3 115200），累加字节流、切帧、校验、填字段。
 *
 * 帧格式：
 *   A5 | len(u16 小端) | seq | CRC8 | cmd(u16 小端) | data[len] | CRC16(u16 小端)
 *   frame_len = len + 9，len ≤ 119。
 *   CRC8：初值 0xFF，多项式 0x8C，覆盖 A5 起的 4 个字节（含自己之前那 4 字节，不含 CRC8）。
 *   CRC16：初值 0xFFFF，多项式 0x7C07，覆盖 frame_len-2 字节。
 *
 * 支持的 cmd：
 *   0x0001 比赛状态：+0 低 4 位 game_type、高 4 位 game_progress；
 *          +1..2 stage_remain_time；+3..10 timestamp(8B)
 *   0x0201 机器人状态：+0 id、+1 level、+2..3 剩余血量、+4..5 满血、
 *          +6..7 冷却率、+8..9 冷却上限、+10..11 底盘功率上限、+12 输出位
 *   0x0202 功率热量：+0..1 电压 mV、+2..3 电流 mA、+4..7 底盘功率 float、
 *          +8..9 缓冲能量、+10..11 17mm 热量 1、+12..13 17mm 热量 2、+14..15 42mm 热量
 *   0x0206 受伤：+0 低 4 位装甲号、高 4 位原因
 *   0x0207 发射：+0 弹种、+1 发射序号、+2 射频、+3..6 初速 float
 *
 * 字节流用环形缓冲收，service 里滑窗找 A5、校验、派发。CRC 不过就丢 1 字节继续找，
 * 不整段清空 —— 串口上偶发一个坏字节不该让后面所有帧都延迟。
 */

#define DEV_REFEREE_FIFO_SIZE 600
#define DEV_REFEREE_MAX_LEN 119
#define DEV_REFEREE_HEAD 0xA5u
#define DEV_REFEREE_TIMEOUT_MS 500

typedef struct {
    uint8_t game_type;
    uint8_t game_progress;
    uint16_t stage_remain_time;

    uint8_t robot_id;
    uint8_t level;
    uint16_t remain_hp;
    uint16_t max_hp;
    uint16_t cooling_rate;
    uint16_t cooling_limit;
    uint16_t chassis_power_limit;
    uint8_t gimbal_output;
    uint8_t chassis_output;
    uint8_t shooter_output;

    uint16_t voltage_mv;
    uint16_t current_ma;
    float chassis_power_w;
    uint16_t buffer_energy;
    uint16_t heat_17mm_1;
    uint16_t heat_17mm_2;
    uint16_t heat_42mm;

    uint8_t armor_id;
    uint8_t armor_reason;

    uint8_t bullet_type;
    uint8_t shooter_number;
    uint8_t launching_frequency;
    float initial_speed;

    uint32_t last_rx_ms;
    uint8_t online;
    uint32_t frame_count;
    uint32_t crc_fail;
} DevRefereeState_t;

typedef struct {
    BspUart_t *port;
    uint32_t timeout_ms;

    uint8_t fifo[DEV_REFEREE_FIFO_SIZE];
    volatile uint16_t head; /* 写位置 */
    volatile uint16_t tail; /* 读位置 */
    volatile uint8_t seq;

    DevRefereeState_t state;
} DevReferee_t;

int DevReferee_init(DevReferee_t *self, BspUart_t *port);

/* 在 BspUart 的接收回调里调用。 */
void DevReferee_onBytes(DevReferee_t *self, const uint8_t *data, uint16_t len);

/* 切帧、校验、更新状态、判离线。 */
void DevReferee_service(DevReferee_t *self, uint32_t now_ms);

#endif
