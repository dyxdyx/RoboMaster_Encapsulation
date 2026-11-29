#ifndef DEVICE_BM_H
#define DEVICE_BM_H

#include "bsp.h"

/*
 * 本末（BM）电机，电流闭环模式。协议是从旧工程驱动反推的，没有实测过。
 *
 * 帧格式：
 *   控制 0x032 管 1~4 号，0x033 管 5~8 号，8 字节 = 四路 int16 大端电流原值。
 *   反馈 0x097~0x09E 每台一个 ID，8 字节：
 *     [0..1] 转速 int16 大端，×0.1（度/秒）
 *     [2..3] 电流 int16 大端，原值
 *     [4..5] 编码器 int16 大端，×0.01098666（度，0~360）
 *     [6]    故障码
 *     [7]    控制模式
 *
 * 反推意味着两件事要提前知道：
 *   1. 电流原值到安培的比例没有可靠来源，所以对外只给原值，标定留给你。
 *   2. 编码器是单圈绝对值，跨圈要自己累加，本模块不做（避免猜齿比）。
 *
 * 用法和 DJI 那组一样：init（总线启动前）→ setCurrent → flush → service。
 */

#define DEV_BM_MOTORS 4          /* 一个控制 ID 管 4 台 */
#define DEV_BM_TIMEOUT_MS 100    /* 反馈断这么久判离线 */
#define DEV_BM_ECD_SCALE 0.01098666f /* 编码器原值到度 */
#define DEV_BM_SPEED_SCALE 0.1f  /* 转速原值到度/秒 */

typedef struct {
    int16_t cmd_raw;      /* 本周期的目标电流原值 */
    int16_t fb_speed_raw; /* 反馈转速原值 */
    float fb_speed_dps;   /* 反馈转速，度/秒 */
    int16_t fb_current_raw;
    int16_t fb_ecd_raw;
    float fb_ecd_deg;     /* 单圈角度，0~360 */
    uint8_t error_code;
    uint8_t control_mode;
    uint32_t last_rx_ms;
    uint8_t online;
    uint8_t seq_seen;
} DevBmMotor_t;

typedef struct {
    volatile uint8_t seq;
    uint8_t data[8];
} DevBmMailbox_t;

typedef struct {
    BspFdcan_t *bus;
    uint32_t tx_id;   /* 0x032 或 0x033 */
    uint32_t rx_base; /* 0x097 或 0x09B */
    uint32_t timeout_ms;

    DevBmMotor_t motor[DEV_BM_MOTORS];
    DevBmMailbox_t mb[DEV_BM_MOTORS];

    uint32_t tx_count;
    uint32_t tx_fail;
} DevBmGroup_t;

/* 登记一组 4 台。tx_id 只接受 0x032 / 0x033。 */
int DevBm_init(DevBmGroup_t *self, BspFdcan_t *bus, uint32_t tx_id);

/* 写目标电流原值。index 0..3。 */
void DevBm_setCurrent(DevBmGroup_t *self, uint8_t index, int16_t raw);

/* 一个控制周期发一次，四台合帧。失败返回 -1，不重发。 */
int DevBm_flush(DevBmGroup_t *self);

/* 取反馈、判离线、推进 seq。 */
void DevBm_service(DevBmGroup_t *self, uint32_t now_ms);

/*
 * 设 8 台的控制模式（0x105，8 字节，每字节一台）。
 * 这类参数帧和电流帧不同：写错一次可能让电机进未知模式，所以不做周期发送，只能显式调。
 */
int DevBm_setMode(DevBmGroup_t *self, const uint8_t mode[8]);

/* 改一台的 CAN ID（0x108）。改完记得重新 init 订阅。 */
int DevBm_setId(DevBmGroup_t *self, uint8_t new_id);

/* 恢复出厂参数（0x109）。IO 含义见厂商手册。 */
int DevBm_factoryReset(DevBmGroup_t *self, uint8_t io);

#endif
