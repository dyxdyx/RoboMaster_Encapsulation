#ifndef DEVICE_DJI_H
#define DEVICE_DJI_H

#include "bsp.h"

/*
 * 大疆 C620 / C610 电调（M3508 / M2006），电流闭环模式。
 *
 * 硬件规则（不是我们定的，照着来）：
 *   - 一帧控制 4 台。0x200 组反馈是 0x201..0x204，0x1FF 组反馈是 0x205..0x208。
 *   - 每帧 8 字节，四路各一个 int16 大端电流原值：-16384..16384 对应满量程电流。
 *     满量程按电调型号：C620(M3508) 20A，C610(M2006) 10A；用 DevDji_initEx 指定。
 *   - 反馈帧 7 字节有效：角度 0..8191、转速 rpm、实际电流原值、温度。
 *
 * 用法：
 *   static DevDjiGroup_t wheel;
 *
 *   DevDji_init(&wheel, &can2, 0x200);    // 必须在 BspFdcan_start 之前
 *   ...
 *   DevDji_setCurrent(&wheel, 0, 2.5f);   // 控制周期里写目标
 *   DevDji_flush(&wheel);                 // 一个周期发一次，四台一起走
 *   DevDji_service(&wheel, Dev_millis()); // 判离线、更新反馈
 *
 * init 里要注册订阅，所以必须在总线启动之前调用。订阅本身支持后加，
 * 但晚注册会丢掉开头几帧反馈。
 */

#define DEV_DJI_MOTORS 4          /* 一组 4 台，编号由电调固件决定 */
#define DEV_DJI_TIMEOUT_MS 100    /* 反馈断这么久判离线 */
#define DEV_DJI_CURRENT_MAX 20.0f      /* 兼容旧名：默认按 C620 20A */
#define DEV_DJI_CURRENT_MAX_C620 20.0f /* C620 / M3508 满量程电流，A */
#define DEV_DJI_CURRENT_MAX_C610 10.0f /* C610 / M2006 满量程电流，A */
#define DEV_DJI_RAW_MAX 16384          /* 满量程对应的原值 */

/* 一台电机的对外状态。业务只读这些字段。 */
typedef struct {
    int16_t cmd_raw;     /* 本周期要下发的原值，flush 读它 */
    int16_t fb_angle;    /* 机械角 0..8191，一圈 8192 */
    int16_t fb_speed;    /* 转子转速，rpm */
    int16_t fb_current;  /* 反馈电流原值，不是安培 */
    uint8_t fb_temp;     /* 摄氏度 */
    uint32_t last_rx_ms;
    uint8_t online;      /* 1 在线 */
    uint8_t rx_seq_seen; /* 内部用：已经解析到哪一帧 */
} DevDjiMotor_t;

/* 中断和任务之间的信箱。seq 只由中断递增，任务只读。 */
typedef struct {
    volatile uint8_t seq;
    uint8_t data[8];
} DevDjiMailbox_t;

typedef struct {
    BspFdcan_t *bus;  /* 挂在哪一路 FDCAN 上 */
    uint32_t tx_id;   /* 0x200 或 0x1FF */
    uint32_t rx_base; /* 0x201 或 0x205 */
    uint32_t timeout_ms;
    float current_max; /* 满量程电流，A（C620 20 / C610 10） */

    DevDjiMotor_t motor[DEV_DJI_MOTORS];
    DevDjiMailbox_t mb[DEV_DJI_MOTORS]; /* 内部用，业务不要碰 */

    uint32_t tx_count; /* 调过多少次 flush */
    uint32_t tx_fail;  /* 其中失败多少次，总线健康度就看这个 */
} DevDjiGroup_t;

/*
 * 登记一组 4 台，并按反馈 ID 注册订阅。
 * tx_id 只接受 0x200 和 0x1FF。句柄为空、ID 不对、订阅表满都返回 -1。
 * 兼容入口：电流满量程按 C620 的 20A。
 */
int DevDji_init(DevDjiGroup_t *self, BspFdcan_t *bus, uint32_t tx_id);

/*
 * 指定电流满量程。C620/M3508 传 DEV_DJI_CURRENT_MAX_C620(20A)，
 * C610/M2006 传 DEV_DJI_CURRENT_MAX_C610(10A)。current_max 必须大于 0。
 */
int DevDji_initEx(DevDjiGroup_t *self, BspFdcan_t *bus, uint32_t tx_id, float current_max);

/* 按安培写目标电流，内部换算成原值并夹在 ±16384。index 0..3。 */
void DevDji_setCurrent(DevDjiGroup_t *self, uint8_t index, float amps);

/* 直接写原值，给标定和开环测试用。同样夹在 ±16384。 */
void DevDji_setRaw(DevDjiGroup_t *self, uint8_t index, int16_t raw);

/*
 * 把四台的目标电流组成一帧发出去。一个控制周期调一次。
 * 成功 0，总线没起或发送 FIFO 满返回 -1 且不重发，等下一拍。
 */
int DevDji_flush(DevDjiGroup_t *self);

/*
 * 取中断收到的反馈并判离线。now_ms 由调用方给，保证同一周期内所有设备用同一个时刻。
 * 反馈断超过 timeout_ms 时 online 清零，cmd_raw 不清，恢复后继续按原目标跑。
 */
void DevDji_service(DevDjiGroup_t *self, uint32_t now_ms);

#endif
