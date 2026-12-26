#ifndef DEVICE_DM_H
#define DEVICE_DM_H

#include "bsp.h"

/*
 * 达妙 DM-J8009 / DM-J4310，MIT 模式。
 *
 * 发送 ID 和反馈 ID 不一定是同一个：
 *   底盘 J8009：发 0x040~0x043，反馈 0x050~0x053（老底盘 Wheel 工程）。
 *   云台 J4310：发 0x020（老代码写 0x02），反馈 0x001（老云台工程）。
 * 量程也不同：J8009 扭矩 ±54 N·m，DM4310 扭矩 ±10 N·m。
 * 用 DevDm_initEx 指定独立的 tx/rx ID 和型号；DevDm_init 是兼容入口（收发同 ID、J8009）。
 *
 * 下发 8 字节位域，全部大端、高位在前：
 *   pos 16 位 | vel 12 位 | kp 12 位 | kd 12 位 | torque 12 位
 * 字节布局（和旧代码一致）：
 *   [0] pos>>8          [1] pos&0xFF
 *   [2] vel>>4          [3] (vel&0xF)<<4 | kp>>8
 *   [4] kp&0xFF         [5] kd>>4
 *   [6] (kd&0xF)<<4 | torque>>8
 *   [7] torque&0xFF
 *
 * 物理量范围：pos ±3.141593 rad、vel ±30 rad/s、kp 0~500、kd 0~5、torque 按型号取 ±54 或 ±10 N·m。
 *
 * 反馈 8 字节：
 *   [0] 低 4 位电机 ID / 高 4 位状态
 *   [1..2] pos 16 位，[3..4] 高 12 位是 vel，[4] 低 4 位 + [5] 是 torque
 *   [6] MOS 温度、[7] 线圈温度
 *
 * 特殊帧（8 字节，前 7 字节全 0xFF）：
 *   [7]=0xFC 使能、0xFD 失能、0xFE 清故障并置零。
 *
 * 用法（每台电机一个对象）：
 *   DevDm_initEx(&j1, &can1, 0x040, 0x050, DEV_DM_J8009);
 *   DevDm_enable(&j1);
 *   DevDm_setMit(&j1, 0.5f, 0.f, 30.f, 0.5f, 0.f);
 *   DevDm_flush(&j1);
 *   DevDm_service(&j1, Dev_millis());
 */

#define DEV_DM_TIMEOUT_MS 100

#define DEV_DM_P_MIN (-3.141593f)
#define DEV_DM_P_MAX (3.141593f)
#define DEV_DM_V_MIN (-30.0f)
#define DEV_DM_V_MAX (30.0f)
#define DEV_DM_KP_MIN 0.0f
#define DEV_DM_KP_MAX 500.0f
#define DEV_DM_KD_MIN 0.0f
#define DEV_DM_KD_MAX 5.0f
#define DEV_DM_T_MIN (-54.0f)
#define DEV_DM_T_MAX (54.0f)
#define DEV_DM_4310_T_MIN (-10.0f)
#define DEV_DM_4310_T_MAX (10.0f)

typedef enum {
    DEV_DM_J8009 = 0, /* 底盘关节电机，扭矩 ±54 N·m，老底盘发 0x040~0x043 / 收 0x050~0x053 */
    DEV_DM_4310 = 1,  /* 云台俯仰电机，扭矩 ±10 N·m，老云台发 0x02 / 收 0x001 */
} DevDmModel_t;

typedef struct {
    uint8_t motor_id; /* 反馈 ID（rx_id），保留旧字段名 */
    uint8_t state;    /* 反馈里的状态半字节 */
    float pos_rad;
    float vel_rad_s;
    float torque_nm;
    float temp_mos;
    float temp_coil;
    uint32_t last_rx_ms;
    uint8_t online;

    /* 本轮要发的目标 */
    float cmd_pos;
    float cmd_vel;
    float cmd_kp;
    float cmd_kd;
    float cmd_torque;
} DevDmMotor_t;

typedef struct {
    BspFdcan_t *bus;
    DevDmMotor_t motor;
    uint32_t timeout_ms;

    uint8_t tx_id;   /* 发往电机的 CAN ID（老底盘 0x040~0x043，老云台 0x02） */
    uint8_t rx_id;   /* 电机反馈的 CAN ID（老底盘 0x050~0x053，老云台 0x001） */
    float t_min;     /* 该型号扭矩下限 */
    float t_max;     /* 该型号扭矩上限 */

    volatile uint8_t seq;
    uint8_t mb[8];
    uint8_t seq_seen;

    uint32_t tx_count;
    uint32_t tx_fail;
} DevDm_t;

/* 兼容入口：收发同 ID，按 J8009 量程。旧代码的“隔离 ID”式用法请改用 DevDm_initEx。 */
int DevDm_init(DevDm_t *self, BspFdcan_t *bus, uint8_t motor_id);

/* 推荐入口：tx_id/rx_id 独立，按 model 选扭矩量程，并按 rx_id 订阅反馈。 */
int DevDm_initEx(DevDm_t *self, BspFdcan_t *bus, uint8_t tx_id, uint8_t rx_id, DevDmModel_t model);

/* 下面三个走特殊帧，长度 8，前 7 字节 0xFF。 */
int DevDm_enable(DevDm_t *self);
int DevDm_disable(DevDm_t *self);
int DevDm_clearError(DevDm_t *self);

/* MIT 五元组。超出范围会被夹住，不会拒发。 */
void DevDm_setMit(DevDm_t *self, float pos_rad, float vel_rad_s, float kp, float kd, float torque_nm);

/* 纯力矩：kp = kd = 0，pos = vel = 0。 */
void DevDm_setTorque(DevDm_t *self, float torque_nm);

/* 发一帧。周期控制里每拍调用一次。 */
int DevDm_flush(DevDm_t *self);

void DevDm_service(DevDm_t *self, uint32_t now_ms);

#endif
