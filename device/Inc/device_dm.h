#ifndef DEVICE_DM_H
#define DEVICE_DM_H

#include "bsp.h"

/*
 * 达妙 DM-J8009，MIT 模式。收发同一个 ID（0x050~0x053），一问一答。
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
 * 物理量范围：pos ±3.141593 rad、vel ±30 rad/s、kp 0~500、kd 0~5、torque ±54 N·m。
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
 *   DevDm_init(&j1, &can1, 0x040);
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

typedef struct {
    uint8_t motor_id; /* 0x040~0x043（旧工程用的地址） */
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

    volatile uint8_t seq;
    uint8_t mb[8];
    uint8_t seq_seen;

    uint32_t tx_count;
    uint32_t tx_fail;
} DevDm_t;

int DevDm_init(DevDm_t *self, BspFdcan_t *bus, uint8_t motor_id);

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
