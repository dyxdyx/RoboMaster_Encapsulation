#ifndef DEVICE_REMOTE_H
#define DEVICE_REMOTE_H

#include "bsp.h"

/*
 * 图传链路遥控器（0x031 键鼠+摇杆、0x032 云台侧，发 0x035 回云台）。
 *
 * 收 0x031，8 字节：
 *   [0..1] 键盘位图 u16 大端：bit0 W、bit1 S、bit2 A、bit3 D、
 *          bit4 Shift、bit5 Ctrl、bit6 Q、bit7 E
 *   [2..3] ch[2] 摇杆，大端，364~1684，中值 1024
 *   [4..5] ch[3] 拨轮，同上
 *   [6]    bit4..5 开关 s（0 关闭/1 红/2 绿/3 蓝）、bit6 stop、bit7 left
 *   [7]    状态机号 State
 *
 * 收 0x032，8 字节：
 *   [0] 右键 right、[1] 开火 fire、[2] 中键 press_m
 *   [3..4] 鼠标 z，大端 int16
 *   [5] 云台 FRT_State、[6] 飞镖 DF_STA
 *   [7] bit0 云台朝后 Auto_Back、bit1 已发现目标 Auto_Aim_Found
 *
 * 发 0x035，8 字节（给云台）：[0..1] 冷却率、[2..3] 冷却上限、[4..5] 枪管热量，
 *   全部大端；[6] Aim_TRG；[7] bit1 恢复请求、bit0 旋转停止。
 *
 * 遥控器掉线在应用层判：本模块只给 last_rx_ms 和 online，不替业务超时。
 */

#define DEV_REMOTE_TIMEOUT_MS 100

typedef struct {
    uint16_t key;    /* 键盘位图，直接用上面的 bit 定义 */
    int16_t ch2;     /* 摇杆 */
    int16_t ch3;     /* 拨轮 */
    uint8_t s;       /* 开关档位 0~3 */
    uint8_t stop;    /* 急停 */
    uint8_t left;    /* 左键 */
    uint8_t state;   /* 状态机号 */

    uint8_t right;
    uint8_t fire;
    uint8_t press_m;
    int16_t mouse_z;
    uint8_t frt_state;
    uint8_t df_sta;
    uint8_t auto_back;
    uint8_t auto_aim_found;
} DevRemoteState_t;

/* 键盘位图 */
#define DEV_REMOTE_KEY_W 0x0001u
#define DEV_REMOTE_KEY_S 0x0002u
#define DEV_REMOTE_KEY_A 0x0004u
#define DEV_REMOTE_KEY_D 0x0008u
#define DEV_REMOTE_KEY_SHIFT 0x0010u
#define DEV_REMOTE_KEY_CTRL 0x0020u
#define DEV_REMOTE_KEY_Q 0x0040u
#define DEV_REMOTE_KEY_E 0x0080u

typedef struct {
    volatile uint8_t seq;
    uint8_t data[8];
} DevRemoteMailbox_t;

typedef struct {
    BspFdcan_t *bus;
    uint32_t timeout_ms;

    DevRemoteState_t state;
    DevRemoteMailbox_t mb_key;   /* 0x031 */
    DevRemoteMailbox_t mb_gimbal; /* 0x032 */
    uint8_t seq_key;
    uint8_t seq_gimbal;

    uint32_t last_rx_ms;
    uint8_t online;
    uint32_t tx_fail;
} DevRemote_t;

int DevRemote_init(DevRemote_t *self, BspFdcan_t *bus);

void DevRemote_service(DevRemote_t *self, uint32_t now_ms);

/* 给云台的交互帧。rotation_stopped / recovery_req 会拼进 [7] 的 bit0/bit1。 */
int DevRemote_sendToGimbal(DevRemote_t *self, uint16_t cooling_rate, uint16_t cooling_limit,
                           uint16_t barrel_heat, uint8_t aim_trg, uint8_t recovery_req,
                           uint8_t rotation_stopped);

#endif
