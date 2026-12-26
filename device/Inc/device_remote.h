#ifndef DEVICE_REMOTE_H
#define DEVICE_REMOTE_H

#include "bsp.h"

/*
 * 图传链路遥控器与板间交互。
 *
 * 链路一：遥控数据
 *   1) CAN 0x031 / 0x032（云台发给底盘，底盘 DevRemote 收）：
 *      0x031 [0..1] key u16 大端、[2..3] ch[2] 大端、[4..5] ch[3] 大端、
 *            [6] RC_KEY_Pack、[7] 状态机号 State
 *      0x032 [0] right、[1] fire、[2] press_m、[3..4] mouse_z 大端、
 *            [5] FRT_State、[6] DF_Sta、[7] bit0 Auto_Back、bit1 Auto_Aim_Found
 *   2) 串口 SBUS 帧（云台收遥控接收机，长度 >= 19，老云台 sbus_to_rc 协议）：
 *      [0]=0xA9 [1]=0x53；ch0..ch4 是 11 位打包，偏移 1024；
 *      [7] bit4..5 开关 s、bit6 stop、bit7 left，RC_KEY_Pack=[7]；
 *      [8]&1 right；[9] bit4 fire；mouse x/y/z 小端 [10..15]；
 *      [16] bit0 press_l、bit2 press_r、bit4 press_m；key 小端 [17..18]。
 *      通道只接受 [-660,660]，越界保留旧值。
 *
 * 链路二：板间 0x035
 *   接收（云台）：[0..1] cooling_rate 大端、[2..3] cooling_limit 大端、
 *                 [4..5] barrel_heat 大端、[6] robot_id（老代码 Car_ID）、
 *                 [7] bit0 rotation_stopped、bit1 recovery_req。
 *                 aim_trg 按老逻辑由 robot_id 推出：3/4 -> 0，否则 1。
 *   发送（底盘）：DevRemote_sendToGimbal(...)。
 *
 * 遥控器在线判定由本模块做（超时清空 state）；0x035 热量链路单独判离线，
 * 用 heat.last_rx_ms / heat.online，不参与遥控器在线。
 */

#define DEV_REMOTE_TIMEOUT_MS 100
#define DEV_REMOTE_HEAT_TIMEOUT_MS 200
#define DEV_REMOTE_SERIAL_MIN_LEN 19u
#define DEV_REMOTE_SERIAL_MAX_LEN 32u
#define DEV_REMOTE_CH_OFFSET 1024
#define DEV_REMOTE_CH_LIMIT 660

typedef struct {
    uint16_t key;    /* 键盘位图 */
    int16_t ch0;     /* 摇杆（仅串口来源有） */
    int16_t ch1;     /* 摇杆（仅串口来源有） */
    int16_t ch2;     /* 摇杆 */
    int16_t ch3;     /* 拨轮 */
    int16_t ch4;     /* 摇杆（仅串口来源有） */
    uint8_t s;       /* 开关档位 0~3 */
    uint8_t stop;    /* 急停 */
    uint8_t left;    /* 左键 */
    uint8_t state;   /* 状态机号 */

    uint8_t right;
    uint8_t fire;
    uint8_t press_l;
    uint8_t press_r;
    uint8_t press_m;
    int16_t mouse_x;
    int16_t mouse_y;
    int16_t mouse_z;
    uint8_t frt_state;
    uint8_t df_sta;
    uint8_t auto_back;
    uint8_t auto_aim_found;
    uint8_t rc_key_pack; /* 老代码 RC_KEY_Pack：串口是帧字节 [7]，CAN 0x031 是字节 [6] */
} DevRemoteState_t;

/* 键盘位图（老协议 16 位全量） */
#define DEV_REMOTE_KEY_W 0x0001u
#define DEV_REMOTE_KEY_S 0x0002u
#define DEV_REMOTE_KEY_A 0x0004u
#define DEV_REMOTE_KEY_D 0x0008u
#define DEV_REMOTE_KEY_SHIFT 0x0010u
#define DEV_REMOTE_KEY_CTRL 0x0020u
#define DEV_REMOTE_KEY_Q 0x0040u
#define DEV_REMOTE_KEY_E 0x0080u
#define DEV_REMOTE_KEY_R 0x0100u
#define DEV_REMOTE_KEY_F 0x0200u
#define DEV_REMOTE_KEY_G 0x0400u
#define DEV_REMOTE_KEY_Z 0x0800u
#define DEV_REMOTE_KEY_X 0x1000u
#define DEV_REMOTE_KEY_C 0x2000u
#define DEV_REMOTE_KEY_V 0x4000u
#define DEV_REMOTE_KEY_B 0x8000u

/* 0x035 热控/板间回传数据（云台侧接收后给发射任务用） */
typedef struct {
    uint16_t cooling_rate;
    uint16_t cooling_limit;
    uint16_t barrel_heat;
    uint8_t robot_id;         /* 老代码 Car_ID */
    uint8_t aim_trg;          /* 老逻辑：robot_id 3/4 -> 0，否则 1 */
    uint8_t rotation_stopped; /* bit0 */
    uint8_t recovery_req;     /* bit1 */
    uint32_t last_rx_ms;
    uint8_t online;
} DevRemoteHeat_t;

typedef struct {
    volatile uint8_t seq;
    uint8_t data[8];
} DevRemoteMailbox_t;

typedef struct {
    BspFdcan_t *bus;
#if defined(BSP_USART_H)
    Usart_t *uart; /* 通过 DevRemote_bindSerial 绑定，NULL 表示不走串口遥控 */
#endif
    uint32_t timeout_ms;

    DevRemoteState_t state;
    DevRemoteHeat_t heat;
    DevRemoteMailbox_t mb_key;    /* 0x031 */
    DevRemoteMailbox_t mb_gimbal; /* 0x032 */
    DevRemoteMailbox_t mb_heat;   /* 0x035 */
    uint8_t seq_key;
    uint8_t seq_gimbal;
    uint8_t seq_heat;

    /* 串口遥控中断信箱：回调只拷贝 + 抬 seq */
    volatile uint8_t ser_seq;
    uint8_t ser_data[DEV_REMOTE_SERIAL_MAX_LEN];
    uint16_t ser_len;
    uint8_t seq_serial;

    uint32_t last_rx_ms;
    uint8_t online;
    uint32_t tx_count;
    uint32_t tx_fail;
} DevRemote_t;

int DevRemote_init(DevRemote_t *self, BspFdcan_t *bus);

#if defined(BSP_USART_H)
/* 绑定承载遥控接收机的 USART（老云台用 USART3 SBUS 帧，回调走 UsartRxFn 签名）。 */
int DevRemote_bindSerial(DevRemote_t *self, Usart_t *uart);
#endif

void DevRemote_service(DevRemote_t *self, uint32_t now_ms);

/* 底盘给云台的交互帧 0x035。rotation_stopped / recovery_req 会拼进 [7] 的 bit0/bit1。 */
int DevRemote_sendToGimbal(DevRemote_t *self, uint16_t cooling_rate, uint16_t cooling_limit,
                           uint16_t barrel_heat, uint8_t robot_id, uint8_t recovery_req,
                           uint8_t rotation_stopped);

/* 云台给底盘的遥控帧 0x031（key/ch2/ch3/RC_KEY_Pack/State）。 */
int DevRemote_sendToChassisKey(DevRemote_t *self, const DevRemoteState_t *state);

/* 云台给底盘的交互帧 0x032（按键/鼠标/状态/自瞄标志）。 */
int DevRemote_sendToChassisButton(DevRemote_t *self, const DevRemoteState_t *state,
                                  uint8_t fri_sta, uint8_t df_io);

#endif
