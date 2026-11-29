#ifndef DEVICE_CH040_H
#define DEVICE_CH040_H

#include "bsp.h"

/*
 * CH040（HI91 模组）姿态传感器，走 USART10 921600，空闲中断整帧接收。
 *
 * 帧格式：0x5A 0xA5 打头，长度至少 66 字节，字段是 **小端 float**：
 *   +18/+22/+26  加速度 x/y/z（g）
 *   +30/+34/+38  角速度 pitch/roll/yaw（度/秒）
 *   +54/+58/+62  姿态 roll/pitch/yaw（度）
 * 合法范围：加速度 ≤200、角速度 ≤2500、角度 ≤400；NaN 丢弃。
 *
 * 帧头/长度不对就在缓冲区里滑动重找，不整帧丢。
 * 解析放在 service 里，回调只拷字节 —— 和旧代码一样，但偏移和校验范围是常量。
 *
 * 上电要发两帧配置（旧代码就这么写的）：
 *   "LOG HI91 ONTIME 0.002\n"  让模组 2 ms 输出一次
 *   "SAVECONFIG\n"             存进模组闪存
 */

#define DEV_CH040_FRAME_MAX 164
#define DEV_CH040_FRAME_MIN 66
#define DEV_CH040_TIMEOUT_MS 100

#define DEV_CH040_HEAD0 0x5Au
#define DEV_CH040_HEAD1 0xA5u

/* 字段偏移，改协议只改这里 */
#define DEV_CH040_OFF_ACC 18u
#define DEV_CH040_OFF_GYRO 30u
#define DEV_CH040_OFF_ANGLE 54u

typedef struct {
    float acc[3];   /* x/y/z，g */
    float gyro[3];  /* pitch/roll/yaw，度/秒 */
    float roll;     /* 度 */
    float pitch;
    float yaw;      /* 0~360 */
    uint8_t online;
    uint32_t last_rx_ms;
    uint32_t frame_count;
    uint32_t bad_count;
} DevCh040State_t;

typedef struct {
    Usart_t *port;
    uint32_t timeout_ms;

    uint8_t bank[2][DEV_CH040_FRAME_MAX];
    volatile uint16_t bank_len[2];
    volatile uint8_t bank_idx;
    volatile uint8_t seq;

    DevCh040State_t state;
    uint8_t seq_seen;
} DevCh040_t;

/* port 要先 Usart_init 好，并在 main.c 里把 Usart_onIdle 接到 HAL 回调。 */
int DevCh040_init(DevCh040_t *self, Usart_t *port);

/* 发上面那两帧配置。返回 0 成功。 */
int DevCh040_config(DevCh040_t *self);

/* 在 Usart 的接收回调里调用：把整帧拷进 bank。 */
void DevCh040_onFrame(DevCh040_t *self, const uint8_t *data, uint16_t len);

/* 解析、判离线。 */
void DevCh040_service(DevCh040_t *self, uint32_t now_ms);

#endif
