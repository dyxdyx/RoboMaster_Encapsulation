#ifndef DEVICE_AUTOAIM_H
#define DEVICE_AUTOAIM_H

/*
 * 视觉自瞄链路（USB CDC 虚拟串口，21 字节定长帧），协议对齐老代码：
 *
 * 接收（云台/底盘相同），usbd_cdc_if.c Parse_Data：
 *   [0]=0xAA [1]=0xBB [2]=保留（0）
 *   [2..5]   yaw       int32 大端 / 10000
 *   [6..9]   pitch     int32 大端 / 10000
 *   [10..13] ui_yaw    int32 大端 / 100
 *   [14..17] ui_pitch  int32 大端 / 100
 *   [18]     found
 *   [19]     fire
 *   [20]=0xBB
 *   有效帧重置超时；200ms 无帧清 found。
 *
 * 发送有两种老格式（因为两块板的旧固件不一样）：
 *   云台（Gimbal_NEW_CTRL）: [3..6] yaw*1000 大端、[7..10] pitch*10000、
 *       [11..14] roll*10000、[15] Shoot_TRG、[16] DF_IO，其余 0，无 tail。
 *   底盘（H7_wheel）: [3..6] -(yaw)*10000 大端、[7..10] pitch*10000、
 *       [11] 自增计数 aapp++，其余 0，无 tail。
 */

#include <stdint.h>

#define DEV_AUTO_AIM_FRAME_LEN 21u
#define DEV_AUTO_AIM_TIMEOUT_MS 200u

typedef struct {
    float yaw;
    float pitch;
    float ui_yaw;
    float ui_pitch;
    uint8_t found;
    uint8_t fire;
    uint32_t last_rx_ms;
    uint8_t online;
    uint32_t tx_seq; /* 底盘格式的 aapp 自增计数 */
} DevAutoAim_t;

void DevAutoAim_init(DevAutoAim_t *self);
void DevAutoAim_reset(DevAutoAim_t *self);

/* 解析一帧 21 字节自瞄数据；0 成功，-1 帧格式/长度不对。 */
int DevAutoAim_parse(DevAutoAim_t *self, const uint8_t *data, uint16_t len, uint32_t now_ms);

/* 判离线：200ms 无有效帧则 found=0、online=0。 */
void DevAutoAim_service(DevAutoAim_t *self, uint32_t now_ms);

/* 按老云台格式打包 21 字节发送帧。 */
int DevAutoAim_packGimbal(uint8_t out[DEV_AUTO_AIM_FRAME_LEN], float yaw, float pitch, float roll,
                          uint8_t shoot_trg, uint8_t df_io);

/* 按老底盘格式打包 21 字节发送帧（self 保存 aapp 计数）。 */
int DevAutoAim_packChassis(DevAutoAim_t *self, uint8_t out[DEV_AUTO_AIM_FRAME_LEN], float yaw,
                           float pitch);

#endif
