# DEVICE API

设备层。只认识帧里的字节含义，不认识车怎么控制。依赖 `bsp`，不直接碰 HAL 句柄。

对象放全局或 `static`。返回值沿用 bsp：`0` 成功，`-2` 忙，`-3` 超时，`-1` 其它失败。

## 接入

在 CubeMX 工程的 `CMakeLists.txt` 里，`bsp` 之后：

```cmake
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../bsp ${CMAKE_BINARY_DIR}/bsp)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../device ${CMAKE_BINARY_DIR}/device)
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE bsp device)
```

源文件里 `#include "device.h"`。

## 三条约定

1. 收帧回调在中断里跑，只做拷贝和置标志。解析放 `service()`，在任务里做。
2. 发送失败不重发。周期指令丢在下一拍，比积压过期指令安全。
3. 不定义 HAL 回调、不创建任务、不调 `osDelay`。什么时候跑 `service()` 由上层决定。

## 时间

`Dev_millis()` 返回单调毫秒。默认实现是 `HAL_GetTick()`，weak 符号。要换成 RTOS 时基，在任意 `.c` 里写同名强符号：

```c
uint32_t Dev_millis(void) { return osKernelGetTickCount(); }
```

`service()` 的 `now_ms` 由调用方传入，保证同一周期里所有设备用同一个时刻。

## DJI 电调（C620 / C610）

头文件 `device_dji.h`。电流闭环模式，一帧控四台。

| 组 | 控制帧 | 反馈帧 |
|---|---|---|
| 1 | `0x200` | `0x201`..`0x204` |
| 2 | `0x1FF` | `0x205`..`0x208` |

控制帧 8 字节：四路各一个 `int16` 大端电流原值，满量程 `-16384`..`16384` 对应当前 `current_max`（默认 C620 的 ±20A；C610 用 `DevDji_initEx` 传 ±10A）。反馈帧 7 字节有效：角度 `0..8191`、转速 rpm、实际电流原值、温度。

```c
static DevDjiGroup_t wheel;

DevDji_init(&wheel, &can2, 0x200);   /* 必须在 BspFdcan_start 之前 */

/* 控制周期里 */
DevDji_setCurrent(&wheel, 0, 2.5f);
DevDji_flush(&wheel);
DevDji_service(&wheel, Dev_millis());

if (wheel.motor[0].online) {
    int16_t rpm = wheel.motor[0].fb_speed;
}
```

`DevDji_init(self, bus, tx_id)`  
登记一组四台，并按反馈 ID 注册订阅，默认电流满量程 20A。`tx_id` 只接受 `0x200` 和 `0x1FF`。必须在 `BspFdcan_start()` 之前调用，否则开头几帧反馈会丢。成功返回 `0`，句柄为空、ID 不对、订阅表满返回 `-1`。

`DevDji_initEx(self, bus, tx_id, current_max)`  
同 `DevDji_init`，但显式给满量程电流（安培）。C610 用 `DEV_DJI_CURRENT_MAX_C610`（10A），C620 用 `DEV_DJI_CURRENT_MAX_C620`（20A）。`current_max <= 0` 返回 `-1`；`setCurrent` 按该值换算并夹住。

`DevDji_setCurrent(self, index, amps)`  
按安培写目标，内部换算并夹在 `±16384`。`index` 取 `0..3`。

`DevDji_setRaw(self, index, raw)`  
直接写原值，给标定和开环测试用。同样夹在 `±16384`。

`DevDji_flush(self)`  
把四台的目标组成一帧发出去。一个周期调一次。成功 `0`，发送 FIFO 满或总线没起返回 `-1`，不重发。失败次数记在 `tx_fail`。

`DevDji_service(self, now_ms)`  
取中断收到的反馈并判离线。超过 `timeout_ms`（默认 `DEV_DJI_TIMEOUT_MS` = 100）没收到新帧时 `online` 清零。`cmd_raw` 不清，恢复后继续按原目标跑。

`DevDjiMotor_t` 只读字段：`fb_angle`（`0..8191`）、`fb_speed`（rpm）、`fb_current`（原值）、`fb_temp`、`last_rx_ms`、`online`。`cmd_raw` 是下行目标，`rx_seq_seen` 内部用。

一组最多 4 台，一路 FDCAN 的订阅上限是 `BSP_FDCAN_MAX_SUBS`（16）。一路挂两组正好 8 条。

## 中断转接（唯一需要写 HAL 回调的地方）

device 不定义 HAL 回调，在工程 `main.c` 的 `USER CODE` 里转接：

```c
/* FDCAN 收到帧：bsp 会自动按订阅表分发给对应的 on_frame，这里只需要转接 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    (void)hfdcan; (void)RxFifo0ITs;
}

/* CH040：USART10 空闲中断 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    Usart_onIdle(huart);
}

/* 裁判系统：USART3 DMA 乒乓，半满/全满各来一次 */
void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart) {
    (void)huart;
}
```

CH040 的接收与裁判系统的接收都要在 `main.c` 里把 `Usart_onIdle` / `BspUart_onRxEvent` 接到对应的 HAL 回调上——具体接哪个由 CubeMX 里开的接收方式决定（空闲中断还是 DMA 乒乓）。

## 达妙 DM-J8009 / DM-J4310

头文件 `device_dm.h`。MIT 模式，一台电机一个对象。老工程里发送 ID 和反馈 ID 不是同一个：

| 场合 | 型号 | 控制 ID | 反馈 ID | 力矩范围 |
|---|---|---|---|---|
| 底盘腿关节 | DM-J8009 | `0x040`~`0x043` | `0x050`~`0x053` | ±54 N·m |
| 云台俯仰 | DM-J4310 | `0x02` | `0x001` | ±10 N·m |

```c
static DevDm_t joint1;
/* 底盘 J8009：控制 0x040、反馈 0x050 */
DevDm_initEx(&joint1, &can1, 0x040, 0x050, DEV_DM_J8009);
DevDm_enable(&joint1);                       /* 特殊帧 FF×7 + 0xFC，发往控制 ID */

DevDm_setMit(&joint1, 0.5f, 0.0f, 30.0f, 0.5f, 0.0f);  /* pos, vel, kp, kd, torque */
DevDm_flush(&joint1);
DevDm_service(&joint1, Dev_millis());

float pos = joint1.motor.pos_rad;            /* 反馈 */
```

`DevDm_init(self, bus, motor_id)` 兼容入口：控制 ID 与反馈 ID 相同，型号 J8009。新代码请用 `DevDm_initEx(self, bus, tx_id, rx_id, model)`。

下发 8 字节位域：`pos` 16 位、`vel` 12 位、`kp` 12 位、`kd` 12 位、`torque` 12 位，大端、高位在前。范围：pos ±3.141593 rad、vel ±30 rad/s、kp 0~500、kd 0~5；torque 按型号 ±54 N·m（`DEV_DM_J8009`）或 ±10 N·m（`DEV_DM_4310`），越界夹住不回绕。

`DevDm_enable` / `DevDm_disable` / `DevDm_clearError` 走特殊帧（前 7 字节 `0xFF`，末字节 `0xFC` / `0xFD` / `0xFE`）。
`DevDm_setTorque(self, t)` 是 `kp = kd = 0, pos = vel = 0` 的纯力矩简写，对应旧代码的 MIT 帧把前四项填 0 的做法。

反馈解码：`[0]` 低 4 位 ID、高 4 位状态，`[1..2]` 位置，`[3..4]` 高 12 位速度，`[4]` 低 4 位 + `[5]` 力矩，`[6]` MOS 温度，`[7]` 线圈温度。注意位置是弧度，旧代码转成 0~360 度是驱动层的选择，本库统一给弧度。

## 本末 BM 电机

头文件 `device_bm.h`。电流闭环，一帧控 4 台。协议从旧工程反推，未实测。

| 组 | 控制帧 | 反馈帧 |
|---|---|---|
| 1 | `0x032` | `0x097`..`0x09A` |
| 2 | `0x033` | `0x09B`..`0x09E` |

控制帧 8 字节：四路 `int16` 大端电流原值。反馈帧：`[0..1]` 转速 `int16` 大端 ×0.1（度/秒）、`[2..3]` 电流原值、`[4..5]` 编码器 ×0.01098666（度）、`[6]` 故障码、`[7]` 控制模式。

```c
static DevBmGroup_t bm;
DevBm_init(&bm, &can1, 0x032);
DevBm_setCurrent(&bm, 0, 1500);
DevBm_flush(&bm);
DevBm_service(&bm, Dev_millis());
```

`DevBm_init(self, bus, tx_id)`：`tx_id` 只接受 `0x032` / `0x033`，内部按组推出反馈基址并订阅 4 条。
`DevBm_setMode(self, mode[8])` / `DevBm_setId(self, new_id)` / `DevBm_factoryReset(self, io)`：参数帧，显式调用，不周期发送。
电流原值到安培的比例没有可靠来源，所以对外只给原值；单圈编码器不跨圈累加（避免猜齿比）。

## 瓴控 LK 电机

头文件 `device_lk.h`。电流模式，一帧控 4 台。

控制帧 `0x280`：四路 `int16` **小端**电流（毫安，±2000 对应 ±20A）。反馈 `0x141`..`0x144`（第二组 `0x145`..`0x148`）：`[0]` 必须是 `0xA1`、`[1]` 温度、`[2..3]` iq 小端 ×0.01A、`[4..5]` 转速小端（dps）、`[6..7]` 编码器小端（0~65535 对应 0~360°）。

```c
static DevLkGroup_t lk;
DevLk_init(&lk, &can1, 0x141);
DevLk_start(&lk);              /* 发 0x88 再发 0x9C 使能 */
DevLk_setCurrent(&lk, 0, 800); /* 800 mA */
DevLk_flush(&lk);
DevLk_service(&lk, Dev_millis());
```

跨圈在 `service()` 里按相邻帧角度跳变 ±180° 累加 `turns`，`pos_deg` 是多圈绝对角。

旧代码 `[3] = two` 的写法把第二路高字节丢了，这里正确按小端拆两个字节。

## CH040 姿态传感器

头文件 `device_ch040.h`。USART10 921600，帧头 `0x5A 0xA5`，≥66 字节，字段是小端 `float`：加速度 `+18/+22/+26`、角速度 `+30/+34/+38`、姿态 `+54/+58/+62`。

```c
static Usart_t imu_port;
static DevCh040_t imu;

Usart_init(&imu_port, &huart10, rx_buf, sizeof(rx_buf));
Usart_bind(&imu_port, &imu, ch040_on_frame);   /* 转接函数里调 DevCh040_onFrame */
DevCh040_init(&imu, &imu_port);
DevCh040_config(&imu);                          /* 发 "LOG HI91 ONTIME 0.002" 和 "SAVECONFIG" */

/* 任务里 */
DevCh040_service(&imu, Dev_millis());
```

`DevCh040_onFrame(self, data, len)` 在 Usart 回调里调，只拷进双缓冲。`service()` 里找帧头、校验范围（acc ≤200、gyro ≤2500、angle ≤400，NaN 丢弃）、填 `state`，并把 yaw 归一到 `0..360`。

## 遥控器 / 板间链路

头文件 `device_remote.h`。协议对齐老底盘/老云台代码：

- 底盘侧收 `0x031`（云台→底盘：键盘键、ch2/ch3、RC_KEY_Pack、State）和 `0x032`（right/fire/press_m/mouse_z/FRT/DF/Auto_Back/Auto_Aim_Found），发 `0x035`（底盘→云台：热量/功率限制/冷却/robot_id/旋转/恢复标志）。
- 云台侧读遥控接收机串口 SBUS 帧（`0xA9 0x53`，`>=19` 字节，ch0..ch4 + 开关 + 键鼠 + 全 16 位键盘），并收 `0x035`（`heat` 字段里含 `aim_trg`、`recovery_req`、`rotation_stopped`），用 `sendToGimbal` 之外的两个发送函数向底盘发 `0x031/0x032`。

```c
static DevRemote_t rc;
DevRemote_init(&rc, &can3);                       /* 订阅 0x031/0x032/0x035 */
DevRemote_bindSerial(&rc, &rc_uart);              /* 云台侧：绑定 SBUS 串口（Usart_t） */
DevRemote_service(&rc, Dev_millis());

if (rc.online && (rc.state.key & DEV_REMOTE_KEY_W)) { /* 前进 */ }
DevRemote_sendToGimbal(&rc, cooling_rate, cooling_limit, barrel_heat, robot_id, recovery_req, rotation_stopped);

/* 云台发底盘 */
DevRemote_sendToChassisKey(&rc, &rc.state);
DevRemote_sendToChassisButton(&rc, &rc.state, fri_sta, df_io);
```

`DevRemoteState_t` 字段：`key`（16 位，`DEV_REMOTE_KEY_*`）、`ch0`/`ch1`/`ch2`/`ch3`/`ch4`、`s`、`stop`、`left`、`state`、`right`、`fire`、`press_l`/`press_r`/`press_m`、`mouse_x`/`mouse_y`/`mouse_z`、`frt_state`、`df_sta`、`auto_back`、`auto_aim_found`、`rc_key_pack`。CAN 0x031 只提供 ch2/ch3/key/开关/State；串口提供 ch0..ch4/mouse/按键/键盘。摇杆原始值 364~1684，中值 1024（串口通道按老协议偏移 1024、限 ±660），换算留给上层。

`rc.heat`（`DevRemoteHeat_t`）：`cooling_rate`、`cooling_limit`、`barrel_heat`、`robot_id`、`aim_trg`（`robot_id == 3/4` 时为 0，否则 1，对齐老逻辑）、`rotation_stopped`、`recovery_req`、`online`。

串口遥控离线超时 100ms（清空 `state` 并 `online=0`）；`0x035` 链路单独 200ms 超时（只清 `heat.online`，不影响遥控器在线判定）。`DevRemote_bindSerial` 在 `BSP_USART_H` 未定义时不存在。

## 视觉自瞄（USB CDC）

头文件 `device_autoaim.h`。21 字节定长帧，协议与老代码一致：

- 接收（两块板相同）：`[0]=0xAA [1]=0xBB [2]=0`，`[2..5]` yaw（int32 大端 /10000）、`[6..9]` pitch（/10000）、`[10..13]` ui_yaw（/100）、`[14..17]` ui_pitch（/100）、`[18]` found、`[19]` fire、`[20]=0xBB`。有效帧重置超时，200ms 无帧清 `found`。
- 发送有两种老格式，由调用方选：
  - 老云台：`DevAutoAim_packGimbal(out, yaw, pitch, roll, shoot_trg, df_io)` → `[3..6]` yaw×1000、`[7..10]` pitch×10000、`[11..14]` roll×10000、`[15]` Shoot_TRG、`[16]` DF_IO，其余 0，无尾字节。
  - 老底盘：`DevAutoAim_packChassis(&aim, out, yaw, pitch)` → `[3..6]` = -yaw×10000、`[7..10]` pitch×10000、`[11]` 自增计数（老代码 `aapp++`），其余 0。

```c
static DevAutoAim_t aim;
DevAutoAim_init(&aim);
DevAutoAim_parse(&aim, bytes, len, Dev_millis());
DevAutoAim_service(&aim, Dev_millis());
```

本模块不绑定 USB 句柄：只做解析/打包/超时；发送由 `bsp_usb_cdc` 的 `BspUsbCdc_send` 或工程里的 CDC 发送函数承担。

## 裁判系统

头文件 `device_referee.h`。USART3 115200，字节流进环形缓冲，`service()` 切帧。

```c
static BspUart_t ref_uart;
static DevReferee_t referee;

BspUart_init(&ref_uart, &huart3, rx_ping, sizeof(rx_ping), tx_buf, sizeof(tx_buf), ref_on_bytes, &referee);
DevReferee_init(&referee, &ref_uart);
DevReferee_service(&referee, Dev_millis());
```

回调 `ref_on_bytes(data, len)` 里调 `DevReferee_onBytes`，只入队；切帧、CRC8/CRC16 校验、字段解析都在 `service()`。

已解析：`0x0001`（比赛状态）、`0x0201`（机器人血量/冷却/功率上限/输出）、`0x0202`（电压/电流/底盘功率/缓冲能量/热量）、`0x0206`（受伤）、`0x0207`（发射/初速）。

CRC 不过只丢 1 个字节继续找帧，不清空整段——串口偶发坏字节不该让后面所有帧都延迟。

## 超级电容

头文件 `device_supercap.h`。发 `0x061`，收 `0x300`。

```c
static DevSupercap_t cap;
DevSupercap_init(&cap, &can2);
DevSupercap_setFlags(&cap, DEV_SUPERCAP_FLAG_DCDC | DEV_SUPERCAP_FLAG_NEW_FEEDBACK);
DevSupercap_setLimits(&cap, power_limit_w, buffer_energy);
DevSupercap_flush(&cap);
DevSupercap_service(&cap, Dev_millis());
```

反馈换算：`功率 = (raw - 16384) / 64` 瓦。旧代码 `message[2] = limit << 8` 赋给 `uint8_t` 恒为 0，本库统一写 `(uint8_t)(v >> 8)`。

## INA226

头文件 `device_ina226.h`。I2C 7 位地址默认 `0x40`（旧代码写的 `0x80` 是把读写位算进去了）。

```c
static BspI2c_t i2c3;
static DevIna226_t ina;
BspI2c_init(&i2c3, &hi2c3, 10);
DevIna226_init(&ina, &i2c3, 0x40, 0.002f, 0.001f);  /* 2 mΩ 分流、1 mA/LSB */
DevIna226_read(&ina, Dev_millis());
```

`init` 写配置（16 次平均、1.1 ms、连续）和校准寄存器，校准值按 `0.00512 / (current_lsb × Rshunt)` 算，装不进 16 位就返回 `-1`。`DevIna226_probe()` 读厂商/芯片 ID（`0x5449` / `0x2260`）确认总线上真有芯片。

## 按键

头文件 `device_key.h`。GPIO 直连、低电平有效、软件消抖。

```c
static BspGpio_t key_gpio;
static DevKey_t key;
BspGpio_bind(&key_gpio, GPIOE, GPIO_PIN_10);
DevKey_init(&key, &key_gpio, 20, 1);   /* 20 ms 消抖，低有效 */
DevKey_service(&key, Dev_millis());

if (DevKey_takePressed(&key)) { /* 刚按下 */ }
```

## 蜂鸣器

头文件 `device_buzzer.h`。无源蜂鸣器，PWM 频率定音高，占空比固定 50%。

```c
static BspPwm_t buz_pwm;
static DevBuzzer_t buzzer;
BspPwm_init(&buz_pwm, &htim3, TIM_CHANNEL_2);
DevBuzzer_init(&buzzer, &buz_pwm, 240000000u);  /* 定时器时钟 240 MHz */
DevBuzzer_tone(&buzzer, 880);
DevBuzzer_off(&buzzer);
```

频率限制在 20 Hz~20 kHz，超出返回 `-1`。换音调靠 `BspPwm_setPeriod` 改 ARR。

## WS2812 灯带

头文件 `device_ws2812.h`（比特层在 `bsp_ws2812.h`）。

```c
static uint32_t ws_bits[1024];       /* 必须 DMA 可达：RAM_D1/RAM_D2，不能放 DTCM */
static uint8_t  ws_pixels[3 * 24];   /* 普通 RAM 即可 */
static BspWs2812_t strip;
static DevWs2812_t leds;

BspWs2812_init(&strip, &htim8, TIM_CHANNEL_1, ws_bits, 1024, 240000000u, 350u, 700u, 80u);
DevWs2812_init(&leds, &strip, ws_pixels, 24, DEV_WS_ORDER_GRB);

DevWs2812_set(&leds, 0, 255, 0, 0);
DevWs2812_show(&leds, 128);          /* 50% 亮度 */
```

分层原因：线序（RGB/GRB/BGR）是灯带属性，比特时序是外设属性。换灯带只改 `order` 枚举。

`BspWs2812_show` 忙时返回 `-2`（上一帧还没搬完），缓冲放不下整帧返回 `-1`（不截断）。搬完在 `HAL_TIM_PWM_PulseFinishedCallback` 里调 `BspWs2812_onPulseFinished(htim)` 收尾。
