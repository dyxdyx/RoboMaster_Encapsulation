# 接入指南

这份文档解决一件事：**把 `bsp/` 和 `device/` 塞进一个 CubeMX 生成的 CMake 工程，并把 HAL 回调接对。**

## 1. 放文件

推荐放在工程根的 `libs/` 下：

```
YourProject/
├─ Core/  Drivers/  Middlewares/  cmake/  USB_DEVICE/
├─ libs/
│  ├─ bsp/
│  └─ device/
└─ CMakeLists.txt
```

`CMakeLists.txt` 里，在 `add_subdirectory(cmake/stm32cubemx)` **之后**：

```cmake
set(BSP_USE_FREERTOS ON)   # 不用 RTOS 就删掉这一行

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/libs/bsp     ${CMAKE_BINARY_DIR}/bsp)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/libs/device  ${CMAKE_BINARY_DIR}/device)

target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE bsp device)
```

`device` 会自动链接 `bsp`（前提是 `bsp` 目标已存在）。

## 2. 初始化顺序

FDCAN 有一处顺序要求：**订阅必须在 `BspFdcan_start()` 之前**，否则开头几帧反馈会丢。

```c
BspFdcan_init(&can1, &hfdcan1);
BspFdcan_addStdFilter(&can1, 0x050, 0x7FF);   /* 按需，StdFiltersNbr 要够 */
DevDm_init(&joint, &can1, 0x050);              /* 内部 subscribe */
BspFdcan_start(&can1);                         /* 最后启动 */
```

## 3. HAL 回调转接（必须写，device 层不定义它们）

全部写在 `main.c` 的 `/* USER CODE BEGIN 4 */` 里。注意 FDCAN 有 FIFO0 和 FIFO1 两个入口，**按 CubeMX 里每条总线的 `RxFifo0ElmtsNbr` 决定走哪个**，两个都要写，少一个就收不到对应总线的帧。

### FDCAN

```c
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    (void)RxFifo0ITs;
    BspFdcan_onRxFifo0(hfdcan);
}

void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs) {
    (void)RxFifo1ITs;
    BspFdcan_onRxFifo1(hfdcan);
}
```

### 串口（两种封装，按设备选）

**裁判系统 → `bsp_uart`（DMA 乒乓，适合 512 字节的大帧）**

```c
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    BspUart_onRxEvent(huart, Size);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    BspUart_onTxCplt(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    BspUart_onError(huart);
}
```

**CH040 → `bsp_usart`（空闲中断整帧，适合 66~164 字节）**

```c
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    Usart_onIdle(huart);      /* 与 bsp_uart 共用同一个回调时，按 huart 分派 */
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    Usart_onTxCplt(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    Usart_onError(huart);
}
```

两路都开的时候，`HAL_UARTEx_RxEventCallback` 里按 `huart->Instance` 或 `huart == &huart3` 分派。

### 定时器

```c
/* WS2812：DMA 搬完一帧 */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim) {
    BspWs2812_onPulseFinished(htim);
}

/* 蜂鸣器不用回调，PWM 一直在跑 */
```

## 4. CubeMX 配置清单

### FDCAN（每条总线）

| 项 | 值 | 说明 |
|---|---|---|
| Frame Format | Classic | 本库只发经典帧 |
| Nominal Bit Timing | 1 Mbps（3 段分别 5/14/5） | 与电调一致 |
| **Std Filters Nbr** | 按实际 ID 段数量 | **和代码里 `BspFdcan_addStdFilter` 的条数必须对上** |
| Rx Fifo0 Elmts Nbr | >0 表示订阅表挂 FIFO0 | 0 则挂 FIFO1 |
| Rx Fifo1 Elmts Nbr | 另一条 FIFO | 至少一条非 0 |
| Tx Fifo Queue Mode | 保持默认 | |

坑：手改 `Core/Src/fdcan.c` 里的 `StdFiltersNbr` 后，CubeMX 重新生成会按 `.ioc` 的值覆盖回去，过滤器就丢了。**要么把条数写进 `.ioc`，要么把过滤器配置整段挪出生成区。**

### UART + DMA

| 项 | 值 |
|---|---|
| USART3（裁判） | 115200，RX/TX DMA 都 Normal，开 UART 全局中断 |
| USART10（CH040） | 921600，RX DMA（Circular 或 Normal 均可，`Usart` 用 IDLE 判帧） |
| DMA 缓冲位置（H7） | **必须放 RAM_D1/RAM_D2**，DTCM 不可被 DMA 访问 |

H7 上把接收缓冲放进指定段：

```c
uint8_t u3_rx[512] __attribute__((section(".dma_buffer"), aligned(32)));
```

`.dma_buffer` 段在链接脚本里指向 `RAM_D2`（`0x3000_0000`）。

### I2C / SPI / PWM

- I2C 开 `HAL_I2C_MODULE_ENABLED`，标准模式 100 kHz 或快速模式 400 kHz 均可。
- SPI 开 `HAL_SPI_MODULE_ENABLED`。
- PWM：WS2812 要开该通道的 DMA（Memory→Peripheral、Word、Normal）并开 DMA 中断；
  蜂鸣器只要 PWM 通道，不需要 DMA。

### FreeRTOS（可选）

- Interface 选 **CMSIS_V1**。
- 需要计数信号量时才勾 `USE_COUNTING_SEMAPHORES`（本库默认不用；没勾时 `BspSem_create` 返回 `-1`，不会静默降级成二值）。
- `configTICK_RATE_HZ` 建议 1000，`Dev_millis()` 直接用 `HAL_GetTick()`。

## 5. 任务里的调用节奏

```c
for (;;) {
    uint32_t now = Dev_millis();

    DevDji_service(&wheel, now);
    DevDm_service(&joint, now);
    DevRemote_service(&rc, now);
    DevReferee_service(&referee, now);
    DevCh040_service(&imu, now);

    /* 控制计算 */

    DevDji_flush(&wheel);
    DevDm_flush(&joint);

    osDelay(1);
}
```

`now_ms` 一个周期只取一次，保证同一拍里所有设备用同一个时刻判超时。

## 6. 常见问题

| 现象 | 原因 |
|---|---|
| 收不到任何 CAN 帧 | `BspFdcan_start` 之前没 subscribe；或 HAL 只写了 FIFO0 回调，总线实际走 FIFO1 |
| 收到几帧后停 | `StdFiltersNbr` 小于 `addStdFilter` 的调用数 |
| 串口偶发丢整段 | 接收缓冲在 DTCM，DMA 写不进去（H7 特有） |
| 灯带颜色错位 | `DevWsOrder_t` 选错，或比特缓冲没按 32 位对齐 |
| `BspSem_create` 返回 -1 | FreeRTOS 没开 `USE_COUNTING_SEMAPHORES` |
| clangd 满屏红波浪 | 编译数据库没指向 build 目录，或没加 `--query-driver=...arm-none-eabi-gcc.exe` |
