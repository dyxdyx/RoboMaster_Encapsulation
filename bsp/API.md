# BSP API

板级驱动。只包 CubeMX 已经生成的 HAL 句柄，不初始化时钟、引脚复用和 DMA，也不包含电机、PID 和业务。

对象放全局或 `static`。中断回调里拿到的缓冲区，回调返回后就不能再读。

返回值：`0` 成功，`-2` 忙，`-3` 超时，`-1` 其它失败。

## 接入

在 CubeMX 工程的 `CMakeLists.txt` 里，`add_subdirectory(cmake/stm32cubemx)` 之后：

```cmake
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../bsp ${CMAKE_BINARY_DIR}/bsp)
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE bsp)
```

`STM32_F4` 到本目录的相对路径是 `../../bsp`。源文件里 `#include "bsp.h"`。

FreeRTOS 要在 CubeMX 里打开，Interface 选 CMSIS_V1（主线是 v1，v2 原件在 `back/bsp_rtos_v2.*`），并在 `add_subdirectory` 之前写：

```cmake
set(BSP_USE_FREERTOS ON)
```

I2C、SPI 的函数要在 CubeMX 打开对应外设之后才会编进来。

## 中断转接

本库不定义 HAL 回调。写在 `main.c` 的 `USER CODE` 里：

```c
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan) {
    BspCan_onRxFifo0(hcan);
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs) {
    BspFdcan_onRxFifo0(hfdcan);
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size) {
    BspUart_onRxEvent(huart, Size);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    BspUart_onTxCplt(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    BspUart_onError(huart);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    BspGpio_onExti(GPIO_Pin);
}
```

## CAN（F103 / F407）

头文件 `bsp_can.h`。这是经典 CAN，句柄类型是 `CAN_HandleTypeDef`。H7 不要用这个头文件。

CubeMX 先调用 `MX_CANx_Init()`。

F407 的两路 CAN 共用 28 个 filter bank：

| 总线 | bank_start | bank_end | slave_start |
|---|---|---|---|
| CAN1 | 0 | 14 | 14 |
| CAN2 | 14 | 28 | 14 |

两路的 `slave_start` 必须相同。F103 只有一路，填 `0, 14, 14`。`BSP_CAN_MAX_BUS` 目前是 2，只决定能同时登记几路，不决定芯片有几路。要第三路经典 CAN 时改这个宏，并传入那一路自己的 bank 区间。

不调用 `BspCan_addStdFilter()` 时，`BspCan_start()` 会收全部标准数据帧。扩展帧和远程帧进不了 FIFO。订阅掩码 `0x7FF` 只收一个标准 ID，掩码 `0` 收全部标准帧。匹配公式是 `(报文 ID & mask) == (订阅 ID & mask)`。

```c
BspCan_t can1;

BspCan_init(&can1, &hcan1, 0, 14, 14);
BspCan_subscribe(&can1, 0x201, 0x7FF, &motor, on_motor);
BspCan_start(&can1);

uint8_t data[8] = {0};
BspCan_sendStd(&can1, 0x200, data, 8);
```

`BspCanMsg_t`：`id` 是 11 位标准 ID，`data[8]` 是数据，`len` 是 0 到 8。这个结构只在回调期间有效。

`BspCan_init(self, hcan, bank_start, bank_end, slave_start)`  
登记这一路并清零订阅表，不启动外设。成功返回 `0`。

`BspCan_addStdFilter(self, std_id, mask)`  
追加一个硬件过滤器，占用下一个 bank，不覆盖已有的。`mask` 为 `0` 时该 bank 接收全部标准数据帧。bank 用完返回 `-1`。

`BspCan_start(self)`  
启动 CAN，并打开 FIFO0 接收中断。还没有过滤器时先装一个全收标准数据帧的过滤器。

`BspCan_subscribe(self, std_id, mask, context, callback)`  
软件订阅。`context` 在回调里原样传回。`callback` 不能是 `NULL`。表满返回 `-1`。`start` 前后都可以订阅。回调在中断里执行。

`BspCan_sendStd(self, std_id, data, len)`  
发送一帧标准数据帧。`len` 大于 8 时截成 8。成功返回 `0`，失败返回 `-1`。邮箱满和还没启动都是 `-1`。周期电流发送失败就等下一拍，不要把旧帧排队。

`BspCan_error(self)`  
返回 HAL 累积的错误标志。这不是单次发送的结果。

`BspCan_onRxFifo0(hcan)`  
在 `HAL_CAN_RxFifo0MsgPendingCallback` 里调用。把 FIFO0 里已经到达的帧读完，再按订阅表分发。扩展帧丢掉。

每路最多 `BSP_CAN_MAX_SUBS`（16）条订阅。

## FDCAN（H7）

头文件 `bsp_fdcan.h`。H7 的外设是 FDCAN，句柄类型是 `FDCAN_HandleTypeDef`。CubeMX 先调用 `MX_FDCANx_Init()`，Frame Format 选 Classic，才能和 F4、大疆电机互通。

每一路有自己的标准过滤器，数量是 CubeMX 里的 Std Filters Number。只全收、不调用 `BspFdcan_addStdFilter()` 时，这个数可以填 0。过滤器要在 `BspFdcan_start()` 之前加完。

没加过滤器时，标准数据帧全部进入 FIFO0。加过过滤器之后，不匹配的标准帧丢掉。扩展帧、远程帧、超过 8 字节的 CAN FD 帧都丢掉。

```c
BspFdcan_t can1;

BspFdcan_init(&can1, &hfdcan1);
BspFdcan_subscribe(&can1, 0x201, 0x7FF, &motor, on_motor);
BspFdcan_start(&can1);

uint8_t data[8] = {0};
BspFdcan_sendStd(&can1, 0x200, data, 8);
```

`BspFdcanMsg_t` 的字段和 `BspCanMsg_t` 相同：`id`、`data[8]`、`len`。只在回调期间有效。

`BspFdcan_init(self, hfdcan)`  
登记这一路并清零订阅表。同时最多 `BSP_FDCAN_MAX_BUS`（3）路。H743 用 2 路，H723 可以用第 3 路。

`BspFdcan_addStdFilter(self, std_id, mask)`  
占用下一个标准过滤器，匹配公式与订阅相同。下标超过 Std Filters Number 返回 `-1`。

`BspFdcan_start(self)`  
设置全局过滤，启动外设，打开 FIFO0 新消息中断。

`BspFdcan_subscribe(self, std_id, mask, context, callback)`  
软件订阅，最多 16 条。`start` 前后都可以调用。

`BspFdcan_sendStd(self, std_id, data, len)`  
发送经典 CAN 标准数据帧，不发 CAN FD。失败返回 `-1`，包括发送 FIFO 满。

`BspFdcan_error(self)`  
返回 HAL 累积错误标志。

`BspFdcan_service(self)`  
每拍（或低频）调用。读取 `HAL_FDCAN_GetProtocolStatus`，发现 BusOff 时置 `recover_needed` 并计 `busoff_count`，随后调用 `BspFdcan_recover`；恢复失败的退避计数保存在 `recover_wait`。

`BspFdcan_recover(self)`  
总线关闭恢复：`HAL_FDCAN_Stop` → `HAL_FDCAN_Start` → 重新激活已打开的接收中断。成功清 `recover_needed`、`recover_count++`；失败 `recover_fail++` 并返回 `-1`。可观测字段：`running`、`recover_needed`、`recover_wait`、`busoff_count`、`recover_count`、`recover_fail`。

`BspFdcan_onRxFifo0(hfdcan)`  
在 `HAL_FDCAN_RxFifo0Callback` 里调用。只处理 CubeMX 把接收 FIFO 配在 FIFO0 的那一路。

`BspFdcan_onRxFifo1(hfdcan)`  
在 `HAL_FDCAN_RxFifo1Callback` 里调用。

云台工程 `H7_sentry/gimbal` 是 STM32H723VGT6，三路都是经典帧。FDCAN1 的接收元素在 FIFO0，FDCAN2 和 FDCAN3 在 FIFO1。每路的 Std Filters Number 是 1。要收多台电机时不要调用 `BspFdcan_addStdFilter()`，让 `start` 全收，再用 `subscribe` 按 ID 分发。

## UART

头文件 `bsp_uart.h`。CubeMX 先调用 `MX_USARTx_UART_Init()`。这条串口的 RX、TX DMA 都选 Normal，并打开 UART 和 DMA 中断。

`rx_storage` 被对半切开做乒乓。单帧上限是 `rx_capacity / 2`。遥控器 18 字节给 64。裁判系统给 512。`tx_storage` 传 `NULL` 表示只收不发。

```c
BspUart_t uart1;
static uint8_t rx[512];
static uint8_t tx[256];

BspUart_init(&uart1, &huart1, rx, sizeof(rx), tx, sizeof(tx), on_frame, NULL);
BspUart_send(&uart1, bytes, len);
```

`BspUart_init(...)`  
挂上 DMA 收发，不调用 `HAL_UART_Init()`。没有 RX DMA、缓冲小于 2 字节、或启动接收失败，返回 `-1`。

`BspUart_send(self, data, len)`  
返回放进发送环的字节数。环满时小于 `len`。没配发送缓冲返回 `-1`。`len` 为 0 返回 `0`。环形缓冲实际能存 `tx_capacity - 1` 字节。

`BspUart_onRxEvent(huart, size)`  
在 `HAL_UARTEx_RxEventCallback` 里调用。半传输忽略。空闲或收满后换另一半缓冲。`data` 指向刚收完的那一半，回调返回后会被覆盖。

`BspUart_onTxCplt(huart)`  
在 `HAL_UART_TxCpltCallback` 里调用。还有数据就继续 DMA。

`BspUart_onError(huart)`  
在 `HAL_UART_ErrorCallback` 里调用。丢掉半包，重新启动接收；错误计入 `error_count` / `rx_dropped`。

`BspUart_service(self)`  
每拍（或低频）调用。若接收未处于武装状态（`rx_armed == 0`），重新启动 DMA 接收；`RxState` 不是 READY 时先 `HAL_UART_AbortReceive` 再重开，失败计数 `abort_fail` / `arm_fail`。

最多登记 `BSP_UART_MAX`（6）路。每次 DMA 发送最多 `BSP_UART_DMA_CHUNK`（128）字节，更长的数据会分几次发完。

## USART

头文件 `bsp_usart.h`。和 `bsp_uart` 不是同一套。

一路串口一个 `Usart_t`。CubeMX 先调用 `MX_USARTx_UART_Init()`，并配好 RX DMA。接收靠空闲中断判断一帧结束，长度是 DMA 还没写完的计数差出来的，然后从缓冲头重新收。库只把 `data` 和 `len` 交给回调，不认识遥控器或陀螺仪的帧格式。

发送一次一帧。配了 TX DMA 就走 DMA，否则走中断。上一帧没发完返回 `HAL_BUSY`。`data` 要保持到发送完成。

```c
Usart_t imu;
static uint8_t imu_rx[128];

Usart_init(&imu, &huart1, imu_rx, sizeof(imu_rx));
Usart_bind(&imu, &imu_dev, imu_on_frame);
Usart_send(&imu, cmd, cmd_len);
```

`it.c` 里要写在 `HAL_UART_IRQHandler` 前面，空闲标志才会先被这层看到：

```c
void USART1_IRQHandler(void) {
    Usart_onIdle(&huart1);
    HAL_UART_IRQHandler(&huart1);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    Usart_onTxCplt(huart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
    Usart_onError(huart);
}
```

`Usart_init` 返回 `0` 成功。`Usart_send` 返回 `HAL_StatusTypeDef`。回调执行期间缓冲有效，返回后会被下一帧覆盖。

`Usart_service(self)`  
每拍（或低频）调用，接收未武装（`rx_armed == 0`）时重新 `HAL_UART_Receive_DMA`，`RxState` 非 READY 时先 `HAL_UART_AbortReceive`。`arm_fail` / `abort_fail` / `rx_dropped` / `error_count` 计数在对象里。

## GPIO

头文件 `bsp_gpio.h`。

CubeMX 已经配好的引脚用 `BspGpio_bind`，只记住端口和引脚。要自己配模式用 `BspGpio_init`。输出引脚初始化结束后是低电平。

外部中断的线、沿和 NVIC 仍在 CubeMX 里开。同一条 EXTI 线全芯片只有一个回调，PA5 和 PB5 不能各登记一个。

```c
BspGpio_t led;
BspGpio_bind(&led, GPIOH, GPIO_PIN_12);
BspGpio_write(&led, 1);

BspGpio_attachExti(GPIO_PIN_5, on_limit, NULL);
```

`BspGpioMode_t`：`BSP_GPIO_IN_FLOAT` 浮空输入，`BSP_GPIO_IN_UP` 上拉，`BSP_GPIO_IN_DOWN` 下拉，`BSP_GPIO_OUT_PP` 推挽，`BSP_GPIO_OUT_OD` 开漏。

`BspGpio_write(self, high)`：`high` 非 0 写高。  
`BspGpio_read(self)`：高电平返回 `1`，低电平返回 `0`。  
`BspGpio_toggle(self)`：翻转输出。  
`BspGpio_attachExti(pin, callback, context)`：`pin` 用 `GPIO_PIN_0` 到 `GPIO_PIN_15` 里的一个。  
`BspGpio_onExti(pin)`：在 `HAL_GPIO_EXTI_Callback` 里调用。

## PWM

头文件 `bsp_pwm.h`。定时器的 PWM 模式和引脚在 CubeMX 里配。需要 `HAL_TIM_MODULE_ENABLED`。

```c
BspPwm_t pwm;
BspPwm_init(&pwm, &htim2, TIM_CHANNEL_1);
BspPwm_start(&pwm);
BspPwm_setDuty(&pwm, 0.5f);
```

`BspPwm_init(self, htim, channel)`  
只记住句柄和通道。`channel` 用 `TIM_CHANNEL_1` 到 `TIM_CHANNEL_4`。

`BspPwm_start(self)` / `BspPwm_stop(self)`  
启动或停止该通道。

`BspPwm_setCompare(self, compare)`  
直接写比较值。大于 ARR 时截成 ARR。

`BspPwm_setDuty(self, duty)`  
`duty` 是 `0` 到 `1`，不是 `0` 到 `100`。超出范围会被夹住。

## DMA 缓冲区与 D-Cache

头文件 `bsp_dma.h`。H7 的 FDCAN、UART DMA 等缓冲区不要放 DTCM（DMA 访问不到），放 `.dma_buffer` 段（RAM_D1/RAM_D2）：

```c
static uint8_t rx[512] BSP_DMA_SECTION;   /* H7 有 DCache 时自动 section(".dma_buffer") + 32 字节对齐 */
```

有 `__DCACHE_PRESENT` 的系列：DMA 发货前 `BspDma_clean(buf, len)`，DMA 收货后 `BspDma_invalidate(buf, len)`；无 Cache 系列是空操作。工程链接脚本要有 `.dma_buffer` 段。

## USB CDC 传输薄层

头文件 `bsp_usb_cdc.h`。不依赖 USB 中间件，只管一个 64 字节发送缓冲的忙碌状态和计数：

```c
static BspUsbCdc_t cdc;
BspUsbCdc_init(&cdc, usb_tx_cb, &huart_ctx);       /* usb_tx_cb 里调 CDC_Transmit_HS */
BspUsbCdc_bindRx(&cdc, on_usb_rx, &dev);           /* USB 接收回调里调 BspUsbCdc_onRx */
BspUsbCdc_send(&cdc, frame, 21);
/* CDCSendCplt 回调里调 BspUsbCdc_onTxCplt(&cdc) */
```

`BspUsbCdc_send` 在上一帧未完成时返回 `-2`（不排队），超过 64 字节返回 `-1`。字段 `tx_count` / `tx_fail` / `tx_busy_count` / `rx_count` 用于观测。

## 时间

头文件 `bsp_time.h`。用内核 DWT 周期计数器，不占用定时器。`SystemClock_Config()` 之后调用一次 `BspDwt_init()`。计数频率是 HCLK。

`BspDwt_init()`  
打开跟踪并清零周期计数器。

`BspDwt_delayUs(us)`  
忙等。`us` 为 0，或时钟还没配好时直接返回。

`BspDwt_micros()`  
从上一次 `init` 起经过的微秒。168 MHz 下大约 25 秒回绕，只适合短间隔。

`BspDwt_cycles()`  
周期计数器原值。两次读数相减可以跨过回绕。

`BspDelay_ms(ms)`  
调度器已经在跑、并且编译了 `BSP_USE_FREERTOS` 时调用 `osDelay`。否则调用 `HAL_Delay`。

## I2C

头文件 `bsp_i2c.h`。CubeMX 打开 I2C 之后这些函数才会存在。阻塞读写，放在初始化里，不要在中断里调用。

`addr_7bit` 是 7 位地址，函数内部左移 1 位。`BSP_I2C_REG_8BIT` 是 8 位寄存器地址，`BSP_I2C_REG_16BIT` 是 BSP 自己的枚举；源码按当前 HAL 系列映射（F1 的 16 位宏是 `0x10`，H7 的是 `2`）。

```c
BspI2c_t i2c;
BspI2c_init(&i2c, &hi2c1, 10);
BspI2c_ready(&i2c, 0x50, 3);

uint8_t value = 0;
BspI2c_readReg(&i2c, 0x50, 0x00, BSP_I2C_REG_8BIT, &value, 1);
BspI2c_writeReg(&i2c, 0x50, 0x00, BSP_I2C_REG_8BIT, &value, 1);
```

`BspI2c_init(self, hi2c, timeout_ms)` 只保存句柄和超时。  
`BspI2c_ready(self, addr_7bit, trials)` 探测设备是否应答。  
`BspI2c_readReg` / `BspI2c_writeReg` 从 `reg` 开始读写 `len` 字节。

## SPI

头文件 `bsp_spi.h`。CubeMX 打开 SPI，NSS 选 Software，片选脚配成推挽输出。一次 `BspSpi_transact` 期间片选保持低，返回前拉高。不要把一次器件读拆成两次调用。

`tx` 和 `rx` 可以有一个是 `NULL`：只有 `tx` 是只发，只有 `rx` 是只收。

```c
BspSpi_t spi;
BspSpi_init(&spi, &hspi1, GPIOA, GPIO_PIN_4, 5);

uint8_t tx[2] = {0x80, 0x00};
uint8_t rx[2];
BspSpi_transact(&spi, tx, rx, 2);
```

## RTOS

头文件 `bsp_rtos.h`。这是 RTOS 的薄封装：主线是 CMSIS-RTOS **v1**（`cmsis_os.h` + FreeRTOS 原生 API），v2 原件在 `back/bsp_rtos_v2.*`。对外函数签名两代一致，换工程只换实现文件。

任务在 `MX_FREERTOS_Init` 或默认任务里创建。不要自己调用 `osKernelStart()`。`stack_bytes` 的单位是字节。超时可以用 `BSP_WAIT_FOREVER`。互斥锁不能在中断里用。队列里存的是一份拷贝。优先级只有 `-3..+3` 七档，非法值直接失败（不降级）。

```c
BspMutex_t lock;
BspMutex_init(&lock);
BspMutex_lock(&lock, BSP_WAIT_FOREVER);
BspMutex_unlock(&lock);

BspSem_t sem;
BspSem_init(&sem, 1, 0);          /* 需要 configUSE_COUNTING_SEMAPHORES = 1 */
BspSem_acquire(&sem, 10);
BspSem_release(&sem);
BspSem_releaseIsr(&sem);

BspQueue_t queue;
BspQueue_init(&queue, sizeof(item), 8);
BspQueue_put(&queue, &item, 0);
BspQueue_putIsr(&queue, &item);
BspQueue_get(&queue, &item, BSP_WAIT_FOREVER);
```

### 周期任务（1kHz 控制环用这个）

```c
static BspTickRef_t s_tick = BSP_TICKREF_INIT;   /* 初值 0，首次调用自动对齐 */

static void ControlTask(void *arg)
{
    (void)arg;
    for (;;) {
        /* 读传感器、算 LQR/VMC、写电机 */
        BspThread_delayUntil(&s_tick, 1);        /* 1 ms 固定周期 */
    }
}

osThreadId id = BspThread_create(ControlTask, NULL, "ctrl", 2048, osPriorityHigh);
```

`BspThread_delayUntil` = 固定周期；`BspDelay_ms` = 相对延迟，会累积漂移。控制环不要用后者。周期内部优先走 `vTaskDelayUntil`；工程没开 `INCLUDE_vTaskDelayUntil` 时自动退化成“算目标 tick + vTaskDelay”，精度同为 1 tick。超期（上一轮算太久）时不补睡，直接对齐当前时刻。

### 可观测性

```c
uint32_t free_bytes = BspThread_stackFree();   /* 当前任务栈历史最低剩余；未开统计时返回 0xFFFFFFFF */
uint32_t heap_free  = BspKernel_heapFree();
uint32_t heap_min   = BspKernel_heapMinFree();
uint32_t now_ticks  = BspKernel_ticks();
uint32_t tick_hz    = BspKernel_tickHz();
```

`BspThread_stackFree` 需要 CubeMX 打开 `FreeRTOS -> Include parameters -> uxTaskGetStackHighWaterMark`。`BspKernel_heapMinFree` 需要 heap_4/heap_5（CubeMX 默认 heap_4）。

`BspThread_create` 失败返回 `NULL`。其余函数返回 `0` 成功，`-3` 超时，`-2` 资源不可用，`-1` 其它失败。`BspQueue_putIsr` 和 `BspSem_releaseIsr` 不等待。`BspMutex_init`/`BspSem_init`/`BspQueue_init` 对已初始化的对象返回 `-1`，不会重复创建内核对象。
