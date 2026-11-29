# RoboMaster_Encapsulation

RoboMaster 机器人固件里**可复用的两层**：外设封装（BSP）和设备封装（Device）。
换一台车、换一块板，这两层不改或只改参数；改的永远是最上面那层业务。

## 分层

```
app      控制逻辑、状态机、裁判系统策略        ← 每个工程自己写
  │
device   帧里的字节是什么意思（DJI、DM、BM、超电、遥控…）
  │
bsp      外设怎么收发（FDCAN、UART、I2C、PWM、GPIO、RTOS 原语）
  │
HAL      STM32Cube 生成的驱动（不在本仓库）
```

依赖方向只有一条：`app → device → bsp → HAL`。反过来一律不做。

## 目录

```
bsp/                外设层
  Inc/ Src/         头文件与实现
  back/             CMSIS-RTOS v2 版本的原件，备查，不参与编译
  API.md            每个外设的接口说明
device/             设备层
  Inc/ Src/         每台设备一个模块
  API.md            每个设备的帧格式与用法
docs/INTEGRATION.md 接入 CubeMX 工程的步骤、HAL 回调转接、CubeMX 配置清单
```

## 依赖

- **STM32 HAL**：由使用方的 CubeMX 工程提供，本仓库不带 HAL 源码。`bsp_port.h` 按芯片宏选择 HAL 头文件。
- **FreeRTOS**：可选。要 `bsp_rtos` 就在 CubeMX 里打开 FreeRTOS 并选 **CMSIS_V1**，然后 `set(BSP_USE_FREERTOS ON)`。
- **CMSIS-DSP**：不依赖。
- C11，`arm-none-eabi-gcc` 与 `armclang` 都能编。

## 接入（CubeMX 生成的 CMake 工程）

```cmake
# 在 add_subdirectory(cmake/stm32cubemx) 之后
set(BSP_USE_FREERTOS ON)                 # 不用 RTOS 就删掉

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/libs/bsp     ${CMAKE_BINARY_DIR}/bsp)
add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/libs/device  ${CMAKE_BINARY_DIR}/device)

target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE bsp device)
```

源文件里只 `#include "device.h"`（它已经把 `bsp.h` 带进来了）。

本仓库顶层的 `CMakeLists.txt` 只是给 IDE 看的目录骨架，**单独 configure 不出固件**——它依赖 CubeMX 工程提供的 HAL 头文件和启动文件。

## 返回值和约定

- `0` 成功，`-1` 其它失败，`-2` 忙，`-3` 超时。
- 对象放全局或 `static`，本库不 `malloc`。
- 收帧回调在中断里跑：只拷字节、置 `seq`，解析放在 `service()`。
- 发送失败不重发：周期指令丢在下一拍，比积压过期指令安全。
- 不定义 HAL 回调、不创建任务、不调 `osDelay`。什么时候跑 `service()` 由上层决定。

## 设备支持

| 模块 | 设备 | 总线 | 实测 |
|---|---|---|---|
| `device_dji` | DJI C620 / C610 电调 | FDCAN | 是 |
| `device_dm` | 达妙 DM-J8009（MIT 模式） | FDCAN | 是 |
| `device_bm` | 本末 BM 电机 | FDCAN | 否（从旧工程反推） |
| `device_lk` | 瓴控 MF6010 | FDCAN | 否（从旧工程反推） |
| `device_supercap` | 超级电容控制板 | FDCAN | 是 |
| `device_remote` | 图传链路遥控器 / 云台交互帧 | FDCAN | 是 |
| `device_ch040` | CH040（HI91）姿态传感器 | UART | 是 |
| `device_referee` | 裁判系统 | UART | 是 |
| `device_ina226` | INA226 电压电流监测 | I2C | 否（车上未接） |
| `device_key` | 按键消抖 | GPIO | 是 |
| `device_buzzer` | 无源蜂鸣器 | PWM | 是 |
| `device_ws2812` | WS2812 / SK6812 灯带 | PWM + DMA | 是 |

“反推”意味着帧格式来自旧工程驱动，方向可信、量纲可能不准（未标定的比例系数一律不猜，只给原值）。

## 版本

- BSP：CMSIS-RTOS **v1** 为主线；v2 原件保留在 `bsp/back/`，文件名带 `_v2` 后缀，不参与编译。
- 设备层不依赖 RTOS，可在裸机工程里直接用。
