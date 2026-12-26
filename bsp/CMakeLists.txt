# 在 CubeMX 工程里、add_subdirectory(cmake/stm32cubemx) 之后：
#
#   add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../bsp ${CMAKE_BINARY_DIR}/bsp)
#   target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE bsp)
#
# FreeRTOS 要在 CubeMX 里打开，接口选 CMSIS_V1，然后在 add_subdirectory 之前：
#
#   set(BSP_USE_FREERTOS ON)
#
# I2C / SPI 的函数只有在 CubeMX 打开了对应 HAL 模块后才会编进来。

add_library(bsp STATIC
    Src/bsp_can.c
    Src/bsp_fdcan.c
    Src/bsp_gpio.c
    Src/bsp_uart.c
    Src/bsp_usart.c
    Src/bsp_i2c.c
    Src/bsp_spi.c
    Src/bsp_pwm.c
    Src/bsp_ws2812.c
    Src/bsp_usb_cdc.c
    Src/bsp_time.c
)

target_include_directories(bsp PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/Inc
)

if(TARGET stm32cubemx)
    target_link_libraries(bsp PUBLIC stm32cubemx)
endif()

option(BSP_USE_FREERTOS "Compile CMSIS-RTOS v1 wrappers" OFF)
if(BSP_USE_FREERTOS)
    target_sources(bsp PRIVATE Src/bsp_rtos.c)
    target_compile_definitions(bsp PUBLIC BSP_USE_FREERTOS)
endif()
