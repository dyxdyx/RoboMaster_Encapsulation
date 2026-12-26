# 设备层。夹在 bsp 和业务之间。
#
# 依赖方向只有一条：app -> device -> bsp -> HAL。
# device 只认 BspFdcan_t / BspUart_t 这类对象，不直接碰 HAL 句柄。
#
# 在 CubeMX 工程里，bsp 之后：
#   add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../bsp ${CMAKE_BINARY_DIR}/bsp)
#   add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../../device ${CMAKE_BINARY_DIR}/device)
#   target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE bsp device)

add_library(device STATIC
    Src/device_time.c
    Src/device_dji.c
    Src/device_dm.c
    Src/device_bm.c
    Src/device_lk.c
    Src/device_ch040.c
    Src/device_remote.c
    Src/device_autoaim.c
    Src/device_referee.c
    Src/device_supercap.c
    Src/device_ina226.c
    Src/device_key.c
    Src/device_buzzer.c
    Src/device_ws2812.c
)

target_include_directories(device PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/Inc
)

if(TARGET bsp)
    target_link_libraries(device PUBLIC bsp)
endif()
