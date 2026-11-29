# 顶层骨架。
#
# 这个文件只是让 IDE 认出 bsp/ 和 device/ 是两个 CMake 子工程，方便单独看代码。
# 真正的构建入口在使用方的 CubeMX 工程里：把下面两行 add_subdirectory 加进去即可。
#
# 单独 `cmake -S . -B build` 能 configure，但编不过——HAL 头文件和启动文件由
# CubeMX 工程提供，不在本仓库里。
#
#   add_subdirectory(path/to/bsp    ${CMAKE_BINARY_DIR}/bsp)
#   add_subdirectory(path/to/device ${CMAKE_BINARY_DIR}/device)
#   target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE bsp device)

cmake_minimum_required(VERSION 3.20)

project(RoboMaster_Encapsulation LANGUAGES C)

add_subdirectory(bsp)
add_subdirectory(device)
