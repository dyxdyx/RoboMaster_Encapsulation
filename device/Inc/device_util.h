#ifndef DEVICE_UTIL_H
#define DEVICE_UTIL_H

/*
 * 设备层共用的字节序小工具。
 *
 * 全部是 static inline + 手写移位，不依赖 memcpy 优化，也不假设对齐：
 * CAN 帧里的 data[8] 可能落在奇数地址，直接取 uint16_t* 在 Cortex-M7 上会 HardFault。
 *
 * 大端：大疆、达妙、本末、裁判系统。
 * 小端：瓴控、CH040、超级电容、INA226。
 */

#include <stdint.h>

/* 读大端无符号 16 位。 */
static inline uint16_t dev_u16_be(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

/* 读大端有符号 16 位。 */
static inline int16_t dev_i16_be(const uint8_t *p) {
    return (int16_t)dev_u16_be(p);
}

/* 写大端无符号 16 位。 */
static inline void dev_put_u16_be(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)v;
}

/* 写大端有符号 16 位。 */
static inline void dev_put_i16_be(uint8_t *p, int16_t v) {
    dev_put_u16_be(p, (uint16_t)v);
}

/* 读小端无符号 16 位。 */
static inline uint16_t dev_u16_le(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[1] << 8) | p[0]);
}

/* 读小端有符号 16 位。 */
static inline int16_t dev_i16_le(const uint8_t *p) {
    return (int16_t)dev_u16_le(p);
}

/* 写小端无符号 16 位。 */
static inline void dev_put_u16_le(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

/* 写小端有符号 16 位。 */
static inline void dev_put_i16_le(uint8_t *p, int16_t v) {
    dev_put_u16_le(p, (uint16_t)v);
}

/* 读小端无符号 32 位。 */
static inline uint32_t dev_u32_le(const uint8_t *p) {
    return ((uint32_t)p[0]) | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* 读小端 float。CH040 的浮点就是小端 IEEE754。 */
static inline float dev_f32_le(const uint8_t *p) {
    uint32_t bits = dev_u32_le(p);
    float value;
    __builtin_memcpy(&value, &bits, sizeof(value));
    return value;
}

/* 把 value 夹在 [low, high]。low 大于 high 时交换，避免调用方写反。 */
static inline float dev_clampf(float value, float low, float high) {
    if (low > high) {
        float tmp = low;
        low = high;
        high = tmp;
    }
    if (value < low) {
        return low;
    }
    if (value > high) {
        return high;
    }
    return value;
}

#endif
