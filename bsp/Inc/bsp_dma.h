#ifndef BSP_DMA_H
#define BSP_DMA_H

#include "bsp_port.h"

#include <stddef.h>
#include <stdint.h>

/*
 * DMA 缓冲区与 Cache 维护。
 *
 * 规则：
 *   1. DMA 可访问的内存不能放在 DTCM（0x20000000 起 128KB）。H7 上 DMA1/DMA2 都够不到 TCM。
 *   2. 带 D-Cache 的芯片（H743/H723 等）上，CPU 写、DMA 读之前先 clean；
 *      DMA 写、CPU 读之前先 invalidate。
 *   3. 缓冲区按 32 字节对齐，避免 cache line 共享造成的踩踏。
 *   4. 本库不替外设调用这些函数；需要时由工程在收发前后显式调用。
 *
 * .dma_buffer 段由各工程的链接脚本提供（H7_wheel 的 STM32H723xG_flash.ld 里是 RAM_D2 NOLOAD）。
 * 工程若没有这个段，请定义 BSP_DMA_SECTION 为空，或换成自己的段名。
 */

#ifndef BSP_DMA_SECTION
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
#define BSP_DMA_SECTION __attribute__((section(".dma_buffer"), aligned(32)))
#else
#define BSP_DMA_SECTION __attribute__((aligned(32)))
#endif
#endif

#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)

/* CPU 写完后、交给 DMA 读之前调用。范围会向外扩到 32 字节边界。 */
static inline void BspDma_clean(const void *addr, uint32_t size) {
    uintptr_t start;
    uintptr_t end;

    if (addr == NULL || size == 0u) {
        return;
    }
    start = (uintptr_t)addr & ~(uintptr_t)31u;
    end = ((uintptr_t)addr + (uintptr_t)size + 31u) & ~(uintptr_t)31u;
    SCB_CleanDCache_by_Addr((uint32_t *)start, (int32_t)(end - start));
    __DSB();
}

/* DMA 写完、CPU 读之前调用。范围会向外扩到 32 字节边界。 */
static inline void BspDma_invalidate(const void *addr, uint32_t size) {
    uintptr_t start;
    uintptr_t end;

    if (addr == NULL || size == 0u) {
        return;
    }
    start = (uintptr_t)addr & ~(uintptr_t)31u;
    end = ((uintptr_t)addr + (uintptr_t)size + 31u) & ~(uintptr_t)31u;
    __DSB();
    SCB_InvalidateDCache_by_Addr((void *)start, (int32_t)(end - start));
    __DSB();
}

#else

/* 没有 D-Cache 的芯片上这两个函数为空操作。 */
static inline void BspDma_clean(const void *addr, uint32_t size) {
    (void)addr;
    (void)size;
}

static inline void BspDma_invalidate(const void *addr, uint32_t size) {
    (void)addr;
    (void)size;
}

#endif

#endif
