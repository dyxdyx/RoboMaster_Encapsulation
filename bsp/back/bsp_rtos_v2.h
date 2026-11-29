#ifndef BSP_RTOS_H
#define BSP_RTOS_H

/*
 * 这是 CMSIS-RTOS v2 的薄封装，不是另一套内核。
 * CubeMX：Middleware -> FreeRTOS，Interface 选 CMSIS_V2。
 * CMake 在 add_subdirectory(bsp) 之前写 set(BSP_USE_FREERTOS ON)。
 * 任务在 MX_FREERTOS_Init 或默认任务里创建。不要自己调用 osKernelStart，CubeMX 的 main 会调用。
 */
#ifndef BSP_USE_FREERTOS
#error "CubeMX 打开 FreeRTOS，接口选 CMSIS_V2，并在 CMake 里 set(BSP_USE_FREERTOS ON)"
#endif

#include "cmsis_os2.h"

#define BSP_WAIT_FOREVER osWaitForever /* 锁、信号量、队列的超时参数。一直等。 */

typedef struct {
    osMutexId_t id; /* osMutexNew 的结果。NULL 表示还没创建成功。互斥锁不能在中断里用。 */
} BspMutex_t;

typedef struct {
    osSemaphoreId_t id; /* 计数信号量。releaseIsr 可以在中断里调用。 */
} BspSem_t;

typedef struct {
    osMessageQueueId_t id; /* 消息队列。放进去的是一份拷贝，不是指针本身。 */
} BspQueue_t;

/*
 * 创建任务。stack_bytes 的单位是字节，控制任务可以先给 2048。
 * priority 用 osPriorityLow、osPriorityNormal、osPriorityHigh。
 * 返回线程 id。失败时返回 NULL。
 * 任务里的死循环要有 BspDelay_ms 或队列阻塞，否则低优先级任务得不到时间。
 */
osThreadId_t BspThread_create(osThreadFunc_t entry, void *argument, const char *name,
                              uint32_t stack_bytes, osPriority_t priority);

/* 创建互斥锁。返回 0 成功，-1 失败。 */
int BspMutex_init(BspMutex_t *self);

/* 获取互斥锁。timeout_ms 可以用 BSP_WAIT_FOREVER。返回 0 成功，-3 超时，-2 资源不可用，-1 其它失败。 */
int BspMutex_lock(BspMutex_t *self, uint32_t timeout_ms);

/* 释放互斥锁。必须由持有它的那个任务调用。 */
int BspMutex_unlock(BspMutex_t *self);

/*
 * 创建计数信号量。
 * max_count 是最大计数值，initial 是初始计数值，不能大于 max_count。
 */
int BspSem_init(BspSem_t *self, uint32_t max_count, uint32_t initial);

/* 计数值减一。减到 0 之后再 acquire 会等到有人 release，或超时。 */
int BspSem_acquire(BspSem_t *self, uint32_t timeout_ms);

/* 计数值加一。在任务里调用。 */
int BspSem_release(BspSem_t *self);

/* 计数值加一。在中断里调用。超时固定为 0。 */
int BspSem_releaseIsr(BspSem_t *self);

/*
 * 创建队列。item_size 是一个元素的字节数，capacity 是元素个数。
 * put 和 get 拷贝 item_size 个字节，队列里保存的是副本。
 */
int BspQueue_init(BspQueue_t *self, uint32_t item_size, uint32_t capacity);

/* 放入一个元素。队列满了会等到有空位或超时。 */
int BspQueue_put(BspQueue_t *self, const void *item, uint32_t timeout_ms);

/* 在中断里放入一个元素。不等待。队列满了返回失败。 */
int BspQueue_putIsr(BspQueue_t *self, const void *item);

/* 取出一个元素到 item。item 指向的内存至少要有 item_size 字节。 */
int BspQueue_get(BspQueue_t *self, void *item, uint32_t timeout_ms);

#endif
