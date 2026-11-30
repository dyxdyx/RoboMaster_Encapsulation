#ifndef BSP_RTOS_H
#define BSP_RTOS_H

/*
 * CMSIS-RTOS 的薄封装，主线给 CMSIS_V1 工程用（FreeRTOS 内核 + cmsis_os.h）。
 *
 * 对外函数和 v2 版一模一样，换工程只换这个文件，上层代码不用动。
 * 内部直接调用 FreeRTOS 原生 API：v1 的 osThreadDef 把入口函数绑在编译期，
 * 没法在运行时传函数指针进去，所以不用 osThreadCreate 那一套。
 *
 * v2 版本的原件在 bsp/back/bsp_rtos_v2.c、bsp/back/bsp_rtos_v2.h，
 * 换到 CMSIS_V2 的工程时把它们换回来即可。
 *
 * CubeMX：Middleware -> FreeRTOS，Interface 选 CMSIS_V1。
 * CMake 在 add_subdirectory(bsp) 之前写 set(BSP_USE_FREERTOS ON)。
 * 任务在 MX_FREERTOS_Init 或默认任务里创建。不要自己调用 osKernelStart，CubeMX 的 main 会调用。
 *
 * 可选的 CubeMX 配置（不开也能编，只是对应 API 返回“不支持”）：
 *   FreeRTOS -> Include parameters -> uxTaskGetStackHighWaterMark = Enabled
 *     打开后 BspThread_stackFree 才能拿到真实水位。
 */
#ifndef BSP_USE_FREERTOS
#error "CubeMX 打开 FreeRTOS，接口选 CMSIS_V1，并在 CMake 里 set(BSP_USE_FREERTOS ON)"
#endif

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "cmsis_os.h"

#define BSP_WAIT_FOREVER osWaitForever /* 锁、信号量、队列的超时参数。一直等。 */

/* 周期任务的节拍基准。必须由调用方持有（静态或结构体成员），初值填 0 即可。 */
typedef TickType_t BspTickRef_t;

#define BSP_TICKREF_INIT 0u /* 第一次 BspThread_delayUntil 会自动对齐到当前 tick。 */

typedef struct {
    osMutexId id; /* xSemaphoreCreateMutex 的结果。NULL 表示还没创建成功。互斥锁不能在中断里用。 */
} BspMutex_t;

typedef struct {
    osSemaphoreId id; /* 计数信号量。releaseIsr 可以在中断里调用。 */
} BspSem_t;

typedef struct {
    osMessageQId id; /* 消息队列。放进去的是一份拷贝，不是指针本身。 */
} BspQueue_t;

/* 任务入口。签名就是 void func(void *argument)，和 CMSIS 两代都兼容。 */
typedef void (*BspThreadFunc_t)(void *argument);

/*
 * 创建任务。stack_bytes 的单位是字节，控制任务可以先给 2048。
 * priority 用 osPriorityLow、osPriorityNormal、osPriorityHigh 这些 v1 的枚举。
 * 注意 v1 的枚举值是 -3..+3，内部按 tskIDLE_PRIORITY + (priority - osPriorityIdle) 换算，
 * 和 CubeMX 自己建任务的换算方式一致，所以两边的优先级可以直接比大小。
 * 优先级非法（osPriorityError 或超出 -3..+3）时直接返回 NULL：这是配置错误，
 * 不接受“落到中间档继续跑”，否则控制任务和普通任务撞优先级，现象很难查。
 * 返回线程句柄。失败时返回 NULL。
 * 任务里的死循环要有 BspDelay_ms 或队列阻塞，否则低优先级任务得不到时间。
 */
osThreadId BspThread_create(BspThreadFunc_t entry, void *argument, const char *name,
                            uint32_t stack_bytes, osPriority priority);

/*
 * 周期节拍：让任务以固定 period_ms 为周期醒来（1kHz 控制环用这个，不要用 BspDelay_ms）。
 *
 * ref 必须由调用方持有，第一次调用时 ref == 0 会自动对齐当前 tick。
 * 内部优先用 vTaskDelayUntil；工程没开 INCLUDE_vTaskDelayUntil 时退化成
 * “算目标 tick 再 vTaskDelay”，精度同样是 1 个 tick。
 * 已经超期（上一轮算太久）时不补睡，直接对齐到当前时刻，避免连续补帧把控制环打爆。
 * 返回 0 成功，-1 参数错。
 */
int BspThread_delayUntil(BspTickRef_t *ref, uint32_t period_ms);

/*
 * 当前任务栈的历史最低剩余（字节）。
 * 需要 CubeMX 打开 uxTaskGetStackHighWaterMark；没打开时返回 0xFFFFFFFF。
 * 在任务里调用，测的就是调用者自己。
 */
uint32_t BspThread_stackFree(void);

/* 内核堆剩余字节（heap_4 的 xPortGetFreeHeapSize）。 */
uint32_t BspKernel_heapFree(void);

/* 内核堆历史最低剩余字节（xPortGetMinimumEverFreeHeapSize，只有 heap_4/heap_5 有）。 */
uint32_t BspKernel_heapMinFree(void);

/* 内核 tick 计数与频率。算超时、做时间戳用。 */
uint32_t BspKernel_ticks(void);
uint32_t BspKernel_tickHz(void);

/* 创建互斥锁。返回 0 成功，-1 失败或已经初始化过（重复 init 不会泄漏内核对象）。 */
int BspMutex_init(BspMutex_t *self);

/* 获取互斥锁。timeout_ms 可以用 BSP_WAIT_FOREVER。返回 0 成功，-3 超时，-1 其它失败。 */
int BspMutex_lock(BspMutex_t *self, uint32_t timeout_ms);

/* 释放互斥锁。必须由持有它的那个任务调用。 */
int BspMutex_unlock(BspMutex_t *self);

/*
 * 创建计数信号量。
 * max_count 是最大计数值，initial 是初始计数值，不能大于 max_count。
 *
 * 需要 FreeRTOSConfig.h 里 configUSE_COUNTING_SEMAPHORES = 1。
 * CubeMX 在 FreeRTOS -> Config parameters 里勾 USE_COUNTING_SEMAPHORES 就有。
 * 没打开时这个函数返回 -1，不会静默创建出一个容量为 1 的假信号量。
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

/* 放入一个元素。队列满了会等到有空位或超时：超时返回 -3，timeout 传 0 且满返回 -2。 */
int BspQueue_put(BspQueue_t *self, const void *item, uint32_t timeout_ms);

/* 在中断里放入一个元素。不等待。队列满了返回 -2。 */
int BspQueue_putIsr(BspQueue_t *self, const void *item);

/* 取出一个元素到 item。item 指向的内存至少要有 item_size 字节。 */
int BspQueue_get(BspQueue_t *self, void *item, uint32_t timeout_ms);

#endif
