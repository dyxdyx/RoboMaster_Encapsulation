#include "bsp_rtos.h"

/* 毫秒换成 RTOS tick。osWaitForever 原样传下去，表示一直等。 */
static uint32_t ms_to_ticks(uint32_t ms) {
    uint32_t freq;

    if (ms == osWaitForever) {
        return osWaitForever;
    }

    freq = osKernelGetTickFreq(); /* 每秒的 tick 数。CubeMX 通常是 1000，那时 1 ms 就是 1 tick */
    return (uint32_t)(((uint64_t)ms * freq) / 1000u);
}

/* CMSIS 状态码换成这套库的返回值。 */
static int from_os(osStatus_t status) {
    if (status == osOK) {
        return 0;
    }
    if (status == osErrorResource) { /* 当前拿不到，例如锁被占用、队列是空的 */
        return -2;
    }
    if (status == osErrorTimeout) {
        return -3;
    }
    return -1; /* 参数错误或内核还没起来 */
}

osThreadId_t BspThread_create(osThreadFunc_t entry, void *argument, const char *name,
                              uint32_t stack_bytes, osPriority_t priority) {
    osThreadAttr_t attr = {0}; /* 没填的栈内存和 TrustZone 字段保持默认，由内核分配 */

    attr.name = name; /* 调试器里看到的任务名 */
    attr.stack_size = stack_bytes; /* 单位是字节，不是字 */
    attr.priority = priority; /* osPriorityNormal、osPriorityHigh 这类枚举 */
    return osThreadNew(entry, argument, &attr); /* 失败时返回 NULL */
}

int BspMutex_init(BspMutex_t *self) {
    if (self == NULL) {
        return -1;
    }
    self->id = osMutexNew(NULL); /* 默认属性。互斥锁不能在中断里用 */
    return self->id == NULL ? -1 : 0;
}

int BspMutex_lock(BspMutex_t *self, uint32_t timeout_ms) {
    uint32_t ticks;

    if (self == NULL || self->id == NULL) {
        return -1;
    }
    ticks = ms_to_ticks(timeout_ms);
    if (timeout_ms > 0u && timeout_ms != osWaitForever && ticks == 0u) { /* 非零等待至少等一个 tick */
        ticks = 1u;
    }
    return from_os(osMutexAcquire(self->id, ticks)); /* 拿到锁才返回 0 */
}

int BspMutex_unlock(BspMutex_t *self) {
    if (self == NULL || self->id == NULL) {
        return -1;
    }
    return from_os(osMutexRelease(self->id)); /* 必须由持有这把锁的任务调用 */
}

int BspSem_init(BspSem_t *self, uint32_t max_count, uint32_t initial) {
    if (self == NULL || max_count == 0u) { /* 最大计数至少为 1 */
        return -1;
    }
    self->id = osSemaphoreNew(max_count, initial, NULL); /* initial 是初始计数值，不能大于 max_count */
    return self->id == NULL ? -1 : 0;
}

int BspSem_acquire(BspSem_t *self, uint32_t timeout_ms) {
    uint32_t ticks;

    if (self == NULL || self->id == NULL) {
        return -1;
    }
    ticks = ms_to_ticks(timeout_ms);
    if (timeout_ms > 0u && timeout_ms != osWaitForever && ticks == 0u) {
        ticks = 1u;
    }
    return from_os(osSemaphoreAcquire(self->id, ticks)); /* 计数减一。已经是 0 就等到有人 release */
}

int BspSem_release(BspSem_t *self) {
    if (self == NULL || self->id == NULL) {
        return -1;
    }
    return from_os(osSemaphoreRelease(self->id)); /* 计数加一。任务和中断都可以调用 CMSIS 的这个函数 */
}

int BspSem_releaseIsr(BspSem_t *self) {
    return BspSem_release(self); /* 名字标明这是中断里的调用，实际仍是计数加一且不等待 */
}

int BspQueue_init(BspQueue_t *self, uint32_t item_size, uint32_t capacity) {
    if (self == NULL || item_size == 0u || capacity == 0u) {
        return -1;
    }
    self->id = osMessageQueueNew(capacity, item_size, NULL); /* capacity 是元素个数，item_size 是每个元素的字节数 */
    return self->id == NULL ? -1 : 0;
}

int BspQueue_put(BspQueue_t *self, const void *item, uint32_t timeout_ms) {
    uint32_t ticks;

    if (self == NULL || self->id == NULL || item == NULL) {
        return -1;
    }
    ticks = ms_to_ticks(timeout_ms);
    if (timeout_ms > 0u && timeout_ms != osWaitForever && ticks == 0u) {
        ticks = 1u;
    }
    return from_os(osMessageQueuePut(self->id, item, 0, ticks)); /* 拷贝 item_size 字节进队列。优先级 0 */
}

int BspQueue_putIsr(BspQueue_t *self, const void *item) {
    if (self == NULL || self->id == NULL || item == NULL) {
        return -1;
    }
    return from_os(osMessageQueuePut(self->id, item, 0, 0)); /* 超时为 0，中断里不能等待 */
}

int BspQueue_get(BspQueue_t *self, void *item, uint32_t timeout_ms) {
    uint32_t ticks;

    if (self == NULL || self->id == NULL || item == NULL) { /* item 指向的内存至少要有一个元素那么大 */
        return -1;
    }
    ticks = ms_to_ticks(timeout_ms);
    if (timeout_ms > 0u && timeout_ms != osWaitForever && ticks == 0u) {
        ticks = 1u;
    }
    return from_os(osMessageQueueGet(self->id, item, NULL, ticks)); /* 拷贝到 item。不取消息优先级 */
}
