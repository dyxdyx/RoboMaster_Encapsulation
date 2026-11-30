#include "bsp_rtos.h"

/*
 * CMSIS-RTOS v1 工程的主线实现。
 *
 * 对外函数和 bsp/back/bsp_rtos_v2.c 完全一致，内部直接调 FreeRTOS 原生 API。
 * 原因是 v1 的 osThreadDef 把入口函数绑死在编译期，osThreadCreate 只能吃
 * 编译期生成的 def 结构体，没法在运行时把函数指针传进来；而本封装必须支持
 * “任意函数 + 任意栈大小 + 任意优先级”，所以绕开 osThreadCreate。
 *
 * 优先级换算和 CubeMX 自己的 cmsis_os.c 保持一致：
 *   fpriority = tskIDLE_PRIORITY + (priority - osPriorityIdle)
 * osPriorityIdle = -3，所以 osPriorityLow(-2) 得到 1，osPriorityNormal(0) 得到 3。
 */

#if (configMAX_PRIORITIES <= 0)
#error "configMAX_PRIORITIES 必须是正数"
#endif

/* CMSIS 的 osPriority 是 -3..+3，换算成 FreeRTOS 的 0..configMAX_PRIORITIES-1。 */
static UBaseType_t bsp_priority(osPriority priority) {
    UBaseType_t value;

    value = (UBaseType_t)((int)priority - (int)osPriorityIdle);
    if (value > (UBaseType_t)(configMAX_PRIORITIES - 1)) {
        value = (UBaseType_t)(configMAX_PRIORITIES - 1);
    }
    return value;
}

/* 优先级合法性：挡住 osPriorityError(0x84) 和负数越界，别让配置错误静默变成“中间档”。 */
static int bsp_priority_valid(osPriority priority) {
    int raw = (int)priority;

    return (raw >= (int)osPriorityIdle && raw <= (int)osPriorityRealtime) ? 1 : 0;
}

/* 毫秒换成 tick。BSP_WAIT_FOREVER 给 portMAX_DELAY，不是 0xFFFFFFFF 个 tick。 */
static TickType_t bsp_ticks(uint32_t timeout_ms) {
    if (timeout_ms == BSP_WAIT_FOREVER) {
        return portMAX_DELAY;
    }
    return pdMS_TO_TICKS(timeout_ms);
}

osThreadId BspThread_create(BspThreadFunc_t entry, void *argument, const char *name,
                            uint32_t stack_bytes, osPriority priority) {
    TaskHandle_t handle = NULL;
    uint32_t words;
    BaseType_t created;

    if (entry == NULL || stack_bytes == 0u) {
        return NULL;
    }
    if (!bsp_priority_valid(priority)) {
        return NULL;
    }

    /* FreeRTOS 的栈深单位是 StackType_t（Cortex-M 上是 4 字节），这里把字节换成字数。 */
    words = (stack_bytes + sizeof(StackType_t) - 1u) / sizeof(StackType_t);
    if (words == 0u) {
        words = 1u;
    }

    created = xTaskCreate((TaskFunction_t)entry,
                          (name != NULL) ? name : "bsp",
                          (configSTACK_DEPTH_TYPE)words,
                          argument,
                          bsp_priority(priority),
                          &handle);

    return (created == pdPASS) ? (osThreadId)handle : NULL;
}

int BspThread_delayUntil(BspTickRef_t *ref, uint32_t period_ms) {
    TickType_t period;
    TickType_t now;
    TickType_t target;
    TickType_t wait;
    int32_t behind;

    if (ref == NULL || period_ms == 0u) {
        return -1;
    }

    period = pdMS_TO_TICKS(period_ms);
    if (period == 0u) {
        period = 1u; /* tick 频率低于 1kHz 时，别退化成忙等 */
    }

#if defined(INCLUDE_vTaskDelayUntil) && (INCLUDE_vTaskDelayUntil == 1)
    if (*ref == 0u) {
        *ref = xTaskGetTickCount();
    }
    vTaskDelayUntil(ref, period);
    (void)now;
    (void)target;
    (void)wait;
    (void)behind;
#else
    /*
     * 工程没开 INCLUDE_vTaskDelayUntil（H7_wheel 默认就是 0），
     * 自己算目标 tick 再 vTaskDelay。精度同样是 1 tick。
     */
    now = xTaskGetTickCount();
    if (*ref == 0u) {
        *ref = now;
    }

    target = *ref + period;
    /* 用有符号差判断是否还没到点，tick 溢出时会自然回绕。 */
    behind = (int32_t)(target - now);

    if (behind > 0) {
        wait = (TickType_t)behind;
        vTaskDelay(wait);
        *ref = target;
    } else {
        /* 已经超期：不补睡，直接对齐当前时刻，避免连续补帧把控制环打爆。 */
        *ref = now;
    }
#endif

    return 0;
}

uint32_t BspThread_stackFree(void) {
#if defined(INCLUDE_uxTaskGetStackHighWaterMark) && (INCLUDE_uxTaskGetStackHighWaterMark == 1)
    return (uint32_t)uxTaskGetStackHighWaterMark(NULL) * (uint32_t)sizeof(StackType_t);
#else
    return 0xFFFFFFFFu;
#endif
}

uint32_t BspKernel_heapFree(void) {
    return (uint32_t)xPortGetFreeHeapSize();
}

uint32_t BspKernel_heapMinFree(void) {
    return (uint32_t)xPortGetMinimumEverFreeHeapSize();
}

uint32_t BspKernel_ticks(void) {
    return (uint32_t)xTaskGetTickCount();
}

uint32_t BspKernel_tickHz(void) {
    return (uint32_t)configTICK_RATE_HZ;
}

int BspMutex_init(BspMutex_t *self) {
    if (self == NULL || self->id != NULL) {
        return -1; /* 重复 init 直接拒绝，避免泄漏一个内核对象 */
    }

    self->id = (osMutexId)xSemaphoreCreateMutex();
    return (self->id != NULL) ? 0 : -1;
}

int BspMutex_lock(BspMutex_t *self, uint32_t timeout_ms) {
    if (self == NULL || self->id == NULL) {
        return -1;
    }

    /* 拿到返回 pdTRUE；超时返回 pdFALSE。互斥锁不能在中断里拿。 */
    return (xSemaphoreTake((SemaphoreHandle_t)self->id, bsp_ticks(timeout_ms)) == pdTRUE) ? 0 : -3;
}

int BspMutex_unlock(BspMutex_t *self) {
    if (self == NULL || self->id == NULL) {
        return -1;
    }

    return (xSemaphoreGive((SemaphoreHandle_t)self->id) == pdTRUE) ? 0 : -1;
}

int BspSem_init(BspSem_t *self, uint32_t max_count, uint32_t initial) {
    if (self == NULL || self->id != NULL || max_count == 0u || initial > max_count) {
        return -1;
    }

#if (configUSE_COUNTING_SEMAPHORES == 1)
    self->id = (osSemaphoreId)xSemaphoreCreateCounting((UBaseType_t)max_count, (UBaseType_t)initial);
    return (self->id != NULL) ? 0 : -1;
#else
    /*
     * 没打开 COUNTING_SEMAPHORES 时 xSemaphoreCreateCounting 根本不存在。
     * 这里明确失败，不要退化成二值信号量——那会让上层以为计数是对的。
     * CubeMX：FreeRTOS -> Config parameters -> USE_COUNTING_SEMAPHORES。
     */
    return -1;
#endif
}

int BspSem_acquire(BspSem_t *self, uint32_t timeout_ms) {
    if (self == NULL || self->id == NULL) {
        return -1;
    }

    return (xSemaphoreTake((SemaphoreHandle_t)self->id, bsp_ticks(timeout_ms)) == pdTRUE) ? 0 : -3;
}

int BspSem_release(BspSem_t *self) {
    if (self == NULL || self->id == NULL) {
        return -1;
    }

    return (xSemaphoreGive((SemaphoreHandle_t)self->id) == pdTRUE) ? 0 : -1;
}

int BspSem_releaseIsr(BspSem_t *self) {
    BaseType_t woken = pdFALSE;
    BaseType_t given;

    if (self == NULL || self->id == NULL) {
        return -1;
    }

    given = xSemaphoreGiveFromISR((SemaphoreHandle_t)self->id, &woken);
    /* 如果唤醒的任务优先级比当前被中断的任务高，退出中断时立刻切过去。 */
    portYIELD_FROM_ISR(woken);
    return (given == pdTRUE) ? 0 : -1;
}

int BspQueue_init(BspQueue_t *self, uint32_t item_size, uint32_t capacity) {
    if (self == NULL || self->id != NULL || item_size == 0u || capacity == 0u) {
        return -1;
    }

    self->id = (osMessageQId)xQueueCreate((UBaseType_t)capacity, (UBaseType_t)item_size);
    return (self->id != NULL) ? 0 : -1;
}

int BspQueue_put(BspQueue_t *self, const void *item, uint32_t timeout_ms) {
    TickType_t ticks;
    BaseType_t sent;

    if (self == NULL || self->id == NULL || item == NULL) {
        return -1;
    }

    ticks = bsp_ticks(timeout_ms);
    sent = xQueueSend((QueueHandle_t)self->id, item, ticks);

    if (sent == pdTRUE) {
        return 0;
    }
    /* 不等待还发不进去，就是队列满；等过一轮还是失败，才算超时。 */
    return (ticks == 0u) ? -2 : -3;
}

int BspQueue_putIsr(BspQueue_t *self, const void *item) {
    BaseType_t woken = pdFALSE;
    BaseType_t sent;

    if (self == NULL || self->id == NULL || item == NULL) {
        return -1;
    }

    sent = xQueueSendFromISR((QueueHandle_t)self->id, item, &woken);
    portYIELD_FROM_ISR(woken);
    return (sent == pdTRUE) ? 0 : -2;
}

int BspQueue_get(BspQueue_t *self, void *item, uint32_t timeout_ms) {
    if (self == NULL || self->id == NULL || item == NULL) {
        return -1;
    }

    return (xQueueReceive((QueueHandle_t)self->id, item, bsp_ticks(timeout_ms)) == pdTRUE) ? 0 : -3;
}
