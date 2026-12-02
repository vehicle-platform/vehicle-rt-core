/**
 * @file rtos_static.c
 * @brief Static memory for the two kernel-owned tasks (idle, timer service).
 *
 * With configSUPPORT_STATIC_ALLOCATION 1 and configSUPPORT_DYNAMIC_ALLOCATION 0 (T13a,
 * Inc/FreeRTOSConfig.h, USER CODE Defines) the kernel asks the application for the TCB and the
 * stack of the idle task and of the timer service task. cmsis_os2.c carries weak versions of
 * these two hooks; they are replaced here so the sizes and the placement are explicit and owned
 * by this repo, not by a vendor file. Everything is a function-scope static object: nothing is
 * allocated at run time (invariant 5).
 *
 * Placement: .bss in DTCM (the CPU is the only user; no DMA touches a task stack or TCB).
 * Stack overflow is caught by configCHECK_FOR_STACK_OVERFLOW 2 (Src/freertos.c).
 */
#include "FreeRTOS.h"
#include "task.h"

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t **ppxIdleTaskStackBuffer,
                                   uint32_t *pulIdleTaskStackSize);
void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
                                    StackType_t **ppxTimerTaskStackBuffer,
                                    uint32_t *pulTimerTaskStackSize);

/* cppcheck-suppress misra-c2012-8.7 ; DEV-007: kernel hook, called by tasks.c, not by this project */
void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t **ppxIdleTaskStackBuffer,
                                   uint32_t *pulIdleTaskStackSize)
{
    /* Function-scope statics: the storage lasts for the whole run (static duration) and is
     * visible to this hook only (MISRA 8.9). */
    static StaticTask_t idle_task_tcb;
    static StackType_t idle_task_stack[configMINIMAL_STACK_SIZE];

    *ppxIdleTaskTCBBuffer = &idle_task_tcb;
    *ppxIdleTaskStackBuffer = &idle_task_stack[0];
    *pulIdleTaskStackSize = (uint32_t)configMINIMAL_STACK_SIZE;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-007: kernel hook, called by timers.c, not by this project */
void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
                                    StackType_t **ppxTimerTaskStackBuffer,
                                    uint32_t *pulTimerTaskStackSize)
{
    static StaticTask_t timer_task_tcb;
    static StackType_t timer_task_stack[configTIMER_TASK_STACK_DEPTH];

    *ppxTimerTaskTCBBuffer = &timer_task_tcb;
    *ppxTimerTaskStackBuffer = &timer_task_stack[0];
    *pulTimerTaskStackSize = (uint32_t)configTIMER_TASK_STACK_DEPTH;
}
