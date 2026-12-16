/**
 * @file spark_capture_tim.c
 * @brief hal/spark_capture.h on TIM4 CH1 (SPARK_IN, PD12) for the spark features: a STUB (T88, D-156).
 *
 * "Not configured": hal_spark_init() returns false and every other call reports nothing, so the
 * vibration task leaves SPARK_STATE UNAVAILABLE. Why it is not wired: rt-core.ioc configures TIM4 CH1 as an
 * input capture, but with prescaler 0 (a 16-bit counter that wraps in a fraction of a millisecond at the
 * timer clock) and without the TIM4 interrupt, and no ISR may be added without a GUI step that
 * regenerates the project. Needed before this stub can be replaced (user, CubeMX):
 *   1. TIM4: prescaler for a 1 MHz tick (timer clock / 1 MHz - 1), period 65535, input filter on CH1 (ICF),
 *      rising edge, NVIC "TIM4 global interrupt" enabled at a priority numerically at or above
 *      configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (the ISR calls no FreeRTOS API).
 *   2. Then: hal_spark_init() starts HAL_TIM_IC_Start_IT(CH1) and enables the update interrupt; the ISR
 *      (CC1 and update flags only, CH2-CH4 belong to the wheel and PPS inputs) extends the 16-bit stamp
 *      with a software overflow count and calls spark_ring_push() (src/hal/spark_ring.c, host-tested,
 *      add it to this image then); it also counts edges per millisecond and masks CC1 above a bound, so a
 *      broken conditioner cannot starve the safety tasks with an interrupt storm.
 * Bench: tests/bench/vibration_spark.md.
 */
#include "hal/spark_capture.h"

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/vib_io (own scan unit) */
bool hal_spark_init(void)
{
    return false;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/vib_io (own scan unit) */
uint32_t hal_spark_tick_hz(void)
{
    return 0u;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/vib_io (own scan unit) */
uint32_t hal_spark_now(void)
{
    return 0u;
}

/* cppcheck-suppress misra-c2012-8.7 ; DEV-002: called by services/vib_io (own scan unit) */
uint32_t hal_spark_read(uint32_t *stamps, uint32_t max, uint32_t *lost)
{
    (void)stamps;
    (void)max;
    *lost = 0u;
    return 0u;
}
