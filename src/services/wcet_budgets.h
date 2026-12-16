#ifndef SERVICES_WCET_BUDGETS_H
#define SERVICES_WCET_BUDGETS_H

/*
 * CPU-time budgets of the task steps (T89), the one place they are named. Microseconds of
 * one step against the step period; the probe overrun counter (services/wcet_core.h)
 * counts steps above the budget. A budget is a design limit to be confirmed on the board,
 * not a measured value: the first H743 numbers replace these only by a recorded decision.
 * A step without a budget here has none yet (budget 0 = not counted).
 */

/* Cornering EKF step (D-065): 1 ms of every 20 ms period = 5 % of the CPU. */
#define WCET_BUDGET_EKF_US 1000u
#define WCET_PERIOD_EKF_US 20000u

/* Comms pass (T13c slice 1): comms_pass() plus the key-off glue step, every 1 ms (RT_APP_COMMS_PERIOD_MS).
 * 400 us = 40 % of the CPU as a design ceiling: the pass has no long loop (at most
 * COMMS_RX_PER_PASS frames per port, one ISO-TP frame per pass), and 60 % stays for the EKF task
 * (5 %), the supervisor and the ISRs. The H743 measurement replaces it by a recorded decision. */
#define WCET_BUDGET_COMMS_US 400u
#define WCET_PERIOD_COMMS_US 1000u

/* Derived-signal step (D-070), every 10 ms. The task is preempted by everything else, so its probe
 * measures from its first dispatch to its end, preemption included: more than the execution time, but
 * less than the response time (the wait before the first dispatch is missing). The limit is the
 * period: a counted overrun is a missed period, but a missed period can go uncounted. */
#define WCET_BUDGET_DERIVED_US 10000u
#define WCET_PERIOD_DERIVED_US 10000u

/* Vibration/spark task step (T88, D-156, RTCORE_VIB), every 10 ms: the drain of two FIFOs over SPI1 (about
 * 0.7 ms of polled transfers) plus, once per 100 ms, up to six 512-point float FFTs (two sensors x three
 * axes) and the feature extraction. PROVISIONAL, to be measured with the DWT probe on the board: the
 * budget is 5 ms of the 10 ms period (50 % of the CPU, QM, preempted by everything above it, so the probe
 * reads response time, as for the derived task). A counted overrun is a step above 5 ms. */
#define WCET_BUDGET_VIB_US 5000u
#define WCET_PERIOD_VIB_US 10000u

#endif /* SERVICES_WCET_BUDGETS_H */
