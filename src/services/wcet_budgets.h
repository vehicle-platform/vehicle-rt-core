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

#endif /* SERVICES_WCET_BUDGETS_H */
