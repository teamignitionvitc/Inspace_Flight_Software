#include "scheduler.h"
#include "hal/hal_timer.h"

void scheduler_init(void) {
    hal_timer_init();
}

void scheduler_run_tasks(task_t *tasks, int num_tasks) {
    for (int i = 0; i < num_tasks; i++) {
        uint32_t now = hal_timer_get_ms();
        if (now - tasks[i].last_run_ms >= tasks[i].period_ms) {
            tasks[i].task_func();
            tasks[i].last_run_ms = hal_timer_get_ms(); // Update after execution
        }
    }
}
