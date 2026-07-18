#ifndef SCHEDULER_H
#define SCHEDULER_H

#include <stdint.h>

typedef struct {
    void (*task_func)(void);
    uint32_t period_ms;
    uint32_t last_run_ms;
} task_t;

void scheduler_init(void);
void scheduler_run_tasks(task_t *tasks, int num_tasks);

#endif // SCHEDULER_H
