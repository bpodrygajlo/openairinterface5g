/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "task_step.h"
#include "common/utils/utils.h"

static void run_items(void *arg)
{
  parallel_step_t *s = arg;
  int item;
  while ((item = __atomic_fetch_add(&s->next_item, 1, __ATOMIC_RELAXED)) < s->num_items)
    s->run(s->arg, item);
  task_step_completed(&s->step);
}

void parallel_step_start(parallel_step_t *s,
                         tpool_t *tpool,
                         int num_items,
                         int num_tasks,
                         void (*run)(void *arg, int item),
                         void (*done)(void *arg),
                         void *arg)
{
  if (num_items <= 0) {
    done(arg);
    return;
  }
  num_tasks = min(num_tasks, min(num_items, tpool ? tpool->len_thr : 0));
  num_tasks = max(num_tasks, 1);
  s->run = run;
  s->arg = arg;
  s->num_items = num_items;
  s->next_item = 0;
  task_step_init(&s->step, num_tasks, done, arg);
  task_t tasks[num_tasks];
  for (int i = 0; i < num_tasks; i++)
    tasks[i] = (task_t){.func = run_items, .args = s};
  if (num_tasks > 1)
    pushTpool_many(tpool, tasks, num_tasks - 1);
  run_items(s);
}
