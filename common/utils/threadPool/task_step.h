/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*! \file task_step.h
 * \brief Dependent work in the thread pool. A task does not wait for other tasks: the parallel tasks of a step count
 * down, and the one that ends last starts what comes next, in the same thread.
 */

#ifndef TASK_STEP_H
#define TASK_STEP_H

#include "assertions.h"
#include "thread-pool.h"

typedef struct {
  /// starts the next step. The step may be reused or freed from here on.
  void (*done)(void *arg);
  void *arg;
  int pending;
} task_step_t;

/// Before pushing the first task. num_tasks > 0.
static inline void task_step_init(task_step_t *step, int num_tasks, void (*done)(void *arg), void *arg)
{
  DevAssert(num_tasks > 0);
  step->done = done;
  step->arg = arg;
  __atomic_store_n(&step->pending, num_tasks, __ATOMIC_RELEASE);
}

/// At the end of each task, which does not access the step afterwards
static inline void task_step_completed(task_step_t *step)
{
  const int left = __atomic_sub_fetch(&step->pending, 1, __ATOMIC_ACQ_REL);
  DevAssert(left >= 0);
  if (left == 0)
    step->done(step->arg);
}

/// A step of independent items, shared by a number of tasks
typedef struct {
  task_step_t step;
  void (*run)(void *arg, int item);
  void *arg;
  int num_items;
  int next_item;
} parallel_step_t;

/// Runs run(arg, 0..num_items - 1) in at most num_tasks tasks, no more than the pool has workers, then done(arg) in the
/// last one. The calling thread is one of them: done may be called before this returns. A task takes the next item when
/// it is done with one, so items of different sizes are balanced. tpool NULL: all in the calling thread.
void parallel_step_start(parallel_step_t *s,
                         tpool_t *tpool,
                         int num_items,
                         int num_tasks,
                         void (*run)(void *arg, int item),
                         void (*done)(void *arg),
                         void *arg);

/// The same, without a part in the calling thread, e.g. one that only reads a device. tpool is not NULL.
void parallel_step_push(parallel_step_t *s,
                        tpool_t *tpool,
                        int num_items,
                        int num_tasks,
                        void (*run)(void *arg, int item),
                        void (*done)(void *arg),
                        void *arg);

#endif
