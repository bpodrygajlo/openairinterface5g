/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#define _GNU_SOURCE
#include <ctype.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "thread-pool.h"
#include "common/utils/utils.h"

#define TPOOL_QUEUE_INITIAL_SIZE 256 // power of 2
#define TPOOL_MAX_WORKERS 128

/// One condition variable per worker, to choose which one wakes up
typedef struct tpool_worker_s {
  pthread_cond_t cond;
  bool wake;
  tpool_t *tpool;
  int idx;
} tpool_worker_t;

static __thread int tpool_worker_index = -1;
static __thread tpool_prio_t current_prio = TPOOL_PRIO_NORMAL;

int get_tpool_worker_index(void)
{
  return tpool_worker_index;
}

static void queue_put(tpool_queue_t *q, task_t task)
{
  if (q->head - q->tail == q->cap) {
    task_t *buf = calloc_or_fail(2 * (size_t)q->cap, sizeof(*buf));
    for (uint32_t i = 0; i < q->cap; i++)
      buf[i] = q->buf[(q->tail + i) & (q->cap - 1)];
    free(q->buf);
    q->buf = buf;
    q->tail = 0;
    q->head = q->cap;
    q->cap *= 2;
  }
  q->buf[q->head++ & (q->cap - 1)] = task;
}

static bool queue_get(tpool_t *tpool, task_t *task, tpool_prio_t *prio)
{
  for (int p = TPOOL_NUM_PRIO - 1; p >= 0; p--) {
    tpool_queue_t *q = &tpool->queue[p];
    if (q->head != q->tail) {
      *task = q->buf[q->tail++ & (q->cap - 1)];
      *prio = p;
      return true;
    }
  }
  return false;
}

static void run_task(task_t task, tpool_prio_t prio)
{
  const tpool_prio_t saved = current_prio;
  current_prio = prio;
  task.func(task.args);
  current_prio = saved;
}

static void push_tasks(tpool_t *tpool, const task_t *tasks, int n, tpool_prio_t prio)
{
  DevAssert(tpool != NULL);
  if (tpool->len_thr == 0) {
    for (int i = 0; i < n; i++)
      run_task(tasks[i], prio);
    return;
  }

  tpool_worker_t *woken[TPOOL_MAX_WORKERS];
  int num_woken = 0;
  mutexlock(tpool->mutex);
  for (int i = 0; i < n; i++) {
    queue_put(&tpool->queue[prio], tasks[i]);
    if (tpool->num_idle > 0) {
      tpool_worker_t *w = &tpool->workers[tpool->idle[--tpool->num_idle]];
      w->wake = true;
      woken[num_woken++] = w;
    }
  }
  if (num_woken > 0)
    __atomic_add_fetch(&tpool->num_signalling, 1, __ATOMIC_RELAXED);
  mutexunlock(tpool->mutex);
  if (num_woken == 0)
    return;
  for (int i = 0; i < num_woken; i++)
    condsignal(woken[i]->cond);
  __atomic_sub_fetch(&tpool->num_signalling, 1, __ATOMIC_RELEASE);
}

void pushTpool_prio(tpool_t *tpool, task_t task, tpool_prio_t prio)
{
  push_tasks(tpool, &task, 1, prio);
}

void pushTpool(tpool_t *tpool, task_t task)
{
  push_tasks(tpool, &task, 1, current_prio);
}

void pushTpool_many(tpool_t *tpool, const task_t *tasks, int n)
{
  push_tasks(tpool, tasks, n, current_prio);
}

static void *worker_thread(void *arg)
{
  tpool_worker_t *w = arg;
  tpool_t *tpool = w->tpool;
  tpool_worker_index = w->idx;

  mutexlock(tpool->mutex);
  while (true) {
    task_t task;
    tpool_prio_t prio;
    if (queue_get(tpool, &task, &prio)) {
      mutexunlock(tpool->mutex);
      run_task(task, prio);
      mutexlock(tpool->mutex);
      continue;
    }
    if (tpool->stop)
      break;
    w->wake = false;
    tpool->idle[tpool->num_idle++] = w->idx;
    while (!w->wake)
      condwait(w->cond, tpool->mutex);
  }
  mutexunlock(tpool->mutex);
  return NULL;
}

void initNamedTpool(char* params, tpool_t* tpool, bool performanceMeas, char* name)
{
  (void)performanceMeas;

  DevAssert(tpool != NULL);
  memset(tpool, 0, sizeof(*tpool));

  char* tname = (name == NULL ? "Tpool" : name);
  char *saveptr, *curptr;
  char* parms_cpy = strdup(params);
  curptr = strtok_r(parms_cpy, ",", &saveptr);
  int core_id[TPOOL_MAX_WORKERS] = {0};
  int num_workers = 0;
  while (curptr != NULL) {
    int c = toupper(curptr[0]);

    switch (c) {
      case 'N':
        break;

      default:
        AssertFatal(num_workers < TPOOL_MAX_WORKERS, "at most %d workers in a thread pool\n", TPOOL_MAX_WORKERS);
        core_id[num_workers++] = atoi(curptr);
    }

    curptr = strtok_r(NULL, ",", &saveptr);
  }
  free(parms_cpy);

  // held for a few instructions: spin before sleeping
  pthread_mutexattr_t attr;
  pthread_mutexattr_init(&attr);
  pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_ADAPTIVE_NP);
  int rc = pthread_mutex_init(&tpool->mutex, &attr);
  AssertFatal(rc == 0, "cannot initialize the mutex of thread pool %s: %d\n", tname, rc);
  pthread_mutexattr_destroy(&attr);
  tpool->len_thr = num_workers;
  if (num_workers == 0)
    return;

  for (int p = 0; p < TPOOL_NUM_PRIO; p++)
    tpool->queue[p] = (tpool_queue_t){.buf = calloc_or_fail(TPOOL_QUEUE_INITIAL_SIZE, sizeof(task_t)), .cap = TPOOL_QUEUE_INITIAL_SIZE};
  tpool->idle = calloc_or_fail(num_workers, sizeof(*tpool->idle));
  tpool->workers = calloc_or_fail(num_workers, sizeof(*tpool->workers));
  tpool->t_arr = calloc_or_fail(num_workers, sizeof(*tpool->t_arr));
  for (int i = 0; i < num_workers; ++i) {
    tpool->workers[i] = (tpool_worker_t){.tpool = tpool, .idx = i};
    condinit(tpool->workers[i].cond);
  }
  for (int i = 0; i < num_workers; ++i) {
    char thread_name[64];
    snprintf(thread_name, sizeof(thread_name), "%s%d_%d", tname, i, core_id[i]);
    threadCreate(&tpool->t_arr[i], worker_thread, &tpool->workers[i], thread_name, core_id[i], OAI_PRIORITY_RT_MAX);
  }
}

void initFloatingCoresTpool(int nbThreads, tpool_t* pool, bool performanceMeas, char* name)
{
  char threads[1024] = "n";
  if (nbThreads) {
    strcpy(threads, "-1");
    for (int i = 1; i < nbThreads; i++)
      strncat(threads, ",-1", sizeof(threads) - 1);
  }
  threads[sizeof(threads) - 1] = 0;
  initNamedTpool(threads, pool, performanceMeas, name);
}

void abortTpool(tpool_t* tpool)
{
  if (tpool->len_thr > 0) {
    mutexlock(tpool->mutex);
    tpool->stop = true;
    while (tpool->num_idle > 0) {
      tpool_worker_t *w = &tpool->workers[tpool->idle[--tpool->num_idle]];
      w->wake = true;
      condsignal(w->cond);
    }
    mutexunlock(tpool->mutex);

    for (int i = 0; i < tpool->len_thr; ++i) {
      int rc = pthread_join(tpool->t_arr[i], NULL);
      DevAssert(rc == 0);
    }
    // the last pushes, from a worker or another thread, may still signal the condition of a worker that has ended
    while (__atomic_load_n(&tpool->num_signalling, __ATOMIC_ACQUIRE) > 0)
      sched_yield();
    for (int i = 0; i < tpool->len_thr; ++i)
      conddestroy(tpool->workers[i].cond);

    for (int p = 0; p < TPOOL_NUM_PRIO; p++)
      free(tpool->queue[p].buf);
    free(tpool->idle);
    free(tpool->workers);
    free(tpool->t_arr);
  }
  mutexdestroy(tpool->mutex);
}
