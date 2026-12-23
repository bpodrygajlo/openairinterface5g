/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#ifndef THREAD_POOL_H
#define THREAD_POOL_H
#include <stdbool.h>
#include <stdint.h>
#include <malloc.h>
#include <stdalign.h>
#include <pthread.h>
#include <unistd.h>
#include <string.h>
#include <sys/syscall.h>
#include "assertions.h"
#include "common/utils/time_meas.h"
#include "common/utils/system.h"
#include "task.h"
#include "pthread_utils.h"

#ifdef DEBUG
  #define THREADINIT   PTHREAD_ERRORCHECK_MUTEX_INITIALIZER_NP
#else
  #define THREADINIT   PTHREAD_MUTEX_INITIALIZER
#endif

/// A worker takes the oldest task of the highest priority. A running task is not interrupted.
typedef enum { TPOOL_PRIO_NORMAL, TPOOL_PRIO_HIGH, TPOOL_NUM_PRIO } tpool_prio_t;

/// Queue of tasks, grows when full. cap is a power of 2.
typedef struct {
  task_t *buf;
  uint32_t cap;
  uint32_t head;
  uint32_t tail;
} tpool_queue_t;

struct tpool_worker_s;

typedef struct {
  pthread_t* t_arr;
  size_t len_thr;

  pthread_mutex_t mutex;
  tpool_queue_t queue[TPOOL_NUM_PRIO];
  struct tpool_worker_s *workers;
  /// sleeping workers, the last one to sleep is the first one woken up
  int *idle;
  int num_idle;
  /// threads that signal the workers they woke, without the mutex
  int num_signalling;
  bool stop;
} tpool_t;

/// @brief Push job to threadpool. May run task inline in case there are no worker threads
///        defined for threadpool. A task pushed by a worker gets the priority of the task
///        this worker runs, others TPOOL_PRIO_NORMAL.
/// @param tpool threadpool to use
/// @param task task description
void pushTpool(tpool_t *tpool, task_t task);

/// @brief As pushTpool(), with a given priority
void pushTpool_prio(tpool_t *tpool, task_t task, tpool_prio_t prio);

/// @brief Push n tasks at once
void pushTpool_many(tpool_t *tpool, const task_t *tasks, int n);

/// @brief Push one task of a batch the caller then joins on; the last task runs on the calling
///        thread instead of waking a worker, saving a wakeup and a context switch per batch.
///
/// init_task_ans()/join_task_ans() are used as with pushTpool(): the inline task signals
/// completion through completed_task_ans() like a worker-run one. With a NULL tpool, all tasks
/// run inline. Suits batches of similar-sized tasks: otherwise the caller may draw a long one
/// and finish after the workers. Not for a caller running in the pool: a task does not wait for
/// other tasks, see task_step.h.
///
/// @param tpool threadpool to use
/// @param task task description
/// @param is_last true for the last task of the batch
static inline void pushTpool_batch(tpool_t *tpool, task_t task, bool is_last)
{
  if (tpool == NULL || is_last)
    task.func(task.args);
  else
    pushTpool(tpool, task);
}

/// @brief Run the queued tasks and those they push, stop all threads and return
/// @param t 
void abortTpool(tpool_t *t);

/// @brief Initialize a threadPool.
/// @param params A string in a form of "<int>,<int>,<int>,...,<int>" or "n"
///               if params is "n" threadpool is disabled and all functions are called inline.
///               else if params is a list of comma separated integers, the number of threads
///               is equal to the list length and each thread is pinned to a core indicated by
///               the integer value. If -1 is specified thread is not pinned to any core.
/// @param pool Theadpool
/// @param performanceMeas unused
/// @param name Name of the theadpool, will be used as pthread names for the pool worker threads
void initNamedTpool(char *params,tpool_t *pool, bool performanceMeas, char *name);

/// @brief Initialize a threadpool with floating core worker threads only
/// @param nbThreads number of floating core worker threads
/// @param pool Threadpool
/// @param performanceMeas unused 
/// @param name Name of the theadpool, will be used as pthread names for the pool worker threads
void initFloatingCoresTpool(int nbThreads,tpool_t *pool, bool performanceMeas, char *name);

/// Convenience macro
#define  initTpool(PARAMPTR,TPOOLPTR, MEASURFLAG) initNamedTpool(PARAMPTR,TPOOLPTR, MEASURFLAG, NULL)

/// Returns the index of the worker thread in the thread pool
/// @return index of the worker thread in a thread pool or -1 if not called from a thread pool worker thread
int get_tpool_worker_index(void);
#endif
