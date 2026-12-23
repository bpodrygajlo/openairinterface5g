/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/* Work of several dependent steps without a waiting task: fork/join chains, ordered chain, pool priorities and wake-ups */

#include <semaphore.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "log.h"
#include "ordered_chain.h"
#include "task_step.h"
#include "thread-pool.h"

static int failures;
#define CHECK(cond, ...)                                   \
  do {                                                     \
    if (!(cond)) {                                         \
      fprintf(stderr, "FAIL %s:%d: ", __FILE__, __LINE__); \
      fprintf(stderr, __VA_ARGS__);                        \
      fprintf(stderr, "\n");                               \
      __atomic_add_fetch(&failures, 1, __ATOMIC_SEQ_CST);  \
    }                                                      \
  } while (0)

/* A job of NUM_STEPS parallel steps, step i sums what step i - 1 wrote; then its end goes through the ordered chain */
#define NUM_JOBS 300
#define NUM_STEPS 5
#define MAX_TASKS 9

typedef struct job_s job_t_;
typedef struct {
  job_t_ *job;
  int idx;
} part_t;

struct job_s {
  ordered_item_t item; // first
  tpool_t *pool;
  ordered_chain_t *chain;
  task_step_t step;
  int cur;
  int num_tasks;
  long in[MAX_TASKS], out[MAX_TASKS];
  part_t part[MAX_TASKS];
};

static int next_ended;
static sem_t all_ended;

static void job_end(ordered_item_t *item)
{
  job_t_ *j = (job_t_ *)item;
  CHECK(next_ended == item->seq, "job %lu ended in place of %d", (unsigned long)item->seq, next_ended);
  // every step writes num_tasks times the sum of the previous one
  long expected = 1;
  for (int s = 1; s < NUM_STEPS; s++)
    expected *= j->num_tasks;
  for (int t = 0; t < j->num_tasks; t++)
    CHECK(j->out[t] == expected, "job %lu task %d: %ld, expected %ld", (unsigned long)item->seq, t, j->out[t], expected);
  next_ended++; // not atomic: one item at a time
  if (next_ended == NUM_JOBS)
    sem_post(&all_ended);
}

static void run_part(void *arg)
{
  part_t *p = arg;
  job_t_ *j = p->job;
  long sum = j->cur == 0;
  for (int i = 0; j->cur > 0 && i < j->num_tasks; i++)
    sum += j->in[i];
  j->out[p->idx] = sum;
  task_step_completed(&j->step);
}

static void start_step(job_t_ *j);

static void step_done(void *arg)
{
  job_t_ *j = arg;
  if (++j->cur == NUM_STEPS) {
    ordered_chain_ready(j->chain, &j->item);
    return;
  }
  memcpy(j->in, j->out, sizeof(j->in));
  start_step(j);
}

static void start_step(job_t_ *j)
{
  const int n = j->num_tasks;
  task_t tasks[MAX_TASKS];
  task_step_init(&j->step, n, step_done, j);
  for (int t = 0; t < n; t++) {
    j->part[t] = (part_t){.job = j, .idx = t};
    tasks[t] = (task_t){.func = run_part, .args = &j->part[t]};
  }
  // the last one here, as the steps of the PHY do
  pushTpool_many(j->pool, tasks, n - 1);
  tasks[n - 1].func(tasks[n - 1].args);
}

static void start_job(void *arg)
{
  start_step(arg);
}

static void test_steps(const char *name, char *cfg)
{
  tpool_t pool;
  initNamedTpool(cfg, &pool, false, "test");
  ordered_chain_t chain;
  ordered_chain_init(&chain);
  next_ended = 0;
  sem_init(&all_ended, 0, 0);
  job_t_ *jobs = calloc(NUM_JOBS, sizeof(*jobs));
  for (int i = 0; i < NUM_JOBS; i++) {
    jobs[i].item = (ordered_item_t){.seq = i, .run = job_end};
    jobs[i].pool = &pool;
    jobs[i].chain = &chain;
    jobs[i].num_tasks = 1 + i % MAX_TASKS;
  }
  // the end of a job waits for the jobs before it: submit each group of 7 backwards
  for (int i = 0; i < NUM_JOBS; i += 7)
    for (int k = 6; k >= 0; k--)
      if (i + k < NUM_JOBS)
        pushTpool(&pool, (task_t){.func = start_job, .args = &jobs[i + k]});
  sem_wait(&all_ended);
  abortTpool(&pool);
  CHECK(next_ended == NUM_JOBS, "%s: %d jobs ended", name, next_ended);
  ordered_chain_free(&chain);
  sem_destroy(&all_ended);
  free(jobs);
  printf("%s: %d jobs of %d steps\n", name, NUM_JOBS, NUM_STEPS);
}

static int order[16], num_order;
static sem_t gate, blocked;

static void block(void *arg)
{
  sem_post(&blocked);
  sem_wait(&gate);
}

static void note(void *arg)
{
  order[num_order++] = (intptr_t)arg; // one worker
}

static void push_two(void *arg)
{
  tpool_t *pool = arg;
  note((void *)10);
  // inherits the high priority: before the normal ones that wait already
  pushTpool(pool, (task_t){.func = note, .args = (void *)11});
  pushTpool_prio(pool, (task_t){.func = note, .args = (void *)3}, TPOOL_PRIO_NORMAL);
}

static void test_priority(void)
{
  tpool_t pool;
  initNamedTpool("-1", &pool, false, "test");
  sem_init(&gate, 0, 0);
  sem_init(&blocked, 0, 0);
  num_order = 0;
  pushTpool(&pool, (task_t){.func = block});
  sem_wait(&blocked);
  pushTpool(&pool, (task_t){.func = note, .args = (void *)1});
  pushTpool(&pool, (task_t){.func = note, .args = (void *)2});
  pushTpool_prio(&pool, (task_t){.func = push_two, .args = &pool}, TPOOL_PRIO_HIGH);
  sem_post(&gate);
  abortTpool(&pool);
  const int expected[] = {10, 11, 1, 2, 3};
  CHECK(num_order == 5 && !memcmp(order, expected, sizeof(expected)),
        "priorities: %d tasks, %d %d %d %d %d",
        num_order,
        order[0],
        order[1],
        order[2],
        order[3],
        order[4]);
  sem_destroy(&gate);
  sem_destroy(&blocked);
}

/* A task never waits behind a running one while a worker sleeps */
static void test_no_task_behind_busy_worker(void)
{
  tpool_t pool;
  initNamedTpool("-1,-1,-1", &pool, false, "test");
  sem_init(&gate, 0, 0);
  sem_init(&blocked, 0, 0);
  for (int i = 0; i < 2; i++)
    pushTpool(&pool, (task_t){.func = block});
  for (int i = 0; i < 2; i++)
    sem_wait(&blocked);
  // two of the three workers are held: the third one runs all of these, or this does not end
  num_order = 0;
  task_step_t step;
  sem_t end;
  sem_init(&end, 0, 0);
  for (int i = 0; i < 2000; i++) {
    task_step_init(&step, 1, (void (*)(void *))sem_post, &end);
    pushTpool(&pool, (task_t){.func = (void (*)(void *))task_step_completed, .args = &step});
    sem_wait(&end);
  }
  sem_post(&gate);
  sem_post(&gate);
  abortTpool(&pool);
  sem_destroy(&end);
  sem_destroy(&gate);
  sem_destroy(&blocked);
}

/* Every item runs once, on no more tasks than asked for, and done sees them all */
#define MAX_ITEMS 200
typedef struct {
  parallel_step_t step;
  int runs[MAX_ITEMS];
  int running, max_running;
  int num_items;
  sem_t end;
} items_t;

static void run_item(void *arg, int item)
{
  items_t *t = arg;
  const int now = __atomic_add_fetch(&t->running, 1, __ATOMIC_SEQ_CST);
  int max = __atomic_load_n(&t->max_running, __ATOMIC_SEQ_CST);
  while (now > max && !__atomic_compare_exchange_n(&t->max_running, &max, now, false, __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST))
    ;
  t->runs[item]++;
  __atomic_sub_fetch(&t->running, 1, __ATOMIC_SEQ_CST);
}

static void items_done(void *arg)
{
  items_t *t = arg;
  for (int i = 0; i < t->num_items; i++)
    CHECK(t->runs[i] == 1, "item %d of %d run %d times", i, t->num_items, t->runs[i]);
  sem_post(&t->end);
}

static void test_parallel_step(char *cfg)
{
  tpool_t pool;
  initNamedTpool(cfg, &pool, false, "test");
  for (int i = 0; i < 500; i++) {
    items_t t = {.num_items = i % MAX_ITEMS};
    sem_init(&t.end, 0, 0);
    const int num_tasks = 1 + i % 6;
    parallel_step_start(&t.step, &pool, t.num_items, num_tasks, run_item, items_done, &t);
    sem_wait(&t.end);
    CHECK(t.max_running <= num_tasks, "%d items at once in %d tasks", t.max_running, num_tasks);
    sem_destroy(&t.end);
  }
  abortTpool(&pool);
}

/* The queue grows, and the tasks pushed during abortTpool() run */
static int count;
static void push_more(void *arg)
{
  if (__atomic_add_fetch(&count, 1, __ATOMIC_SEQ_CST) <= 3000)
    pushTpool(arg, (task_t){.func = push_more, .args = arg});
}

static void test_grow_and_abort(void)
{
  tpool_t pool;
  initNamedTpool("-1,-1", &pool, false, "test");
  count = 0;
  for (int i = 0; i < 2000; i++)
    pushTpool(&pool, (task_t){.func = push_more, .args = &pool});
  abortTpool(&pool);
  CHECK(count >= 5000, "%d tasks run", count);
}

static tpool_t *short_pool;

static void post(void *arg)
{
  sem_post(arg);
}

static void push_to_short_pool(void *arg)
{
  pushTpool(short_pool, (task_t){.func = post, .args = arg});
}

/* A pool can end while a thread that is not one of its workers returns from the last push. For the thread sanitizer. */
static void test_abort_after_push(void)
{
  tpool_t pool;
  char params[] = "-1";
  initTpool(params, &pool, false);
  sem_t done;
  sem_init(&done, 0, 0);
  for (int i = 0; i < 100; i++) {
    tpool_t other;
    char other_params[] = "-1,-1";
    initTpool(other_params, &other, false);
    usleep(100); // idle workers: the push has to wake one
    short_pool = &other;
    pushTpool(&pool, (task_t){.func = push_to_short_pool, .args = &done});
    sem_wait(&done);
    abortTpool(&other);
  }
  abortTpool(&pool);
  sem_destroy(&done);
}

int main(void)
{
  logInit();
  alarm(120); // a deadlock fails the test
  test_steps("4 workers", "-1,-1,-1,-1");
  test_steps("1 worker", "-1");
  // no worker: each job ends in its push, in reverse order
  test_steps("no worker", "n");
  test_parallel_step("-1,-1,-1,-1");
  test_parallel_step("n");
  test_priority();
  test_no_task_behind_busy_worker();
  test_grow_and_abort();
  test_abort_after_push();
  if (failures) {
    fprintf(stderr, "%d failures\n", failures);
    return 1;
  }
  printf("all passed\n");
  return 0;
}
