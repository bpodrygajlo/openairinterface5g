/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/* Offload of LDPC libraries that wait for a device: the pool stays free, done runs in the pool, errors, refused slots */

#include <pthread.h>
#include <semaphore.h>
#include <stdio.h>
#include <string.h>
#include "log.h"
#include "nrLDPC_offload.h"

static int failures;
#define CHECK(cond)                                            \
  do {                                                         \
    if (!(cond)) {                                             \
      fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
      __atomic_add_fetch(&failures, 1, __ATOMIC_SEQ_CST);      \
    }                                                          \
  } while (0)

#define NUM_SLOTS (NRLDPC_OFFLOAD_MAX_SLOTS + 1)

static tpool_t pool;
/// The fake device answers once per post
static sem_t device;
static sem_t num_done;
static _Atomic pthread_t device_thread;
static int order[NUM_SLOTS];
static int num_ordered;

typedef struct {
  nrLDPC_slot_decoding_parameters_t params;
  nrLDPC_TB_decoding_parameters_t tb;
  uint32_t processed;
  bool offloaded;
} test_slot_t;

/// Fails in slot 3
static int32_t fake_decoder(nrLDPC_slot_decoding_parameters_t *p)
{
  CHECK(p->done == NULL);
  device_thread = pthread_self();
  sem_wait(&device);
  order[num_ordered++] = p->slot;
  p->TBs[0].decodeSuccess[0] = true;
  *p->TBs[0].processedSegments = 1;
  return p->slot == 3 ? -1 : 0;
}

static int32_t fake_encoder(nrLDPC_slot_encoding_parameters_t *p)
{
  p->TBs[0].output[0] = 42;
  return 0;
}

static void decoded(void *arg)
{
  test_slot_t *s = arg;
  if (s->offloaded)
    CHECK(!pthread_equal(pthread_self(), device_thread));
  CHECK(s->tb.decodeSuccess[0] == (s->params.slot != 3));
  CHECK(s->processed == (s->params.slot != 3));
  sem_post(&num_done);
}

static void post(void *arg)
{
  sem_post(arg);
}

static void init_slot(test_slot_t *s, int slot, tpool_t *tpool)
{
  memset(s, 0, sizeof(*s));
  s->tb.C = 1;
  s->tb.processedSegments = &s->processed;
  s->params = (nrLDPC_slot_decoding_parameters_t){.slot = slot, .nb_TBs = 1, .threadPool = tpool, .TBs = &s->tb};
}

int main(int argc, char *argv[])
{
  logInit();
  char params[] = "-1";
  initTpool(params, &pool, false);
  sem_init(&device, 0, 0);
  sem_init(&num_done, 0, 0);
  nrLDPC_coding_decoder_t *decoder = nrLDPC_offload_start_decoder(fake_decoder);
  nrLDPC_coding_encoder_t *encoder = nrLDPC_offload_start_encoder(fake_encoder);

  // the slot in progress counts: the last one is refused
  static test_slot_t slots[NUM_SLOTS];
  for (int i = 0; i < NUM_SLOTS; i++) {
    init_slot(&slots[i], i, &pool);
    slots[i].offloaded = true;
    slots[i].params.done = decoded;
    slots[i].params.done_arg = &slots[i];
    CHECK((decoder(&slots[i].params) == 0) == (i < NRLDPC_OFFLOAD_MAX_SLOTS));
  }

  // the only worker is free while the device is busy
  sem_t ran;
  sem_init(&ran, 0, 0);
  pushTpool(&pool, (task_t){.func = post, .args = &ran});
  sem_wait(&ran);

  // and so is the encoder
  uint8_t output = 0;
  nrLDPC_TB_encoding_parameters_t tb = {.output = &output};
  nrLDPC_slot_encoding_parameters_t enc = {.nb_TBs = 1, .threadPool = &pool, .TBs = &tb, .done = post, .done_arg = &ran};
  CHECK(encoder(&enc) == 0);
  sem_wait(&ran);
  CHECK(output == 42);

  for (int i = 0; i < NRLDPC_OFFLOAD_MAX_SLOTS; i++)
    sem_post(&device);
  for (int i = 0; i < NRLDPC_OFFLOAD_MAX_SLOTS; i++)
    sem_wait(&num_done);
  for (int i = 0; i < NRLDPC_OFFLOAD_MAX_SLOTS; i++)
    CHECK(order[i] == i);

  // without done: in this thread, with the return value of the library
  num_ordered = 0;
  test_slot_t s;
  init_slot(&s, 5, &pool);
  sem_post(&device);
  CHECK(decoder(&s.params) == 0);
  CHECK(pthread_equal(device_thread, pthread_self()));
  CHECK(s.tb.decodeSuccess[0]);

  // without a pool, and the accepted slots are processed at the stop
  init_slot(&s, 6, NULL);
  s.params.done = decoded;
  s.params.done_arg = &s;
  CHECK(decoder(&s.params) == 0);
  sem_post(&device);
  nrLDPC_offload_stop();
  CHECK(sem_trywait(&num_done) == 0);

  abortTpool(&pool);
  sem_destroy(&ran);
  sem_destroy(&num_done);
  sem_destroy(&device);
  printf("%s\n", failures ? "FAILED" : "PASSED");
  return failures != 0;
}
