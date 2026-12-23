/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#define _GNU_SOURCE
#include "nrLDPC_offload.h"
#include <pthread.h>
#include <sched.h>
#include <sys/sysinfo.h>
#include "assertions.h"
#include "common/utils/LOG/log.h"
#include "common/utils/system.h"
#include "common/utils/utils.h"

typedef struct {
  pthread_t thread;
  pthread_mutex_t mutex;
  pthread_cond_t cond;
  /// processes a slot, then calls or pushes its done
  void (*process)(void *slot);
  void *slots[NRLDPC_OFFLOAD_MAX_SLOTS];
  int first;
  /// including the one in progress
  int num;
  bool stopping;
} offload_queue_t;

static struct {
  nrLDPC_coding_decoder_t *decoder;
  nrLDPC_coding_encoder_t *encoder;
  offload_queue_t decoding;
  offload_queue_t encoding;
} offload;

static void *offload_thread(void *arg)
{
  offload_queue_t *q = arg;
  mutexlock(q->mutex);
  while (true) {
    while (q->num == 0 && !q->stopping)
      condwait(q->cond, q->mutex);
    if (q->num == 0)
      break;
    void *slot = q->slots[q->first];
    mutexunlock(q->mutex);
    q->process(slot);
    mutexlock(q->mutex);
    q->first = (q->first + 1) % NRLDPC_OFFLOAD_MAX_SLOTS;
    q->num--;
  }
  mutexunlock(q->mutex);
  return NULL;
}

static int offload_slot(offload_queue_t *q, void *slot)
{
  mutexlock(q->mutex);
  const bool accepted = q->num < NRLDPC_OFFLOAD_MAX_SLOTS && !q->stopping;
  if (accepted) {
    q->slots[(q->first + q->num) % NRLDPC_OFFLOAD_MAX_SLOTS] = slot;
    q->num++;
    condsignal(q->cond);
  }
  mutexunlock(q->mutex);
  return accepted ? 0 : -1;
}

/// The next step of the slot is signal processing: not in the thread that waits for the accelerator
static void slot_done(tpool_t *tpool, void (*done)(void *done_arg), void *done_arg)
{
  if (tpool && tpool->len_thr > 0)
    pushTpool_prio(tpool, (task_t){.func = done, .args = done_arg}, TPOOL_PRIO_HIGH);
  else
    done(done_arg);
}

static void decode_slot(void *slot)
{
  nrLDPC_slot_decoding_parameters_t *p = slot;
  void (*done)(void *) = p->done;
  p->done = NULL;
  const int ret = offload.decoder(p);
  if (ret != 0) {
    LOG_E(NR_PHY, "%d.%d LDPC decoder error %d, %d TBs not decoded\n", p->frame, p->slot, ret, p->nb_TBs);
    for (int i = 0; i < p->nb_TBs; i++) {
      *p->TBs[i].processedSegments = 0;
      for (int r = 0; r < p->TBs[i].C; r++)
        p->TBs[i].decodeSuccess[r] = false;
    }
  }
  slot_done(p->threadPool, done, p->done_arg);
}

static void encode_slot(void *slot)
{
  nrLDPC_slot_encoding_parameters_t *p = slot;
  void (*done)(void *) = p->done;
  p->done = NULL;
  const int ret = offload.encoder(p);
  if (ret != 0)
    LOG_E(NR_PHY, "%d.%d LDPC encoder error %d, %d TBs not encoded\n", p->frame, p->slot, ret, p->nb_TBs);
  slot_done(p->threadPool, done, p->done_arg);
}

static int32_t offload_decoder(nrLDPC_slot_decoding_parameters_t *p)
{
  return p->done ? offload_slot(&offload.decoding, p) : offload.decoder(p);
}

static int32_t offload_encoder(nrLDPC_slot_encoding_parameters_t *p)
{
  return p->done ? offload_slot(&offload.encoding, p) : offload.encoder(p);
}

static void start_queue(offload_queue_t *q, void (*process)(void *slot), char *name)
{
  *q = (offload_queue_t){.process = process};
  pthread_mutex_init(&q->mutex, NULL);
  pthread_cond_init(&q->cond, NULL);
  threadCreate(&q->thread, offload_thread, q, name, -1, OAI_PRIORITY_RT);
  // the thread that loads the library can be pinned: do not share its core
  cpu_set_t cpus;
  CPU_ZERO(&cpus);
  for (int i = 0; i < get_nprocs_conf() && i < CPU_SETSIZE; i++)
    CPU_SET(i, &cpus);
  if (pthread_setaffinity_np(q->thread, sizeof(cpus), &cpus) != 0)
    LOG_W(NR_PHY, "%s keeps the CPU affinity of the thread that started it\n", name);
}

static void stop_queue(offload_queue_t *q)
{
  mutexlock(q->mutex);
  q->stopping = true;
  condsignal(q->cond);
  mutexunlock(q->mutex);
  pthread_join(q->thread, NULL);
  pthread_cond_destroy(&q->cond);
  pthread_mutex_destroy(&q->mutex);
}

nrLDPC_coding_decoder_t *nrLDPC_offload_start_decoder(nrLDPC_coding_decoder_t *decoder)
{
  AssertFatal(!offload.decoder, "LDPC decoder offload already started\n");
  offload.decoder = decoder;
  start_queue(&offload.decoding, decode_slot, "ldpc_dec_offl");
  return offload_decoder;
}

nrLDPC_coding_encoder_t *nrLDPC_offload_start_encoder(nrLDPC_coding_encoder_t *encoder)
{
  AssertFatal(!offload.encoder, "LDPC encoder offload already started\n");
  offload.encoder = encoder;
  start_queue(&offload.encoding, encode_slot, "ldpc_enc_offl");
  return offload_encoder;
}

void nrLDPC_offload_stop(void)
{
  if (offload.decoder)
    stop_queue(&offload.decoding);
  if (offload.encoder)
    stop_queue(&offload.encoding);
  offload.decoder = NULL;
  offload.encoder = NULL;
}
