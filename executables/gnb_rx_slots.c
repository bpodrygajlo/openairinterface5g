/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "executables/gnb_rx_slots.h"
#include <pthread.h>
#include "PHY/MODULATION/nr_modulation.h"
#include "PHY/NR_TRANSPORT/nr_transport_proto.h"
#include "PHY/nr_phy_common/inc/nr_phy_meas.h"
#include "NR_PHY_INTERFACE/NR_IF_Module.h"
#include "SCHED_NR/phy_frame_config_nr.h"
#include "SCHED_NR/sched_nr.h"
#include "common/utils/LOG/log.h"
#include "common/utils/threadPool/job_runner.h"
#include "common/utils/threadPool/ordered_chain.h"
#include "common/utils/threadPool/task_step.h"
#include "radio/COMMON/gnb_fhi72_if.h"
#include "utils.h"

/// PRACH detections that wait for the one in progress. More are dropped: the UEs send another preamble.
#define MAX_PARKED_PRACH_JOBS 8

struct gNB_rx_slot_s {
  PHY_VARS_gNB *gNB;
  gNB_rx_input_t input;
  /// order of the slots
  uint64_t seq;
  /// number of radio slots before this one
  uint64_t radio_slot;
  // protected by the mutex of gNB_rx_slots_t
  bool busy;
  bool front_end_running;
  bool scheduled;
  bool reading_prach;

  /// PRACH ending in this slot
  int num_prach;
  prach_item_t prach[NUMBER_OF_NR_PRACH_MAX];
  void (*read_prach)(void *arg, prach_item_t *prach);
  void *read_prach_arg;

  /// front end and MAC scheduler
  task_step_t ready;
  parallel_step_t preparation;
  ordered_item_t ready_item;
  job_t control_job;
  job_t pusch_job; // resource: nr_pusch_buffers_t
  ordered_item_t end_item;

  nr_ul_slot_t *ul;
  NR_UL_IND_t ind;
  time_single_t meas;
};

/// Detection of the PRACH of a slot
typedef struct {
  job_t job; // resource: nfapi_nr_rach_indication_t
  PHY_VARS_gNB *gNB;
  int num_prach;
  prach_item_t prach[];
} prach_job_t;

typedef struct gNB_rx_slots_s {
  pthread_mutex_t mutex;
  pthread_cond_t cond;
  gNB_rx_slot_t slots[RU_RX_SLOT_DEPTH];
  uint64_t next_seq;
  uint64_t radio_slot;
  bool stopping;
  bool stopped;

  ordered_chain_t ready_chain;
  job_runner_t control_jobs;
  job_runner_t prach_jobs;
  nfapi_nr_rach_indication_t rach_ind;
  nfapi_nr_prach_indication_pdu_t rach_pdus[MAX_NUM_NR_RX_RACH_PDUS];
  job_runner_t pusch_jobs;
  int num_pusch_buffers;
  nr_pusch_buffers_t *pusch_buffers;
  ordered_chain_t end_chain;
} gNB_rx_slots_t;

static nfapi_nr_p7_message_header_t fapi_header(uint16_t message_id)
{
  return (nfapi_nr_p7_message_header_t){.phy_id = 0, .message_id = message_id};
}

static void init_indications(NR_UL_IND_t *ind)
{
  ind->uci_ind.header = fapi_header(NFAPI_NR_PHY_MSG_TYPE_UCI_INDICATION);
  ind->uci_ind.uci_list = ind->uci_pdu_list;
  ind->crc_ind.header = fapi_header(NFAPI_NR_PHY_MSG_TYPE_CRC_INDICATION);
  ind->crc_ind.crc_list = ind->crc_pdu_list;
  ind->rx_ind.header = fapi_header(NFAPI_NR_PHY_MSG_TYPE_RX_DATA_INDICATION);
  ind->rx_ind.pdu_list = ind->rx_pdu_list;
  ind->srs_ind.header = fapi_header(NFAPI_NR_PHY_MSG_TYPE_SRS_INDICATION);
  ind->srs_ind.pdu_list = ind->srs_pdu_list;
  ind->srs_toa_vendor_ext_ind.header = fapi_header(NFAPI_NR_PHY_MSG_TYPE_SRS_TOA_VENDOR_EXTENSION_INDICATION);
  ind->srs_toa_vendor_ext_ind.pdu_list = ind->srs_toa_vendor_ext_pdu_list;
}

/// Indications to the MAC, then the slot can be used again
static void end_slot(ordered_item_t *item)
{
  gNB_rx_slot_t *rx = container_of(item, gNB_rx_slot_t, end_item);
  PHY_VARS_gNB *gNB = rx->gNB;
  nr_ul_slot_end(rx->ul);

  stop_single_meas(&rx->meas);
  merge_single_meas(&gNB->l1_rx_proc, &rx->meas);
  const nr_slot_type_t slot_type = nr_slot_select(&gNB->gNB_config, rx->input.frame, rx->input.slot);
  time_stats_t *front_end = gNB->fhi72_transport ? &gNB->fhi72_transport->s7cfg.ul_up : &gNB->RU_list[0]->ofdm_demod_stats;
  MERGE_SINGLE_MEAS_FULL_SLOT(front_end, &rx->input.meas, slot_type, NR_UPLINK_SLOT);

  LOG_D(NR_PHY, "%d.%d RX slot done\n", rx->input.frame, rx->input.slot);
  gNB_rx_slots_t *s = gNB->rx_slots;
  mutexlock(s->mutex);
  rx->busy = false;
  rx->scheduled = false;
  condbroadcast(s->cond);
  mutexunlock(s->mutex);
}

static void pusch_received(void *arg)
{
  gNB_rx_slot_t *rx = arg;
  job_drop(&rx->pusch_job);
}

static void run_pusch_job(job_t *job)
{
  gNB_rx_slot_t *rx = container_of(job, gNB_rx_slot_t, pusch_job);
  job_hold(job); // dropped by pusch_received()
  nr_ul_slot_pusch_start(rx->ul, job->resource, pusch_received, rx);
}

/// No task of the slot is left
static void pusch_job_released(job_t *job)
{
  gNB_rx_slot_t *rx = container_of(job, gNB_rx_slot_t, pusch_job);
  ordered_chain_ready(&rx->gNB->rx_slots->end_chain, &rx->end_item);
}

static void run_prach_job(job_t *job)
{
  prach_job_t *p = container_of(job, prach_job_t, job);
  nfapi_nr_rach_indication_t *ind = job->resource;
  ind->number_of_pdus = 0;
  // the last PRACH's frame/slot is when all UE's appear to have accessed
  for (int i = 0; i < p->num_prach; i++)
    L1_nr_prach_procedures(p->gNB, &p->prach[i], ind);
  if (ind->number_of_pdus > 0)
    p->gNB->if_inst->nr_rach_indication(ind);
}

static void free_prach_job(job_t *job)
{
  free(container_of(job, prach_job_t, job));
}

static void submit_prach(gNB_rx_slot_t *rx)
{
  PHY_VARS_gNB *gNB = rx->gNB;
  const size_t size = rx->num_prach * sizeof(*rx->prach);
  prach_job_t *p = malloc_or_fail(sizeof(*p) + size);
  p->job = (job_t){.run = run_prach_job, .release = free_prach_job};
  p->gNB = gNB;
  p->num_prach = rx->num_prach;
  memcpy(p->prach, rx->prach, size);
  if (job_runner_submit(&gNB->rx_slots->prach_jobs, &p->job))
    return;
  LOG_W(NR_PHY, "%d.%d PRACH detection is late, %d PRACH dropped\n", rx->input.frame, rx->input.slot, p->num_prach);
  for (int i = 0; i < p->num_prach; i++)
    free_nr_prach_entry(&p->prach[i]);
  free(p);
}

static void control_received(void *arg)
{
  gNB_rx_slot_t *rx = arg;
  job_drop(&rx->control_job);
}

static void run_control_job(job_t *job)
{
  gNB_rx_slot_t *rx = container_of(job, gNB_rx_slot_t, control_job);
  PHY_VARS_gNB *gNB = rx->gNB;
  T(T_GNB_PHY_UL_TICK, T_INT(gNB->Mod_id), T_INT(rx->input.frame), T_INT(rx->input.slot));

  // the preambles are not noise: before the measurement
  for (int i = 0; i < rx->num_prach; i++)
    nr_prach_rb_mask_update(gNB, &rx->prach[i]);
  if (rx->num_prach > 0)
    submit_prach(rx);

  NR_UL_IND_t *ind = &rx->ind;
  init_indications(ind);
  job_hold(job); // dropped by control_received()
  nr_ul_slot_control_start(rx->ul,
                           gNB,
                           rx->input.frame,
                           rx->input.slot,
                           &ind->uci_ind,
                           &ind->crc_ind,
                           &ind->rx_ind,
                           &ind->srs_ind,
                           &ind->srs_toa_vendor_ext_ind,
                           control_received,
                           rx);
}

static void control_job_released(job_t *job)
{
  gNB_rx_slot_t *rx = container_of(job, gNB_rx_slot_t, control_job);
  rx->pusch_job = (job_t){.run = run_pusch_job, .release = pusch_job_released};
  const bool ret = job_runner_submit(&rx->gNB->rx_slots->pusch_jobs, &rx->pusch_job);
  DevAssert(ret);
}

static void submit_control_job(ordered_item_t *item)
{
  gNB_rx_slot_t *rx = container_of(item, gNB_rx_slot_t, ready_item);
  rx->control_job = (job_t){.run = run_control_job, .release = control_job_released};
  const bool ret = job_runner_submit(&rx->gNB->rx_slots->control_jobs, &rx->control_job);
  DevAssert(ret);
}

static void rotate_antenna(void *arg, int aa)
{
  const gNB_rx_slot_t *rx = arg;
  const PHY_VARS_gNB *gNB = rx->gNB;
  const NR_DL_FRAME_PARMS *fp = &gNB->frame_parms;
  const int slot = rx->input.slot;
  c16_t *symbols = gNB->common_vars.rxdataF[aa] + (slot % RU_RX_SLOT_DEPTH) * fp->symbols_per_slot * fp->ofdm_symbol_size;
  for (int sym = 0; sym < fp->symbols_per_slot; sym++)
    apply_nr_rotation_symbol_fftshifted_RX(fp->symbols_per_slot,
                                           fp->slots_per_subframe,
                                           fp->timeshift_symbol_rotation,
                                           symbols + sym * fp->ofdm_symbol_size,
                                           fp->symbol_rotation[1],
                                           fp->N_RB_UL,
                                           slot,
                                           sym);
}

/// PRACH first, they take longer
static void prepare_item(void *arg, int item)
{
  gNB_rx_slot_t *rx = arg;
  if (item < rx->num_prach)
    rx->read_prach(rx->read_prach_arg, &rx->prach[item]);
  else
    rotate_antenna(rx, item - rx->num_prach);
}

static void slot_prepared(void *arg)
{
  gNB_rx_slot_t *rx = arg;
  gNB_rx_slots_t *s = rx->gNB->rx_slots;
  if (rx->num_prach > 0) {
    mutexlock(s->mutex);
    rx->reading_prach = false;
    condbroadcast(s->cond);
    mutexunlock(s->mutex);
  }
  ordered_chain_ready(&s->ready_chain, &rx->ready_item);
}

static void process_slot(void *arg)
{
  gNB_rx_slot_t *rx = arg;
  PHY_VARS_gNB *gNB = rx->gNB;
  LOG_D(NR_PHY, "%d.%d Starting RX processing\n", rx->input.frame, rx->input.slot);
  reset_single_meas(&rx->meas);
  start_single_meas(&rx->meas);
  const int num_items = rx->num_prach + (gNB->phase_comp ? gNB->frame_parms.nb_antennas_rx : 0);
  parallel_step_start(&rx->preparation, &gNB->threadPool, num_items, num_items, prepare_item, slot_prepared, rx);
}

/// In a task of the L1 thread pool: the front end can end in another one, and the MAC scheduler runs at high priority
static void push_slot(void *arg)
{
  gNB_rx_slot_t *rx = arg;
  pushTpool_prio(&rx->gNB->threadPool, (task_t){.func = process_slot, .args = rx}, TPOOL_PRIO_NORMAL);
}

gNB_rx_slot_t *gNB_rx_slot_take(PHY_VARS_gNB *gNB,
                                int frame,
                                int slot,
                                void (*read_prach)(void *arg, prach_item_t *prach),
                                void *read_prach_arg)
{
  gNB_rx_slots_t *s = gNB->rx_slots;
  gNB_rx_slot_t *rx = &s->slots[slot % RU_RX_SLOT_DEPTH];
  mutexlock(s->mutex);
  while (rx->busy && !s->stopping)
    condwait(s->cond, s->mutex);
  if (s->stopping) {
    mutexunlock(s->mutex);
    return NULL;
  }
  rx->busy = true;
  rx->front_end_running = true;
  rx->radio_slot = s->radio_slot;
  rx->seq = s->next_seq++;
  rx->input.frame = frame;
  rx->input.slot = slot;
  rx->num_prach = 0;
  rx->read_prach = read_prach;
  rx->read_prach_arg = read_prach_arg;
  reset_single_meas(&rx->input.meas);
  rx->ready_item = (ordered_item_t){.seq = rx->seq, .run = submit_control_job};
  rx->end_item = (ordered_item_t){.seq = rx->seq, .run = end_slot};
  task_step_init(&rx->ready, 2, push_slot, rx);
  mutexunlock(s->mutex);
  return rx;
}

gNB_rx_input_t *gNB_rx_slot_input(gNB_rx_slot_t *rx)
{
  return &rx->input;
}

void gNB_rx_slot_received(void *arg)
{
  gNB_rx_slot_t *rx = arg;
  gNB_rx_slots_t *s = rx->gNB->rx_slots;
  mutexlock(s->mutex);
  rx->front_end_running = false;
  condbroadcast(s->cond);
  mutexunlock(s->mutex);
  // the slot is busy until this
  task_step_completed(&rx->ready);
}

/// With the mutex of the slots. A slot not scheduled when the L1 stops is not processed.
static bool samples_needed(const gNB_rx_slots_t *s, const gNB_rx_slot_t *rx)
{
  return rx->busy && (rx->front_end_running || rx->reading_prach || (!rx->scheduled && !s->stopping));
}

void gNB_rx_wait_front_end(PHY_VARS_gNB *gNB, int max_age)
{
  gNB_rx_slots_t *s = gNB->rx_slots;
  mutexlock(s->mutex);
  s->radio_slot++;
  for (int i = 0; i < RU_RX_SLOT_DEPTH; i++) {
    const gNB_rx_slot_t *rx = &s->slots[i];
    while (samples_needed(s, rx) && s->radio_slot - rx->radio_slot >= max_age)
      condwait(s->cond, s->mutex);
  }
  mutexunlock(s->mutex);
}

void gNB_rx_wait_front_end_idle(PHY_VARS_gNB *gNB)
{
  gNB_rx_slots_t *s = gNB->rx_slots;
  mutexlock(s->mutex);
  for (int i = 0; i < RU_RX_SLOT_DEPTH; i++) {
    while (samples_needed(s, &s->slots[i]))
      condwait(s->cond, s->mutex);
  }
  mutexunlock(s->mutex);
}

void gNB_rx_slot_scheduled(PHY_VARS_gNB *gNB, int frame, int slot)
{
  gNB_rx_slots_t *s = gNB->rx_slots;
  gNB_rx_slot_t *rx = &s->slots[slot % RU_RX_SLOT_DEPTH];
  mutexlock(s->mutex);
  const bool taken = rx->busy && !rx->scheduled && rx->input.frame == frame && rx->input.slot == slot;
  if (taken) {
    // queued by the scheduler some slots ago
    const fsn_t now = {.f = frame, .s = slot, .mu = gNB->frame_parms.numerology_index};
    while (rx->num_prach < NUMBER_OF_NR_PRACH_MAX && get_next_nr_prach(&gNB->prach_ru_queue, &now, &rx->prach[rx->num_prach]))
      rx->num_prach++;
    rx->reading_prach = rx->num_prach > 0;
    rx->scheduled = true;
    condbroadcast(s->cond);
  }
  mutexunlock(s->mutex);
  AssertFatal(taken, "%d.%d UL slot scheduled, but not received\n", frame, slot);
  task_step_completed(&rx->ready);
}

void init_gNB_rx_slots(PHY_VARS_gNB *gNB)
{
  gNB_rx_slots_t *s = calloc_or_fail(1, sizeof(*s));
  gNB->rx_slots = s;
  pthread_mutex_init(&s->mutex, NULL);
  pthread_cond_init(&s->cond, NULL);
  for (int i = 0; i < RU_RX_SLOT_DEPTH; i++) {
    s->slots[i].gNB = gNB;
    s->slots[i].ul = new_nr_ul_slot();
  }
  ordered_chain_init(&s->ready_chain);
  ordered_chain_init(&s->end_chain);

  // at most RU_RX_SLOT_DEPTH slots: none is refused
  void *no_resource = NULL;
  job_runner_init(&s->control_jobs, &gNB->threadPool, 1, &no_resource, RU_RX_SLOT_DEPTH);

  s->num_pusch_buffers = gNB->num_parallel_rx_slots > 0 ? min(gNB->num_parallel_rx_slots, RU_RX_SLOT_DEPTH) : 1;
  if (gNB->pusch_llr_pool) // one buffer, for the GPU
    s->num_pusch_buffers = 1;
  s->pusch_buffers = calloc_or_fail(s->num_pusch_buffers, sizeof(*s->pusch_buffers));
  void *buffers[RU_RX_SLOT_DEPTH];
  for (int i = 0; i < s->num_pusch_buffers; i++)
    buffers[i] = &s->pusch_buffers[i];
  job_runner_init(&s->pusch_jobs, &gNB->threadPool, s->num_pusch_buffers, buffers, RU_RX_SLOT_DEPTH);

  s->rach_ind.header = fapi_header(NFAPI_NR_PHY_MSG_TYPE_RACH_INDICATION);
  s->rach_ind.pdu_list = s->rach_pdus;
  void *rach_ind = &s->rach_ind;
  job_runner_init(&s->prach_jobs, &gNB->threadPool, 1, &rach_ind, MAX_PARKED_PRACH_JOBS);
}

void stop_gNB_rx_slots(PHY_VARS_gNB *gNB)
{
  gNB_rx_slots_t *s = gNB->rx_slots;
  mutexlock(s->mutex);
  s->stopping = true;
  condbroadcast(s->cond);
  // a slot not scheduled is not processed
  for (int i = 0; i < RU_RX_SLOT_DEPTH; i++) {
    while (s->slots[i].scheduled)
      condwait(s->cond, s->mutex);
  }
  mutexunlock(s->mutex);
  job_runner_stop(&s->control_jobs);
  job_runner_stop(&s->pusch_jobs);
  job_runner_stop(&s->prach_jobs);
  mutexlock(s->mutex);
  s->stopped = true;
  condbroadcast(s->cond);
  mutexunlock(s->mutex);
}

void gNB_rx_wait_stopped(PHY_VARS_gNB *gNB)
{
  gNB_rx_slots_t *s = gNB->rx_slots;
  mutexlock(s->mutex);
  while (!s->stopped)
    condwait(s->cond, s->mutex);
  mutexunlock(s->mutex);
}

void free_gNB_rx_slots(PHY_VARS_gNB *gNB)
{
  gNB_rx_slots_t *s = gNB->rx_slots;
  if (!s)
    return;
  job_runner_free(&s->control_jobs);
  job_runner_free(&s->pusch_jobs);
  job_runner_free(&s->prach_jobs);
  ordered_chain_free(&s->ready_chain);
  ordered_chain_free(&s->end_chain);
  for (int i = 0; i < s->num_pusch_buffers; i++)
    free_nr_pusch_buffers(&s->pusch_buffers[i]);
  free(s->pusch_buffers);
  for (int i = 0; i < RU_RX_SLOT_DEPTH; i++)
    free_nr_ul_slot(s->slots[i].ul);
  pthread_cond_destroy(&s->cond);
  pthread_mutex_destroy(&s->mutex);
  free(s);
  gNB->rx_slots = NULL;
}
