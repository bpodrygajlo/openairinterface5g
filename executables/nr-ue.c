/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "PHY/defs_nr_common.h"
#include "PHY/impl_defs_nr.h"
#define _GNU_SOURCE // For pthread_setname_np
#include <limits.h>
#include <math.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include "executables/nr-ue-ru.h"
#include "executables/nr-uesoftmodem.h"
#include "PHY/INIT/nr_phy_init.h"
#include "LAYER2/NR_MAC_UE/mac_proto.h"
#include "RRC/NR_UE/rrc_proto.h"
#include "RRC/NR_UE/L2_interface_ue.h"
#include "SCHED_NR_UE/defs.h"
#include "PHY/NR_UE_TRANSPORT/nr_transport_proto_ue.h"
#include "executables/softmodem-common.h"
#include "radio/COMMON/common_lib.h"
#include "LAYER2/nr_pdcp/nr_pdcp_oai_api.h"
#include "LAYER2/nr_rlc/nr_rlc_oai_api.h"
#include "openair1/PHY/TOOLS/phy_scope_interface.h"
#include "instrumentation.h"
#include "common/utils/threadPool/notified_fifo.h"
#include "actor.h"
#include "position_interface.h"
#include "nr_phy_common.h"
#include "PHY/MODULATION/nr_modulation.h"
#include "log.h"

/*
 *  NR SLOT PROCESSING SEQUENCE
 *
 *  Processing occurs with following steps for connected mode:
 *
 *  - Rx samples for a slot are received,
 *  - PDCCH processing (including DCI extraction for downlink and uplink),
 *  - PDSCH processing (including transport blocks decoding),
 *  - PUCCH/PUSCH (transmission of acknowledgements, CSI, ... or data).
 *
 *  Time between reception of the slot and related transmission depends on UE processing performance.
 *  It is defined by the value command line parameter ue-capability-rx2tx.
 *
 *  In NR, network gives the duration between Rx slot and Tx slot in the DCI:
 *  - for reception of a PDSCH and its associated acknowledgment slot (with a PUCCH or a PUSCH),
 *  - for reception of an uplink grant and its associated PUSCH slot.
 *
 *  So duration between reception and it associated transmission depends on its transmission slot given in the DCI.
 *  ue-capability-rx2tx means the minimum duration but higher duration can be given by the network because UE can support it.
 *
 *                                                                                                    Slot k
 *                                                                                  -------+------------+--------
 *                Frame                                                                    | Tx samples |
 *                Subframe                                                                 |   buffer   |
 *                Slot n                                                            -------+------------+--------
 *       ------ +------------+--------                                                     |
 *              | Rx samples |                                                             |
 *              |   buffer   |                                                             |
 *       -------+------------+--------                                                     |
 *                           |                                                             |
 *                           V                                                             |
 *                           +------------+                                                |
 *                           |   PDCCH    |                                                |
 *                           | processing |                                                |
 *                           +------------+                                                |
 *                           |            |                                                |
 *                           |            v                                                |
 *                           |            +------------+                                   |
 *                           |            |   PDSCH    |                                   |
 *                           |            | processing | decoding result                   |
 *                           |            +------------+    -> ACK/NACK of PDSCH           |
 *                           |                         |                                   |
 *                           |                         v                                   |
 *                           |                         +-------------+------------+        |
 *                           |                         | PUCCH/PUSCH | Tx samples |        |
 *                           |                         |  processing | transfer   |        |
 *                           |                         +-------------+------------+        |
 *                           |                                                             |
 *                           |/___________________________________________________________\|
 *                            \  duration between reception and associated transmission   /
 *
 * Remark: processing is done slot by slot, it can be distribute on different threads which are executed in parallel.
 * This is an architecture optimization in order to cope with real time constraints.
 * By example, for LTE, subframe processing is spread over 4 different threads.
 *
 */

void start_process_slot_tx(void* arg) {
  notifiedFIFO_elt_t *newTx = arg;
  nr_rxtx_thread_data_t *curMsgTx = NotifiedFifoData(newTx);
  int num_ul_actors = get_nrUE_params()->num_ul_actors;
  if (num_ul_actors > 0) {
    pushNotifiedFIFO(&curMsgTx->ul_actors[curMsgTx->proc.nr_slot_tx % num_ul_actors].fifo, newTx);
  } else {
    // inline: the actor thread is not there to free the message
    newTx->processingFunc(curMsgTx);
    delNotifiedFIFO_elt(newTx);
  }
}

static size_t dump_L1_UE_meas_stats(PHY_VARS_NR_UE *ue, char *output, size_t max_len)
{
  const char *begin = output;
  const char *end = output + max_len;
  output += print_meas_log_header(NULL, NULL, output, end - output, cpu_meas_enabled);
  for (int i = 0; i < MAX_CPU_STAT_TYPE; i++) {
    output += print_meas_log(&ue->phy_cpu_stats.cpu_time_stats[i],
                             ue->phy_cpu_stats.cpu_time_stats[i].meas_name,
                             NULL,
                             NULL,
                             output,
                             end - output);
    if (cpu_meas_enabled > 0) {
      reset_meas(&ue->phy_cpu_stats.cpu_time_stats[i]);
    }
  }
  return output - begin;
}

void *nrL1_UE_stats_thread(void *param)
{
  PHY_VARS_NR_UE *ue = (PHY_VARS_NR_UE *) param;
  const int max_len = 16384;
  char output[max_len];
  char filename[30];
  snprintf(filename, 29, "nrL1_UE_stats-%d.log", ue->Mod_id);
  filename[29] = 0;
  FILE *fd = fopen(filename, "w");
  AssertFatal(fd != NULL, "Cannot open %s\n", filename);

  while (!oai_exit) {
    if (cpu_meas_enabled > 0) {
      sleep(cpu_meas_enabled);
    } else {
      sleep(1);
    }
    const int len = dump_L1_UE_meas_stats(ue, output, max_len);
    AssertFatal(len < max_len, "exceeded length\n");
    fwrite(output, len + 1, 1, fd); // + 1 for terminating NULL byte
    fflush(fd);
    fseek(fd, 0, SEEK_SET);
  }
  fclose(fd);

  return NULL;
}

int determine_N_TA_offset(PHY_VARS_NR_UE *ue) {
  if (ue->sl_mode == SL_MODE2_SUPPORTED)
    return 0;
  else {
    int N_TA_offset = ue->nrUE_config.cell_config.N_TA_offset;
    if (N_TA_offset == -1) {
      return set_default_nta_offset(ue->frame_parms.freq_range, ue->frame_parms.samples_per_subframe);
    } else {
      // Return N_TA_offet in samples, as described in 38.211 4.1 and 4.3.1
      // T_c[s] =  1/(Δf_max x N_f) = 1 / (480 * 1000 * 4096)
      // N_TA_offset[s] = N_TA_offset x T_c
      // N_TA_offset[samples] = samples_per_second x N_TA_offset[s]
      // N_TA_offset[samples] = N_TA_offset x samples_per_subframe x 1000 x T_c
      return (N_TA_offset * ue->frame_parms.samples_per_subframe) / (4096 * 480);
    }
  }
}

void init_nr_ue_vars(PHY_VARS_NR_UE *ue, uint8_t UE_id)
{
  int nb_connected_gNB = 1;

  ue->Mod_id      = UE_id;
  ue->if_inst     = nr_ue_if_module_init(UE_id);
  ue->dci_thres   = 0;
  ue->target_Nid_cell = -1;

  // initialize all signal buffers
  init_nr_ue_signal(ue, nb_connected_gNB);

  // intialize transport
  init_nr_ue_transport(ue);

  // Initialization of measurement variables
  init_phy_nr_measurements(ue);

  ue->ta_frame = -1;
  ue->ta_slot = -1;
}

/*!
 * It performs band scanning and synchonization.
 * \param arg is a pointer to a \ref PHY_VARS_NR_UE structure.
 */

typedef struct {
  c16_t **input;
  int input_sz;
  PHY_VARS_NR_UE *UE;
  UE_nr_rxtx_proc_t proc;
  nr_gscn_info_t gscnInfo[MAX_GSCN_BAND];
  int numGscn;
  int rx_offset;
} syncData_t;

static void UE_synch(void *arg) {
  syncData_t *syncD = (syncData_t *)arg;
  PHY_VARS_NR_UE *UE = syncD->UE;
  UE->is_synchronized = 0;

  if (UE->target_Nid_cell != -1) {
    LOG_W(NR_PHY, "Starting re-sync detection for target Nid_cell %i\n", UE->target_Nid_cell);
  } else {
    LOG_W(NR_PHY, "Starting sync detection\n");
  }

  LOG_I(PHY, "[UE thread Synch] Running Initial Synch \n");

  // Start with the last set hardware frequency to track frequency offset.
  uint64_t dl_carrier, ul_carrier;
  nrue_ru_get_freq(UE, &ul_carrier, &dl_carrier, 0);

  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  nr_initial_sync_t ret = {0};
  if (UE->sl_mode == SL_MODE2_SUPPORTED) {
    fp = &UE->SL_UE_PHY_PARAMS.sl_frame_params;
    ret = sl_nr_slss_search(UE, &syncD->proc, SL_NR_SSB_REPETITION_IN_FRAMES, syncD->input_sz, syncD->input);
  } else {
    ret = nr_initial_sync(&syncD->proc, UE, syncD->input_sz, syncD->input, syncD->gscnInfo, syncD->numGscn);
  }

  if (ret.cell_detected) {
    syncD->rx_offset = ret.rx_offset;
    const int freq_offset = UE->sl_mode == SL_MODE2_SUPPORTED ? UE->SL_UE_PHY_PARAMS.sync_params.freq_offset
                                                            : UE->common_vars.freq_offset;
    const int hw_slot_offset =
        ((ret.rx_offset * 2) / fp->samples_per_subframe * fp->slots_per_subframe)
        + round((float)((ret.rx_offset * 2) % fp->samples_per_subframe) / fp->samples_per_slot0);

    UE->freq_offset = freq_offset - UE->dl_Doppler_shift;
    nr_trs_cfo_filter_reset(&UE->trs_cfo_filter);
    // Restart continuous tracking from the newly acquired frequency estimate.
    if (get_nrUE_params()->cont_fo_comp)
      UE->freq_off_acc = 0.0;
    else {
      // rerun with new cell parameters and frequency-offset
      nrue_ru_set_freq(UE, ul_carrier, dl_carrier, freq_offset);
    }

    if (get_nrUE_params()->agc) {
      nrue_ru_adjust_rx_gain(UE, UE->adjust_rxgain);
    }

    LOG_I(PHY, "Got synch: hw_slot_offset %d, carrier off %d Hz\n", hw_slot_offset, freq_offset);

    UE->is_synchronized = 1;
  } else {
    int gain_change = 0;
    if (get_nrUE_params()->agc)
      gain_change = nrue_ru_adjust_rx_gain(UE, INCREASE_IN_RXGAIN);
    if (gain_change)
      LOG_I(PHY, "synch retry: Rx gain increased \n");
    else
      LOG_E(PHY, "synch Failed: \n");
  }
}

static uint num_dl_symbols_slot(const fapi_nr_config_request_t *cfg, int nr_slot)
{
  if (cfg->cell_config.frame_duplex_type == FDD)
    return NR_SYMBOLS_PER_SLOT;

  const fapi_nr_tdd_table_t *tdd_table = &cfg->tdd_table;
  if (tdd_table->max_tdd_periodicity_list == NULL) {
    LOG_E(NR_PHY, "No TDD table present in PHY config\n");
    return 0;
  }

  int rel_slot = nr_slot % tdd_table->tdd_period_in_slots;

  const fapi_nr_max_tdd_periodicity_t *current_slot = &tdd_table->max_tdd_periodicity_list[rel_slot];
  return current_slot->num_dl_ul_symbols_list.num_dl;
}

nr_slot_type_t nr_ue_slot_select(const fapi_nr_config_request_t *cfg, int nr_slot)
{
  if (cfg->cell_config.frame_duplex_type == FDD)
    return NR_FDD_SLOT;

  const fapi_nr_tdd_table_t *tdd_table = &cfg->tdd_table;
  int rel_slot = nr_slot % tdd_table->tdd_period_in_slots;

  if (tdd_table->max_tdd_periodicity_list == NULL) // this happens before receiving TDD configuration
    return NR_DOWNLINK_SLOT;

  const fapi_nr_max_tdd_periodicity_t *current_slot = &tdd_table->max_tdd_periodicity_list[rel_slot];

  if (current_slot->num_dl_ul_symbols_list.num_dl == NR_SYMBOLS_PER_SLOT)
    return NR_DOWNLINK_SLOT;

  if (current_slot->num_dl_ul_symbols_list.num_ul == NR_SYMBOLS_PER_SLOT)
    return NR_UPLINK_SLOT;

  return NR_MIXED_SLOT;
}

static nr_slot_type_t sl_tx_window_slot_type(const sl_nr_phy_config_request_t *cfg, int slot)
{
  if (sl_nr_ue_slot_select(cfg, slot, TDD) != NR_SIDELINK_SLOT)
    return NR_DOWNLINK_SLOT;
  const int period = cfg->tdd_table.tdd_period_in_slots;
  return cfg->tdd_table.max_tdd_periodicity_list[slot % period].num_dl_ul_symbols_list.num_dl
             ? NR_MIXED_SLOT : NR_UPLINK_SLOT;
}

/* The PRACH sent ahead was written with the TX slots of its range: the TX slots do not write there. A signal of
   a TX slot there is dropped, an error: the PRACH is sent ahead only when the UE has no other UL */
static void ue_tx_write(PHY_VARS_NR_UE *UE, openair0_timestamp_t ts, c16_t **txp, int nsamps, int nbAnt, int flags, bool ahead)
{
  const NR_UE_PRACH *prach = UE->prach_vars[0];
  // the range is set before its index
  const int range = ahead ? 0 : __atomic_load_n(&prach->ahead, __ATOMIC_ACQUIRE);
  const openair0_timestamp_t start = range ? prach->ahead_range[range - 1].start : 0;
  const openair0_timestamp_t end = range ? prach->ahead_range[range - 1].end : 0;
  if (nsamps == 0 || ts >= end || ts + nsamps <= start) {
    int tmp = nrue_ru_write_reorder(UE, ts, (void **)txp, nsamps, nbAnt, flags);
    AssertFatal(tmp == nsamps, "write to reorder function failed %d", tmp);
    return;
  }
  if (txp)
    LOG_E(PHY,
          "TX samples %lu to %lu overlap the PRACH sent ahead in %lu to %lu: dropped\n",
          (uint64_t)ts,
          (uint64_t)(ts + nsamps),
          (uint64_t)start,
          (uint64_t)end);
  if (ts < start) {
    // the burst goes on in the range
    const int before = flags == TX_BURST_START_AND_END ? TX_BURST_START : flags == TX_BURST_END ? TX_BURST_MIDDLE : flags;
    int tmp = nrue_ru_write_reorder(UE, ts, (void **)txp, start - ts, nbAnt, before);
    AssertFatal(tmp == start - ts, "write to reorder function failed %d", tmp);
  }
  if (ts + nsamps > end) {
    const int skip = end - ts;
    c16_t *after[nbAnt];
    for (int a = 0; txp && a < nbAnt; a++)
      after[a] = txp[a] + skip;
    // the burst started in the range
    const int cont = flags == TX_BURST_START_AND_END ? TX_BURST_END : flags == TX_BURST_START ? TX_BURST_MIDDLE : flags;
    int tmp = nrue_ru_write_reorder(UE, end, txp ? (void **)after : NULL, nsamps - skip, nbAnt, cont);
    AssertFatal(tmp == nsamps - skip, "write to reorder function failed %d", tmp);
  }
}

/* txp NULL: nothing is transmitted in the slot, the reorder ring counts the write without adding samples.
   prach_ahead: written by the job of the PRACH sent ahead, in place of the TX slot */
static void ue_write_slot(PHY_VARS_NR_UE *UE,
                          const UE_nr_rxtx_proc_t *proc,
                          int writeBlockSize,
                          uint64_t deadline_us,
                          c16_t **txp,
                          bool prach_ahead)
{
  if (writeBlockSize == 0)
    return;

  const fapi_nr_config_request_t *cfg = &UE->nrUE_config;

  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  if (UE->sl_mode == SL_MODE2_SUPPORTED)
    fp = &UE->SL_UE_PHY_PARAMS.sl_frame_params;

  int slot = proc->nr_slot_tx;

  radio_tx_burst_flag_t flags = TX_BURST_INVALID;

  const bool sidelink = UE->sl_mode == SL_MODE2_SUPPORTED;
  const sl_nr_phy_config_request_t *sl_cfg = &UE->SL_UE_PHY_PARAMS.sl_config;
  const nr_slot_type_t curr_slot_type = sidelink ? sl_tx_window_slot_type(sl_cfg, slot) : nr_ue_slot_select(cfg, slot);
  if (UE->received_config_request) {
    if (fp->frame_type == FDD || get_softmodem_params()->continuous_tx) {
      flags = TX_BURST_MIDDLE;
    } else {
      int slots_frame = fp->slots_per_frame;
      if (curr_slot_type != NR_DOWNLINK_SLOT) {
        nr_slot_type_t next_slot = sidelink ? sl_tx_window_slot_type(sl_cfg, (slot + 1) % slots_frame)
                                            : nr_ue_slot_select(cfg, (slot + 1) % slots_frame);
        nr_slot_type_t prev_slot = sidelink ? sl_tx_window_slot_type(sl_cfg, (slot + slots_frame - 1) % slots_frame)
                                            : nr_ue_slot_select(cfg, (slot + slots_frame - 1) % slots_frame);
        if (sidelink && prev_slot == NR_DOWNLINK_SLOT && next_slot == NR_DOWNLINK_SLOT)
          flags = TX_BURST_START_AND_END;
        else if (prev_slot == NR_DOWNLINK_SLOT)
          flags = TX_BURST_START;
        else if (next_slot == NR_DOWNLINK_SLOT)
          flags = TX_BURST_END;
        else
          flags = TX_BURST_MIDDLE;
      }
    }
  }

  if (!IS_SOFTMODEM_RFSIM) {
    struct timespec current_time;
    if (clock_gettime(CLOCK_REALTIME, &current_time)) {
      LOG_E(PHY, "clock_gettime failed\n");
    }
    uint64_t current_time_us = current_time.tv_sec * 1e6 + current_time.tv_nsec / 1e3;
    if (current_time_us > deadline_us) {
      static unsigned int deadline_warning_rate_limit = 0;
      if (deadline_warning_rate_limit % 1000 == 0) {
        LOG_W(PHY,
              "Deadline missed for tx slot %d.%d (current time %lu us, deadline %lu us, missed by %lu)\n",
              proc->frame_tx,
              proc->nr_slot_tx,
              current_time_us,
              deadline_us,
              current_time_us - deadline_us);
      }
      deadline_warning_rate_limit++;
    }
  }

  openair0_timestamp_t writeTimestamp = proc->timestamp_tx;
  // if writeBlockSize gets longer that slot size, fill with dummy
  const int maxWriteBlockSize = get_samples_per_slot(proc->nr_slot_tx, fp);
  while (writeBlockSize > maxWriteBlockSize) {
    const int dummyBlockSize = min(writeBlockSize - maxWriteBlockSize, maxWriteBlockSize);
    ue_tx_write(UE, writeTimestamp, txp, dummyBlockSize, fp->nb_antennas_tx, flags, prach_ahead);

    writeTimestamp += dummyBlockSize;
    writeBlockSize -= dummyBlockSize;
  }

  // if mixed slot in TDD, set start of burst in first guard symbol.
  if ((flags == TX_BURST_START || (sidelink && flags == TX_BURST_START_AND_END)) && curr_slot_type == NR_MIXED_SLOT) {
    const uint num_dl_symbols = sidelink
        ? sl_cfg->tdd_table.max_tdd_periodicity_list[slot % sl_cfg->tdd_table.tdd_period_in_slots]
              .num_dl_ul_symbols_list.num_dl
        : num_dl_symbols_slot(cfg, slot);
    const uint num_zero_samples = get_samples_symbol_timestamp(fp, slot, num_dl_symbols);
    ue_tx_write(UE, writeTimestamp, txp, num_zero_samples, fp->nb_antennas_tx, TX_BURST_INVALID, prach_ahead);

    writeTimestamp += num_zero_samples;
    writeBlockSize -= num_zero_samples;
    for (int ant = 0; txp && ant < fp->nb_antennas_tx; ant++)
      txp[ant] += num_zero_samples;
  }

  // pre-compensate UL frequency offset
  if (txp && flags != TX_BURST_INVALID && get_nrUE_params()->cont_fo_comp) {
    double ul_freq_offset = -UE->freq_offset * ((double)fp->ul_CarrierFreq / (double)fp->dl_CarrierFreq);
    if (get_nrUE_params()->cont_fo_comp == 2) // different from LO frequency error compensation, Doppler UL pre-compensation has to be negative
      ul_freq_offset = -ul_freq_offset;
    else if (get_nrUE_params()->cont_fo_comp == 3) // do not consider residual DL FO for UL pre-compensation at all
      ul_freq_offset = 0;
    for (int i = 0; i < fp->nb_antennas_tx; i++)
      nr_fo_compensation(UE->ul_Doppler_shift + ul_freq_offset,
                         fp->samples_per_subframe,
                         writeTimestamp,
                         txp[i],
                         txp[i],
                         writeBlockSize);
  }

  ue_tx_write(UE, writeTimestamp, txp, writeBlockSize, fp->nb_antennas_tx, flags, prach_ahead);
}

static void RU_write(nr_rxtx_thread_data_t *rxtxD, c16_t **txp)
{
  ue_write_slot(rxtxD->UE, &rxtxD->proc, rxtxD->writeBlockSize, rxtxD->absolute_deadline_us, txp, false);
}

typedef struct {
  PHY_VARS_NR_UE *UE;
  UE_nr_rxtx_proc_t proc; ///< TX slot scheduled when the PRACH was sent ahead
  openair0_timestamp_t start; ///< end of its write
  int lead; ///< slots from it to the first PRACH slot
  int prach_slots;
} prach_ahead_t;

/* Write the preamble to the radio with the TX slots from the one after a->proc to the last PRACH slot, as their TX slots
   would: the radio gets the PRACH that many slots ahead */
static void prach_ahead_job(void *arg)
{
  prach_ahead_t *a = arg;
  PHY_VARS_NR_UE *UE = a->UE;
  NR_UE_PRACH *prach = UE->prach_vars[0];
  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  const fapi_nr_ul_config_prach_pdu *pdu = &prach->prach_pdu;
  const int slot0 = a->proc.nr_slot_tx;
  const int nb_tx = fp->nb_antennas_tx;

  // the PRACH slots do not take it anymore, a reset or the next PDU first wait for this job
  const bool taken = nr_ue_prach_take(prach);
  DevAssert(taken);
  const int prach_len = get_samples_slot_duration(fp, pdu->prach_slot, a->prach_slots);
  c16_t *buf[nb_tx];
  for (int ant = 0; ant < nb_tx; ant++)
    buf[ant] = malloc16_clear(prach_len * sizeof(c16_t));
  nr_prach_transmit(UE, &prach->wf, prach->frame, pdu->prach_slot, buf);
  UE->tx_power_dBm[pdu->prach_slot] = pdu->prach_tx_power;

  // the slots follow the write of a->proc, as their TX slots would
  const openair0_timestamp_t first = a->start;
  const int slot1 = (slot0 + 1) % fp->slots_per_frame;
  const openair0_timestamp_t prach_ts = first + get_samples_slot_duration(fp, slot1, a->lead - 1);
  for (int i = 0; i < a->lead - 1 + a->prach_slots; i++) {
    UE_nr_rxtx_proc_t proc = a->proc;
    const int s = slot0 + 1 + i;
    proc.nr_slot_tx = s % fp->slots_per_frame;
    proc.frame_tx = (proc.frame_tx + s / fp->slots_per_frame) % MAX_FRAME_NUMBER;
    const openair0_timestamp_t start = first + get_samples_slot_duration(fp, slot1, i);
    const openair0_timestamp_t end = first + get_samples_slot_duration(fp, slot1, i + 1);
    proc.timestamp_tx = start;
    c16_t *txp[nb_tx];
    const bool in_prach = i >= a->lead - 1;
    for (int ant = 0; in_prach && ant < nb_tx; ant++)
      txp[ant] = buf[ant] + (start - prach_ts);
    ue_write_slot(UE, &proc, end - start, UINT64_MAX, in_prach ? txp : NULL, true);
  }
  for (int ant = 0; ant < nb_tx; ant++)
    free(buf[ant]);
  LOG_D(PHY,
        "[UE %d][RAPROC] PRACH Msg1 of %d.%d sent ahead (preamble %d, digital power %d dB)\n",
        UE->Mod_id,
        prach->frame,
        pdu->prach_slot,
        pdu->ra_PreambleIndex,
        dB_fixed(prach->wf.energy));
  completed_task_ans(&prach->done);
  free(a);
}

/* RX thread, before scheduling the TX slot proc of writeBlockSize samples: send the requested PRACH ahead, in place of its
   TX slots, if they are not scheduled yet and their timing is known: no NTN timing update, no drift compensation */
static void prach_send_ahead(PHY_VARS_NR_UE *UE, const UE_nr_rxtx_proc_t *proc, int writeBlockSize, int duration_rx_to_tx, bool ntn)
{
  NR_UE_PRACH *prach = UE->prach_vars[0];
  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  const fapi_nr_ul_config_prach_pdu *pdu = &prach->prach_pdu;
  const int nb_slot = fp->slots_per_frame;
  const int frame_slots = MAX_FRAME_NUMBER * nb_slot;
  const int lead =
      (prach->frame * nb_slot + pdu->prach_slot - proc->frame_tx * nb_slot - proc->nr_slot_tx + frame_slots) % frame_slots;
  if (lead < 1 || lead > nb_slot || writeBlockSize == 0 || ntn)
    return;
  const int prach_slots = pdu->prach_format < 4 ? get_long_prach_dur(pdu->prach_format, fp->numerology_index) : 1;
  const int n = lead - 1 + prach_slots;
  // the drift compensation changes the TX slot of the last RX slot of a frame
  for (int i = 1; i <= n; i++)
    if ((proc->nr_slot_tx + i - duration_rx_to_tx + nb_slot) % nb_slot == nb_slot - 1)
      return;
  const openair0_timestamp_t start = proc->timestamp_tx + writeBlockSize;
  const openair0_timestamp_t end = start + get_samples_slot_duration(fp, (proc->nr_slot_tx + 1) % nb_slot, n);
  // the reorder ring (a frame) forces out what is half a ring behind its last sample: the TX slots before, still to write
  if (end - (proc->timestamp_tx - get_samples_slot_duration(fp, 0, duration_rx_to_tx)) > fp->samples_per_frame / 2)
    return;
  // the TX slots of the PRACH are scheduled after this: they do not send it
  for (int s = 0; s < prach_slots; s++)
    prach->tx_frame[(pdu->prach_slot + s) % nb_slot] = -1;
  const int range = prach->ahead_count++ % 2;
  prach->ahead_range[range].start = start;
  prach->ahead_range[range].end = end;
  __atomic_store_n(&prach->ahead, range + 1, __ATOMIC_RELEASE);
  init_task_ans(&prach->done, 1);
  prach->ahead_pushed = true;
  prach_ahead_t *a = malloc_or_fail(sizeof(*a));
  *a = (prach_ahead_t){.UE = UE, .proc = *proc, .start = start, .lead = lead, .prach_slots = prach_slots};
  pushTpool(&get_nrUE_params()->Tpool, (task_t){.func = prach_ahead_job, .args = a});
}

/* PUSCH data job of a TX slot: starts once the previous slot is scheduled, possibly before the DL decoding the UCI of the slot
   depends on. Schedules the PUSCH and encodes it, then lets the control job of the slot start */
void processSlotTX_pusch(void *arg)
{
  TracyCZone(ctx, true);
  nr_rxtx_thread_data_t *rxtxD = arg;
  const UE_nr_rxtx_proc_t *proc = &rxtxD->proc;
  PHY_VARS_NR_UE *UE = rxtxD->UE;
  nr_ue_tx_slot_t *tx = rxtxD->tx;

  if (UE->if_inst)
    UE->if_inst->slot_indication(UE->Mod_id, true);

  tx->ul_indication = (nr_uplink_indication_t){.module_id = UE->Mod_id,
                                               .frame = proc->frame_tx,
                                               .slot = proc->nr_slot_tx,
                                               .phy_data = &tx->phy_data};
  const bool ul_slot = SLOT_HAS_UL(proc->tx_slot_type);
  if (ul_slot && UE->sl_mode != SL_MODE2_SUPPORTED && UE->if_inst != NULL && UE->if_inst->ul_indication_pusch != NULL) {
    start_meas(&UE->ue_ul_indication_stats);
    UE->if_inst->ul_indication_pusch(&tx->ul_indication);
    stop_meas(&UE->ue_ul_indication_stats);
    if (tx->ul_indication.step == NR_UE_UL_SCHED_PUSCH_DONE)
      nr_ue_ulsch_encode(UE, proc->frame_tx, proc->nr_slot_tx, &tx->phy_data);
  }
  dynamic_barrier_join(rxtxD->next_barrier);
  TracyCZoneEnd(ctx);
}

/* Control job of a TX slot: schedules what remains of the slot (the UCI), then transmits */
void processSlotTX(void *arg)
{
  TracyCZone(ctx, true);
  nr_rxtx_thread_data_t *rxtxD = arg;
  const UE_nr_rxtx_proc_t *proc = &rxtxD->proc;
  PHY_VARS_NR_UE *UE = rxtxD->UE;
  nr_phy_data_tx_t *phy_data = &rxtxD->tx->phy_data;
  bool transmit = true; // false: no signal in this slot

  LOG_D(PHY, "SlotTx %d.%d => slot type %d\n", proc->frame_tx, proc->nr_slot_tx, proc->tx_slot_type);

  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  c16_t *txp[fp->nb_antennas_tx];
  for (int i = 0; i < fp->nb_antennas_tx; i++) {
    txp[i] = UE->common_vars.txData[i] + get_samples_slot_timestamp(fp, proc->nr_slot_tx);
  }

  if (SLOT_HAS_UL(proc->tx_slot_type)) {
    if (UE->sl_mode == SL_MODE2_SUPPORTED && proc->tx_slot_type == NR_SIDELINK_SLOT) {
      // trigger L2 to run ue_sidelink_scheduler thru IF module
      if (UE->if_inst != NULL && UE->if_inst->sl_indication != NULL) {
        start_meas(&UE->ue_ul_indication_stats);
        nr_sidelink_indication_t sl_indication = {.module_id = UE->Mod_id,
                                                  .hfn_tx = proc->hfn_tx,
                                                  .frame_tx = proc->frame_tx,
                                                  .slot_tx = proc->nr_slot_tx,
                                                  .hfn_rx = proc->hfn_rx,
                                                  .frame_rx = proc->frame_rx,
                                                  .slot_rx = proc->nr_slot_rx,
                                                  .slot_type = SIDELINK_SLOT_TYPE_TX,
                                                  .phy_data = phy_data};

        UE->if_inst->sl_indication(&sl_indication);
        stop_meas(&UE->ue_ul_indication_stats);
      }
      dynamic_barrier_join(rxtxD->next_barrier);

      if (phy_data->sl_tx_action)
        AssertFatal((phy_data->sl_tx_action >= SL_NR_CONFIG_TYPE_TX_PSBCH && phy_data->sl_tx_action < SL_NR_CONFIG_TYPE_TX_MAXIMUM),
                    "Incorrect SL TX Action Scheduled\n");

      // Always run the SL TX chain: it generates a channel when one is scheduled,
      // and in all cases its OFDM modulator rewrites this slot's txData (zeroing the
      // symbols we don't use), so we never re-radiate the stale waveform left in the
      // buffer by a previous frame. Mirrors the NR UL path.
      phy_procedures_nrUE_SL_TX(UE, proc, phy_data, txp);

    } else {
      // trigger L2 to run ue_scheduler thru IF module
      // [TODO] mapping right after NR initial sync
      // what the PUSCH data job did not schedule
      if (UE->if_inst != NULL && UE->if_inst->ul_indication != NULL) {
        start_meas(&UE->ue_ul_indication_stats);
        rxtxD->tx->ul_indication.empty_tx_slot = !UE->fd_ifdevice && rxtxD->writeBlockSize == 0;
        UE->if_inst->ul_indication(&rxtxD->tx->ul_indication);
        stop_meas(&UE->ue_ul_indication_stats);
      }
      // the first PRACH slot also fills the TX buffer of the next ones: they wait for it
      const bool prach = UE->prach_vars[0]->tx_frame[proc->nr_slot_tx] == proc->frame_tx;
      if (!prach)
        dynamic_barrier_join(rxtxD->next_barrier);

      transmit = phy_procedures_nrUE_TX(UE, proc, phy_data, txp);
      if (prach)
        dynamic_barrier_join(rxtxD->next_barrier);
    }
  } else {
    // MAC prepares PRACH ahead of its slot, which can come after DL slots: tell it of every slot
    if (UE->sl_mode != SL_MODE2_SUPPORTED && UE->if_inst != NULL && UE->if_inst->ul_indication != NULL) {
      rxtxD->tx->ul_indication.empty_tx_slot = !UE->fd_ifdevice && rxtxD->writeBlockSize == 0;
      UE->if_inst->ul_indication(&rxtxD->tx->ul_indication);
    }
    dynamic_barrier_join(rxtxD->next_barrier);
    transmit = UE->sl_mode == SL_MODE2_SUPPORTED; // DL slot
  }
  // Note: SL non-transmit slots used to leave a stale waveform in txData here (a
  // previous frame's PSCCH), which the peer kept decoding. This was previously
  // worked around with an explicit memset of txp; it is now handled by always
  // calling phy_procedures_nrUE_SL_TX() above, whose OFDM modulator zeros this
  // slot's txData when no channel is scheduled.
  RU_write(rxtxD, transmit ? txp : NULL);
  TracyCZoneEnd(ctx);
}

static void process_slot_tx_job(void *arg)
{
  nr_rxtx_thread_data_t *data = arg;
  processSlotTX(arg);
  __atomic_fetch_add(&data->UE->tx_jobs_completed, 1, __ATOMIC_RELEASE);
}

static void process_slot_tx_pusch_job(void *arg)
{
  nr_rxtx_thread_data_t *data = arg;
  processSlotTX_pusch(arg);
  __atomic_fetch_add(&data->UE->tx_jobs_completed, 1, __ATOMIC_RELEASE);
}

typedef struct {
  nr_rxtx_thread_data_t msg;
  nr_ue_tx_slot_t tx;
} nr_ue_tx_control_msg_t;

void nr_ue_schedule_tx_slot(PHY_VARS_NR_UE *UE,
                            const UE_nr_rxtx_proc_t *proc,
                            int writeBlockSize,
                            uint64_t absolute_deadline_us,
                            Actor_t *ul_actors,
                            uint64_t slot_and_frame,
                            uint64_t next_slot_and_frame,
                            int wait_for_dlsch,
                            bool wait_for_prev_slot,
                            void (*pusch_job)(void *),
                            void (*control_job)(void *))
{
  const int idx = slot_and_frame % NUM_PROCESS_SLOT_TX_BARRIERS;
  const int next_idx = next_slot_and_frame % NUM_PROCESS_SLOT_TX_BARRIERS;

  notifiedFIFO_elt_t *control = newNotifiedFIFO_elt(sizeof(nr_ue_tx_control_msg_t), 0, 0, control_job);
  nr_ue_tx_control_msg_t *c = NotifiedFifoData(control);
  memset(c, 0, sizeof(*c));
  c->msg.proc = *proc;
  c->msg.UE = UE;
  c->msg.writeBlockSize = writeBlockSize;
  c->msg.absolute_deadline_us = absolute_deadline_us;
  c->msg.ul_actors = ul_actors;
  c->msg.tx = &c->tx;
  // the next slot is scheduled once the MAC scheduling of this one is done
  c->msg.next_barrier = &UE->process_slot_tx_data_barriers[next_idx];

  notifiedFIFO_elt_t *pusch = newNotifiedFIFO_elt(sizeof(nr_rxtx_thread_data_t), 0, 0, pusch_job);
  nr_rxtx_thread_data_t *p = NotifiedFifoData(pusch);
  p->proc = *proc;
  p->UE = UE;
  p->writeBlockSize = 0;
  p->absolute_deadline_us = 0;
  p->ul_actors = ul_actors;
  p->tx = &c->tx; // the control job runs after the PUSCH data job, and frees it
  p->next_barrier = &UE->process_slot_tx_barriers[idx];

  dynamic_barrier_update(&UE->process_slot_tx_barriers[idx], wait_for_dlsch + 1, start_process_slot_tx, control);
  dynamic_barrier_update(&UE->process_slot_tx_data_barriers[idx], wait_for_prev_slot ? 1 : 0, start_process_slot_tx, pusch);
}

void nr_ue_reset_tx_barriers(PHY_VARS_NR_UE *UE)
{
  for (int i = 0; i < NUM_PROCESS_SLOT_TX_BARRIERS; i++) {
    dynamic_barrier_reset(&UE->process_slot_tx_barriers[i]);
    dynamic_barrier_reset(&UE->process_slot_tx_data_barriers[i]);
  }
}

static void flush_ue_jobs(PHY_VARS_NR_UE *UE, Actor_t *ul_actors)
{
  job_runner_wait_idle(&UE->dl_jobs);

  // Main-thread admission has stopped. A TX predecessor can still enqueue its
  // successor behind an actor's flush sentinel, so drain the finite admitted
  // chain until an entire sweep completes without another TX job returning.
  uint64_t completed;
  do {
    completed = __atomic_load_n(&UE->tx_jobs_completed, __ATOMIC_ACQUIRE);
    for (int i = 0; i < get_nrUE_params()->num_ul_actors; i++)
      flush_actor(&ul_actors[i]);
  } while (completed != __atomic_load_n(&UE->tx_jobs_completed, __ATOMIC_ACQUIRE));
}

static uint64_t get_carrier_frequency(const int N_RB, const int mu, const uint32_t pointA_freq_khz)
{
  const uint64_t bw = (NR_NB_SC_PER_RB * N_RB) * MU_SCS(mu);
  const uint64_t carrier_freq = (pointA_freq_khz + bw / 2) * 1000;
  return carrier_freq;
}

static int handle_sync_req_from_mac(PHY_VARS_NR_UE *UE, Actor_t *ul_actors)
{
  NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  // Start synchronization with a target gNB
  if (UE->synch_request.received_synch_request == 1) {
    // Finish old-cell jobs before changing their radio configuration or HARQ state.
    flush_ue_jobs(UE, ul_actors);
    nr_ue_prach_reset(UE->prach_vars[0]);

    // if upper layers signal BW scan we do as instructed by command line parameter
    // if upper layers disable BW scan we set it to false
    if (UE->synch_request.synch_req.ssb_bw_scan)
      UE->UE_scan_carrier = get_nrUE_params()->UE_scan_carrier;
    else
      UE->UE_scan_carrier = false;
    UE->target_Nid_cell = UE->synch_request.synch_req.target_Nid_cell;

    const fapi_nr_config_request_t *config = &UE->nrUE_config;
    const fapi_nr_ue_carrier_config_t *cfg = &config->carrier_config;
    if (cfg->dl_frequency != 0) {
      uint64_t dl_CarrierFreq = get_carrier_frequency(fp->N_RB_DL, fp->numerology_index, cfg->dl_frequency);
      uint64_t ul_CarrierFreq = get_carrier_frequency(fp->N_RB_UL, fp->numerology_index, cfg->uplink_frequency);
      if (dl_CarrierFreq != fp->dl_CarrierFreq || ul_CarrierFreq != fp->ul_CarrierFreq) {
        LOG_I(NR_PHY,
              "[UE %d] SYNC REQ: RF frequency change: dl %lu->%lu Hz, ul %lu->%lu Hz (from dl_frequency=%u kHz, "
              "target_Nid_cell=%d)\n",
              UE->Mod_id,
              fp->dl_CarrierFreq,
              dl_CarrierFreq,
              fp->ul_CarrierFreq,
              ul_CarrierFreq,
              cfg->dl_frequency,
              UE->target_Nid_cell);
        nrue_ru_set_freq(UE, ul_CarrierFreq, dl_CarrierFreq, 0);
        fp->dl_CarrierFreq = dl_CarrierFreq;
        fp->ul_CarrierFreq = ul_CarrierFreq;
        init_symbol_rotation(fp);
      }

      int ssb_start_subcarrier = nr_get_ssb_start_sc(fp->numerology_index,
                                                     config->ssb_table.ssb_offset_point_a,
                                                     config->ssb_table.ssb_subcarrier_offset,
                                                     fp->freq_range);
      // SSB location can change during for ex: handover on the target cell
      if (ssb_start_subcarrier != fp->ssb_start_subcarrier) {
        fp->ssb_start_subcarrier = ssb_start_subcarrier;
        LOG_I(NR_PHY, "SYNC REQ: SSB location changed:%d\n", fp->ssb_start_subcarrier);
      }
    }

    // Apply Doppler based on NTN-Config for target cell
    if (UE->nrUE_config.ntn_config.is_targetcell)
      apply_ntn_timing_advance_and_doppler(UE, fp, -1);
    // Apply NTN DL Doppler as initial FO
    UE->initial_fo = UE->dl_Doppler_shift;

    clean_UE_harq(UE);
    UE->is_synchronized = 0;
    UE->synch_request.received_synch_request = 0;
    return 0;
  }
  return 1;
}

/** @brief Process what RRC thread sent to MAC */
void nr_ue_dequeue_rrc_to_mac_msgs(PHY_VARS_NR_UE *UE)
{
  do {
    notifiedFIFO_elt_t *elt = pollNotifiedFIFO(&get_mac_inst(UE->Mod_id)->input_nf);
    if (!elt) {
      break;
    }
    process_msg_rcc_to_mac(NotifiedFifoData(elt), UE->Mod_id);
    delNotifiedFIFO_elt(elt);
  } while (true);
}

static bool is_dl_rx_slot(const UE_nr_rxtx_proc_t *proc)
{
  return SLOT_HAS_DL(proc->rx_slot_type);
}

/* Run before the slot samples are read: get the RX slot configuration from MAC */
void UE_dl_slot_indication(PHY_VARS_NR_UE *UE, const UE_nr_rxtx_proc_t *proc, nr_phy_data_t *phy_data)
{
  nr_ue_dequeue_rrc_to_mac_msgs(UE);

  if (UE->if_inst)
    UE->if_inst->slot_indication(UE->Mod_id, false);

  if (is_dl_rx_slot(proc) && UE->if_inst != NULL && UE->if_inst->dl_indication != NULL) {
    nr_downlink_indication_t dl_indication = (nr_downlink_indication_t){
        .gNB_index = proc->gNB_id,
        .module_id = UE->Mod_id,
        .cc_id = UE->CC_id,
        .hfn = proc->hfn_rx,
        .frame = proc->frame_rx,
        .slot = proc->nr_slot_rx,
        .phy_data = phy_data,
    };
    UE->if_inst->dl_indication(&dl_indication);
  }
}

/* The RX slot can be read in two blocks. Not in sidelink, that reads with its own frame parameters, nor with the IQ
   recorder and player, that replay the reads block by block */
static bool split_rx_read(const PHY_VARS_NR_UE *UE)
{
  return UE->sl_mode != SL_MODE2_SUPPORTED && !IS_SOFTMODEM_IQPLAYER && !IS_SOFTMODEM_IQRECORDER;
}

/* Number of samples of the RX read block (which starts at symbol 1) to receive before PDCCH can be decoded */
static int get_pdcch_readBlockSize(const PHY_VARS_NR_UE *UE, const UE_nr_rxtx_proc_t *proc, const nr_phy_data_t *phy_data)
{
  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  if (!split_rx_read(UE) || !is_dl_rx_slot(proc) || phy_data->phy_pdcch_config.nb_search_space == 0)
    return 0;
  int first_symb, last_symb;
  set_first_last_pdcch_symb(&phy_data->phy_pdcch_config, fp->symbols_per_slot, &first_symb, &last_symb);
  // symbol 0 was read with the previous slot
  if (last_symb == 0)
    return 0;
  return get_samples_symbol_duration(fp, proc->nr_slot_rx, 1, last_symb);
}

/* Run once the PDCCH symbols are received, before the rest of the slot */
void UE_pdcch_preprocessing(PHY_VARS_NR_UE *UE, const UE_nr_rxtx_proc_t *proc, int *tx_wait_for_dlsch, nr_phy_data_t *phy_data)
{
  if (!is_dl_rx_slot(proc))
    return;
  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  nr_ue_dlsch_init(phy_data->dlsch, NR_MAX_NB_LAYERS > 4 ? 2 : 1, UE->max_ldpc_iterations);
  pdcch_processing(UE, proc, phy_data, 0);
  if (phy_data->dlsch[0].active
      && (phy_data->dlsch[0].rnti_type == TYPE_C_RNTI_ || phy_data->dlsch[0].rnti_type == TYPE_RA_RNTI_)) {
    // indicate to tx thread to wait for DLSCH decoding
    if (phy_data->dlsch_config.k1_feedback) { // if feedback is 0 there is no HARQ associated with this DLSCH
      const int ack_nack_slot = (proc->nr_slot_rx + phy_data->dlsch_config.k1_feedback) % fp->slots_per_frame;
      tx_wait_for_dlsch[ack_nack_slot]++;
    }
  }
}

int UE_dl_preprocessing(PHY_VARS_NR_UE *UE,
                        const UE_nr_rxtx_proc_t *proc,
                        int *tx_wait_for_dlsch,
                        nr_phy_data_t *phy_data,
                        bool *stats_printed,
                        bool *sl_stats_printed)
{
  TracyCZone(ctx, true);
  int sampleShift = INT_MAX;
  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  if (UE->sl_mode == SL_MODE2_SUPPORTED)
    fp = &UE->SL_UE_PHY_PARAMS.sl_frame_params;

  const bool dl_slot = is_dl_rx_slot(proc);
  if (dl_slot)
    sampleShift = pbch_processing(UE, proc);
  if (fp->frame_type == FDD || !dl_slot) {
    // good time to print statistics, we don't have to spend time  to decode DCI
    if (proc->frame_rx % 128 == 0) {
      if (*stats_printed == false) {
        print_ue_mac_stats(UE->Mod_id, proc->frame_rx, proc->nr_slot_rx);
        *stats_printed = true;
      }
    } else {
      *stats_printed = false;
    }
  }

  if (UE->sl_mode == SL_MODE2_SUPPORTED) {
    if (proc->rx_slot_type == NR_SIDELINK_SLOT) {
      phy_data->sl_rx_action = 0;
      nr_sl_print_phy_stats(UE, proc->frame_rx, proc->nr_slot_rx, sl_stats_printed);
      if (UE->if_inst != NULL && UE->if_inst->sl_indication != NULL) {
        nr_sidelink_indication_t sl_indication = {.module_id = UE->Mod_id,
                                                  .hfn_rx = proc->hfn_rx,
                                                  .frame_rx = proc->frame_rx,
                                                  .slot_rx = proc->nr_slot_rx,
                                                  .hfn_tx = proc->hfn_tx,
                                                  .frame_tx = proc->frame_tx,
                                                  .slot_tx = proc->nr_slot_tx,
                                                  .slot_type = SIDELINK_SLOT_TYPE_RX,
                                                  .phy_data = phy_data};
        UE->if_inst->sl_indication(&sl_indication);
      }

      if (phy_data->sl_rx_action) {

        AssertFatal((phy_data->sl_rx_action >= SL_NR_CONFIG_TYPE_RX_PSBCH &&
                     phy_data->sl_rx_action < SL_NR_CONFIG_TYPE_RX_MAXIMUM), "Incorrect SL RX Action Scheduled\n");

        start_meas(&UE->SL_UE_PHY_PARAMS.phy_proc_sl_rx);
        sampleShift = psbch_processing(UE, proc, phy_data);
        psfch_processing(UE, proc, phy_data);
        pscch_processing(UE, proc, phy_data);

        /* A decoded SCI-1A replaces the action with the PSSCH reception it
         * grants, so the feedback timing is only known once PSCCH is done. */
        if (phy_data->sl_rx_action == SL_NR_CONFIG_TYPE_RX_PSSCH_SCI) {
          // as for the DLSCH, indicate to the tx thread to wait for the decoding
          // of this PSSCH before it answers with PSFCH
          const int feedback_slot = nr_sl_psfch_feedback_abs_slot(phy_data, proc, fp->slots_per_frame);
          if (feedback_slot >= 0)
            tx_wait_for_dlsch[feedback_slot % fp->slots_per_frame]++;
        }
        stop_meas(&UE->SL_UE_PHY_PARAMS.phy_proc_sl_rx);
      }
    }
  }

  TracyCZoneEnd(ctx);
  return sampleShift;
}

static void UE_dl_processing(job_t *job)
{
  TracyCZone(ctx, true);
  nr_rxtx_thread_data_t *rxtxD = (nr_rxtx_thread_data_t *)job;
  UE_nr_rxtx_proc_t *proc = &rxtxD->proc;
  PHY_VARS_NR_UE    *UE   = rxtxD->UE;
  nr_phy_data_t *phy_data = &rxtxD->phy_data;

  if (UE->sl_mode == SL_MODE2_SUPPORTED)
    pssch_processing(UE, proc, phy_data, job);
  else
    pdsch_processing(UE, proc, phy_data, job);

  TracyCZoneEnd(ctx);
}

static void UE_dl_release(job_t *job)
{
  free(job);
}

nr_rxtx_thread_data_t *nr_ue_new_dl_slot(void)
{
  _Static_assert(offsetof(nr_rxtx_thread_data_t, dl_job) == 0, "dl_job must be the first field");
  nr_rxtx_thread_data_t *msg = malloc16(sizeof(*msg));
  AssertFatal(msg != NULL, "out of memory\n");
  msg->dl_job = (job_t){.run = UE_dl_processing, .release = UE_dl_release};
  return msg;
}

void nr_ue_submit_dl_slot(PHY_VARS_NR_UE *UE, nr_rxtx_thread_data_t *msg)
{
  if (job_runner_submit(&UE->dl_jobs, &msg->dl_job))
    return;
  LOG_W(NR_PHY,
        "[UE %d] %d.%d DL slot dropped, processing is too late (%lu dropped)\n",
        UE->Mod_id,
        msg->proc.frame_rx,
        msg->proc.nr_slot_rx,
        UE->dl_jobs.num_refused);
  if (UE->sl_mode == SL_MODE2_SUPPORTED)
    pssch_drop(UE, &msg->proc, &msg->phy_data);
  else
    pdsch_drop(UE, &msg->proc, &msg->phy_data);
  UE_dl_release(&msg->dl_job);
}

void dummyWrite(PHY_VARS_NR_UE *UE, openair0_timestamp_t timestamp, int writeBlockSize)
{
  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  if (UE->sl_mode == SL_MODE2_SUPPORTED)
    fp = &UE->SL_UE_PHY_PARAMS.sl_frame_params;

  // no samples: silence
  int tmp = nrue_ru_write_reorder(UE, timestamp, NULL, writeBlockSize, fp->nb_antennas_tx, 4);
  AssertFatal(writeBlockSize == tmp, "write to reorder function failed %d", tmp);
}

static int compute_sync_size(PHY_VARS_NR_UE *UE)
{
  int sz = 0;
  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  // two frames for initial sync
  int num_frames = 2;
  // In Sidelink worst case SL-SSB can be sent once in 16 frames
  if (UE->sl_mode == SL_MODE2_SUPPORTED) {
    fp = &UE->SL_UE_PHY_PARAMS.sl_frame_params;
    num_frames = SL_NR_PSBCH_REPETITION_IN_FRAMES;
  }
  for (int slot_rx = 0; slot_rx < fp->slots_per_subframe; slot_rx++)
    sz += get_samples_per_slot(slot_rx, fp);
  sz *= num_frames * NR_NUMBER_OF_SUBFRAMES_PER_FRAME;
  return sz;
}

static void readFrame(PHY_VARS_NR_UE *UE, openair0_timestamp_t *timestamp, int duration_rx_to_tx, int sz, c16_t **result)
{
  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  c16_t *rxp[fp->nb_antennas_rx];
  if (!result) {
    int sz = 0;
    for (int slot = 0; slot < fp->slots_per_subframe; slot++)
      sz = max(sz, get_samples_per_slot(slot, fp));
    rxp[0] = malloc16(sz * sizeof(**rxp));
    for (int i = 1; i < fp->nb_antennas_rx; i++)
      rxp[i] = rxp[0];
  } else {
    for (int i = 0; i < fp->nb_antennas_rx; i++)
      rxp[i] = result[i];
  }

  for (int remain = sz; remain > 0;) {
    for (int slot_rx = 0; slot_rx < fp->slots_per_subframe; slot_rx++) {
      int readBlockSize = min(get_samples_per_slot(slot_rx, fp), sz);
      int tmp = nrue_ru_read(UE, timestamp, (void **)rxp, readBlockSize, fp->nb_antennas_rx);
      AssertFatal(readBlockSize == tmp, "read rf board failed %d", tmp);
      UEscopeCopy(UE, ueTimeDomainSamplesBeforeSync, rxp[0], sizeof(c16_t), 1, readBlockSize, 0);
      if (result)
        for (int i = 0; i < fp->nb_antennas_rx; i++)
          rxp[i] += readBlockSize;
      remain -= readBlockSize;
      if (IS_SOFTMODEM_RFSIM) {
        int slot_tx = (slot_rx + duration_rx_to_tx) % fp->slots_per_frame;
        int writeBlockSize = get_samples_per_slot(slot_tx, fp);
        int ta = UE->timing_advance + UE->timing_advance_ntn;
        const openair0_timestamp_t writeTimestamp =
            *timestamp + get_samples_slot_duration(fp, slot_rx, duration_rx_to_tx) - UE->N_TA_offset - ta;
        dummyWrite(UE, writeTimestamp, writeBlockSize);
      }
    }
  }
  if (!result)
    free(rxp[0]);
}

static int sync_frame_start(int next_frame, int samples_per_frame, int *rx_offset)
{
  // Sometimes offset is negative meaning we need to skip ahead to next frame
  if (*rx_offset < 0) {
    *rx_offset += samples_per_frame;
    next_frame++;
  }
  return (next_frame) % MAX_FRAME_NUMBER;
}

static void syncInFrame(PHY_VARS_NR_UE *UE, openair0_timestamp_t *timestamp, int duration_rx_to_tx, openair0_timestamp_t rx_offset)
{
  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  if (UE->sl_mode == SL_MODE2_SUPPORTED)
    fp = &UE->SL_UE_PHY_PARAMS.sl_frame_params;

  LOG_I(PHY, "Resynchronizing RX by %ld samples\n", rx_offset);

  int size = rx_offset;
  while (size > 0) {
    // Set a maximum transfer size. As we usually read/write single slots, we use the size of slot 0 as maximum here.
    const int unitTransfer = min(get_samples_per_slot(0, fp), size);
    const int res = nrue_ru_read(UE, timestamp, (void **)UE->common_vars.rxdata, unitTransfer, fp->nb_antennas_rx);
    DevAssert(unitTransfer == res);
    if (IS_SOFTMODEM_RFSIM) {
      int ta = UE->timing_advance + UE->timing_advance_ntn;
      const openair0_timestamp_t writeTimestamp =
          *timestamp + get_samples_slot_duration(fp, 0, duration_rx_to_tx) - UE->N_TA_offset - ta;
      dummyWrite(UE, writeTimestamp, unitTransfer);
    }
    size -= unitTransfer;
  }
}

// Keeps RRC timers (T310/T311/T304/...) advancing while out of sync: one RRC tick per frame read from the radio.
static void out_of_sync_rrc_timer_tick(PHY_VARS_NR_UE *UE, int num_frames, int *frame, int *hfn)
{
  for (int i = 0; i < num_frames; i++) {
    nr_ue_rrc_timer_trigger(UE->Mod_id, *hfn, *frame, 0);
    *frame = (*frame + 1) % MAX_FRAME_NUMBER;
    if (*frame == 0)
      (*hfn)++;
  }
}

static inline int get_firstSymSamp(uint16_t slot, const NR_DL_FRAME_PARMS *fp)
{
  return get_samples_symbol_duration(fp, slot, 0, 1);
}

static inline int get_readBlockSize(uint16_t slot, const NR_DL_FRAME_PARMS *fp)
{
  int rem_samples = get_samples_per_slot(slot, fp) - get_firstSymSamp(slot, fp);
  int next_slot_first_symbol = 0;
  if (slot < (fp->slots_per_frame-1))
    next_slot_first_symbol = get_firstSymSamp(slot+1, fp);
  return rem_samples + next_slot_first_symbol;
}

void trs_freq_correction(PHY_VARS_NR_UE *ue, const UE_nr_rxtx_proc_t *proc, int cfo)
{
  if (abs(cfo) > TRS_CFO_THRESH)
    LOG_I(PHY, "CFO estimated (%d) from TRS exceeded threshold (%d)\n", cfo, TRS_CFO_THRESH);
  const uint64_t frame = (uint64_t)proc->hfn_rx * MAX_FRAME_NUMBER + proc->frame_rx;
  const int correction = nr_trs_cfo_filter(&ue->trs_cfo_filter, frame, cfo);
  if (correction == 0)
    return;
  // FD-UE: the Low-PHY owns the radio (shared by every instance); no retuning.
  if (ue->fd_ifdevice) {
    LOG_W(PHY, "CFO %d Hz confirmed by TRS, not corrected in FD-UE mode\n", correction);
    return;
  }
  LOG_A(PHY, "CFO %d Hz confirmed by %d TRS estimates. Adjusting radio CF\n", correction, TRS_CFO_CONFIRM);
  ue->freq_offset += correction;
  // Retune relative to the current frequency, as the sync does
  uint64_t dl_carrier, ul_carrier;
  nrue_ru_get_freq(ue, &ul_carrier, &dl_carrier, 0);
  nrue_ru_set_freq(ue, ul_carrier, dl_carrier, correction);
}

/* Parse --actor-affinity into cores[]. Returns number of cores. Empty/NULL -> 0. */
static int parse_actor_affinity(const char *params, int *cores, int max_cores)
{
  if (params == NULL || params[0] == '\0')
    return 0;

  char *cpy = strdup(params);
  AssertFatal(cpy != NULL, "Memory exhausted\n");
  int n = 0;
  char *saveptr = NULL;
  for (char *tok = strtok_r(cpy, ",", &saveptr); tok != NULL; tok = strtok_r(NULL, ",", &saveptr)) {
    AssertFatal(n < max_cores, "actor-affinity has more than %d entries\n", max_cores);
    cores[n++] = atoi(tok);
  }
  free(cpy);
  return n;
}

/* Assign one core from the shared pool to each UL actor.
 * If a spare remains, pin SYNC too (sync_actor may be NULL: none). Leave everyone at
 * -1 when actor-affinity is unset. The actors live as long as the thread owning them. */
void init_ue_actors(Actor_t *sync_actor, Actor_t *ul_actors)
{
  const nrUE_params_t *p = get_nrUE_params();
  const int need = p->num_ul_actors;
  int cores[64] = {0};
  const int have = parse_actor_affinity(p->actor_affinity, cores, sizeof(cores) / sizeof(cores[0]));
  AssertFatal(have == 0 || have >= need, "actor-affinity has %d entries but needs at least num-ul-actors (%d)\n", have, need);

  int idx = 0;
  const int sync_core = (have > need) ? cores[need] : -1;
  if (sync_actor)
    init_actor(sync_actor, "SYNC_", sync_core);

  for (int i = 0; i < p->num_ul_actors; i++) {
    const int core = (have > 0) ? cores[idx++] : -1;
    init_actor(&ul_actors[i], "UL_", core);
  }
  if (have > 0)
    LOG_I(PHY,
          "Pinned actors from actor-affinity=%s (UL %d, SYNC %d)%s\n",
          p->actor_affinity,
          p->num_ul_actors,
          sync_core,
          have > need + 1 ? " (extra cores unused)" : "");
}

/* Start the TX processing of the slot. It runs in parallel with RX slot processing: rx_to_tx is the limit to get the UL
   data to encode from a RX slot */
static void ue_thread_schedule_tx_slot(PHY_VARS_NR_UE *UE,
                                       const UE_nr_rxtx_proc_t *proc_tx,
                                       int writeBlockSize,
                                       uint64_t absolute_deadline_us,
                                       Actor_t *ul_actors,
                                       int nb_slot_frame,
                                       uint64_t next_slot_and_frame,
                                       int tx_wait_for_dlsch[NR_MAX_SLOTS_PER_FRAME],
                                       enum stream_status_e *stream_status)
{
  const int slot = proc_tx->nr_slot_tx;
  const uint64_t slot_and_frame = slot + proc_tx->frame_tx * nb_slot_frame;
  nr_ue_schedule_tx_slot(UE,
                         proc_tx,
                         writeBlockSize,
                         absolute_deadline_us,
                         ul_actors,
                         slot_and_frame,
                         next_slot_and_frame,
                         tx_wait_for_dlsch[slot],
                         *stream_status == STREAM_STATUS_SYNCED,
                         process_slot_tx_pusch_job,
                         process_slot_tx_job);
  *stream_status = STREAM_STATUS_SYNCED;
  tx_wait_for_dlsch[slot] = 0;
}

void *UE_thread(void *arg)
{
  //this thread should be over the processing thread to keep in real time
  PHY_VARS_NR_UE *UE = (PHY_VARS_NR_UE *)arg;
  const NR_DL_FRAME_PARMS *fp = &UE->frame_parms;
  //  int tx_enabled = 0;
  enum stream_status_e stream_status = STREAM_STATUS_UNSYNC;
  fapi_nr_config_request_t *cfg = &UE->nrUE_config;
  sl_nr_phy_config_request_t *sl_cfg = NULL;
  if (UE->sl_mode == SL_MODE2_SUPPORTED) {
    fp = &UE->SL_UE_PHY_PARAMS.sl_frame_params;
    sl_cfg = &UE->SL_UE_PHY_PARAMS.sl_config;
  }

  UE->is_synchronized = 0;
  InitSinLUT();

  notifiedFIFO_t nf;
  initNotifiedFIFO(&nf);

  notifiedFIFO_t freeBlocks;
  initNotifiedFIFO_nothreadSafe(&freeBlocks);

  const int num_ul_actors = get_nrUE_params()->num_ul_actors;
  Actor_t sync_actor;
  // zero-length VLAs are undefined (C11 6.7.6.2), hence the size-1 floor
  Actor_t ul_actors[num_ul_actors > 0 ? num_ul_actors : 1];
  __atomic_store_n(&UE->tx_jobs_completed, 0, __ATOMIC_RELAXED);
  init_ue_actors(&sync_actor, ul_actors);
  nr_ue_dl_jobs_init(UE, get_nrUE_params()->num_dl_actors > 0 ? &get_nrUE_params()->Tpool : NULL);

  const double ntn_init_time_drift = get_nrUE_params()->ntn_init_time_drift;
  if (get_nrUE_params()->time_sync_I)
    // ntn_init_time_drift is in µs/s, max_pos_acc * time_sync_I is in samples/frame
    UE->max_pos_acc = ntn_init_time_drift * 1e-6 * fp->samples_per_frame / get_nrUE_params()->time_sync_I;
  else
    UE->max_pos_acc = 0;

  bool ntn_targetcell = false;
  int ntn_koffset = 0;
  int duration_rx_to_tx = get_nrUE_params()->ue_capability_rx2tx;
  int timing_advance = UE->timing_advance + UE->timing_advance_ntn;
  UE->N_TA_offset = determine_N_TA_offset(UE);
  NR_UE_MAC_INST_t *mac = get_mac_inst(UE->Mod_id);

  bool syncRunning = false;
  const int nb_slot_frame = fp->slots_per_frame;
  int absolute_slot = 0, decoded_frame_rx = MAX_FRAME_NUMBER - 1, skipped_frames = 0;
  int tx_wait_for_dlsch[NR_MAX_SLOTS_PER_FRAME];
  // out-of-sync RRC timer tick frame/hfn (see out_of_sync_rrc_timer_tick())
  int out_of_sync_rrc_tick_frame = 0, out_of_sync_rrc_tick_hfn = 0;
  bool out_of_sync_rrc_tick_seeded = false;
  // --ue-start-spacing: UE instance i starts its first cell search after i times this duration, in received samples
  int start_frames_left = UE->Mod_id * get_nrUE_params()->ue_start_spacing_ms / 10;

  for(int i = 0; i < NUM_PROCESS_SLOT_TX_BARRIERS; i++) {
    dynamic_barrier_init(&UE->process_slot_tx_data_barriers[i]);
    dynamic_barrier_init(&UE->process_slot_tx_barriers[i]);
  }
  double shiftForNextFrame = 0.0;
  double timing_remainder = 0.0;
  int intialSyncOffset = 0;
  openair0_timestamp_t sync_timestamp;
  bool stats_printed = false;
  bool sl_stats_printed = false;

  if (get_softmodem_params()->sync_ref && UE->sl_mode == SL_MODE2_SUPPORTED) {
    UE->is_synchronized = 1;
  } else {
    //warm up the RF board
    openair0_timestamp_t tmp;
    for (int i = 0; i < 50; i++)
      readFrame(UE, &tmp, duration_rx_to_tx, compute_sync_size(UE), NULL);
  }

  c16_t *sync_buf[fp->nb_antennas_rx];
  memset(sync_buf, 0, sizeof(sync_buf)); // mandatory for CI compile options

  while (!oai_exit) {
    if (syncRunning) {
      notifiedFIFO_elt_t *res = pollNotifiedFIFO(&nf);

      if (res) {
        syncRunning = false;
        for (int i = 0; i < fp->nb_antennas_rx; i++)
          free(sync_buf[i]);
        if (UE->is_synchronized) {
          UE->synch_request.received_synch_request = 0;
          out_of_sync_rrc_tick_seeded = false;
          if (UE->sl_mode == SL_MODE2_SUPPORTED)
            decoded_frame_rx = UE->SL_UE_PHY_PARAMS.sync_params.DFN;
          else {
            // Wait for RRC to send the decoded MIB with the frame number. Messages
            // RRC queued during the search come first: process them in order.
            bool mib_received = false;
            while (!mib_received) {
              notifiedFIFO_elt_t *elt = pullNotifiedFIFO(&mac->input_nf);
              AssertFatal(elt != NULL, "fifo error while waiting for MIB");
              nr_mac_rrc_message_t *msg = NotifiedFifoData(elt);
              mib_received = msg->payload_type == NR_MAC_RRC_CONFIG_MIB;
              process_msg_rcc_to_mac(msg, UE->Mod_id);
              delNotifiedFIFO_elt(elt);
            }
            decoded_frame_rx = mac->mib_frame;
          }
          int decoded_frame_offset = 0;
          if (UE->sl_mode == SL_MODE2_SUPPORTED) {
            const int samples_per_frame = UE->SL_UE_PHY_PARAMS.sl_frame_params.samples_per_frame;
            const int ssb_offset = UE->SL_UE_PHY_PARAMS.sync_params.ssb_offset;
            decoded_frame_offset = ssb_offset / samples_per_frame;
            AssertFatal(decoded_frame_offset >= 0 && decoded_frame_offset < SL_NR_PSBCH_REPETITION_IN_FRAMES,
                        "Invalid sidelink synchronization frame offset %d (SSB sample offset %d)\n",
                        decoded_frame_offset,
                        ssb_offset);
          }
          LOG_A(PHY,
                "UE synchronized! decoded_frame_rx=%d skipped_frames=%d decoded_frame_offset=%d\n",
                decoded_frame_rx,
                skipped_frames,
                decoded_frame_offset);
          // shift the frame index with all the frames we trashed meanwhile we perform the synch search
          syncData_t *syncMsg = (syncData_t *)NotifiedFifoData(res);
          decoded_frame_rx = sync_frame_start(decoded_frame_rx + skipped_frames - decoded_frame_offset,
                                              fp->samples_per_frame,
                                              &syncMsg->rx_offset);
          intialSyncOffset = syncMsg->rx_offset;
        }
        delNotifiedFIFO_elt(res);
        stream_status = STREAM_STATUS_UNSYNC;
      } else {
        if (IS_SOFTMODEM_IQPLAYER || IS_SOFTMODEM_IQRECORDER) {
          /* For IQ recorder-player we force synchronization to happen in a fixed duration so that
             the replay runs in sync with recorded samples.
          */
          openair0_config_t *cfg0 = &openair0_cfg_g[UE->rf_map.card];
          const unsigned int sync_in_frames = cfg0->recplay_conf->u_f_sync;
          while (skipped_frames != sync_in_frames) {
            readFrame(UE, &sync_timestamp, duration_rx_to_tx, compute_sync_size(UE), NULL);
            skipped_frames += 2;
            out_of_sync_rrc_timer_tick(UE, 2, &out_of_sync_rrc_tick_frame, &out_of_sync_rrc_tick_hfn);
          }
        } else {
          readFrame(UE, &sync_timestamp, duration_rx_to_tx, compute_sync_size(UE), NULL);
          const int num_frames_read = (UE->sl_mode == SL_MODE2_SUPPORTED) ? SL_NR_PSBCH_REPETITION_IN_FRAMES : 2;
          skipped_frames += num_frames_read;
          out_of_sync_rrc_timer_tick(UE, num_frames_read, &out_of_sync_rrc_tick_frame, &out_of_sync_rrc_tick_hfn);
        }
        continue;
      }
    }

    AssertFatal(!syncRunning, "At this point synchronization can't be running\n");

    if (!UE->is_synchronized)
      nr_ue_dequeue_rrc_to_mac_msgs(UE);
    /* check if MAC has sent sync request */
    if (handle_sync_req_from_mac(UE, ul_actors) == 0)
      continue;

    if (!UE->is_synchronized && start_frames_left > 0) {
      readFrame(UE, &sync_timestamp, duration_rx_to_tx, compute_sync_size(UE), NULL);
      start_frames_left -= 2;
      continue;
    }

    if (!UE->is_synchronized) {
      // seed the out-of-sync tick once from the last known synchronized frame/hfn:
      // absolute_slot doesn't advance while out of sync, so failed sync attempts must not re-seed
      if (!out_of_sync_rrc_tick_seeded) {
        out_of_sync_rrc_tick_frame = (absolute_slot / nb_slot_frame) % MAX_FRAME_NUMBER;
        out_of_sync_rrc_tick_hfn = (absolute_slot / nb_slot_frame) / MAX_FRAME_NUMBER;
        out_of_sync_rrc_tick_seeded = true;
      }
      int sz = compute_sync_size(UE);
      for (int i = 0; i < fp->nb_antennas_rx; i++)
        sync_buf[i] = malloc(sz * sizeof(**sync_buf));
      readFrame(UE, &sync_timestamp, duration_rx_to_tx, sz, sync_buf);
      notifiedFIFO_elt_t *Msg = newNotifiedFIFO_elt(sizeof(syncData_t), 0, &nf, UE_synch);
      syncData_t *syncMsg = (syncData_t *)NotifiedFifoData(Msg);
      *syncMsg = (syncData_t){.input = sync_buf, .input_sz = sz};
      if (UE->UE_scan_carrier) {
        // Get list of GSCN in this band for UE's bandwidth and center frequency.
        LOG_W(PHY, "UE set to scan all GSCN in current bandwidth\n");
        syncMsg->numGscn =
            get_scan_ssb_first_sc(fp->dl_CarrierFreq, fp->N_RB_DL, nrue_get_band(UE), fp->numerology_index, syncMsg->gscnInfo);
      } else {
        LOG_W(PHY, "SSB position provided\n");
        syncMsg->gscnInfo[0] = (nr_gscn_info_t){.ssbFirstSC = fp->ssb_start_subcarrier};
        syncMsg->numGscn = 1;
      }
      syncMsg->UE = UE;
      memset(&syncMsg->proc, 0, sizeof(syncMsg->proc));
      pushNotifiedFIFO(&sync_actor.fifo, Msg);
      skipped_frames = UE->sl_mode == SL_MODE2_SUPPORTED ? SL_NR_PSBCH_REPETITION_IN_FRAMES : 2; // the capture for decoding
      out_of_sync_rrc_timer_tick(UE, skipped_frames, &out_of_sync_rrc_tick_frame, &out_of_sync_rrc_tick_hfn);
      syncRunning = true;
      continue;
    }

    if (stream_status == STREAM_STATUS_UNSYNC) {
      stream_status = STREAM_STATUS_SYNCING;
      /* The time drift during the frames of the initial sync is compensated now, in the jump to the frame start. Left to
         the end of the first frame, the first SSB was received with the whole drift: beyond the cyclic prefix it could
         still be decoded, with a timing estimate that is wrong and that replaced this compensation */
      const double time_sync_I = get_nrUE_params()->time_sync_I;
      const int sync_drift = -round(skipped_frames * UE->max_pos_acc * time_sync_I);
      int sync_offset = intialSyncOffset - sync_drift;
      if (sync_offset < 0) {
        sync_offset += fp->samples_per_frame;
        decoded_frame_rx = (decoded_frame_rx + 1) % MAX_FRAME_NUMBER;
      }
      syncInFrame(UE, &sync_timestamp, duration_rx_to_tx, sync_offset);
      nrue_ru_write_reorder_clear_context(UE);
      shiftForNextFrame = -(UE->max_pos_acc * time_sync_I);
      timing_remainder = 0.0;
      LOG_I(PHY,
            "max_pos_acc = %d, drift during the initial sync %d samples (%d frames)\n",
            UE->max_pos_acc,
            sync_drift,
            skipped_frames);
      // read in first symbol
      int ret = nrue_ru_read(UE,
                             &sync_timestamp,
                             (void **)UE->common_vars.rxdata,
                             fp->ofdm_symbol_size + fp->nb_prefix_samples0,
                             fp->nb_antennas_rx);
      AssertFatal(fp->ofdm_symbol_size + fp->nb_prefix_samples0 == ret, "read rf board failed %d", ret);
      // we have the decoded frame index in the return of the synch process
      // and we shifted above to the first slot of next frame
      const int prev_frame_rx = (absolute_slot / nb_slot_frame) % MAX_FRAME_NUMBER;
      const int prev_hfn_rx = (absolute_slot / nb_slot_frame) / MAX_FRAME_NUMBER;
      int decoded_hfn_rx = prev_hfn_rx;
      if (decoded_frame_rx <= prev_frame_rx)
        decoded_hfn_rx++;
      // we do ++ first in the regular processing, so it will be begin of frame;
      absolute_slot = (decoded_hfn_rx * MAX_FRAME_NUMBER + decoded_frame_rx) * nb_slot_frame - 1;
      if (UE->sl_mode == SL_MODE2_SUPPORTED) {
        // Set to the slot where the SL-SSB was decoded
        absolute_slot += UE->SL_UE_PHY_PARAMS.sync_params.slot_offset;
      }
      // With the correct frame and slot numbers, we can now fix the UL timing
      fix_ntn_epoch_hfn(UE, decoded_hfn_rx, decoded_frame_rx);
      if (UE->nrUE_config.ntn_config.params_changed) {
        apply_ntn_config(UE,
                         fp,
                         decoded_hfn_rx,
                         decoded_frame_rx,
                         0,
                         &duration_rx_to_tx,
                         &timing_advance,
                         &ntn_koffset,
                         &ntn_targetcell);
      } else {
        const int abs_subframe_tx = (absolute_slot + 1 + duration_rx_to_tx) / fp->slots_per_subframe;
        apply_ntn_timing_advance_and_doppler(UE, fp, abs_subframe_tx);
        ntn_targetcell = false;
      }
      UE->timing_advance = 0;
      // We have resynchronized, maybe after RF loss so we need to purge any existing context
      memset(tx_wait_for_dlsch, 0, sizeof(tx_wait_for_dlsch));
      nr_ue_reset_tx_barriers(UE);
      continue;
    }

    // start of normal case, the UE is in sync
    absolute_slot++;
    TracyCFrameMark;

    int slot_nr = absolute_slot % nb_slot_frame;
    nr_rxtx_thread_data_t curMsg = {0};
    curMsg.UE=UE;
    // update thread index for received subframe
    curMsg.proc.nr_slot_rx  = slot_nr;
    curMsg.proc.nr_slot_tx  = (absolute_slot + duration_rx_to_tx) % nb_slot_frame;
    curMsg.proc.frame_rx    = (absolute_slot / nb_slot_frame) % MAX_FRAME_NUMBER;
    curMsg.proc.frame_tx    = ((absolute_slot + duration_rx_to_tx) / nb_slot_frame) % MAX_FRAME_NUMBER;
    curMsg.proc.hfn_rx      = (absolute_slot / nb_slot_frame) / MAX_FRAME_NUMBER;
    curMsg.proc.hfn_tx      = ((absolute_slot + duration_rx_to_tx) / nb_slot_frame) / MAX_FRAME_NUMBER;
    if (UE->received_config_request) {
      if (UE->sl_mode == SL_MODE2_SUPPORTED) {
        NR_UE_MAC_INST_t *mac = get_mac_inst(UE->Mod_id);
        uint8_t pool_id = 0;

        // Temporarily setting this to this initial NON_NR_SIDELINK_SLOT slot type.
        // Later we should properly determine if the current slot is an NR_DOWNLINK_SLOT, NR_UPLINK_SLOT, or NR_MIXED_SLOT
        curMsg.proc.rx_slot_type = sl_nr_ue_slot_select(sl_cfg, curMsg.proc.nr_slot_rx, TDD);
        curMsg.proc.tx_slot_type = sl_nr_ue_slot_select(sl_cfg, curMsg.proc.nr_slot_tx, TDD);

        SL_ResourcePool_params_t *sl_tx_rsrc_pool = mac->SL_MAC_PARAMS->sl_TxPool[pool_id];
        uint16_t phy_map_sz_tx = ((sl_tx_rsrc_pool->phy_sl_bitmap.size << 3) - sl_tx_rsrc_pool->phy_sl_bitmap.bits_unused);
        bool sl_tx_slot = is_sl_slot(&sl_tx_rsrc_pool->phy_sl_bitmap, phy_map_sz_tx, absolute_slot + duration_rx_to_tx);
        if (sl_tx_slot) {
          frameslot_t frame_slot_tx;
          frame_slot_tx.frame = curMsg.proc.frame_tx;
          frame_slot_tx.slot = curMsg.proc.nr_slot_tx;
          validate_selected_sl_slot(mac, true, false, mac->SL_MAC_PARAMS->sl_TDD_config, frame_slot_tx);
          curMsg.proc.tx_slot_type = NR_SIDELINK_SLOT;
        }

        SL_ResourcePool_params_t *sl_rx_rsrc_pool = mac->SL_MAC_PARAMS->sl_RxPool[pool_id];
        uint16_t phy_map_sz_rx = ((sl_rx_rsrc_pool->phy_sl_bitmap.size << 3) - sl_rx_rsrc_pool->phy_sl_bitmap.bits_unused);
        bool sl_rx_slot = is_sl_slot(&sl_rx_rsrc_pool->phy_sl_bitmap, phy_map_sz_rx, absolute_slot);
        if (sl_rx_slot) {
          frameslot_t frame_slot_rx;
          frame_slot_rx.frame = curMsg.proc.frame_rx;
          frame_slot_rx.slot = curMsg.proc.nr_slot_rx;
          validate_selected_sl_slot(mac, false, true, mac->SL_MAC_PARAMS->sl_TDD_config, frame_slot_rx);
          curMsg.proc.rx_slot_type = NR_SIDELINK_SLOT;
        }
      } else {
        curMsg.proc.rx_slot_type = nr_ue_slot_select(cfg, curMsg.proc.nr_slot_rx);
        curMsg.proc.tx_slot_type = nr_ue_slot_select(cfg, curMsg.proc.nr_slot_tx);
      }
    }
    else {
      curMsg.proc.rx_slot_type = NR_DOWNLINK_SLOT;
      curMsg.proc.tx_slot_type = NR_DOWNLINK_SLOT;
    }

    int firstSymSamp = get_firstSymSamp(slot_nr, fp);
    c16_t *rxp[fp->nb_antennas_rx];
    for (int i = 0; i < fp->nb_antennas_rx; i++)
      rxp[i] = &UE->common_vars.rxdata[i][firstSymSamp + get_samples_slot_timestamp(fp, slot_nr)];

    int iq_shift_to_apply = 0;
    if (slot_nr == nb_slot_frame - 1) {
      // Carry fractional drift only when this frame's sample adjustment is applied.
      const double requested = shiftForNextFrame + timing_remainder;
      const double applied = round(requested);
      AssertFatal(isfinite(applied) && applied >= INT_MIN && applied <= INT_MAX, "Invalid timing shift %f\n", applied);
      iq_shift_to_apply = (int)applied;
      if (UE->sl_mode == SL_NOT_SUPPORTED)
        timing_remainder = requested - applied;
      // autonomous timing advance calculation, which does not use SIB19 information
      if (ntn_koffset && get_nrUE_params()->autonomous_ta)
        UE->timing_advance_ntn -= 2 * iq_shift_to_apply;
      shiftForNextFrame = -(UE->max_pos_acc * get_nrUE_params()->time_sync_I);
    }

    // Calculate new TA based on SIB19 information for each subframe in NTN mode, if "autonomous_ta" is not enabled
    if (ntn_koffset && !ntn_targetcell && !get_nrUE_params()->autonomous_ta
        && (absolute_slot + duration_rx_to_tx) % fp->slots_per_subframe == 0) {
      const int abs_subframe_tx = (absolute_slot + duration_rx_to_tx) / fp->slots_per_subframe;
      apply_ntn_timing_advance_and_doppler(UE, fp, abs_subframe_tx);
    }

    // RX slot processing. We launch and forget.
    nr_rxtx_thread_data_t *curMsgRx = nr_ue_new_dl_slot();
    /* not zeroing the whole message: 10 KB per slot and per UE are the search space configurations, that the scheduled
       response writes entirely, up to nb_search_space */
    curMsgRx->proc = curMsg.proc;
    curMsgRx->UE = UE;
    curMsgRx->writeBlockSize = 0;
    curMsgRx->next_barrier = NULL;
    curMsgRx->absolute_deadline_us = 0;
    curMsgRx->ul_actors = NULL;
    nr_phy_data_t *phy_data_rx = &curMsgRx->phy_data;
    _Static_assert(offsetof(nr_phy_data_t, phy_pdcch_config) == 0, "phy_pdcch_config must be the first field");
    nr_ue_reset_phy_data_rx(phy_data_rx);
    UE_dl_slot_indication(UE, &curMsgRx->proc, phy_data_rx);

    /* Receive the slot head first, up to the last PDCCH symbol and at least symbol 1 for the RX timestamp. Once PDCCH
       is decoded, the TX slot has its grants and knows the PDSCHs it acknowledges: schedule it before receiving the rest
       of the slot. Sidelink schedules the TX slot after the slot processing, that adds its PSFCH feedback slots */
    const bool sl = UE->sl_mode == SL_MODE2_SUPPORTED;
    const int readBlockSize = get_readBlockSize(slot_nr, fp) - iq_shift_to_apply;
    int headBlockSize = readBlockSize;
    if (split_rx_read(UE))
      headBlockSize =
          min(max(get_pdcch_readBlockSize(UE, &curMsgRx->proc, phy_data_rx), get_samples_symbol_duration(fp, slot_nr, 1, 1)),
              readBlockSize);
    openair0_timestamp_t rx_timestamp;
    int tmp = nrue_ru_read(UE, &rx_timestamp, (void **)rxp, headBlockSize, fp->nb_antennas_rx);
    AssertFatal(headBlockSize == tmp, "read to rf board failed %d", tmp);
    struct timespec current_time;
    if (clock_gettime(CLOCK_REALTIME, &current_time)) {
      LOG_E(PHY, "clock_gettime failed\n");
    }

    // use previous timing_advance value to compute writeTimestamp
    const openair0_timestamp_t writeTimestamp =
        rx_timestamp + get_samples_slot_duration(fp, slot_nr, duration_rx_to_tx) - firstSymSamp - UE->N_TA_offset - timing_advance;

    // Calculate TX deadline, approximately 1 symbol before the first sample should be written
    const uint64_t samples_diff = writeTimestamp - rx_timestamp - fp->ofdm_symbol_size;
    const float deadline_us = samples_diff * 1e3 / fp->samples_per_subframe;
    const uint64_t absolute_deadline_us = current_time.tv_sec * 1e6 + current_time.tv_nsec * 1e-3 + deadline_us;

    // a PRACH request resets the TA before asking for sending ahead: read with it
    const bool prach_ahead = __atomic_exchange_n(&UE->prach_vars[0]->ahead_wanted, false, __ATOMIC_ACQ_REL);
    if (UE->sl_mode != SL_MODE2_SUPPORTED)
      ue_ta_procedures(UE, curMsg.proc.nr_slot_tx, curMsg.proc.frame_tx);
    // Use the timing advance of the TX slot to compute writeBlockSize: the next slot starts at the updated time
    int writeBlockSize = get_samples_per_slot((slot_nr + duration_rx_to_tx) % nb_slot_frame, fp) - iq_shift_to_apply;
    int new_timing_advance = UE->timing_advance + UE->timing_advance_ntn;
    if (new_timing_advance != timing_advance) {
      writeBlockSize -= new_timing_advance - timing_advance;
      timing_advance = new_timing_advance;
    }
    int new_N_TA_offset = determine_N_TA_offset(UE);
    if (new_N_TA_offset != UE->N_TA_offset) {
      LOG_I(PHY, "N_TA_offset changed from %d to %d\n", UE->N_TA_offset, new_N_TA_offset);
      writeBlockSize -= new_N_TA_offset - UE->N_TA_offset;
      UE->N_TA_offset = new_N_TA_offset;
    }
    if (writeBlockSize < 0) {
      timing_advance += writeBlockSize;
      LOG_I(PHY, "writeBlockSize is %d, setting it to 0 and changing timing_advance to %d\n", writeBlockSize, timing_advance);
      writeBlockSize = 0;
    }

    UE_pdcch_preprocessing(UE, &curMsgRx->proc, tx_wait_for_dlsch, phy_data_rx);

    // apply new NTN timing information: from the next TX slot, that this one is linked to
    apply_ntn_config(UE,
                     fp,
                     curMsg.proc.hfn_rx,
                     curMsg.proc.frame_rx,
                     curMsg.proc.nr_slot_rx,
                     &duration_rx_to_tx,
                     &timing_advance,
                     &ntn_koffset,
                     &ntn_targetcell);

    UE_nr_rxtx_proc_t proc_tx = curMsg.proc;
    proc_tx.timestamp_tx = writeTimestamp;
    const uint64_t next_tx_slot_and_frame = absolute_slot + duration_rx_to_tx + 1;
    // before the TX slot is scheduled: the PRACH takes the place of the next ones
    if (prach_ahead)
      prach_send_ahead(UE, &proc_tx, writeBlockSize, duration_rx_to_tx, ntn_koffset || UE->nrUE_config.ntn_config.params_changed);
    if (!sl)
      ue_thread_schedule_tx_slot(UE,
                                 &proc_tx,
                                 writeBlockSize,
                                 absolute_deadline_us,
                                 ul_actors,
                                 nb_slot_frame,
                                 next_tx_slot_and_frame,
                                 tx_wait_for_dlsch,
                                 &stream_status);

    const int restBlockSize = readBlockSize - headBlockSize;
    if (restBlockSize > 0) {
      c16_t *rxp_rest[fp->nb_antennas_rx];
      for (int i = 0; i < fp->nb_antennas_rx; i++)
        rxp_rest[i] = rxp[i] + headBlockSize;
      openair0_timestamp_t rest_timestamp;
      tmp = nrue_ru_read(UE, &rest_timestamp, (void **)rxp_rest, restBlockSize, fp->nb_antennas_rx);
      AssertFatal(restBlockSize == tmp, "read to rf board failed %d", tmp);
    }
    metadata meta = {.slot = curMsg.proc.nr_slot_rx, .frame = curMsg.proc.frame_rx};
    UEscopeCopyWithMetadata(UE, ueTimeDomainSamples, rxp[0] - firstSymSamp, sizeof(c16_t), 1, readBlockSize, 0, &meta);

    if (slot_nr == (nb_slot_frame - 1)) {
      // read in first symbol of next frame and adjust for timing drift
      int first_symbols = fp->ofdm_symbol_size + fp->nb_prefix_samples0; // first symbol of every frames

      if (first_symbols > 0) {
        openair0_timestamp_t ignore_timestamp;
        int tmp = nrue_ru_read(UE, &ignore_timestamp, (void **)UE->common_vars.rxdata, first_symbols, fp->nb_antennas_rx);
        AssertFatal(first_symbols == tmp, "read to rf board failed %d", tmp);

      } else
        LOG_E(PHY, "can't compensate: diff =%d\n", first_symbols);
    }

    if (curMsg.proc.nr_slot_rx == 0)
      nr_ue_rrc_timer_trigger(UE->Mod_id, curMsg.proc.hfn_rx, curMsg.proc.frame_rx, curMsg.proc.gNB_id);

    int ret = UE_dl_preprocessing(UE, &curMsgRx->proc, tx_wait_for_dlsch, &curMsgRx->phy_data, &stats_printed, &sl_stats_printed);
    if (ret != INT_MAX) {
      shiftForNextFrame = ret;
      timing_remainder = 0.0;
    }
    nr_ue_submit_dl_slot(UE, curMsgRx);

    if (sl)
      ue_thread_schedule_tx_slot(UE,
                                 &proc_tx,
                                 writeBlockSize,
                                 absolute_deadline_us,
                                 ul_actors,
                                 nb_slot_frame,
                                 next_tx_slot_and_frame,
                                 tx_wait_for_dlsch,
                                 &stream_status);
  }
  LOG_W(NR_PHY, "UE main thread is ending\n");
  // DL decodings start TX slots on the UL actors
  job_runner_free(&UE->dl_jobs);
  for (int i = 0; i < num_ul_actors; i++)
    shutdown_actor(&ul_actors[i]);
  destroy_actor(&sync_actor);
  return NULL;
}

void init_NR_UE(int nb_inst, char *uecap_file, char *reconfig_file, char *rbconfig_file, int rx2tx, int numerology)
{
  for (int instance_id = 0; instance_id < nb_inst; instance_id++) {
    NR_UE_RRC_INST_t* rrc = nr_rrc_init_ue(uecap_file, instance_id, get_nrUE_params()->nb_antennas_tx);
    NR_UE_MAC_INST_t *mac = nr_l2_init_ue(instance_id, numerology, rx2tx);

    nr_rrc_set_mac_queue(instance_id, &mac->input_nf);
    mac->if_module = nr_ue_if_module_init(instance_id);
    AssertFatal(mac->if_module, "can not initialize IF module\n");
    if (!IS_SA_MODE(get_softmodem_params()) && !get_softmodem_params()->sl_mode) {
      init_nsa_message(rrc, reconfig_file, rbconfig_file);
      nr_rlc_create_ue(mac->crnti);
      nr_rlc_activate_srb0(mac->crnti, NULL, send_srb0_rrc);
    }
    //TODO: Move this call to RRC
    start_sidelink(instance_id);
  }
}

void init_NR_UE_threads(PHY_VARS_NR_UE *UE) {
  char thread_name[16];
  sprintf(thread_name, "UEthread_%d", UE->Mod_id);
  // Above the thread pool and actors: a pool saturated by sync jobs must not delay the radio read
  threadCreate(&UE->main_thread, UE_thread, (void *)UE, thread_name, -1, OAI_PRIORITY_RT_MAX + 1);
  if (!IS_SOFTMODEM_NOSTATS) {
    sprintf(thread_name, "L1_UE_stats_%d", UE->Mod_id);
    threadCreate(&UE->stat_thread, nrL1_UE_stats_thread, UE, thread_name, -1, OAI_PRIORITY_RT_LOW);
  }
}
