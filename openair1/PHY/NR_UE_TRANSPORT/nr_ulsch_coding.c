/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*! \file PHY/NR_UE_TRANSPORT/nr_ulsch_coding_slot.c
 */

#include "PHY/NR_UE_TRANSPORT/nr_transport_proto_ue.h"
#include "PHY/CODING/coding_defs.h"
#include "PHY/CODING/coding_extern.h"
#include "PHY/CODING/nrLDPC_extern.h"
#include "PHY/CODING/nrLDPC_coding/nrLDPC_coding_interface.h"
#include "PHY/nr_phy_common/inc/nr_phy_common.h"
#include "PHY/NR_UE_TRANSPORT/nr_transport_ue.h"
#include "T_messages_creator.h"
#include "executables/nr-uesoftmodem.h"
#include "PHY/nr_phy_common/inc/nr_phy_common.h"

int nr_ulsch_pre_encoding(NR_UL_UE_HARQ_t *harq_process,
                          uint32_t tb_size_bytes,
                          uint8_t nrOfLayers,
                          uint8_t ldpcBaseGraph)
{
  const uint32_t A = tb_size_bytes << 3;

  ///////////////////////// a---->| add CRC |---->b /////////////////////////

  // payload_AB holds the TB and its CRC of at most 3 bytes
  if (tb_size_bytes + 3 > harq_process->payload_AB_size) {
    LOG_E(PHY, "TB of %u bytes is too big for the HARQ buffer of %d bytes\n", tb_size_bytes, harq_process->payload_AB_size);
    return -1;
  }
  int B;
  if (A > NR_MAX_PDSCH_TBS) {
    // Add 24-bit crc (polynomial A) to payload
    const unsigned int crc = crc24a(harq_process->payload_AB, A) >> 8;
    harq_process->payload_AB[A >> 3] = ((uint8_t *)&crc)[2];
    harq_process->payload_AB[1 + (A >> 3)] = ((uint8_t *)&crc)[1];
    harq_process->payload_AB[2 + (A >> 3)] = ((uint8_t *)&crc)[0];
    B = A + 24;
  } else {
    // Add 16-bit crc (polynomial A) to payload
    const unsigned int crc = crc16(harq_process->payload_AB, A) >> 16;
    harq_process->payload_AB[A >> 3] = ((uint8_t *)&crc)[1];
    harq_process->payload_AB[1 + (A >> 3)] = ((uint8_t *)&crc)[0];
    B = A + 16;
  }

  ///////////////////////// b---->| block segmentation |---->c /////////////////////////

  harq_process->BG = ldpcBaseGraph;

  harq_process->Kb = nr_segmentation(harq_process->payload_AB,
                                     harq_process->c,
                                     B,
                                     &harq_process->C,
                                     &harq_process->K,
                                     &harq_process->Z,
                                     &harq_process->F,
                                     harq_process->BG);
  if (harq_process->C > MAX_NUM_NR_XLSCH_SEGMENTS_PER_LAYER * nrOfLayers) {
    LOG_E(PHY, "nr_segmentation.c: too many segments %d, B %d\n", harq_process->C, B);
    return (-1);
  }
  return 0;
}

static void nr_ue_sch_encoded(void *arg)
{
  nr_ue_sch_encoding_t *enc = arg;
  time_stats_t *stats = enc->ue->phy_cpu_stats.cpu_time_stats;
  for (int r = 0; r < enc->TB.C; r++)
    merge_single_meas(&stats[ULSCH_LDPC_ENCODING_STATS], &enc->TB.segments[r].ts_ldpc_encode);
  stop_single_meas(&enc->meas);
  merge_single_meas(&stats[ULSCH_ENCODING_STATS], &enc->meas);
  if (enc->done)
    enc->done(enc->done_arg);
}

/// enc->TB has the parameters that do not come from the segmentation
static int nr_ue_sch_encoding_start(nr_ue_sch_encoding_t *enc,
                                    PHY_VARS_NR_UE *ue,
                                    int frame,
                                    int slot,
                                    const NR_UL_UE_HARQ_t *harq,
                                    void (*done)(void *done_arg),
                                    void *done_arg)
{
  reset_single_meas(&enc->meas);
  start_single_meas(&enc->meas);
  enc->ue = ue;
  enc->done = done;
  enc->done_arg = done_arg;
  nrLDPC_TB_encoding_parameters_t *TB = &enc->TB;
  TB->C = harq->C;
  TB->K = harq->K;
  TB->Z = harq->Z;
  TB->F = harq->F;
  TB->BG = harq->BG;
  TB->Kb = harq->Kb;
  TB->output = harq->f;
  memset(TB->output, 0, nr_max_coded_bits(TB->nb_rb, NR_SYMBOLS_PER_SLOT, TB->nb_layers) / 8 + 8);
  const size_t size = TB->C * sizeof(*TB->segments);
  TB->segments = scratch_buf_get(&enc->segments, size);
  memset(TB->segments, 0, size);
  for (int r = 0; r < TB->C; r++) {
    const int E = nr_get_E(TB->G, TB->C, TB->Qm, TB->nb_layers, r);
    if (E < 0)
      return -1;
    TB->segments[r].c = harq->c[r];
    TB->segments[r].E = E;
    reset_single_meas(&TB->segments[r].ts_ldpc_encode);
  }
  enc->slot = (nrLDPC_slot_encoding_parameters_t){.frame = frame,
                                                  .slot = slot,
                                                  .nb_TBs = 1,
                                                  .threadPool = &get_nrUE_params()->Tpool,
                                                  .TBs = TB,
                                                  .done = done ? nr_ue_sch_encoded : NULL,
                                                  .done_arg = enc,
                                                  .scratch = &enc->ldpc};
  if (ue->nrLDPC_coding_interface.nrLDPC_coding_encoder(&enc->slot) != 0)
    return -1;
  if (!done)
    nr_ue_sch_encoded(enc);
  return 0;
}

int nr_ulsch_encoding(PHY_VARS_NR_UE *ue,
                      nr_ue_sch_encoding_t *enc,
                      const nfapi_nr_ue_pusch_pdu_t *pusch_pdu,
                      int frame,
                      int slot,
                      unsigned int G,
                      void (*done)(void *done_arg),
                      void *done_arg)
{
  const int harq_pid = pusch_pdu->pusch_data.harq_process_id;
  enc->TB = (nrLDPC_TB_encoding_parameters_t){.harq_unique_pid = 2 * harq_pid,
                                              .nb_rb = pusch_pdu->rb_size,
                                              .Qm = pusch_pdu->qam_mod_order,
                                              .mcs = pusch_pdu->mcs_index,
                                              .nb_layers = pusch_pdu->nrOfLayers,
                                              .rv_index = pusch_pdu->pusch_data.rv_index,
                                              .G = G,
                                              .tbslbrm = pusch_pdu->tbslbrm,
                                              .A = pusch_pdu->pusch_data.tb_size / 8};
  return nr_ue_sch_encoding_start(enc, ue, frame, slot, &ue->ul_harq_processes[harq_pid], done, done_arg);
}

int nr_slsch_encoding(PHY_VARS_NR_UE *ue,
                      nr_ue_sch_encoding_t *enc,
                      const sl_nr_tx_config_pscch_pssch_pdu_t *pdu,
                      int frame,
                      int slot,
                      unsigned int G,
                      void (*done)(void *done_arg),
                      void *done_arg)
{
  const NR_UL_UE_HARQ_t *harq = &ue->sl_harq_processes[pdu->harq_pid];
  DevAssert(harq->C > 0);
  enc->TB = (nrLDPC_TB_encoding_parameters_t){// the LDPC backends key per-HARQ state on this id, shared with the UL processes
                                              .harq_unique_pid = 2 * pdu->harq_pid,
                                              .nb_rb = pdu->l_subch * pdu->subchannel_size,
                                              .Qm = pdu->mod_order,
                                              .mcs = pdu->mcs,
                                              .nb_layers = pdu->num_layers,
                                              .rv_index = pdu->rv_index,
                                              .G = G,
                                              .tbslbrm = 0, // TS 38.212 section 8.2: I_LBRM = 0 for SL-SCH.
                                              .A = pdu->tb_size};
  return nr_ue_sch_encoding_start(enc, ue, frame, slot, harq, done, done_arg);
}

void nr_ue_sch_encoding_free(nr_ue_sch_encoding_t *enc)
{
  scratch_buf_free(&enc->segments);
  scratch_buf_free(&enc->ldpc);
}
