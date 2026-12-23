/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief functions used for PUSCH/ULSCH physical and transport channels for gNB
 */

#ifndef NR_ULSCH_H_
#define NR_ULSCH_H_

#include "PHY/defs_gNB.h"
#include "common/utils/scratch_buf.h"
#include "openair2/NR_PHY_INTERFACE/NR_IF_Module.h"
#include "common/utils/threadPool/thread-pool.h"
#include "time_meas.h"

#define NUMBER_FRAMES_PHY_UE_INACTIVE 10

void free_gNB_ulsch(NR_gNB_ULSCH_t *ulsch, uint16_t N_RB_UL);

NR_gNB_ULSCH_t new_gNB_ulsch(uint8_t max_ldpc_iterations, uint16_t N_RB_UL);

/// Decoding of the PUSCH of a slot, zero initialized. TS 38.212 subclause 6.2
typedef struct {
  PHY_VARS_gNB *gNB;
  int nb_pusch;
  int ULSCH_ids[MAX_UL_PDUS_PER_SLOT];
  nrLDPC_slot_decoding_parameters_t params;
  scratch_buf_t TBs;
  void (*done)(void *done_arg);
  void *done_arg;
} nr_ulsch_decoding_t;

/// Does not wait: done is called at the end, from any thread, possibly before this returns. The result is in the HARQ
/// process of each ULSCH. c_buf, for the decoded code blocks, is used until then.
void nr_ulsch_decoding_start(nr_ulsch_decoding_t *d,
                             PHY_VARS_gNB *gNB,
                             int frame,
                             int slot,
                             const int *ULSCH_ids,
                             int nb_pusch,
                             scratch_buf_t *c_buf,
                             void (*done)(void *done_arg),
                             void *done_arg);
/// After done, one slot at a time: time statistics of the decoder
void nr_ulsch_decoding_end(const nr_ulsch_decoding_t *d);
void nr_ulsch_decoding_free(nr_ulsch_decoding_t *d);

void dump_pusch_stats(FILE *fd,PHY_VARS_gNB *gNB);
int get_pusch_cqi(const NR_gNB_PUSCH *pusch, int frame, int slot);
int get_pusch_ta(const PHY_VARS_gNB *gNB, NR_gNB_PHY_STATS_t *stats, const NR_gNB_PUSCH *pusch, int frame, int slot);
int get_pusch_rssi(const NR_gNB_PUSCH *pusch, int n_rx);
NR_gNB_SCH_STATS_t *get_ulsch_stats(PHY_VARS_gNB *gNB,NR_gNB_ULSCH_t *ulsch);
#endif /* NR_ULSCH_H_ */
