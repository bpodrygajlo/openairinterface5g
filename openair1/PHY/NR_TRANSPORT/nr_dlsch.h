/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*!
 * \brief data structures for PDSCH/DLSCH/PUSCH/ULSCH physical and transport channel descriptors (TX/RX)
 */

#ifndef __NR_DLSCH__H
#define __NR_DLSCH__H

#include "PHY/defs_gNB.h"
#include "time_meas.h"
#include "common/utils/scratch_buf.h"
#include "common/utils/threadPool/task_step.h"

/// Encoding of the DLSCHs of a slot. Zero initialized, the buffers are kept across slots.
typedef struct {
  PHY_VARS_gNB *gNB;
  nrLDPC_slot_encoding_parameters_t slot;
  void (*done)(void *done_arg);
  void *done_arg;
  scratch_buf_t input; // TB and segment parameters, code blocks
  scratch_buf_t ldpc; // of the LDPC library
} nr_dlsch_encoding_t;

typedef struct nr_pdsch_params_s nr_pdsch_params_t;
typedef struct nr_pdsch_task_stats_s nr_pdsch_task_stats_t;

/// Generation of the PDSCHs of a slot: one per TX slot in flight. Zero initialized, the buffers are kept across slots.
typedef struct nr_pdsch_tx_s {
  PHY_VARS_gNB *gNB;
  int frame;
  int slot;
  int n_dlsch;
  NR_gNB_DLSCH_t *dlsch;
  void (*done)(void *done_arg);
  void *done_arg;
  nr_dlsch_encoding_t encoding;
  parallel_step_t step;
  int num_mod_chunks;
  int first_symbol;
  int num_symbols;
  int symbols_per_item;
  nr_pdsch_params_t *params; // per DLSCH
  nr_pdsch_task_stats_t *stats; // per item of the symbol step
  scratch_buf_t coded; // encoder output
  scratch_buf_t symbols; // params, stats, scrambling sequences, scrambled bits, layers
} nr_pdsch_tx_t;

/// Writes the PDSCHs of the slot to txdataF in the thread pool, without waiting. done is called once at the end, from
/// any thread, possibly before this returns. The PDUs of dlsch_array must stay valid until then.
void nr_generate_pdsch_start(PHY_VARS_gNB *gNB,
                             nr_pdsch_tx_t *tx,
                             int n_dlsch,
                             NR_gNB_DLSCH_t *dlsch_array,
                             int frame,
                             int slot,
                             void (*done)(void *done_arg),
                             void *done_arg);
void nr_pdsch_tx_free(nr_pdsch_tx_t *tx);

/// Starts the encoding, completed as nr_generate_pdsch_start(). Returns -1 on error: done is not called.
int nr_dlsch_encoding_start(PHY_VARS_gNB *gNB,
                            nr_dlsch_encoding_t *encoding,
                            int n_dlsch,
                            NR_gNB_DLSCH_t *dlsch_array,
                            int frame,
                            uint8_t slot,
                            unsigned char *output,
                            void (*done)(void *done_arg),
                            void *done_arg);

/// Encodes and waits: not in a task of the pool
int nr_dlsch_encoding(PHY_VARS_gNB *gNB,
                      int n_dlsch,
                      NR_gNB_DLSCH_t *dlsch_array,
                      int frame,
                      uint8_t slot,
                      unsigned char *output);

void dump_pdsch_stats(FILE *fd,PHY_VARS_gNB *gNB);

#endif
