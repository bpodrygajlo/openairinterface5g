/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*! \file nrLDPC_offload.h
 * \brief Threads that wait for an LDPC accelerator, so that no worker of the thread pool does. For the libraries that
 * finish before they return: these export the symbols nrLDPC_coding_decoder_synchronous, nrLDPC_coding_encoder_synchronous.
 */

#ifndef NRLDPC_OFFLOAD_H
#define NRLDPC_OFFLOAD_H

#include "nrLDPC_coding_interface.h"

/// Slots accepted per direction, including the one in progress. More are refused: the caller gets an error.
#define NRLDPC_OFFLOAD_MAX_SLOTS 16

/// Start a thread that calls the function of the library, and return the function to use instead. The done of a slot is
/// called by a task of its thread pool, or by the thread without a pool. An error of the library fails the TBs of the slot.
/// Without done, the function of the library is called directly.
nrLDPC_coding_decoder_t *nrLDPC_offload_start_decoder(nrLDPC_coding_decoder_t *decoder);
nrLDPC_coding_encoder_t *nrLDPC_offload_start_encoder(nrLDPC_coding_encoder_t *encoder);
/// Processes the accepted slots, then ends the threads
void nrLDPC_offload_stop(void);

#endif
