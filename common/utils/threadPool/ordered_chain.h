/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*! \file ordered_chain.h
 * \brief Serial work done in sequence order while its input completes in any order. No thread waits: an item that is
 * not the next one is kept, and the thread that ends the one before runs it.
 */

#ifndef ORDERED_CHAIN_H
#define ORDERED_CHAIN_H

#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>

/// Part of the caller's data, untouched by the chain once run has been called
typedef struct ordered_item_s {
  struct ordered_item_s *next;
  uint64_t seq;
  void (*run)(struct ordered_item_s *item);
} ordered_item_t;

typedef struct {
  pthread_mutex_t mutex;
  uint64_t next_seq;
  bool running;
  ordered_item_t *pending;
} ordered_chain_t;

/// The first item to run has sequence number 0. Every sequence number has to come.
void ordered_chain_init(ordered_chain_t *chain);
void ordered_chain_free(ordered_chain_t *chain);
/// item->seq and item->run are set. Runs the items that are next, one at a time, or leaves item to the thread doing it.
void ordered_chain_ready(ordered_chain_t *chain, ordered_item_t *item);

#endif
