/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

/*! \file gnb_rx_slots.h
 * \brief UL slots of the L1 in the thread pool. The thread that reads the radio only takes a slot, starts its front end
 * and goes on. Once the front end has ended and the MAC scheduler has run for the slot, chains of tasks do the rest:
 *  - noise measurement, PUCCH and SRS, one slot at a time
 *  - PRACH detection, one slot at a time
 *  - PUSCH, L1_num_parallel_rx_slots slots at a time
 *  - indications to the MAC, one slot at a time, in order
 */

#ifndef GNB_RX_SLOTS_H
#define GNB_RX_SLOTS_H

#include "PHY/defs_gNB.h"

typedef struct gNB_rx_slot_s gNB_rx_slot_t;

/// Input of the front end: rxdataF is written at slot % RU_RX_SLOT_DEPTH
typedef struct {
  int frame;
  int slot;
  /// time taken by the front end
  time_single_t meas;
} gNB_rx_input_t;

void init_gNB_rx_slots(PHY_VARS_gNB *gNB);
/// Waits for the end of the slots passed to gNB_rx_slot_scheduled(). The threads reading the radio take no other slot.
void stop_gNB_rx_slots(PHY_VARS_gNB *gNB);
void free_gNB_rx_slots(PHY_VARS_gNB *gNB);

/// For the thread that reads the radio, for each slot with UL, in order: waits until the RU_RX_SLOT_DEPTH'th slot before is
/// not used anymore, which limits the UL slots in progress (e.g. rfsim can be faster than real time). NULL: L1 is stopped.
/// read_prach fills prach_buf of a PRACH that ends in this slot. It is called from tasks, once the MAC scheduler has run.
gNB_rx_slot_t *gNB_rx_slot_take(PHY_VARS_gNB *gNB,
                                int frame,
                                int slot,
                                void (*read_prach)(void *arg, prach_item_t *prach),
                                void *read_prach_arg);
gNB_rx_input_t *gNB_rx_slot_input(gNB_rx_slot_t *rx);
/// At the end of the front end of the slot (a gNB_rx_slot_t), from any thread
void gNB_rx_slot_received(void *rx);
/// Once per slot of the radio, before reading the next one: waits until the samples of the slots taken max_age slots ago or
/// more are not needed anymore
void gNB_rx_wait_front_end(PHY_VARS_gNB *gNB, int max_age);
/// For the thread that reads the radio, at its end: waits until the samples of all the slots are not needed anymore
void gNB_rx_wait_front_end_idle(PHY_VARS_gNB *gNB);
/// Waits for the end of stop_gNB_rx_slots()
void gNB_rx_wait_stopped(PHY_VARS_gNB *gNB);

/// The MAC scheduler has run: the PDUs of the slot are in the queues of the L1. For each slot with UL, in order.
void gNB_rx_slot_scheduled(PHY_VARS_gNB *gNB, int frame, int slot);

#endif
