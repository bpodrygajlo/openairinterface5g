<!-- SPDX-License-Identifier: CC-BY-4.0 -->

# The gNB RACH Processing

## 1. Schedule the Occasion

The scheduler runs in the TX job of a slot, some slots before the slot is received:
`tx_func() => NR_slot_indication() => nr_save_ul_tti_req() => nr_schedule_rx_prach()`
puts a `prach_item_t` for each PRACH occasion in the queue `prach_ru_queue`.

## 2. Collect I/Q Samples

When the slot with the end of the occasion is received and its TX job has run the scheduler,
`gNB_rx_slot_scheduled()` takes the items of the slot from the queue. Tasks of the thread pool then
store the I/Q samples in the `prach_item_t`: `rx_nr_prach_ru()`, or `read_prach()` with the 7.2 fronthaul.

## 3. Process the Samples

A PRACH job (`executables/gnb_rx_slots.c`) calls `L1_nr_prach_procedures()`, that fills the
`nfapi_nr_rach_indication_t` from the result of `rx_nr_prach()`. The jobs run one at a time in the thread pool. If too
many of them wait, the detection is dropped with a warning: the UEs send another preamble.
The job sends the detected preambles with `nr_rach_indication()`, that calls `handle_nr_rach() => nr_initiate_ra_proc()`.

`nr_initiate_ra_proc()` creates a UE context if it needs, then sets `UE.ra.ra_state` to what it should do.

## 4. Send the RACH DL

In a later TX job:
`tx_func()=>run_scheduler_monolithic()=>gNB_dlsch_ulsch_scheduler()=>nr_scheduler_RA()`
`nr_scheduler_RA()` process all existing UE contexts, to see it it has to schedule a RACH DL.
