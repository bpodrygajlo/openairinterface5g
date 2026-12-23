<!-- SPDX-License-Identifier: CC-BY-4.0 -->

This document is a high-level overview over the L1 threading mechanism of the gNB.

One thread waits for the radio: `ru_thread()`, or `split7_thread()` with the 7.2
fronthaul. All the signal processing and the MAC scheduler run in tasks of the
[thread pool](../common/utils/threadPool/thread-pool.md). A task does not wait
for other tasks: the last task of a step starts the next step.

```mermaid
flowchart TB
    radio[wait for a slot of the radio] --> UL{is UL slot?}
    UL -- yes --> take["gNB_rx_slot_take()"] --> fep["push the front end: nr_feprx_start(), process_ul_data()"] --> tx["gNB_push_tx_job()"]
    UL -- no --> tx
    tx --> age["gNB_rx_wait_front_end()"] --> radio
```

`gNB_rx_slot_take()` waits if the L1 still uses the UL slot received
`RU_RX_SLOT_DEPTH` slots before, which limits the UL slots in progress.
`gNB_rx_wait_front_end()` waits if samples about to be overwritten are still needed.

## TX

```mermaid
flowchart TB
    subgraph job[TX job: one at a time, in order]
        sched["NR_slot_indication(): run the scheduler
          - monolithic: run_scheduler_monolithic()
          - nFAPI: send indication via pnf_send_slot_ind()"]
        sched --> scheduled["gNB_rx_slot_scheduled()"] --> gen["phy_procedures_gNB_TX_start()"]
        gen --> pdsch[["PDSCH: encoding, modulation, mapping"]] --> feptx[["nr_feptx_start(): IDFT per antenna"]] --> out["fh_south_ctrl(), fh_south_out()"]
    end
    scheduled -. UL slot .-> rx[RX]
```

`tx_func()` in `executables/nr-gnb.c` starts the job. The boxes with a double
border are steps of parallel tasks. The TX jobs run at high priority.

## RX

```mermaid
flowchart TB
    fe[front end done] --> ready{both}
    sch[scheduler has run] --> ready
    ready --> prep[["PRACH extraction, phase compensation per antenna"]]
    prep --> control["control job: PUCCH, SRS, noise measurement
      one slot at a time, in order"]
    prep --> prach["PRACH detection, RACH.indication
      one slot at a time"]
    control --> pusch[["PUSCH job: channel estimation, demodulation, decoding
      L1_num_parallel_rx_slots slots in parallel"]]
    pusch --> ind["nr_ul_slot_end(): indications to the MAC
      one slot at a time, in order"]
```

This is in `executables/gnb_rx_slots.c`. The PRACH detections that wait for the
one in progress are limited: more are dropped, with a warning.

## Work per task

- `L1_re_per_task`: number of REs (times layers) per task. The steps are split
  into tasks accordingly, up to the number of workers.
- `L1_num_parallel_rx_slots`: number of UL slots whose PUSCH are received in
  parallel.

## LDPC accelerators

A library that waits for a device is called from its own thread, see
`nrLDPC_offload.h`. When the device has finished, this thread pushes the next step
of the slot to the thread pool.
