/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include <assert.h>
#include <stdio.h>
#include "openair2/LAYER2/NR_MAC_COMMON/nr_mac_common.h"
#include "executables/softmodem-common.h"
#include "common/utils/LOG/log.h"

softmodem_params_t *get_softmodem_params(void)
{
  return NULL;
}

// 30 kHz TDD, 5 ms period DDDDDDDSUU, mixed slot 6 DL + 4 UL symbols
static frame_structure_t tdd_dddddddsuu(void)
{
  frame_structure_t fs = {.numb_slots_frame = 20, .numb_slots_period = 10, .numb_period_frame = 2, .frame_type = TDD};
  for (int s = 0; s < 7; s++)
    fs.period_cfg.tdd_slot_bitmap[s] = (tdd_bitmap_t){TDD_NR_DOWNLINK_SLOT, 14, 0};
  fs.period_cfg.tdd_slot_bitmap[7] = (tdd_bitmap_t){TDD_NR_MIXED_SLOT, 6, 4};
  fs.period_cfg.tdd_slot_bitmap[8] = fs.period_cfg.tdd_slot_bitmap[9] = (tdd_bitmap_t){TDD_NR_UPLINK_SLOT, 0, 14};
  fs.period_cfg.num_dl_slots = 7;
  fs.period_cfg.num_ul_slots = 2;
  return fs;
}

int main(void)
{
  logInit();
  const frame_structure_t fs = tdd_dddddddsuu();

  // index 152: A1 short format in subframes 4 and 9, 2 PRACH slots per subframe at 30 kHz, all in UL slots: the
  // occasions run over both slots of a subframe before the next subframe (TS 38.213 §8.1)
  nr_prach_info_t info = get_nr_prach_occasion_info_from_index(152, FR1, TDD);
  nr_prach_time_occasion_t occ[nr_prach_max_time_occasions(&info)];
  int n = nr_get_prach_time_occasions(&info, 1, &fs, sizeofArray(occ), occ);
  printf("index 152: %d time occasions:", n);
  for (int i = 0; i < n; i++)
    printf(" slot %d symbol %d", occ[i].slot, occ[i].start_symbol);
  printf("\n");
  assert(info.N_RA_slot == 2);
  assert(n == 2 * info.N_t_slot * info.N_RA_slot);
  const int per_slot = info.N_t_slot;
  const int slots[] = {8, 9, 18, 19};
  for (int s = 0; s < 4; s++) {
    for (int t = 0; t < per_slot; t++) {
      const nr_prach_time_occasion_t *o = &occ[s * per_slot + t];
      assert(o->slot == slots[s]);
      assert(o->start_symbol == info.start_symbol + t * info.N_dur);
      assert(o->frame_idx == 0);
    }
  }

  // an occasion in a DL slot is not counted: with only the second half of the frame UL, subframe 4 has none
  frame_structure_t fs_late = fs;
  for (int s = 8; s < 10; s++)
    fs_late.period_cfg.tdd_slot_bitmap[s] = (tdd_bitmap_t){TDD_NR_DOWNLINK_SLOT, 14, 0};
  fs_late.numb_slots_period = 20;
  fs_late.numb_period_frame = 1;
  for (int s = 10; s < 20; s++)
    fs_late.period_cfg.tdd_slot_bitmap[s] = fs.period_cfg.tdd_slot_bitmap[s - 10];
  n = nr_get_prach_time_occasions(&info, 1, &fs_late, sizeofArray(occ), occ);
  assert(n == info.N_t_slot * info.N_RA_slot);
  assert(occ[0].slot == 18 && occ[n - 1].slot == 19);

  printf("All PRACH occasion unit tests passed.\n");
  return 0;
}
