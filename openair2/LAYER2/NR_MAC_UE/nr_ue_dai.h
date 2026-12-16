/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#ifndef NR_UE_DAI_H
#define NR_UE_DAI_H

/// 0-based assignment index of a DCI with counter DAI dai (0..3) following the assignment index highest_dai
/// (-1 for none) of the same HARQ-ACK occasion. The counter DAI is the assignment index modulo 4 (TS 38.213
/// 9.1.3.1): the gap to the highest index received so far are the DCIs missed in between (up to 3).
static inline int nr_ue_dai_cumul(int dai, int highest_dai)
{
  const int next = highest_dai + 1;
  return next + (((dai - next) % 4) + 4) % 4;
}

#endif
