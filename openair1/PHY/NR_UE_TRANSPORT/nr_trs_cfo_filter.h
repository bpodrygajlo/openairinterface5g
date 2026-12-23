/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#ifndef NR_TRS_CFO_FILTER_H
#define NR_TRS_CFO_FILTER_H

#include <stdint.h>
#include <stdlib.h>

// CFO above which the radio is retuned (Hz)
#define TRS_CFO_THRESH 500
// Consistent TRS estimates needed before retuning
#define TRS_CFO_CONFIRM 3
// A longer gap than the largest TRS periodicity (80 ms, TS 38.214 5.1.6.1.1) means TRS stopped
#define TRS_CFO_MAX_GAP_FRAMES 8

typedef struct {
  int count; // consistent estimates above threshold so far
  double mean; // their mean (Hz)
  uint64_t last_frame; // absolute frame of the last estimate
} nr_trs_cfo_filter_t;

static inline void nr_trs_cfo_filter_reset(nr_trs_cfo_filter_t *f)
{
  f->count = 0;
  f->mean = 0;
}

/* Feed one TRS CFO estimate taken in absolute frame `frame`. Return the CFO to correct (Hz), or 0 while the
 * estimates do not yet confirm one: TRS_CFO_CONFIRM estimates in a row, all above TRS_CFO_THRESH and within
 * TRS_CFO_THRESH of their mean, with no TRS gap in between. */
static inline int nr_trs_cfo_filter(nr_trs_cfo_filter_t *f, uint64_t frame, int cfo)
{
  if (frame - f->last_frame > TRS_CFO_MAX_GAP_FRAMES)
    nr_trs_cfo_filter_reset(f);
  f->last_frame = frame;

  if (abs(cfo) <= TRS_CFO_THRESH) {
    nr_trs_cfo_filter_reset(f);
    return 0;
  }
  if (f->count > 0 && abs(cfo - (int)f->mean) > TRS_CFO_THRESH)
    nr_trs_cfo_filter_reset(f);
  f->count++;
  f->mean += (cfo - f->mean) / f->count;
  if (f->count < TRS_CFO_CONFIRM)
    return 0;

  const int correction = (int)f->mean;
  nr_trs_cfo_filter_reset(f);
  return correction;
}

#endif
