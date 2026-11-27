/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include <inttypes.h>
#include <stdio.h>
#include "PHY/NR_UE_TRANSPORT/nr_trs_cfo_filter.h"

typedef struct {
  uint64_t frame;
  int cfo;
  int expected;
} step_t;

static int run(const char *name, const step_t *steps, int n)
{
  nr_trs_cfo_filter_t f = {0};
  for (int i = 0; i < n; i++) {
    const int got = nr_trs_cfo_filter(&f, steps[i].frame, steps[i].cfo);
    if (got != steps[i].expected) {
      printf("FAIL %s: step %d (frame %" PRIu64 ", cfo %d) returned %d, expected %d\n",
             name,
             i,
             steps[i].frame,
             steps[i].cfo,
             got,
             steps[i].expected);
      return 1;
    }
  }
  printf("PASS %s\n", name);
  return 0;
}

#define RUN(name, ...)                             \
  do {                                             \
    const step_t s[] = {__VA_ARGS__};              \
    fails += run(name, s, sizeof(s) / sizeof(*s)); \
  } while (0)

int main(void)
{
  int fails = 0;
  // TRS every 2 frames (20 ms)
  RUN("isolated outlier", {100, 1702, 0}, {102, 30, 0}, {104, -20, 0}, {106, 10, 0});
  RUN("opposite-sign outliers", {100, -3077, 0}, {102, 502, 0}, {104, 600, 0});
  RUN("scattered outliers", {100, 1500, 0}, {102, 2600, 0}, {104, -900, 0}, {106, 3300, 0});
  RUN("confirmed offset", {100, 1000, 0}, {102, 1100, 0}, {104, 900, 1000}, {106, 50, 0});
  RUN("negative offset", {100, -800, 0}, {102, -700, 0}, {104, -900, -800});
  RUN("restart on inconsistent estimate", {100, 1000, 0}, {102, 2000, 0}, {104, 2100, 0}, {106, 1900, 2000});
  RUN("reset below threshold", {100, 1000, 0}, {102, 1000, 0}, {104, 100, 0}, {106, 1000, 0}, {108, 1000, 0});
  RUN("reset on TRS gap", {100, 1000, 0}, {102, 1000, 0}, {120, 1000, 0}, {122, 1000, 0}, {124, 1000, 1000});
  RUN("hyper-frame boundary", {1022, 1000, 0}, {1024, 1000, 0}, {1026, 1000, 1000});
  RUN("restart after a correction", {100, 1000, 0}, {102, 1000, 0}, {104, 1000, 1000}, {106, 1000, 0});
  return fails ? 1 : 0;
}
