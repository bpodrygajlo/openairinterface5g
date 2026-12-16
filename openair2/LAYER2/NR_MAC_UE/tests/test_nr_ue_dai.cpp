/*
 * SPDX-License-Identifier: LicenseRef-CSSL-1.0
 */

#include "gtest/gtest.h"
#include <algorithm>
#include <vector>
extern "C" {
#include "openair2/LAYER2/NR_MAC_UE/nr_ue_dai.h"
}

// The 0-based assignment indexes of the DCIs of one HARQ-ACK occasion, from their counter DAIs
static std::vector<int> cumul(const std::vector<int> &dais)
{
  std::vector<int> out;
  int highest = -1;
  for (int dai : dais) {
    const int idx = nr_ue_dai_cumul(dai, highest);
    out.push_back(idx);
    highest = std::max(highest, idx);
  }
  return out;
}

TEST(nr_ue_dai, consecutive)
{
  EXPECT_EQ(cumul({0, 1, 2, 3}), (std::vector<int>{0, 1, 2, 3}));
}

TEST(nr_ue_dai, wrap)
{
  EXPECT_EQ(cumul({0, 1, 2, 3, 0, 1}), (std::vector<int>{0, 1, 2, 3, 4, 5}));
}

TEST(nr_ue_dai, missed_first)
{
  EXPECT_EQ(cumul({1, 2}), (std::vector<int>{1, 2}));
}

TEST(nr_ue_dai, missed_before_wrap)
{
  // DAI 3 missed: the next DAI 0 is the 5th assignment, not the 1st
  EXPECT_EQ(cumul({0, 1, 2, 0}), (std::vector<int>{0, 1, 2, 4}));
}

TEST(nr_ue_dai, missed_after_wrap)
{
  EXPECT_EQ(cumul({0, 1, 2, 3, 1, 2}), (std::vector<int>{0, 1, 2, 3, 5, 6}));
}

TEST(nr_ue_dai, missed_across_two_wraps)
{
  EXPECT_EQ(cumul({0, 1, 3, 0, 2, 3, 0}), (std::vector<int>{0, 1, 3, 4, 6, 7, 8}));
}

int main(int argc, char **argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
