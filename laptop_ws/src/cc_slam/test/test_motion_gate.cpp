// SPDX-License-Identifier: LGPL-2.1-or-later
#include <limits>
#include "gtest/gtest.h"
#include "cc_slam/motion_gate.hpp"

using cc_slam::MotionGate;
using cc_slam::ScanPose;
constexpr std::int64_t kStep = 100000000;

TEST(MotionGate, FirstScanThenNoStationaryGraphGrowth)
{
  MotionGate gate(kStep, 0.1, 0.1, 1);
  ScanPose initial{0, 0.0, 0.0, 0.0};
  ASSERT_TRUE(gate.consider(initial));
  gate.accepted(initial);
  for (int i = 1; i < 100; ++i) {
    EXPECT_FALSE(gate.consider({i * kStep, 0.0, 0.0, 0.0}));
  }
}

TEST(MotionGate, PureRotationIsAccepted)
{
  MotionGate gate(kStep, 0.1, 0.1, 1);
  const ScanPose start{0, 0.0, 0.0, 0.0};
  ASSERT_TRUE(gate.consider(start));
  gate.accepted(start);
  EXPECT_TRUE(gate.consider({kStep, 0.0, 0.0, 0.11}));
}

TEST(MotionGate, TranslationIsAcceptedWithoutRotation)
{
  MotionGate gate(kStep, 0.1, 0.1, 1);
  const ScanPose start{0, 0.0, 0.0, 0.0};
  ASSERT_TRUE(gate.consider(start));
  gate.accepted(start);
  EXPECT_TRUE(gate.consider({kStep, 0.11, 0.0, 0.0}));
}

TEST(MotionGate, HeadingWrapDoesNotCreateFalseMotion)
{
  MotionGate gate(kStep, 0.1, 0.1, 1);
  const ScanPose start{0, 0.0, 0.0, 3.13};
  ASSERT_TRUE(gate.consider(start));
  gate.accepted(start);
  EXPECT_FALSE(gate.consider({kStep, 0.0, 0.0, -3.13}));
  EXPECT_TRUE(gate.consider({2 * kStep, 0.0, 0.0, -3.0}));
}

TEST(MotionGate, ProcessingIntervalAppliesToRotationAndTranslation)
{
  MotionGate gate(kStep, 0.1, 0.1, 1);
  const ScanPose start{0, 0.0, 0.0, 0.0};
  ASSERT_TRUE(gate.consider(start));
  gate.accepted(start);
  EXPECT_FALSE(gate.consider({kStep - 1, 0.0, 0.0, 0.2}));
  EXPECT_FALSE(gate.consider({kStep - 1, 0.2, 0.0, 0.0}));
  EXPECT_TRUE(gate.consider({kStep, 0.2, 0.0, 0.0}));
}

TEST(MotionGate, RejectedMapperScanDoesNotAdvanceMotionOrigin)
{
  MotionGate gate(kStep, 0.1, 0.1, 1);
  const ScanPose start{0, 0.0, 0.0, 0.0};
  ASSERT_TRUE(gate.consider(start));
  gate.accepted(start);
  ASSERT_TRUE(gate.consider({kStep, 0.11, 0.0, 0.0}));
  // Simulate addScan returning nullptr: no accepted() call.
  EXPECT_FALSE(gate.consider({kStep + 1, 0.12, 0.0, 0.0}));
  EXPECT_TRUE(gate.consider({2 * kStep, 0.12, 0.0, 0.0}));
}

TEST(MotionGate, FailedInitialScanStillRespectsTimeLimit)
{
  MotionGate gate(kStep, 0.1, 0.1, 1);
  ASSERT_TRUE(gate.consider({0, 0.0, 0.0, 0.0}));
  EXPECT_FALSE(gate.consider({kStep - 1, 0.0, 0.0, 0.0}));
  EXPECT_TRUE(gate.consider({kStep, 0.0, 0.0, 0.0}));
}

TEST(MotionGate, RejectsRepeatedAndOldTimestampsEvenWithZeroInterval)
{
  MotionGate gate(0, 0.1, 0.1, 1);
  const ScanPose start{kStep, 0.0, 0.0, 0.0};
  ASSERT_TRUE(gate.consider(start));
  gate.accepted(start);
  EXPECT_FALSE(gate.consider({kStep, 1.0, 0.0, 0.0}));
  EXPECT_FALSE(gate.consider({kStep - 1, 1.0, 0.0, 0.0}));
}

TEST(MotionGate, ResetStartsANewSession)
{
  MotionGate gate(kStep, 0.1, 0.1, 1);
  const ScanPose start{10 * kStep, 0.0, 0.0, 0.0};
  ASSERT_TRUE(gate.consider(start));
  gate.accepted(start);
  gate.reset();
  EXPECT_TRUE(gate.consider({0, 0.0, 0.0, 0.0}));
}

TEST(MotionGate, SeparateNodesHaveIndependentState)
{
  MotionGate first(kStep, 0.1, 0.1, 1), second(kStep, 0.1, 0.1, 1);
  const ScanPose start{0, 0.0, 0.0, 0.0};
  ASSERT_TRUE(first.consider(start));
  first.accepted(start);
  EXPECT_TRUE(second.consider(start));
}

TEST(MotionGate, ThrottlePreservesFirstScan)
{
  MotionGate gate(kStep, 0.1, 0.1, 3);
  const ScanPose start{0, 0.0, 0.0, 0.0};
  ASSERT_TRUE(gate.consider(start));
  gate.accepted(start);
  EXPECT_FALSE(gate.consider({kStep, 0.2, 0.0, 0.0}));
  EXPECT_TRUE(gate.consider({2 * kStep, 0.2, 0.0, 0.0}));
}

TEST(MotionGate, InvalidInputCannotPoisonState)
{
  MotionGate gate(kStep, 0.1, 0.1, 1);
  EXPECT_FALSE(gate.consider({0, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}));
  EXPECT_FALSE(gate.consider({-1, 0.0, 0.0, 0.0}));
  EXPECT_TRUE(gate.consider({0, 0.0, 0.0, 0.0}));
}

TEST(MotionGate, RejectsConfigurationThatWouldGrowStationaryGraph)
{
  EXPECT_THROW(MotionGate(kStep, 0.0, 0.1, 1), std::invalid_argument);
  EXPECT_THROW(MotionGate(kStep, 0.1, 0.0, 1), std::invalid_argument);
  EXPECT_THROW(MotionGate(-1, 0.1, 0.1, 1), std::invalid_argument);
  EXPECT_THROW(MotionGate(kStep, 0.1, 0.1, 0), std::invalid_argument);
}
