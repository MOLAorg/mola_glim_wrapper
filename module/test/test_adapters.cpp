/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2026, Jose Luis Blanco-Claraco
 SPDX-License-Identifier: BSD-3-Clause
 See LICENSE for full license information.
*/

/**
 * @file   test_adapters.cpp
 * @brief  Time span of a converted scan.
 *
 * It must be that of the valid returns: the scan is held until the IMU
 * covers its end, and GLIM takes per-point times relative to its start.
 */

#include <gtest/gtest.h>
#include <mrpt/maps/CGenericPointsMap.h>

#include "GlimOdometry_Adapters.h"

using mola::scanEndTime;
using mola::toGlimCloud;
using mola::withTimeOffset;

namespace
{
constexpr double kObsTime = 1000.0;  // [s]
constexpr float kSweep = 0.09375f;   // [s], exact in binary
constexpr float kStaleTime = 3.5f;   // [s], far outside the sweep

// Four returns at 5 m spread over one sweep, then two missing returns (all
// zeros) with `strayTime`.
mrpt::obs::CObservationPointCloud makeScan(float strayTime)
{
  auto pc = mrpt::maps::CGenericPointsMap::Create();
  pc->registerField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  auto add = [&](float x, float y, float z, float t) {
    pc->insertPointFast(x, y, z);
    pc->insertPointField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP, t);
  };
  add(5.0f, 0.0f, 0.0f, 0.0f);
  add(0.0f, 5.0f, 0.0f, 0.03125f);
  add(-5.0f, 0.0f, 0.0f, 0.0625f);
  add(0.0f, -5.0f, 0.0f, kSweep);
  add(0.0f, 0.0f, 0.0f, strayTime);
  add(0.0f, 0.0f, 0.0f, strayTime);

  mrpt::obs::CObservationPointCloud obs;
  obs.timestamp = mrpt::Clock::fromDouble(kObsTime);
  obs.pointcloud = pc;
  return obs;
}

}  // namespace

TEST(GlimAdapters, TimeSpanIsThatOfTheValidReturns)
{
  for (const float strayTime : {kStaleTime, -kStaleTime}) {
    const auto obs = makeScan(strayTime);
    double tBeg = 0;
    double tEnd = 0;
    const auto cloud = toGlimCloud(obs, 0.1, tBeg, tEnd);

    EXPECT_EQ(tBeg, kObsTime);
    EXPECT_EQ(tEnd, kObsTime + static_cast<double>(kSweep));
    EXPECT_EQ(scanEndTime(obs, 0.0, false), tEnd);
    // No blind range: the missing returns pass, with their time clamped into
    // the span.
    ASSERT_EQ(cloud.size(), 6u);
    for (const auto & p : cloud) {
      EXPECT_GE(p.t_offset_sec, 0.0);
      EXPECT_LE(p.t_offset_sec, static_cast<double>(kSweep));
    }
  }
}

TEST(GlimAdapters, TimeOffsetMovesTheScanAndKeepsTheOriginal)
{
  const auto obs = makeScan(kStaleTime);
  // A power of two: exact in both the double and the 100 ns clock.
  constexpr double kOffset = -0.0625;
  const auto shifted = withTimeOffset(obs, kOffset);

  double tBeg = 0;
  double tEnd = 0;
  toGlimCloud(*shifted, 0.1, tBeg, tEnd);
  EXPECT_EQ(tBeg, kObsTime + kOffset);
  EXPECT_EQ(tEnd, kObsTime + kOffset + static_cast<double>(kSweep));
  EXPECT_EQ(scanEndTime(*shifted, 0.0, false), tEnd);
  EXPECT_EQ(shifted->pointcloud, obs.pointcloud);
  EXPECT_EQ(mrpt::Clock::toDouble(obs.timestamp), kObsTime);
}

TEST(GlimAdapters, PointsInsideTheBlindRangeDoNotSetTheTimeSpan)
{
  auto obs = makeScan(0.0f);
  obs.pointcloud->insertPointFast(0.2f, 0.0f, 0.0f);
  obs.pointcloud->insertPointField_float(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP, kStaleTime);

  double tBeg = 0;
  double tEnd = 0;
  const auto cloud = toGlimCloud(obs, 0.1, tBeg, tEnd, 1.0);

  EXPECT_EQ(tEnd, kObsTime + static_cast<double>(kSweep));
  EXPECT_EQ(scanEndTime(obs, 1.0, false), tEnd);
  EXPECT_EQ(cloud.size(), 4u);
}

TEST(GlimAdapters, ScanWithoutValidReturnsIsEmptyAtTheObservationTime)
{
  const auto obs = makeScan(kStaleTime);
  double tBeg = 0;
  double tEnd = 0;
  const auto cloud = toGlimCloud(obs, 0.1, tBeg, tEnd, 10.0);

  EXPECT_TRUE(cloud.empty());
  EXPECT_EQ(tBeg, kObsTime);
  EXPECT_EQ(tEnd, kObsTime);
  EXPECT_EQ(scanEndTime(obs, 10.0, false), kObsTime);
}
