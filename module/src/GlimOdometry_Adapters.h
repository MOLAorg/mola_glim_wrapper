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
 * @file   GlimOdometry_Adapters.h
 * @brief  Conversions between MRPT/MOLA and glim_core plain types
 *         (private to this module, not installed).
 */
#pragma once

#include <mrpt/maps/CPointsMap.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationPointCloud.h>

#include <glim_core/Types.hpp>

namespace mola
{
/** See the .cpp file for the full documentation of the conversion logic. */
glim_core::LidarPointVector toGlimCloud(
  const mrpt::obs::CObservationPointCloud & obs, double fallback_scan_period, double & t_beg,
  double & t_end, double blind = 0.0, bool * usedPerPointTimestamps = nullptr,
  bool ignorePointTimestamps = false);

/** Absolute time of the last point of a scan, with the same conventions as
 * toGlimCloud(): the observation timestamp plus the largest per-point time
 * offset among the valid returns, or the observation timestamp itself
 * without per-point times. */
double scanEndTime(
  const mrpt::obs::CObservationPointCloud & obs, double blind, bool ignorePointTimestamps);

glim_core::ImuSample toGlimImu(const mrpt::obs::CObservationIMU & obs);

/** A copy of a LiDAR observation with its timestamp moved by `offsetSec`
 * (to MRPT's clock resolution, 100 ns), for a LiDAR whose stamps are
 * consistently late or early against the IMU. The per-point times are offsets
 * from the observation time, so they all move with it. The point cloud is
 * shared, not copied. */
mrpt::obs::CObservationPointCloud::Ptr withTimeOffset(
  const mrpt::obs::CObservationPointCloud & obs, double offsetSec);

mrpt::maps::CPointsMap::Ptr toMrptPointsMap(const glim_core::XYZIPointVector & points);

}  // namespace mola
