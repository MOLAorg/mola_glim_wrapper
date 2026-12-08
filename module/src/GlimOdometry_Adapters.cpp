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
 * @file   GlimOdometry_Adapters.cpp
 * @brief  Conversions between MRPT/MOLA and glim_core plain types
 */
#include "GlimOdometry_Adapters.h"

#include <mrpt/maps/CSimplePointsMap.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

namespace mola
{
using glim_core::LidarPoint;
using glim_core::LidarPointVector;
using glim_core::XYZIPointVector;

namespace
{
/// Squared range of a point from the sensor.
double squaredRange(float x, float y, float z)
{
  return static_cast<double>(x) * x + static_cast<double>(y) * y + static_cast<double>(z) * z;
}

/// True for an actual return that GLIM will use: finite coordinates, not the
/// all-zero placeholder that LiDAR drivers write for a missing return, and not
/// inside the blind range.
bool isValidReturn(double r2, double blind2)
{
  return std::isfinite(r2) && r2 > 0.0 && r2 >= blind2;
}
}  // namespace

/** Converts an incoming LiDAR observation into GLIM points, and computes the
 * scan's absolute [t_beg, t_end] time span.
 *
 * If the point cloud carries a per-point relative-time channel
 * (`CPointsMap::POINT_FIELD_TIMESTAMP`, seconds, in any convention -- centered
 * on the observation timestamp, start-relative, etc.), it is used directly:
 * each point's `t_offset_sec` is re-normalized against this scan's own
 * min/max, so no assumption about the dataset's time convention is needed.
 * This is what GLIM's deskewing runs on. That min/max is taken over the
 * valid returns only: any other point (a missing return, typically) may carry
 * a time from outside the sweep. Such a point, if it is passed on at all,
 * gets its time clamped into the span.
 *
 * Otherwise (no per-point timestamps, e.g. KITTI), the offset is synthesized
 * from each point's azimuth angle assuming constant angular velocity across
 * `fallback_scan_period` seconds, treating the observation timestamp as the
 * scan's end. Same construction as the Fast-LIO2 and DLIO wrappers use, so
 * the three see identical per-point clocks on such a dataset.
 */
LidarPointVector toGlimCloud(
  const mrpt::obs::CObservationPointCloud & obs, double fallback_scan_period, double & t_beg,
  double & t_end, double blind, bool * usedPerPointTimestamps, bool ignorePointTimestamps)
{
  LidarPointVector out;
  const double blind2 = blind * blind;

  const auto & pts = obs.pointcloud;
  if (!pts) {
    t_beg = t_end = mrpt::Clock::toDouble(obs.timestamp);
    return out;
  }

  const auto & xs = pts->getPointsBufferRef_x();
  const auto & ys = pts->getPointsBufferRef_y();
  const auto & zs = pts->getPointsBufferRef_z();
  const auto n = xs.size();

  const auto * is =
    pts->getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_INTENSITY);
  const auto * ts =
    pts->getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);

  out.resize(n);

  const double obsTime = mrpt::Clock::toDouble(obs.timestamp);

  if (ignorePointTimestamps) {
    // Already motion-compensated input: every point at the observation time.
    if (usedPerPointTimestamps) {
      *usedPerPointTimestamps = false;
    }
    t_beg = t_end = obsTime;
    size_t k = 0;
    for (size_t i = 0; i < n; i++) {
      const double r2 = static_cast<double>(xs[i]) * xs[i] + static_cast<double>(ys[i]) * ys[i] +
                        static_cast<double>(zs[i]) * zs[i];
      if (r2 < blind2) {
        continue;
      }
      LidarPoint & p = out[k++];
      p.x = xs[i];
      p.y = ys[i];
      p.z = zs[i];
      p.intensity = is && i < is->size() ? (*is)[i] : 0.f;
      p.t_offset_sec = 0.0;
    }
    out.resize(k);
    return out;
  }

  if (usedPerPointTimestamps) {
    *usedPerPointTimestamps = ts && ts->size() == n && n > 0;
  }

  if (ts && ts->size() == n && n > 0) {
    bool anyValid = false;
    float tMin = 0.0f;
    float tMax = 0.0f;
    for (size_t i = 0; i < n; i++) {
      if (!isValidReturn(squaredRange(xs[i], ys[i], zs[i]), blind2)) {
        continue;
      }
      const float t = (*ts)[i];
      tMin = anyValid ? std::min(tMin, t) : t;
      tMax = anyValid ? std::max(tMax, t) : t;
      anyValid = true;
    }
    t_beg = obsTime + tMin;
    t_end = obsTime + tMax;

    size_t k = 0;
    for (size_t i = 0; i < n; i++) {
      if (squaredRange(xs[i], ys[i], zs[i]) < blind2) {
        continue;
      }
      LidarPoint & p = out[k++];
      p.x = xs[i];
      p.y = ys[i];
      p.z = zs[i];
      p.intensity = is && i < is->size() ? (*is)[i] : 0.f;
      p.t_offset_sec = static_cast<double>(std::clamp((*ts)[i], tMin, tMax) - tMin);
    }
    out.resize(k);
  } else {
    t_beg = obsTime - fallback_scan_period;
    t_end = obsTime;

    size_t k = 0;
    for (size_t i = 0; i < n; i++) {
      const double r2 = static_cast<double>(xs[i]) * xs[i] + static_cast<double>(ys[i]) * ys[i] +
                        static_cast<double>(zs[i]) * zs[i];
      if (r2 < blind2) {
        continue;
      }
      LidarPoint & p = out[k++];
      p.x = xs[i];
      p.y = ys[i];
      p.z = zs[i];
      p.intensity = is && i < is->size() ? (*is)[i] : 0.f;

      // Azimuth in [0, 2*pi), 0 at the scan start.
      const double azimuth = std::atan2(static_cast<double>(ys[i]), static_cast<double>(xs[i]));
      const double azimuth01 = (azimuth + M_PI) / (2.0 * M_PI);
      p.t_offset_sec = azimuth01 * fallback_scan_period;
    }
    out.resize(k);
  }

  return out;
}

double scanEndTime(
  const mrpt::obs::CObservationPointCloud & obs, double blind, bool ignorePointTimestamps)
{
  const double obsTime = mrpt::Clock::toDouble(obs.timestamp);
  if (!obs.pointcloud || ignorePointTimestamps) {
    return obsTime;
  }
  const auto * ts =
    obs.pointcloud->getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
  if (!ts || ts->empty() || ts->size() != obs.pointcloud->size()) {
    return obsTime;
  }
  const auto & xs = obs.pointcloud->getPointsBufferRef_x();
  const auto & ys = obs.pointcloud->getPointsBufferRef_y();
  const auto & zs = obs.pointcloud->getPointsBufferRef_z();
  const double blind2 = blind * blind;
  bool anyValid = false;
  float tMax = 0.0f;
  for (size_t i = 0; i < ts->size(); i++) {
    if (!isValidReturn(squaredRange(xs[i], ys[i], zs[i]), blind2)) {
      continue;
    }
    tMax = anyValid ? std::max(tMax, (*ts)[i]) : (*ts)[i];
    anyValid = true;
  }
  return obsTime + static_cast<double>(tMax);
}

mrpt::obs::CObservationPointCloud::Ptr withTimeOffset(
  const mrpt::obs::CObservationPointCloud & obs, double offsetSec)
{
  auto out = std::make_shared<mrpt::obs::CObservationPointCloud>(obs);
  out->timestamp +=
    std::chrono::duration_cast<mrpt::Clock::duration>(std::chrono::duration<double>(offsetSec));
  return out;
}

glim_core::ImuSample toGlimImu(const mrpt::obs::CObservationIMU & obs)
{
  glim_core::ImuSample s;
  s.t = mrpt::Clock::toDouble(obs.timestamp);
  s.acc = Eigen::Vector3d(
    obs.get(mrpt::obs::IMU_X_ACC), obs.get(mrpt::obs::IMU_Y_ACC), obs.get(mrpt::obs::IMU_Z_ACC));
  s.gyro = Eigen::Vector3d(
    obs.get(mrpt::obs::IMU_WX), obs.get(mrpt::obs::IMU_WY), obs.get(mrpt::obs::IMU_WZ));
  return s;
}

mrpt::maps::CPointsMap::Ptr toMrptPointsMap(const XYZIPointVector & points)
{
  auto out = mrpt::maps::CSimplePointsMap::Create();
  out->reserve(points.size());
  for (const auto & p : points) {
    out->insertPointFast(p.x, p.y, p.z);
  }
  return out;
}

}  // namespace mola
