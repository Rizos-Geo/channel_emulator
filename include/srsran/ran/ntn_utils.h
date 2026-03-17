/*
 *
 * Copyright 2021-2025 Software Radio Systems Limited
 *
 * This file is part of srsRAN.
 *
 * srsRAN is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as
 * published by the Free Software Foundation, either version 3 of
 * the License, or (at your option) any later version.
 *
 * srsRAN is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Affero General Public License for more details.
 *
 * A copy of the GNU Affero General Public License can be found in
 * the LICENSE file in the top-level directory of this distribution
 * and at http://www.gnu.org/licenses/.
 *
 */

#pragma once

#include "srsran/ran/ntn.h"
#include <cmath>
#include <optional>
#include <tuple>

namespace srsran {

/// NTN utility helpers:
/// - geodetic_to_ecef: convert gateway latitude/longitude/altitude (deg/m) to WGS-84 ECEF meters.
/// - compute_ntn_ta_common_usec: derive feeder-link propagation delay (TA_common) in microseconds using
///   gateway geodetic coordinates and satellite ECEF ephemeris; applies 2x (uplink alignment at gateway), clamps to
///   ASN.1 TA_common bounds; returns nullopt if inputs are missing or ephemeris is not ECEF. This is used to
///   auto-populate SIB19 ta-Common when the config does not provide an explicit value.
/// Convert geodetic (deg, m) to ECEF (m) using WGS-84 ellipsoid.
inline std::tuple<double, double, double> geodetic_to_ecef(const geodetic_coordinates_t& geo)
{
  constexpr double pi = 3.14159265358979323846;
  constexpr double a  = 6378137.0;               // semi-major axis (m)
  constexpr double f  = 1.0 / 298.257223563;     // flattening
  constexpr double e2 = f * (2.0 - f);           // eccentricity squared

  const double lat_rad = geo.latitude * pi / 180.0;
  const double lon_rad = geo.longitude * pi / 180.0;
  const double sin_lat = std::sin(lat_rad);
  const double cos_lat = std::cos(lat_rad);
  const double sin_lon = std::sin(lon_rad);
  const double cos_lon = std::cos(lon_rad);

  const double N = a / std::sqrt(1.0 - e2 * sin_lat * sin_lat);

  const double x = (N + geo.altitude) * cos_lat * cos_lon;
  const double y = (N + geo.altitude) * cos_lat * sin_lon;
  const double z = (N * (1.0 - e2) + geo.altitude) * sin_lat;
  return {x, y, z};
}

/// Compute feeder-link one-way propagation delay (TA common) in microseconds from gateway geodetic coordinates and
/// satellite ECEF position/velocity. Applies 2x (uplink alignment at gateway) and clamps to ASN.1 bounds.
inline double compute_ntn_ta_common_usec(const geodetic_coordinates_t& gateway_geo, const ecef_coordinates_t& sat)
{
  const auto [gw_x, gw_y, gw_z] = geodetic_to_ecef(gateway_geo);
  const double dx               = sat.position_x - gw_x;
  const double dy               = sat.position_y - gw_y;
  const double dz               = sat.position_z - gw_z;
  const double distance_m       = std::sqrt(dx * dx + dy * dy + dz * dz);

  constexpr double c_light_ms   = 299792458.0;  // m/s
  constexpr double nta_unit_us  = 0.004072;     // microseconds per TA unit used in translators
  constexpr double max_ta_units = 66485757.0;   // ASN.1 upper bound

  double ta_us = (distance_m / c_light_ms) * 1e6;
  ta_us *= 2.0; // total feeder-link advance (2x one-way)
  const double max_ta_us = max_ta_units * nta_unit_us;
  if (ta_us > max_ta_us) {
    ta_us = max_ta_us; // avoid exceeding encoding range
  }
  return ta_us;
}

/// Compute TA common drift in microseconds per second (us/s) from gateway geodetic coordinates and satellite ECEF
/// position/velocity. Applies 2x (uplink alignment at gateway) and clamps to ASN.1 bounds.
inline double compute_ntn_ta_common_drift_usec_per_s(const geodetic_coordinates_t& gateway_geo,
                                                     const ecef_coordinates_t& sat)
{
  const auto [gw_x, gw_y, gw_z] = geodetic_to_ecef(gateway_geo);
  const double dx               = sat.position_x - gw_x;
  const double dy               = sat.position_y - gw_y;
  const double dz               = sat.position_z - gw_z;
  const double distance_m       = std::sqrt(dx * dx + dy * dy + dz * dz);
  if (distance_m <= 0.0) {
    return 0.0;
  }

  // Range rate is derivative of distance along the line-of-sight.
  const double range_rate_ms = (dx * sat.velocity_vx + dy * sat.velocity_vy + dz * sat.velocity_vz) / distance_m;

  constexpr double c_light_ms   = 299792458.0;  // m/s
  constexpr double drift_unit_us_per_s = 0.0002; // us/s per TA_common_drift unit (0.2 ns/s)
  constexpr double max_drift_units     = 257303.0; // ASN.1 bound
  const double max_drift_us_per_s      = max_drift_units * drift_unit_us_per_s;

  double drift_us_per_s = (2.0 * range_rate_ms / c_light_ms) * 1e6; // 2x one-way feeder, in us/s
  if (drift_us_per_s > max_drift_us_per_s) {
    drift_us_per_s = max_drift_us_per_s;
  } else if (drift_us_per_s < -max_drift_us_per_s) {
    drift_us_per_s = -max_drift_us_per_s;
  }
  return drift_us_per_s;
}

/// Compute feeder-link one-way propagation delay (TA common) in microseconds from gateway geodetic coordinates and
/// satellite ephemeris. Returns std::nullopt if the required inputs are missing.
inline std::optional<double> compute_ntn_ta_common_usec(const ntn_config& ntn_cfg)
{
  if (!ntn_cfg.ntn_gateway_location.has_value()) {
    return std::nullopt;
  }
  if (!std::holds_alternative<ecef_coordinates_t>(ntn_cfg.ephemeris_info)) {
    return std::nullopt; // Only implemented for ECEF ephemeris.
  }

  const auto gateway_geo = ntn_cfg.ntn_gateway_location.value();
  const auto sat         = std::get<ecef_coordinates_t>(ntn_cfg.ephemeris_info);
  return compute_ntn_ta_common_usec(gateway_geo, sat);
}

} // namespace srsran
