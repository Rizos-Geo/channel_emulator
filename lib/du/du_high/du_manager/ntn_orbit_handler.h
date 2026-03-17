/*
 * Basic NTN orbit propagation helper (implementation-defined).
 * Propagates ECEF ephemeris using a simple 2-body integrator in ECI,
 * rotating back to ECEF.
 */

#pragma once

#include "srsran/ran/ntn.h"

namespace srsran {
namespace srs_du {

class ntn_orbit_handler
{
public:
  /// Propagate the given ECEF ephemeris forward by dt_sec seconds using a 2-body ECI model.
  static ecef_coordinates_t propagate(const ecef_coordinates_t& base, double dt_sec);
};

} // namespace srs_du
} // namespace srsran

