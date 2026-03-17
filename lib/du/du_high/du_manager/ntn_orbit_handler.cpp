/*
 * Basic NTN orbit propagation helper (implementation-defined).
 * Propagates ECEF ephemeris using a simple 2-body integrator in ECI,
 * rotating back to ECEF. No perturbations/Doppler.
 */

#include "ntn_orbit_handler.h"
#include <algorithm>
#include <cmath>

using namespace srsran;
using namespace srsran::srs_du;

namespace {

constexpr double MU_EARTH     = 3.986004418e14;  // m^3/s^2
constexpr double OMEGA_EARTH  = 7.2921150e-5;    // rad/s
constexpr double MAX_STEP_SEC = 0.25;            // integrator step cap

struct vec3 {
  double x, y, z;
  vec3 operator+(const vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  vec3 operator-(const vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  vec3 operator*(double k) const { return {x * k, y * k, z * k}; }
};

inline double norm(const vec3& v)
{
  return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

inline vec3 cross(const vec3& a, const vec3& b)
{
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

inline vec3 accel_two_body(const vec3& r)
{
  const double rn = norm(r);
  const double k  = -MU_EARTH / (rn * rn * rn);
  return {r.x * k, r.y * k, r.z * k};
}

inline vec3 rot_z(const vec3& v, double theta)
{
  const double c = std::cos(theta);
  const double s = std::sin(theta);
  return {c * v.x - s * v.y, s * v.x + c * v.y, v.z};
}

static void rk4_step(vec3& r, vec3& v, double h)
{
  const vec3 a1 = accel_two_body(r);
  const vec3 k1r = v;
  const vec3 k1v = a1;

  const vec3 r2 = r + k1r * (0.5 * h);
  const vec3 v2 = v + k1v * (0.5 * h);
  const vec3 a2 = accel_two_body(r2);
  const vec3 k2r = v2;
  const vec3 k2v = a2;

  const vec3 r3 = r + k2r * (0.5 * h);
  const vec3 v3 = v + k2v * (0.5 * h);
  const vec3 a3 = accel_two_body(r3);
  const vec3 k3r = v3;
  const vec3 k3v = a3;

  const vec3 r4 = r + k3r * h;
  const vec3 v4 = v + k3v * h;
  const vec3 a4 = accel_two_body(r4);
  const vec3 k4r = v4;
  const vec3 k4v = a4;

  r = r + (k1r + k2r * 2.0 + k3r * 2.0 + k4r) * (h / 6.0);
  v = v + (k1v + k2v * 2.0 + k3v * 2.0 + k4v) * (h / 6.0);
}

} // namespace

ecef_coordinates_t ntn_orbit_handler::propagate(const ecef_coordinates_t& base, double dt_sec)
{
  vec3 r_ecef{base.position_x, base.position_y, base.position_z};
  vec3 r_eci = r_ecef;
  vec3 omega{0.0, 0.0, OMEGA_EARTH};
  vec3 v_eci{base.velocity_vx, base.velocity_vy, base.velocity_vz};
  v_eci = v_eci + cross(omega, r_ecef);

  double t_left = dt_sec;
  while (t_left > 0.0) {
    const double h = std::min(MAX_STEP_SEC, t_left);
    rk4_step(r_eci, v_eci, h);
    t_left -= h;
  }

  const double theta = -OMEGA_EARTH * dt_sec;
  vec3 r_ecef_new    = rot_z(r_eci, theta);
  vec3 v_ecef_new    = rot_z(v_eci, theta) - cross(omega, r_ecef_new);

  ecef_coordinates_t out = base;
  out.position_x         = r_ecef_new.x;
  out.position_y         = r_ecef_new.y;
  out.position_z         = r_ecef_new.z;
  out.velocity_vx        = v_ecef_new.x;
  out.velocity_vy        = v_ecef_new.y;
  out.velocity_vz        = v_ecef_new.z;
  return out;
}
