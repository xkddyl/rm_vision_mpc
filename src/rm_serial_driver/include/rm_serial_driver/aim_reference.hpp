#ifndef RM_SERIAL_DRIVER__AIM_REFERENCE_HPP_
#define RM_SERIAL_DRIVER__AIM_REFERENCE_HPP_

#include <cmath>
#include <stdexcept>
#include <string>
#include "rm_serial_driver/mpc_planner.hpp"

namespace rm_serial_driver
{
enum class AimReferenceMode {Ballistic, LineOfSight};

inline AimReferenceMode parse_reference_mode(const std::string & mode)
{
  if (mode == "ballistic") {return AimReferenceMode::Ballistic;}
  if (mode == "line_of_sight") {return AimReferenceMode::LineOfSight;}
  throw std::invalid_argument("aim.reference_mode must be ballistic or line_of_sight");
}

// Camera/processing/control delay remains relevant even without projectile flight.
inline double reference_prediction_time(
  double age, double delay, double horizon_offset, double flight, AimReferenceMode mode)
{
  return age + delay + horizon_offset + (mode == AimReferenceMode::Ballistic ? flight : 0.0);
}

inline AimReference make_aim_reference(
  double x, double y, double z, AimReferenceMode mode, double bullet_speed, double gravity)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    throw std::domain_error("non-finite aim position");
  }
  const double horizontal = std::hypot(x, y);
  if (horizontal < 0.05) {throw std::domain_error("target is too close");}
  double elevation;
  if (mode == AimReferenceMode::LineOfSight) {
    elevation = std::atan2(z, horizontal);
  } else {
    if (!std::isfinite(bullet_speed) || bullet_speed <= 1.0 ||
      !std::isfinite(gravity) || gravity <= 0.0)
    {
      throw std::domain_error("invalid ballistic configuration");
    }
    const double v2 = bullet_speed * bullet_speed;
    const double discriminant = v2 * v2 - gravity *
      (gravity * horizontal * horizontal + 2.0 * z * v2);
    if (!std::isfinite(discriminant) || discriminant <= 0.0) {
      throw std::domain_error("target has no ballistic solution");
    }
    elevation = std::atan((v2 - std::sqrt(discriminant)) / (gravity * horizontal));
  }
  // Preserve the existing world/5A Pitch convention. No DM mechanical conversion here.
  return {std::atan2(y, x), -elevation};
}
}  // namespace rm_serial_driver
#endif
