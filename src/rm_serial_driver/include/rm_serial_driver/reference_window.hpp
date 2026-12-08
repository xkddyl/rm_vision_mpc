#ifndef RM_SERIAL_DRIVER__REFERENCE_WINDOW_HPP_
#define RM_SERIAL_DRIVER__REFERENCE_WINDOW_HPP_

#include <limits>
#include <vector>
#include "rm_serial_driver/aim_reference.hpp"

namespace rm_serial_driver
{
struct ReferenceTarget
{
  double x=0, y=0, z=0, vx=0, vy=0, vz=0;
  double yaw=0, v_yaw=0, radius_1=0, radius_2=0, dz=0;
  int armors_num=0;
};
struct ReferenceConfig
{
  std::size_t horizon=100;
  double dt=.01, delay=.03, bullet_speed=25, gravity=9.80665;
  AimReferenceMode mode=AimReferenceMode::Ballistic;
  bool feedback_origin=false;
  bool los_hold_tracked_armor=false; // Explicit bench mode; disabled by default.
  int locked_armor=-1; // -1 selects once from the current target sample.
};
struct ReferenceTrace {std::vector<int> armor_indices;};

// Shared by production and the offline replay. Geometry, iteration count,
// schema-1 centered window remains available for archived replay. Production
// uses a forward window, one physical candidate, and an observed initial state.
inline std::vector<AimReference> build_reference_window(
  const ReferenceTarget & target, double message_age, const ReferenceConfig & config,
  ReferenceTrace * trace=nullptr)
{
  std::vector<AimReference> reference;
  reference.reserve(config.horizon);
  if (trace) {trace->armor_indices.clear(); trace->armor_indices.reserve(config.horizon);}
  if (config.los_hold_tracked_armor) {
    if (config.mode!=AimReferenceMode::LineOfSight || !config.feedback_origin) {
      throw std::invalid_argument("held LOS requires line_of_sight and feedback-origin execution");
    }
    // Tracker::getArmorPositionFromState: index zero is the currently tracked
    // armor. This bench mode holds this frame's LOS across the optimization
    // horizon; it neither selects another armor nor extrapolates its orbit.
    // Every fresh target frame replaces it. TTL/revocation remain caller-owned.
    for (double v : {target.x,target.y,target.z,target.vx,target.vy,target.vz,
      target.yaw,target.v_yaw,target.radius_1,target.radius_2,target.dz,message_age}) {
      if (!std::isfinite(v)) {throw std::domain_error("non-finite held LOS target");}
    }
    if (target.radius_1<0 || message_age<0) {throw std::domain_error("invalid held LOS target");}
    const auto aim=make_aim_reference(target.x-target.radius_1*std::cos(target.yaw),
      target.y-target.radius_1*std::sin(target.yaw),target.z,config.mode,
      config.bullet_speed,config.gravity);
    reference.assign(config.horizon,aim);
    if (trace) {trace->armor_indices.assign(config.horizon,0);}
    return reference;
  }
  struct Point {double x,y,z; int armor;};
  const auto point_at = [&](double offset,int forced) {
    double flight=0, x=0, y=0, z=0;
    int selected=-1;
    const unsigned iterations=config.mode==AimReferenceMode::Ballistic ? 3u : 1u;
    for (unsigned iteration=0; iteration<iterations; ++iteration) {
      const double t=reference_prediction_time(message_age, config.delay,
        offset,
        flight, config.mode);
      const double center_x=target.x+target.vx*t;
      const double center_y=target.y+target.vy*t;
      const double center_z=target.z+target.vz*t;
      double best_distance=std::numeric_limits<double>::infinity();
      for (int armor=forced<0?0:forced; armor<(forced<0?target.armors_num:forced+1); ++armor) {
        const double armor_yaw=target.yaw+target.v_yaw*t+
          armor*2.0*std::acos(-1.0)/target.armors_num;
        const bool alternate=target.armors_num==4 && (armor & 1);
        const double radius=alternate ? target.radius_2 : target.radius_1;
        const double candidate_x=center_x-radius*std::cos(armor_yaw);
        const double candidate_y=center_y-radius*std::sin(armor_yaw);
        const double candidate_z=center_z+(alternate ? target.dz : 0.0);
        const double distance=candidate_x*candidate_x+candidate_y*candidate_y+
          candidate_z*candidate_z;
        if (distance<best_distance) {
          best_distance=distance; x=candidate_x; y=candidate_y; z=candidate_z;
          selected=armor;
        }
      }
      if (config.mode==AimReferenceMode::Ballistic) {
        flight=std::hypot(std::hypot(x,y),z)/config.bullet_speed;
      }
    }
    return Point{x,y,z,selected};
  };
  // Select one physical armor at the current reference time and hold that
  // identity across the whole horizon. Re-selecting the nearest armor for every
  // point can turn a plate switch into a false angular velocity/acceleration.
  if (target.armors_num <= 0) {
    throw std::invalid_argument("reference target has no armors");
  }
  if (config.locked_armor >= target.armors_num) {
    throw std::invalid_argument("locked armor is outside the target");
  }
  const int fixed=config.locked_armor >= 0 ? config.locked_armor : point_at(0.0,-1).armor;
  if (fixed < 0) {
    throw std::domain_error("reference target armor selection failed");
  }
  for (std::size_t k=0; k<config.horizon; ++k) {
    const double offset=config.feedback_origin ? (static_cast<double>(k)+1.0)*config.dt :
      (static_cast<double>(k)-static_cast<double>(config.horizon/2))*config.dt;
    const auto p=point_at(offset,fixed);
    reference.push_back(make_aim_reference(p.x,p.y,p.z,config.mode,config.bullet_speed,config.gravity));
    if (trace) {trace->armor_indices.push_back(p.armor);}
  }
  return reference;
}
}  // namespace rm_serial_driver
#endif
