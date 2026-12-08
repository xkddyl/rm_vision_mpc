#ifndef RM_SERIAL_DRIVER__MPC_FRAME_DIAGNOSTICS_HPP_
#define RM_SERIAL_DRIVER__MPC_FRAME_DIAGNOSTICS_HPP_

#include <cstdint>
#include <iomanip>
#include <locale>
#include <sstream>
#include <string>
#include "rm_serial_driver/reference_window.hpp"
#include "rm_serial_driver/world_trajectory_contract.hpp"

namespace rm_serial_driver
{
inline std::string json_number(double value)
{
  if (!std::isfinite(value)) {return "null";}
  std::ostringstream s; s.imbue(std::locale::classic()); s<<std::setprecision(17)<<value;
  return s.str();
}
inline std::string json_string(const std::string & value)
{
  std::ostringstream s; s<<'"';
  for (unsigned char c:value) {
    if (c=='"' || c=='\\') {s<<'\\'<<c;}
    else if (c<0x20) {s<<"\\u"<<std::hex<<std::setw(4)<<std::setfill('0')<<unsigned(c)<<std::dec;}
    else {s<<c;}
  }
  s<<'"'; return s.str();
}
inline std::string plan_json(const PlannedState & p)
{
  return "["+json_number(p.yaw)+","+json_number(p.pitch)+","+json_number(p.yaw_speed)+","+
    json_number(p.pitch_speed)+","+json_number(p.yaw_acc)+","+json_number(p.pitch_acc)+"]";
}
struct FeedbackObservation
{
  bool available=false;
  bool rates_available=false;
  std::uint64_t received_steady_ns=0, counter=0;
  double roll=0, pitch=0, yaw=0;
  double roll_rate=0, pitch_rate=0, yaw_rate=0;
  std::uint32_t mcu_time_ms=0;
  std::uint16_t extended_sequence=0;
};
struct MpcFrameDiagnostics
{
  std::string run_id, target_id, reason;
  std::uint64_t frame_id=0, origin_steady_ns=0;
  std::int64_t target_stamp_ns=0;
  bool tracking=false, plan_ready=false, initial_ready=false;
  MpcInitialState initial, raw_initial, reference_initial;
  bool reference_progression=false,reference_carried=false,reference_initial_ready=false;
  bool initial_model_limited=false;
  MpcControlHistory previous_control;
  std::string initial_error;
  double message_age=0, elapsed_ms=0;
  ReferenceTarget target;
  ReferenceConfig config;
  MpcWeights weights;
  WorldTrajectoryPolicy policy;
  FeedbackObservation feedback;
  std::vector<AimReference> reference;
  ReferenceTrace trace;
  PlannedState plan;
  TrajectoryCommand wire;
  std::vector<std::uint8_t> wire_bytes;
};

inline std::string frame_json(const MpcFrameDiagnostics & f)
{
  const auto & t=f.target; const auto & c=f.config; const auto & p=f.policy;
  std::ostringstream s; s.imbue(std::locale::classic());
  s<<"{\"schema\":"<<(c.feedback_origin?(f.reference_progression?3:2):1)<<",\"run_id\":"<<json_string(f.run_id)<<",\"frame_id\":"<<f.frame_id
   <<",\"origin_steady_ns\":"<<f.origin_steady_ns<<",\"target_stamp_ns\":"<<f.target_stamp_ns
   <<",\"message_age_s\":"<<json_number(f.message_age)<<",\"elapsed_ms\":"<<json_number(f.elapsed_ms)
   <<",\"target\":{\"id\":"<<json_string(f.target_id)<<",\"tracking\":"<<(f.tracking?"true":"false")
   <<",\"armors_num\":"<<t.armors_num;
  const char * names[]={"x","y","z","vx","vy","vz","yaw","v_yaw","radius_1","radius_2","dz"};
  const double values[]={t.x,t.y,t.z,t.vx,t.vy,t.vz,t.yaw,t.v_yaw,t.radius_1,t.radius_2,t.dz};
  for (unsigned i=0;i<11;++i) {s<<",\""<<names[i]<<"\":"<<json_number(values[i]);}
  s<<"},\"config\":{\"mode\":"<<json_string(c.mode==AimReferenceMode::LineOfSight?"line_of_sight":"ballistic")
   <<",\"horizon\":"<<c.horizon<<",\"dt\":"<<json_number(c.dt)<<",\"delay\":"<<json_number(c.delay)
   <<",\"bullet_speed\":"<<json_number(c.bullet_speed)<<",\"gravity\":"<<json_number(c.gravity)
   <<",\"limits\":["<<json_number(p.limits.yaw_speed)<<','<<json_number(p.limits.pitch_speed)<<','
   <<json_number(p.limits.yaw_acc)<<','<<json_number(p.limits.pitch_acc)<<"]"
   <<",\"weights\":["<<json_number(f.weights.angle)<<','<<json_number(f.weights.speed)<<','
   <<json_number(f.weights.acceleration)<<','<<json_number(f.weights.acceleration_delta)<<"]"
   <<",\"ttl_ms\":"<<p.ttl_ms<<",\"transport_age_ms\":"<<p.transport_age_ms
   <<",\"pitch_min\":"<<json_number(p.pitch_min)<<",\"pitch_max\":"<<json_number(p.pitch_max)
   <<",\"target_timeout_ms\":"<<json_number(p.target_timeout_ms)
   <<",\"feedback_origin\":"<<(c.feedback_origin?"true":"false")
   <<",\"reference_progression\":"<<(f.reference_progression?"true":"false")
   <<",\"los_hold_tracked_armor\":"<<(c.los_hold_tracked_armor?"true":"false")<<"},";
  s<<"\"initial_state\":";
  if (f.initial_ready) {
    s<<'['<<json_number(f.initial.yaw)<<','<<json_number(f.initial.pitch)<<','
     <<json_number(f.initial.yaw_speed)<<','<<json_number(f.initial.pitch_speed)<<']';
  } else {s<<"null";}
  s<<",\"reference_initial\":";
  if(f.reference_initial_ready) {
    s<<'['<<json_number(f.reference_initial.yaw)<<','<<json_number(f.reference_initial.pitch)<<','
     <<json_number(f.reference_initial.yaw_speed)<<','<<json_number(f.reference_initial.pitch_speed)<<']';
  } else {s<<"null";}
  s<<",\"reference_carried\":"<<(f.reference_carried?"true":"false");
  s<<",\"initial_error\":"<<json_string(f.initial_error)
   <<",\"initial_velocity_source\":"<<json_string(c.feedback_origin?"5A_host_time_bounded_observer":"legacy_reference_difference")
   <<",\"raw_initial_velocity\":["<<json_number(f.raw_initial.yaw_speed)<<','<<json_number(f.raw_initial.pitch_speed)<<']'
   <<",\"initial_model_limited\":"<<(f.initial_model_limited?"true":"false")
   <<",\"previous_control\":["
   <<(f.previous_control.valid?1:0)<<','<<json_number(f.previous_control.yaw_acc)<<','
   <<json_number(f.previous_control.pitch_acc)<<"],\"reference\":[";
  for (std::size_t i=0;i<f.reference.size();++i) {
    if (i) {s<<',';} s<<'['<<json_number(f.reference[i].yaw)<<','<<json_number(f.reference[i].pitch)<<']';
  }
  s<<"],\"armor_indices\":[";
  for (std::size_t i=0;i<f.trace.armor_indices.size();++i) {if (i) {s<<',';} s<<f.trace.armor_indices[i];}
  s<<"],\"plan\":"<<(f.plan_ready?plan_json(f.plan):"null")<<",\"wire\":{\"valid\":"
   <<(f.wire.valid?"true":"false")<<",\"sequence\":"<<f.wire.sequence<<",\"host_ms\":"<<f.wire.host_ms
   <<",\"age_ms\":"<<f.wire.age_ms<<",\"ttl_ms\":"<<f.wire.ttl_ms<<",\"state\":["
   <<json_number(f.wire.yaw)<<','<<json_number(f.wire.pitch)<<','<<json_number(f.wire.yaw_speed)<<','
   <<json_number(f.wire.pitch_speed)<<','<<json_number(f.wire.yaw_acc)<<','<<json_number(f.wire.pitch_acc)
   <<"],\"hex\":\"";
  for (auto b:f.wire_bytes) {s<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(b);}
  s<<std::dec<<"\",\"write_complete\":true,\"mcu_ack_available\":false},\"feedback\":{\"available\":"
   <<(f.feedback.available?"true":"false")<<",\"counter\":"<<f.feedback.counter
   <<",\"received_steady_ns\":"<<f.feedback.received_steady_ns<<",\"rpy\":["
   <<json_number(f.feedback.roll)<<','<<json_number(f.feedback.pitch)<<','<<json_number(f.feedback.yaw)
   <<"],\"transport_age_ms\":";
  if (f.feedback.available && f.origin_steady_ns>=f.feedback.received_steady_ns) {
    s<<json_number(double(f.origin_steady_ns-f.feedback.received_steady_ns)/1e6);
  } else {s<<"null";}
  s<<",\"rate_available\":"<<(f.feedback.rates_available?"true":"false")
   <<",\"rpy_rate\":["<<json_number(f.feedback.roll_rate)<<','
   <<json_number(f.feedback.pitch_rate)<<','<<json_number(f.feedback.yaw_rate)
   <<"],\"mcu_time_ms\":"<<f.feedback.mcu_time_ms
   <<",\"extended_sequence\":"<<f.feedback.extended_sequence
   <<",\"motor_speed_available\":false,\"imu_sample_age_available\":false,\"rc_mode_available\":false}"
   <<",\"reason\":"<<json_string(f.reason)<<'}';
  return s.str();
}
}  // namespace rm_serial_driver
#endif
