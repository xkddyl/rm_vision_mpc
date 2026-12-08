#include <iostream>
#include "rm_serial_driver/mpc_frame_diagnostics.hpp"
#include "rm_serial_driver/reference_state.hpp"
#include "rm_serial_driver/trajectory_packet.hpp"
using namespace rm_serial_driver;
int main(int argc,char **)
{
 MpcPlanner planner(100,.01,{},{});ReferenceState progression;
 for(unsigned i=0;i<96;i++) {
  MpcFrameDiagnostics f;f.run_id="reference-fixture";f.frame_id=i+1;
  f.origin_steady_ns=1000000000ULL+i*22000000ULL+(i>=80?61000000ULL:0);
  if(i==80){planner.reset();progression.reset();}
  f.target_id="3";f.tracking=i!=50;f.config.mode=AimReferenceMode::LineOfSight;
  f.config.feedback_origin=true;f.config.los_hold_tracked_armor=argc>1;
  f.reference_progression=true;f.target.armors_num=4;
  f.target.x=3;f.target.y=i>=20&&i<30?-2.:1.;f.target.z=.8;
  f.target.radius_1=.3;f.target.radius_2=.26;
  f.initial_ready=i!=60;f.initial={.1,-.06,0,0};
  f.initial_error=i==60?"feedback_velocity_warmup":"";
  f.previous_control=planner.control_history();f.message_age=i==70?.051:.01;f.elapsed_ms=7.;
  f.wire.sequence=static_cast<std::uint16_t>(65500+i);f.wire.host_ms=0xfffffff0u+i*22;
  f.wire.ttl_ms=40;f.reason="no_tracking_target";
  try {
   if(f.tracking) {
    auto error=target_age_error(f.message_age,f.policy);
    if(!error.empty())throw std::domain_error(error);
    if(!f.initial_ready)throw std::domain_error(f.initial_error);
    f.reference=build_reference_window(f.target,f.message_age,f.config,&f.trace);
    f.reference_initial=progression.seed(f.origin_steady_ns,f.initial);
    f.reference_initial_ready=true;f.reference_carried=progression.carried();
    f.plan=planner.solve(f.reference,f.reference_initial);f.plan_ready=true;
    f.wire.valid=true;f.wire.yaw=f.plan.yaw;f.wire.pitch=f.plan.pitch;
    f.wire.yaw_speed=f.plan.yaw_speed;f.wire.pitch_speed=f.plan.pitch_speed;
    f.wire.yaw_acc=f.plan.yaw_acc;f.wire.pitch_acc=f.plan.pitch_acc;
    f.reason="ok_line_of_sight_world_pitch";
   } else {planner.reset();progression.reset();}
  }catch(const std::logic_error & e){revoke_trajectory(f.wire);planner.reset();progression.reset();f.reason=e.what();}
  auto error=finalize_world_trajectory(f.wire,f.policy,f.elapsed_ms);
  if(!error.empty()){f.reason=error;planner.reset();progression.reset();}
  if(f.wire.valid)progression.commit(f.origin_steady_ns,{f.wire.yaw,f.wire.pitch,
    f.wire.yaw_speed,f.wire.pitch_speed,f.wire.yaw_acc,f.wire.pitch_acc});
  else progression.reset();
  auto bytes=pack_trajectory(f.wire);f.wire_bytes.assign(bytes.begin(),bytes.end());
  std::cout<<frame_json(f)<<'\n';
 }
}
