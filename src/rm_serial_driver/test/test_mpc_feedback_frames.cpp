#include <iostream>
#include "rm_serial_driver/mpc_frame_diagnostics.hpp"
#include "rm_serial_driver/trajectory_packet.hpp"
using namespace rm_serial_driver;
int main()
{
  MpcPlanner planner(100,.01,{},{});
  for (unsigned i=0;i<8;i++) {
    MpcFrameDiagnostics f;f.run_id="feedback-fixture";f.frame_id=i+1;
    f.origin_steady_ns=1000000000ULL+i*22000000ULL;
    f.target_id="3";f.tracking=i!=5;f.config.mode=AimReferenceMode::LineOfSight;
    f.config.feedback_origin=true;f.target.armors_num=4;
    f.target.x=3;f.target.y=.3;f.target.z=.2;f.target.radius_1=.3;f.target.radius_2=.26;
    f.initial_ready=i!=3;f.initial={.1,-.06,.2,-.03};
    f.initial_error=i==3?"feedback_velocity_warmup":"";
    f.previous_control=planner.control_history();f.message_age=i==4?.051:.01;f.elapsed_ms=7.;
    f.wire.sequence=static_cast<std::uint16_t>(65534+i);f.wire.host_ms=0xfffffff0u+i*22;
    f.wire.ttl_ms=40;f.reason="no_tracking_target";
    if (i==1) {f.target.y=2.0;}
    if (i==2) {f.target.y=-2.0;}
    try {
      if (f.tracking) {
        auto error=target_age_error(f.message_age,f.policy);
        if (!error.empty()) {throw std::domain_error(error);}
        if (!f.initial_ready) {throw std::domain_error(f.initial_error);}
        f.reference=build_reference_window(f.target,f.message_age,f.config,&f.trace);
        f.plan=planner.solve(f.reference,f.initial);f.plan_ready=true;
        f.wire.valid=true;f.wire.yaw=f.plan.yaw;f.wire.pitch=f.plan.pitch;
        f.wire.yaw_speed=f.plan.yaw_speed;f.wire.pitch_speed=f.plan.pitch_speed;
        f.wire.yaw_acc=f.plan.yaw_acc;f.wire.pitch_acc=f.plan.pitch_acc;
        f.reason="ok_line_of_sight_world_pitch";
      } else {planner.reset();}
    } catch(const std::logic_error & e) {revoke_trajectory(f.wire);planner.reset();f.reason=e.what();}
    auto error=finalize_world_trajectory(f.wire,f.policy,f.elapsed_ms);
    if (!error.empty()) {f.reason=error;planner.reset();}
    auto bytes=pack_trajectory(f.wire);f.wire_bytes.assign(bytes.begin(),bytes.end());
    std::cout<<frame_json(f)<<'\n';
  }
}
