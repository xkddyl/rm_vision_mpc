#include <cassert>
#include <iostream>
#include <limits>
#include "rm_serial_driver/mpc_frame_diagnostics.hpp"
#include "rm_serial_driver/trajectory_packet.hpp"
using namespace rm_serial_driver;

int main(int argc, char **)
{
  unsigned checks=0;
  const auto check=[&](bool ok) {++checks; assert(ok);};
  ReferenceTarget target;
  target.x=3; target.radius_1=.2; target.radius_2=.25; target.armors_num=4;
  ReferenceConfig config; config.mode=AimReferenceMode::LineOfSight;
  ReferenceTrace trace;
  auto reference=build_reference_window(target,.01,config,&trace);
  check(reference.size()==100 && trace.armor_indices.size()==100);
  for (std::size_t k=0;k<reference.size();++k) {
    check(reference[k].yaw==0 && reference[k].pitch==0 && trace.armor_indices[k]==0);
  }
  auto without_trace=build_reference_window(target,.01,config);
  check(without_trace.size()==reference.size());
  target.z=.2;
  reference=build_reference_window(target,.01,config,&trace);
  check(std::abs(reference[50].pitch+std::atan2(.2,2.8))<1e-12);
  check(json_string("\"\\\n")=="\"\\\"\\\\\\u000a\"");
  check(json_number(std::numeric_limits<double>::quiet_NaN())=="null");
  check(json_number(std::numeric_limits<double>::infinity())=="null");

  for (unsigned index=0;index<9;++index) {
    MpcFrameDiagnostics f;
    f.run_id="test-run"; f.frame_id=index+1; f.target_id="armor\"\\\n";
    f.origin_steady_ns=1000000000ULL+index*22000000ULL;
    f.config=config; f.target=target; f.tracking=true; f.message_age=.01;
    f.elapsed_ms=5.; f.wire.sequence=static_cast<std::uint16_t>(65534+index);
    f.wire.host_ms=0xfffffff0u+index*22;
    if (index==1) {f.config.mode=AimReferenceMode::Ballistic;}
    if (index==2) {f.tracking=false;}
    if (index==3) {f.message_age=.051;}
    if (index==4) {f.target.armors_num=1;}
    if (index==5) {f.target.x=0; f.target.y=0; f.target.radius_1=f.target.radius_2=0;}
    if (index==6) {f.elapsed_ms=38.;}
    if (index==7) {f.target.x=std::numeric_limits<double>::quiet_NaN();}
    if (index==8) {f.target.x=-3; f.target.y=-1e-7; f.target.radius_1=f.target.radius_2=0;}
    MpcPlanner planner(f.config.horizon,f.config.dt,f.policy.limits,f.weights);
    f.reason="no_tracking_target";
    try {
      if (f.tracking && (f.target.armors_num==2 || f.target.armors_num==3 || f.target.armors_num==4)) {
        const auto error=target_age_error(f.message_age,f.policy);
        if (!error.empty()) {throw std::domain_error(error);}
        f.reference=build_reference_window(f.target,f.message_age,f.config,&f.trace);
        f.plan=planner.solve(f.reference); f.plan_ready=true; f.wire.valid=true;
        f.wire.yaw=static_cast<float>(f.plan.yaw); f.wire.pitch=static_cast<float>(f.plan.pitch);
        f.wire.yaw_speed=static_cast<float>(f.plan.yaw_speed);
        f.wire.pitch_speed=static_cast<float>(f.plan.pitch_speed);
        f.wire.yaw_acc=static_cast<float>(f.plan.yaw_acc);
        f.wire.pitch_acc=static_cast<float>(f.plan.pitch_acc);
        f.reason=f.config.mode==AimReferenceMode::LineOfSight?
          "ok_line_of_sight_world_pitch":"ok_world_pitch";
      } else if (f.tracking) {f.reason="invalid_armor_count";}
    } catch (const std::logic_error & error) {revoke_trajectory(f.wire); f.reason=error.what();}
    const auto error=finalize_world_trajectory(f.wire,f.policy,f.elapsed_ms);
    if (!error.empty()) {f.reason=error;}
    const auto bytes=pack_trajectory(f.wire); f.wire_bytes.assign(bytes.begin(),bytes.end());
    const auto json=frame_json(f);
    check(json.find("\"rc_mode_available\":false")!=std::string::npos);
    check(json.find("\"motor_speed_available\":false")!=std::string::npos);
    check(f.wire_bytes.size()==38);
    if (argc>1) {std::cout<<json<<'\n';}
  }
  if (argc==1) {std::cout<<checks<<" MPC frame checks passed\n";}
}
