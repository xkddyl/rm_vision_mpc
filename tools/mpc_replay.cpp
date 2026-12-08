// Offline only: production geometry, solver, A6 policy and packer; no ROS/USB.
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include "rm_serial_driver/mpc_frame_diagnostics.hpp"
#include "rm_serial_driver/feedback_state.hpp"
#include "rm_serial_driver/reference_state.hpp"
#include "rm_serial_driver/trajectory_packet.hpp"
using namespace rm_serial_driver;
int main(int argc,char ** argv)
{
  const bool reference_replan=argc>1 && std::string(argv[1])=="--replan-reference";
  const bool replan=reference_replan || (argc>1 && std::string(argv[1])=="--replan-feedback");
  ReferenceState progression;
  FeedbackStateEstimator estimator;
  MpcControlHistory history;
  std::uint64_t last_feedback=0,last_origin=0;
  std::string line;
  while (std::getline(std::cin,line)) {
    try {
      std::istringstream input(line); std::vector<std::string> tokens; std::string token;
      while (input>>token) {tokens.push_back(token);}
      std::size_t index=0;
      const auto number=[&]() {return std::stod(tokens.at(index++));};
      const auto integer=[&]() {return std::stoull(tokens.at(index++));};
      MpcFrameDiagnostics f;
      f.frame_id=integer(); f.config.horizon=integer(); f.config.dt=number();
      f.config.delay=number(); f.config.bullet_speed=number(); f.config.gravity=number();
      f.config.mode=integer()?AimReferenceMode::LineOfSight:AimReferenceMode::Ballistic;
      f.message_age=number(); f.tracking=integer(); f.target.armors_num=integer();
      f.target.x=number(); f.target.y=number(); f.target.z=number();
      f.target.vx=number(); f.target.vy=number(); f.target.vz=number();
      f.target.yaw=number(); f.target.v_yaw=number();
      f.target.radius_1=number(); f.target.radius_2=number(); f.target.dz=number();
      f.policy.limits.yaw_speed=number(); f.policy.limits.pitch_speed=number();
      f.policy.limits.yaw_acc=number(); f.policy.limits.pitch_acc=number();
      f.weights.angle=number(); f.weights.speed=number();
      f.weights.acceleration=number(); f.weights.acceleration_delta=number();
      f.policy.ttl_ms=integer(); f.policy.transport_age_ms=integer();
      f.policy.pitch_min=number(); f.policy.pitch_max=number();
      f.policy.target_timeout_ms=number(); f.elapsed_ms=number();
      f.wire.sequence=static_cast<std::uint16_t>(integer());
      f.wire.host_ms=static_cast<std::uint32_t>(integer());
      f.config.feedback_origin=integer();f.initial_ready=integer();
      f.initial.yaw=number();f.initial.pitch=number();
      f.initial.yaw_speed=number();f.initial.pitch_speed=number();
      f.previous_control.valid=integer();f.previous_control.yaw_acc=number();
      f.previous_control.pitch_acc=number();f.initial_error=tokens.at(index++);
      if (f.initial_error=="-") {f.initial_error.clear();}
      f.origin_steady_ns=integer();f.feedback.available=integer();
      f.feedback.counter=integer();f.feedback.received_steady_ns=integer();
      f.feedback.yaw=number();f.feedback.pitch=number();
      if(index<tokens.size()) {
        f.reference_progression=integer();f.reference_initial_ready=integer();
        f.reference_initial.yaw=number();f.reference_initial.pitch=number();
        f.reference_initial.yaw_speed=number();f.reference_initial.pitch_speed=number();
        f.reference_carried=integer();
      }
      if(index<tokens.size()) {f.config.los_hold_tracked_armor=integer();}
      if (index!=tokens.size()) {throw std::invalid_argument("extra replay columns");}
      if (replan) {
        if (last_origin && (f.origin_steady_ns<=last_origin ||
          f.origin_steady_ns-last_origin>static_cast<std::uint64_t>(f.policy.ttl_ms)*1000000ULL)) {
          history={};progression.reset();
        }
        if (!reference_replan && f.feedback.available && f.feedback.counter!=last_feedback) {
          estimator.add(f.feedback.received_steady_ns,f.feedback.yaw,f.feedback.pitch);
          last_feedback=f.feedback.counter;
        }
        f.config.feedback_origin=true;f.previous_control=history;
        if (!reference_replan) {
        f.initial_ready=false;f.initial_error.clear();
        try {f.initial=estimator.at(f.origin_steady_ns);f.initial_ready=true;
          f.raw_initial=estimator.raw_fit();f.initial_model_limited=estimator.model_limited();}
        catch (const std::domain_error & e) {f.initial_error=e.what();}
        }
        f.reference_progression=reference_replan;
        last_origin=f.origin_steady_ns;
      }
      f.reason="no_tracking_target";
      validate_world_policy(f.policy,"world");
      MpcPlanner planner(f.config.horizon,f.config.dt,f.policy.limits,f.weights,f.policy.ttl_ms*.001);
      planner.restore_control_history(f.previous_control);
      try {
        if (f.tracking && (f.target.armors_num==2 || f.target.armors_num==3 || f.target.armors_num==4)) {
          const auto error=target_age_error(f.message_age,f.policy);
          if (!error.empty()) {throw std::domain_error(error);}
          if (f.config.feedback_origin && !f.initial_ready) {throw std::domain_error(f.initial_error);}
          f.reference=build_reference_window(f.target,f.message_age,f.config,&f.trace);
          if(reference_replan) {
            f.reference_initial=progression.seed(f.origin_steady_ns,f.initial);
            f.reference_initial_ready=true;f.reference_carried=progression.carried();
          }
          if(f.reference_progression && !f.reference_initial_ready) {
            throw std::domain_error("missing_reference_initial");
          }
          f.plan=f.config.feedback_origin?planner.solve(f.reference,
            f.reference_progression?f.reference_initial:f.initial):planner.solve(f.reference); f.plan_ready=true;
          f.wire.valid=true;
          f.wire.yaw=static_cast<float>(f.plan.yaw); f.wire.pitch=static_cast<float>(f.plan.pitch);
          f.wire.yaw_speed=static_cast<float>(f.plan.yaw_speed);
          f.wire.pitch_speed=static_cast<float>(f.plan.pitch_speed);
          f.wire.yaw_acc=static_cast<float>(f.plan.yaw_acc);
          f.wire.pitch_acc=static_cast<float>(f.plan.pitch_acc);
          f.reason=f.config.mode==AimReferenceMode::LineOfSight?
            "ok_line_of_sight_world_pitch":"ok_world_pitch";
        } else if (f.tracking) {f.reason="invalid_armor_count";}
      } catch (const std::logic_error & ex) {revoke_trajectory(f.wire); f.reason=ex.what();}
      const auto error=finalize_world_trajectory(f.wire,f.policy,f.elapsed_ms);
      if (!error.empty()) {f.reason=error;}
      if (replan) {
        history=f.wire.valid?planner.control_history():MpcControlHistory{};
        if(reference_replan && f.wire.valid) {
          progression.commit(f.origin_steady_ns,{f.wire.yaw,f.wire.pitch,f.wire.yaw_speed,
            f.wire.pitch_speed,f.wire.yaw_acc,f.wire.pitch_acc});
        } else {progression.reset();}
      }
      const auto bytes=pack_trajectory(f.wire);
      f.wire_bytes.assign(bytes.begin(),bytes.end());
      std::cout<<frame_json(f)<<'\n';
    } catch (const std::exception & ex) {std::cerr<<ex.what()<<'\n'; return 1;}
  }
}
