#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include "rm_serial_driver/feedback_state.hpp"
#include "rm_serial_driver/reference_window.hpp"
using namespace rm_serial_driver;
int main()
{
  unsigned checks=0;
  const auto check=[&](bool ok) {++checks;assert(ok);};
  MpcPlanner planner(100,.01,{},{});
  std::vector<AimReference> reference(100,AimReference(2.4,-.2));
  auto plan=planner.solve(reference,MpcInitialState{.3,-.1,0,0});
  check(plan.yaw==.3 && plan.pitch==-.1);
  check(plan.yaw_speed==0 && plan.pitch_speed==0);
  check(std::abs(plan.yaw_acc)<=20 && std::abs(plan.pitch_acc)<=8);
  check(plan.yaw_acc>0 && plan.pitch_acc<0);
  for (unsigned i=0;i<20;i++) {
    reference.assign(100,AimReference(i%2?2.4:-2.4,i%2?.3:-.3));
    plan=planner.solve(reference,MpcInitialState{.3,-.1,.2,-.1});
    check(plan.yaw==.3 && plan.pitch==-.1);
    check(plan.yaw_speed==.2 && plan.pitch_speed==-.1);
    check(std::abs(plan.yaw_acc)<=20 && std::abs(plan.pitch_acc)<=8);
  }
  try {planner.solve(reference,MpcInitialState{0,0,5.01,0});check(false);} catch (const std::domain_error &) {check(true);}
  try {planner.solve(reference,MpcInitialState{NAN,0,0,0});check(false);} catch (const std::domain_error &) {check(true);}
  planner.reset();
  const double pi=std::acos(-1.0);
  reference.assign(100,AimReference(-pi+.01,0));plan=planner.solve(reference,MpcInitialState{pi-.01,0,0,0});
  check(std::abs(plan.yaw-(pi-.01))<1e-12 && plan.yaw_acc>0);
  reference.assign(100,AimReference(2.4,.3));
  plan=planner.solve(reference,MpcInitialState{0,0,4.99,.59});
  check(plan.yaw_speed+.04*plan.yaw_acc<=5.0+1e-12);
  check(plan.pitch_speed+.04*plan.pitch_acc<=.6+1e-12);
  // Kinematic solver fixture: acceleration is applied directly. This is not
  // a PID-servo model; reference-state, actual MCU PID and PTY tests cover that interface.
  MpcInitialState plant;planner.reset();reference.assign(100,AimReference(.5,-.1));
  for(unsigned i=0;i<150;i++) {
    plan=planner.solve(reference,plant);
    check(std::abs(plan.yaw-plant.yaw)<1e-12);
    check(std::abs(plan.pitch-plant.pitch)<1e-12);
    check(std::abs(plan.yaw_speed+.04*plan.yaw_acc)<=5.0+1e-9);
    check(std::abs(plan.pitch_speed+.04*plan.pitch_acc)<=.6+1e-9);
    const double dt=.02;
    plant.yaw+=plant.yaw_speed*dt+.5*plan.yaw_acc*dt*dt;
    plant.pitch+=plant.pitch_speed*dt+.5*plan.pitch_acc*dt*dt;
    plant.yaw_speed+=plan.yaw_acc*dt;plant.pitch_speed+=plan.pitch_acc*dt;
  }
  check(std::abs(plant.yaw-.5)<.02 && std::abs(plant.pitch+.1)<.02);
  FeedbackStateEstimator estimator;
  for (unsigned i=0;i<6;i++) estimator.add(1000000000ULL+i*10000000ULL,.3,-.1);
  auto state=estimator.at(1055000000ULL);
  check(std::abs(state.yaw-.3)<1e-12 && std::abs(state.pitch+.1)<1e-12);
  check(std::abs(state.yaw_speed)<1e-12 && std::abs(state.pitch_speed)<1e-12);
  try {estimator.at(1071000000ULL);check(false);} catch (const std::domain_error &) {check(true);}
  estimator.clear();
  for (unsigned i=0;i<6;i++) estimator.add(2000000000ULL+i*10000000ULL,pi-.02+.01*i,-.1+.002*i);
  state=estimator.at(2050000000ULL);
  check(std::abs(state.yaw_speed-1)<1e-9 && std::abs(state.pitch_speed-.2)<1e-9);
  estimator.add(2050100000ULL,0,0);
  try {estimator.at(2050100000ULL);check(false);} catch (const std::domain_error &) {check(true);}
  for (int axis=0;axis<2;axis++) {
    estimator.clear();
    for(unsigned i=0;i<6;i++) estimator.add(3000000000ULL+i*10000000ULL,
      axis?.3:.3+.01*i,axis?-.1+.002*i:-.1);
    state=estimator.at(3050000000ULL);
    check(std::abs(state.yaw_speed-(axis?0.:1.))<1e-8);
    check(std::abs(state.pitch_speed-(axis?.2:0.))<1e-8);
  }
  estimator.clear();
  for(unsigned i=0;i<6;i++) estimator.add(4000000000ULL+i*10000000ULL,.3,-.1);
  estimator.add(4060000000ULL,2.4,-.1);
  try {estimator.at(4060000000ULL);check(false);} catch(const std::domain_error &) {check(true);}
  estimator.add(4050000000ULL,.3,-.1);
  try {estimator.at(4060000000ULL);check(false);} catch(const std::domain_error &) {check(true);}
  estimator.clear();MpcInitialState previous;bool have_previous=false;
  for(unsigned i=0;i<=100;i++) {
    const double time=i*.01;
    estimator.add(5000000000ULL+i*10000000ULL,
      std::round((.3+.4*time)*100)/100,std::round((-.1+.1*time)*100)/100);
    try {
      state=estimator.at(5000000000ULL+i*10000000ULL);
      if(have_previous) {
        check(std::abs(std::remainder(state.yaw-previous.yaw,2*pi))<=5*.01+1e-9);
        check(std::abs(state.pitch-previous.pitch)<=.6*.01+1e-9);
        check(std::abs(state.yaw_speed-previous.yaw_speed)<=20*.01+1e-9);
        check(std::abs(state.pitch_speed-previous.pitch_speed)<=8*.01+1e-9);
      }
      previous=state;have_previous=true;
    } catch(const std::domain_error &){check(i<3);}
  }
  check(std::abs(state.yaw-.7)<.015 && std::abs(state.pitch)<.015);
  ReferenceTarget target;target.x=2.7828149965313775;target.y=1.3148604689125176;target.z=.2984197702391474;
  target.vx=.8446610049068672;target.vy=.04330590136555945;target.vz=.22655902018009288;
  target.yaw=.414841995685395;target.v_yaw=1.7320076494609817;target.radius_1=.30802437676217065;target.radius_2=.26;target.armors_num=4;
  ReferenceConfig config;config.mode=AimReferenceMode::LineOfSight;config.feedback_origin=true;
  ReferenceTrace trace;auto refs=build_reference_window(target,.01,config,&trace);
  check(refs.size()==100);
  for (int armor:trace.armor_indices) check(armor==trace.armor_indices.front());
  planner.reset();plan=planner.solve(refs,MpcInitialState{.39,-.03,0,0});
  check(std::abs(plan.yaw-.39)<1e-12 && std::abs(plan.yaw_acc)<=20);
  std::cout<<checks<<" feedback-origin MPC checks passed\n";
}
