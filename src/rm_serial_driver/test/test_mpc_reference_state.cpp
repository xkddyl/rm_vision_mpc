#include <cassert>
#include <cmath>
#include <iostream>
#include "rm_serial_driver/reference_state.hpp"
using namespace rm_serial_driver;
int main()
{
 unsigned checks=0;const auto check=[&](bool ok){checks++;assert(ok);};
 MpcLimits limits;MpcPlanner planner(100,.01,limits,{});ReferenceState state(limits);
 MpcInitialState stationary;std::vector<AimReference> target(100,AimReference(.15,-.08));
 PlannedState last;bool have=false;std::uint64_t now=1000000000ULL;
 double baseline_max=0;
 for(unsigned i=0;i<100;i++) {
  auto seed=state.seed(now,stationary);auto p=planner.solve(target,seed);
  check(std::abs(p.yaw_speed+.04*p.yaw_acc)<=5+1e-9);
  check(std::abs(p.pitch_speed+.04*p.pitch_acc)<=.6+1e-9);
  if(have){
   check(state.carried());
   check(std::abs(std::remainder(p.yaw-last.yaw,2*std::acos(-1.0)))<=5*.02+1e-8);
   check(std::abs(p.pitch-last.pitch)<=.6*.02+1e-8);
   check(std::abs(p.yaw_speed-last.yaw_speed)<=20*.02+1e-8);
   check(std::abs(p.pitch_speed-last.pitch_speed)<=8*.02+1e-8);
  }
  state.commit(now,p);last=p;have=true;now+=20000000ULL;
 }
 check(last.yaw>.1 && last.pitch<-.05); // Reference moves even while the motor is stuck.
 state.reset();auto seed=state.seed(now,stationary);check(!state.carried()&&seed.yaw==0);
 state.commit(now,last);seed=state.seed(now+40000001ULL,stationary);check(!state.carried()&&seed.yaw==0);
 seed=state.seed(now-1,stationary);check(!state.carried()&&seed.yaw==0);
 // The earlier feedback-every-frame behavior reproduces the collapsed reference.
 planner.reset();
 for(unsigned i=0;i<50;i++){auto p=planner.solve(target,stationary);baseline_max=std::fmax(baseline_max,std::abs(p.yaw));}
 check(baseline_max==0);
 state.reset();last={3.14,0,1,0,0,0};state.commit(now,last);
 seed=state.seed(now+20000000ULL,stationary);check(seed.yaw< -3.12);
 state.reset();last={0,0,4.99,.59,.25,.25};state.commit(now,last);
 seed=state.seed(now+40000000ULL,stationary);check(seed.yaw_speed<=5&&seed.pitch_speed<=.6);
 std::cout<<checks<<" reference-state progression/reset/gap/wrap/limits checks passed\n";
}
