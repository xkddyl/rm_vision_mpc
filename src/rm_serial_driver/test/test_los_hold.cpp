// PC-only reference-source tests; no ROS, serial, motor model or hardware.
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include "rm_serial_driver/reference_window.hpp"
using namespace rm_serial_driver;
int main()
{
  unsigned cases=0;const auto check=[&](bool v){++cases;assert(v);};
  ReferenceConfig c;c.mode=AimReferenceMode::LineOfSight;c.feedback_origin=true;
  ReferenceTarget t;t.x=2.;t.y=.2;t.z=.1;t.yaw=-1.2;t.v_yaw=2.5;
  t.vx=.3;t.vy=-.2;t.vz=.1;t.radius_1=.14;t.radius_2=.26;t.dz=.2;t.armors_num=4;
  check(!c.los_hold_tracked_armor);
  const auto legacy=build_reference_window(t,.01,c);
  check(std::abs(legacy.front().yaw-legacy.back().yaw)>.001);
  auto production=c;production.feedback_origin=false;
  ReferenceTarget moving;moving.x=2.;moving.y=0.;moving.z=.1;moving.yaw=0.;
  moving.v_yaw=4.;moving.radius_1=.8;moving.radius_2=.8;moving.armors_num=4;
  ReferenceTrace production_trace;
  const auto centered=build_reference_window(moving,.01,production,&production_trace);
  check(centered.size()==100 && production_trace.armor_indices.size()==100);
  const int locked=production_trace.armor_indices.front();
  for(int armor:production_trace.armor_indices) {
    check(armor==locked);
  }
  production.locked_armor=2;
  const auto persistent=build_reference_window(moving,.01,production,&production_trace);
  check(persistent.size()==100);
  for(int armor:production_trace.armor_indices) {
    check(armor==2);
  }
  production.locked_armor=4;
  bool bad_lock=false;
  try {build_reference_window(moving,.01,production);}
  catch(const std::invalid_argument &) {bad_lock=true;}
  check(bad_lock);
  c.los_hold_tracked_armor=true;ReferenceTrace trace;
  for(unsigned i=0;i<80;++i) {
    // Keep the tracked plate fixed while the vehicle-model phase and other
    // virtual armors change. It must never select a different virtual plate.
    t.yaw=-3.2+.08*i;t.x=2.+t.radius_1*std::cos(t.yaw);
    t.y=.2+t.radius_1*std::sin(t.yaw);
    const auto ref=build_reference_window(t,.01,c,&trace);
    check(ref.size()==100 && trace.armor_indices.size()==100);
    for(unsigned k=0;k<100;++k) {
      check(trace.armor_indices[k]==0);
      check(std::abs(ref[k].yaw-std::atan2(.2,2.))<1e-12);
      check(std::abs(ref[k].pitch+std::atan2(.1,std::hypot(2.,.2)))<1e-12);
    }
    auto late=c;late.delay=.2;const auto held=build_reference_window(t,.04,late);
    check(held.front().yaw==ref.front().yaw && held.back().pitch==ref.back().pitch);
  }
  for(bool wrong_mode:{false,true}) {
    auto bad=c;if(wrong_mode)bad.mode=AimReferenceMode::Ballistic;else bad.feedback_origin=false;
    bool rejected=false;try{build_reference_window(t,.01,bad);}catch(const std::invalid_argument &){rejected=true;}
    check(rejected);
  }
  for(unsigned i=0;i<12;++i) {
    auto bad=t;double age=.01;const double nan=std::numeric_limits<double>::quiet_NaN();
    double ReferenceTarget::* const fields[]={&ReferenceTarget::x,&ReferenceTarget::y,
      &ReferenceTarget::z,&ReferenceTarget::vx,&ReferenceTarget::vy,&ReferenceTarget::vz,
      &ReferenceTarget::yaw,&ReferenceTarget::v_yaw,&ReferenceTarget::radius_1,
      &ReferenceTarget::radius_2,&ReferenceTarget::dz};
    if(i<11)bad.*fields[i]=nan;else age=nan;
    bool rejected=false;try{build_reference_window(bad,age,c);}catch(const std::domain_error &){rejected=true;}
    check(rejected);
  }
  for(double side:{-1.,1.}) {
    auto target=t;target.x=2.;target.y=side*.5;target.z=.1;target.yaw=0;
    const auto ref=build_reference_window(target,.01,c);
    MpcPlanner planner(100,.01,{},{});const auto result=planner.solve(ref,MpcInitialState{0,0,0,0});
    check(result.yaw==0 && result.yaw_speed==0);
    check(result.yaw_acc*side>0);
    check(std::abs(result.yaw_acc)<=20 && std::abs(result.pitch_acc)<=8);
  }
  std::cout<<cases<<" held LOS reference checks passed\n";
}
