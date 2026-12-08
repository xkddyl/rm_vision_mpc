#ifndef RM_SERIAL_DRIVER__FEEDBACK_STATE_HPP_
#define RM_SERIAL_DRIVER__FEEDBACK_STATE_HPP_
#include <cmath>
#include <cstdint>
#include <deque>
#include <stdexcept>
#include "rm_serial_driver/mpc_planner.hpp"
namespace rm_serial_driver
{
// 5A has quantized angles and no sensor time or gyro velocity. This is a host-
// arrival-time estimate, not a new sensor field. The MCU retains its own IMU gate.
class FeedbackStateEstimator
{
public:
  explicit FeedbackStateEstimator(MpcLimits limits={}): limits_(limits) {}
  void clear()
  {
    samples_.clear(); ready_=false; direct_rates_=false;
    output_ns_=0; limited_=false;
  }
  bool model_limited() const {return limited_;}
  MpcInitialState raw_fit() const {return raw_;}
  void add(std::uint64_t ns,double yaw,double pitch)
  {
    direct_rates_=false;
    if (!std::isfinite(yaw) || !std::isfinite(pitch)) {clear(); return;}
    if (!samples_.empty()) {
      const auto & last=samples_.back();
      if (ns<=last.ns) {clear(); return;}
      const double dt=double(ns-last.ns)*1e-9;
      const double dy=std::remainder(yaw-last.yaw,2.0*std::acos(-1.0));
      // A queued burst cannot provide real sample timing. Rewarm on spaced data.
      if (dt<.005 || dt>.030 ||
        std::abs(dy)>limits_.yaw_speed*dt+.010001 ||
        std::abs(pitch-last.pitch)>limits_.pitch_speed*dt+.010001)
      {clear();}
      else {yaw=last.yaw+dy;}
    }
    samples_.push_back({ns,yaw,pitch});
    while (samples_.size()>1 && ns-samples_.front().ns>50000000ULL) {samples_.pop_front();}
    ready_=samples_.size()>=3 && ns-samples_.front().ns>=20000000ULL;
  }
  void add_measured(
    std::uint64_t ns,double yaw,double pitch,double yaw_speed,double pitch_speed)
  {
    if (!std::isfinite(yaw) || !std::isfinite(pitch) ||
      !std::isfinite(yaw_speed) || !std::isfinite(pitch_speed) ||
      std::abs(yaw_speed)>limits_.yaw_speed ||
      std::abs(pitch_speed)>limits_.pitch_speed)
    {
      clear();
      return;
    }
    raw_={std::remainder(yaw,2.0*std::acos(-1.0)),pitch,yaw_speed,pitch_speed};
    output_=raw_;
    output_ns_=ns;
    limited_=false;
    ready_=true;
    direct_rates_=true;
  }
  MpcInitialState at(std::uint64_t now_ns)
  {
    if (!ready_) {throw std::domain_error("feedback_velocity_warmup");}
    if (direct_rates_) {
      if (now_ns<output_ns_ || now_ns-output_ns_>20000000ULL) {
        throw std::domain_error("feedback_transport_stale");
      }
      const double dt=double(now_ns-output_ns_)*1e-9;
      return {
        std::remainder(output_.yaw+output_.yaw_speed*dt,2.0*std::acos(-1.0)),
        output_.pitch+output_.pitch_speed*dt,
        output_.yaw_speed,output_.pitch_speed};
    }
    const auto last=samples_.back().ns;
    if (now_ns<last || now_ns-last>20000000ULL) {
      throw std::domain_error("feedback_transport_stale");
    }
    double mt=0,my=0,mp=0;
    for (const auto & s:samples_) {mt+=double(s.ns-samples_.front().ns)*1e-9; my+=s.yaw; mp+=s.pitch;}
    const double n=double(samples_.size());mt/=n;my/=n;mp/=n;
    double variance=0,ycov=0,pcov=0;
    for (const auto & s:samples_) {
      const double t=double(s.ns-samples_.front().ns)*1e-9-mt;
      variance+=t*t;ycov+=t*(s.yaw-my);pcov+=t*(s.pitch-mp);
    }
    const double vy=ycov/variance,vp=pcov/variance;
    if (!std::isfinite(vy) || !std::isfinite(vp) ||
      std::abs(vy)>limits_.yaw_speed || std::abs(vp)>limits_.pitch_speed)
    {throw std::domain_error("feedback_estimated_speed_out_of_range");}
    const double t=double(now_ns-samples_.front().ns)*1e-9-mt;
    const double pi2=2.0*std::acos(-1.0);
    raw_={std::remainder(my+vy*t,pi2),mp+vp*t,vy,vp};
    limited_=false;
    if (output_ns_ && now_ns<output_ns_) {throw std::domain_error("feedback_clock_reversed");}
    if (output_ns_ && now_ns==output_ns_) {return output_;}
    if (output_ns_ && now_ns-output_ns_<=40000000ULL) {
      const double dt=double(now_ns-output_ns_)*1e-9;
      // A bounded observer, not measured gyro feedback: correct drift through
      // velocity over the existing 50 ms observation window. Position itself
      // never receives an instantaneous correction while this state is live.
      const double ey=std::remainder(raw_.yaw-output_.yaw-output_.yaw_speed*dt,pi2);
      const double ep=raw_.pitch-output_.pitch-output_.pitch_speed*dt;
      const auto bound=[](double v,double lo,double hi) {return std::fmax(lo,std::fmin(hi,v));};
      const double next_y=bound(bound(vy+ey/.05,-limits_.yaw_speed,limits_.yaw_speed),
        output_.yaw_speed-limits_.yaw_acc*dt,output_.yaw_speed+limits_.yaw_acc*dt);
      const double next_p=bound(bound(vp+ep/.05,-limits_.pitch_speed,limits_.pitch_speed),
        output_.pitch_speed-limits_.pitch_acc*dt,output_.pitch_speed+limits_.pitch_acc*dt);
      output_.yaw=std::remainder(output_.yaw+.5*(output_.yaw_speed+next_y)*dt,pi2);
      output_.pitch+=.5*(output_.pitch_speed+next_p)*dt;
      output_.yaw_speed=next_y;output_.pitch_speed=next_p;
      limited_=std::abs(next_y-vy)>1e-12 || std::abs(next_p-vp)>1e-12;
      if (std::abs(std::remainder(raw_.yaw-output_.yaw,pi2))>limits_.yaw_speed*.05+.010001 ||
        std::abs(raw_.pitch-output_.pitch)>limits_.pitch_speed*.05+.010001)
      {clear();throw std::domain_error("feedback_observer_inconsistent");}
    } else {output_=raw_;}
    output_ns_=now_ns;return output_;
  }
private:
  struct Sample {std::uint64_t ns; double yaw,pitch;};
  MpcLimits limits_;
  std::deque<Sample> samples_;
  bool ready_=false,limited_=false;
  bool direct_rates_=false;
  std::uint64_t output_ns_=0;
  MpcInitialState output_,raw_;
};
}  // namespace rm_serial_driver
#endif
