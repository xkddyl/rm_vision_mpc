#ifndef RM_SERIAL_DRIVER__REFERENCE_STATE_HPP_
#define RM_SERIAL_DRIVER__REFERENCE_STATE_HPP_
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include "rm_serial_driver/mpc_planner.hpp"
namespace rm_serial_driver
{
// State of the commanded reference, not an estimate of motor state. The MCU
// must use the matching C-entry reference governor before enabling this path.
class ReferenceState
{
public:
  explicit ReferenceState(MpcLimits limits={},std::uint64_t ttl_ns=40000000ULL)
  : limits_(limits),ttl_ns_(ttl_ns) {}
  void reset() {valid_=carried_=false;}
  bool carried() const {return carried_;}
  MpcInitialState seed(std::uint64_t now,const MpcInitialState & measured)
  {
    carried_=false;
    if (!valid_ || now<=origin_ || now-origin_>ttl_ns_) {reset();return measured;}
    const double dt=double(now-origin_)*1e-9;
    const auto bound=[](double v,double limit) {return std::fmax(-limit,std::fmin(limit,v));};
    carried_=true;
    return {std::remainder(last_.yaw+last_.yaw_speed*dt+.5*last_.yaw_acc*dt*dt,
        2.0*std::acos(-1.0)),
      last_.pitch+last_.pitch_speed*dt+.5*last_.pitch_acc*dt*dt,
      bound(last_.yaw_speed+last_.yaw_acc*dt,limits_.yaw_speed),
      bound(last_.pitch_speed+last_.pitch_acc*dt,limits_.pitch_speed)};
  }
  void commit(std::uint64_t origin,PlannedState sent)
  {
    const double values[]={sent.yaw,sent.pitch,sent.yaw_speed,sent.pitch_speed,sent.yaw_acc,sent.pitch_acc};
    for(double v:values) {if(!std::isfinite(v)){reset();throw std::domain_error("nonfinite_reference_commit");}}
    const float duration=static_cast<float>(ttl_ns_*1e-9);
    const auto within=[](double v,double limit) {return std::abs(static_cast<float>(v))<=static_cast<float>(limit);};
    if(!within(sent.yaw_speed,limits_.yaw_speed)||!within(sent.pitch_speed,limits_.pitch_speed)||
      !within(sent.yaw_acc,limits_.yaw_acc)||!within(sent.pitch_acc,limits_.pitch_acc)||
      !within(sent.yaw_speed+duration*sent.yaw_acc,limits_.yaw_speed)||
      !within(sent.pitch_speed+duration*sent.pitch_acc,limits_.pitch_speed))
    {reset();throw std::domain_error("reference_commit_bounds");}
    origin_=origin;last_=sent;valid_=true;
  }
private:
  MpcLimits limits_;
  std::uint64_t ttl_ns_,origin_=0;
  bool valid_=false,carried_=false;
  PlannedState last_;
};
}
#endif
