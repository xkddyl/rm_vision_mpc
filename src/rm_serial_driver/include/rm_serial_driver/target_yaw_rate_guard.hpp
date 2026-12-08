#ifndef RM_SERIAL_DRIVER__TARGET_YAW_RATE_GUARD_HPP_
#define RM_SERIAL_DRIVER__TARGET_YAW_RATE_GUARD_HPP_

#include <cmath>
#include <cstdint>
#include <deque>
#include <string>

namespace rm_serial_driver
{
struct TargetYawRateGuardConfig
{
  std::uint64_t reversal_window_ns = 500'000'000ULL;
  std::uint64_t unstable_hold_ns = 300'000'000ULL;
  double reversal_deadband_rad_s = 0.2;
  std::size_t max_reversals = 2;
};

struct TargetYawRateState
{
  double yaw = 0.0;
  double v_yaw = 0.0;
  bool held = false;
};

class TargetYawRateGuard
{
public:
  explicit TargetYawRateGuard(const TargetYawRateGuardConfig & config = {})
  : config_(config) {}

  TargetYawRateState update(
    const std::string & id, int armors_num, double yaw, double v_yaw, std::uint64_t now_ns)
  {
    if (
      !std::isfinite(yaw) || !std::isfinite(v_yaw) || id.empty() || armors_num <= 0) {
      reset();
      return {yaw, v_yaw, false};
    }
    if (id != id_ || armors_num != armors_num_) {
      reset();
      id_ = id;
      armors_num_ = armors_num;
      hold_yaw_ = wrap(yaw);
      seen_ = true;
      update_reversals(v_yaw, now_ns);
      return {yaw, v_yaw, false};
    }
    if (!seen_) {
      hold_yaw_ = wrap(yaw);
      seen_ = true;
    }
    if (sample_seen_ && now_ns < last_sample_ns_) {
      reset();
      id_ = id;
      armors_num_ = armors_num;
      hold_yaw_ = wrap(yaw);
      seen_ = true;
      update_reversals(v_yaw, now_ns);
      return {yaw, v_yaw, false};
    }

    const auto reversals = update_reversals(v_yaw, now_ns);
    if (reversals >= config_.max_reversals) {
      unstable_ = true;
      unstable_until_ns_ = now_ns + config_.unstable_hold_ns;
    }
    if (unstable_ && now_ns > unstable_until_ns_) {
      unstable_ = false;
    }
    sample_seen_ = true;
    last_sample_ns_ = now_ns;
    if (unstable_) {
      return {hold_yaw_, 0.0, true};
    }
    hold_yaw_ = wrap(yaw);
    return {yaw, v_yaw, false};
  }

  void reset()
  {
    id_.clear();
    armors_num_ = 0;
    seen_ = false;
    sample_seen_ = false;
    unstable_ = false;
    hold_yaw_ = 0.0;
    last_sample_ns_ = 0;
    unstable_until_ns_ = 0;
    signs_.clear();
  }

  bool held() const {return unstable_;}

private:
  static double wrap(double value)
  {
    return std::remainder(value, 2.0 * std::acos(-1.0));
  }

  std::size_t update_reversals(double v_yaw, std::uint64_t now_ns)
  {
    while (!signs_.empty() && now_ns - signs_.front().first > config_.reversal_window_ns) {
      signs_.pop_front();
    }
    if (std::abs(v_yaw) > config_.reversal_deadband_rad_s) {
      const int sign = v_yaw > 0.0 ? 1 : -1;
      if (signs_.empty() || signs_.back().second != sign) {
        signs_.push_back({now_ns, sign});
      }
    }
    return signs_.empty() ? 0u : signs_.size() - 1u;
  }

  TargetYawRateGuardConfig config_;
  std::string id_;
  int armors_num_ = 0;
  bool seen_ = false;
  bool sample_seen_ = false;
  bool unstable_ = false;
  double hold_yaw_ = 0.0;
  std::uint64_t last_sample_ns_ = 0;
  std::uint64_t unstable_until_ns_ = 0;
  std::deque<std::pair<std::uint64_t, int>> signs_;
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__TARGET_YAW_RATE_GUARD_HPP_
