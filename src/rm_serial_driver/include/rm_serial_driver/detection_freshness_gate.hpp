#ifndef RM_SERIAL_DRIVER__DETECTION_FRESHNESS_GATE_HPP_
#define RM_SERIAL_DRIVER__DETECTION_FRESHNESS_GATE_HPP_

#include <cstddef>
#include <cstdint>
#include <cmath>
#include <limits>

namespace rm_serial_driver
{
struct DetectionFreshnessConfig
{
  std::uint64_t timeout_ns = 60'000'000ULL;
  std::size_t required_consecutive_frames = 3;
};

inline bool detectionWithinImageRadius(double distance_px, double max_distance_px)
{
  return std::isfinite(distance_px) && distance_px >= 0.0 &&
         std::isfinite(max_distance_px) && max_distance_px > 0.0 &&
         distance_px <= max_distance_px;
}

class DetectionFreshnessGate
{
public:
  explicit DetectionFreshnessGate(const DetectionFreshnessConfig & config = {})
  : config_(config) {}

  void observe(bool matching_detection, std::uint64_t now_ns)
  {
    if (!matching_detection) {
      consecutive_frames_ = 0;
      return;
    }

    if (
      seen_ &&
      (now_ns < last_positive_ns_ ||
      now_ns - last_positive_ns_ > config_.timeout_ns))
    {
      consecutive_frames_ = 0;
    }
    if (consecutive_frames_ < config_.required_consecutive_frames) {
      ++consecutive_frames_;
    }
    last_positive_ns_ = now_ns;
    seen_ = true;
  }

  bool ready(std::uint64_t now_ns) const
  {
    return seen_ && consecutive_frames_ >= config_.required_consecutive_frames &&
           now_ns >= last_positive_ns_ && now_ns - last_positive_ns_ <= config_.timeout_ns;
  }

  std::size_t consecutive_frames() const {return consecutive_frames_;}

  std::uint64_t age_ns(std::uint64_t now_ns) const
  {
    if (!seen_ || now_ns < last_positive_ns_) {
      return std::numeric_limits<std::uint64_t>::max();
    }
    return now_ns - last_positive_ns_;
  }

  void reset()
  {
    seen_ = false;
    last_positive_ns_ = 0;
    consecutive_frames_ = 0;
  }

private:
  DetectionFreshnessConfig config_;
  bool seen_ = false;
  std::uint64_t last_positive_ns_ = 0;
  std::size_t consecutive_frames_ = 0;
};
}  // namespace rm_serial_driver

#endif  // RM_SERIAL_DRIVER__DETECTION_FRESHNESS_GATE_HPP_
