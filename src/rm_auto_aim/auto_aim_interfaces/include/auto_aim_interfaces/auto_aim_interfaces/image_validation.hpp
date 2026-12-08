// Copyright 2026 rm_vision contributors
// Licensed under the Apache-2.0 License.

#ifndef AUTO_AIM_INTERFACES__IMAGE_VALIDATION_HPP_
#define AUTO_AIM_INTERFACES__IMAGE_VALIDATION_HPP_

#include <cstddef>
#include <cstdint>
#include <string>

namespace rm_auto_aim
{

// Reject image layouts that cannot be safely mapped to a three-channel cv::Mat.
inline bool validRgb8ImageLayout(
  const std::string & encoding, std::uint32_t width, std::uint32_t height, std::uint32_t step,
  std::size_t data_size)
{
  constexpr std::uint32_t kMaxDimension = 4096;
  constexpr std::size_t kMaxImageBytes = 64U * 1024U * 1024U;

  if (
    encoding != "rgb8" || width == 0 || height == 0 || width > kMaxDimension ||
    height > kMaxDimension)
  {
    return false;
  }

  const std::size_t minimum_step = static_cast<std::size_t>(width) * 3U;
  if (step < minimum_step || step > kMaxImageBytes / height) {
    return false;
  }

  return data_size >= static_cast<std::size_t>(step) * height;
}

}  // namespace rm_auto_aim

#endif  // AUTO_AIM_INTERFACES__IMAGE_VALIDATION_HPP_
