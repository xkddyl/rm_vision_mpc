// Copyright 2026 rm_vision contributors
// Licensed under the Apache-2.0 License.

#include <gtest/gtest.h>

#include <cstdint>
#include <string>

#include "auto_aim_interfaces/image_validation.hpp"

TEST(ImageValidation, AcceptsBoundedRgb8Layout)
{
  EXPECT_TRUE(
    rm_auto_aim::validRgb8ImageLayout(
      "rgb8", 640, 640, 640 * 3, static_cast<std::size_t>(640) * 640 * 3));
  EXPECT_TRUE(
    rm_auto_aim::validRgb8ImageLayout(
      "rgb8", 640, 480, 640 * 3 + 16, static_cast<std::size_t>(640 * 3 + 16) * 480));
}

TEST(ImageValidation, RejectsUnsafeOrUnsupportedLayouts)
{
  EXPECT_FALSE(rm_auto_aim::validRgb8ImageLayout("bgr8", 640, 640, 1920, 640U * 640U * 3U));
  EXPECT_FALSE(rm_auto_aim::validRgb8ImageLayout("rgb8", 0, 640, 0, 0));
  EXPECT_FALSE(rm_auto_aim::validRgb8ImageLayout("rgb8", 4097, 1, 4097 * 3, 4097U * 3U));
  EXPECT_FALSE(rm_auto_aim::validRgb8ImageLayout("rgb8", 640, 640, 640 * 3 - 1, 640U * 640U * 3U));
  EXPECT_FALSE(rm_auto_aim::validRgb8ImageLayout("rgb8", 640, 640, 640 * 3, 1));
  EXPECT_FALSE(
    rm_auto_aim::validRgb8ImageLayout("rgb8", 4096, 4096, 16385, 64U * 1024U * 1024U + 1U));
}
