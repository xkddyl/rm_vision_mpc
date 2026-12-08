// Copyright 2026 rm_vision contributors
// Licensed under the Apache-2.0 License.

#include <gtest/gtest.h>

#include <cmath>
#include <memory>

#include "armor_tracker/tracker.hpp"

namespace
{
auto_aim_interfaces::msg::Armors::SharedPtr matchingArmor()
{
  auto message = std::make_shared<auto_aim_interfaces::msg::Armors>();
  auto_aim_interfaces::msg::Armor armor;
  armor.number = "1";
  armor.type = "small";
  armor.confidence = 1.0F;
  armor.distance_to_image_center = 0.0F;
  armor.pose.position.x = 0.0;
  armor.pose.position.y = 0.0;
  armor.pose.position.z = 0.0;
  armor.pose.orientation.w = 1.0;
  message->armors.push_back(armor);
  return message;
}

rm_auto_aim::Tracker configuredTracker()
{
  rm_auto_aim::Tracker tracker(1.0, 2.0);
  auto f = [](const Eigen::VectorXd & x) {
      Eigen::VectorXd next = x;
      next(0) += x(1) * 0.01;
      next(2) += x(3) * 0.01;
      next(4) += x(5) * 0.01;
      next(6) += x(7) * 0.01;
      return next;
    };
  auto j_f = [](const Eigen::VectorXd &) {
      Eigen::MatrixXd matrix = Eigen::MatrixXd::Identity(9, 9);
      matrix(0, 1) = matrix(2, 3) = matrix(4, 5) = matrix(6, 7) = 0.01;
      return matrix;
    };
  auto h = [](const Eigen::VectorXd & x) {
      Eigen::VectorXd measurement(4);
      measurement << x(0) - x(8) * std::cos(x(6)), x(2) - x(8) * std::sin(x(6)), x(4), x(6);
      return measurement;
    };
  auto j_h = [](const Eigen::VectorXd & x) {
      Eigen::MatrixXd matrix = Eigen::MatrixXd::Zero(4, 9);
      matrix(0, 0) = 1;
      matrix(0, 6) = x(8) * std::sin(x(6));
      matrix(0, 8) = -std::cos(x(6));
      matrix(1, 2) = 1;
      matrix(1, 6) = -x(8) * std::cos(x(6));
      matrix(1, 8) = -std::sin(x(6));
      matrix(2, 4) = 1;
      matrix(3, 6) = 1;
      return matrix;
    };
  auto q = []() {return Eigen::MatrixXd::Identity(9, 9) * 1.0e-4;};
  auto r = [](const Eigen::VectorXd &) {return Eigen::MatrixXd::Identity(4, 4) * 1.0e-2;};
  tracker.ekf =
    rm_auto_aim::ExtendedKalmanFilter(f, h, j_f, j_h, q, r, Eigen::MatrixXd::Identity(9, 9));
  return tracker;
}
}  // namespace

TEST(TrackerInitialization, DetectionCounterStartsAtZero)
{
  auto tracker = configuredTracker();
  tracker.tracking_thres = 3;

  const auto message = matchingArmor();
  tracker.init(message);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::DETECTING);

  tracker.update(message);
  tracker.update(message);
  tracker.update(message);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::DETECTING);

  tracker.update(message);
  EXPECT_EQ(tracker.tracker_state, rm_auto_aim::Tracker::TRACKING);
}
