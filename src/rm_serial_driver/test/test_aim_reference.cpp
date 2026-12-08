#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include "rm_serial_driver/aim_reference.hpp"

using namespace rm_serial_driver;
int main()
{
  unsigned cases = 0;
  const auto check = [&](bool ok) {++cases; assert(ok);};
  const auto los = AimReferenceMode::LineOfSight;
  const auto ballistic = AimReferenceMode::Ballistic;
  const double pi = std::acos(-1.0);
  check(parse_reference_mode("line_of_sight") == los);
  check(parse_reference_mode("ballistic") == ballistic);
  bool rejected = false;
  try {(void)parse_reference_mode("los_typo");} catch (const std::invalid_argument &) {rejected = true;}
  check(rejected);
  auto level = make_aim_reference(2, 0, 0, los, 25, 9.80665);
  check(level.yaw == 0.0 && level.pitch == 0.0);
  auto above = make_aim_reference(1, 0, 1, los, 25, 9.80665);
  auto below = make_aim_reference(1, 0, -1, los, 25, 9.80665);
  check(std::abs(above.pitch + pi / 4) < 1e-12);
  check(std::abs(below.pitch - pi / 4) < 1e-12);
  check(std::abs(make_aim_reference(0, 2, 0, los, 25, 9.8).yaw - pi / 2) < 1e-12);
  const double epsilon = 1e-6;
  auto left = make_aim_reference(-2, epsilon, 0, los, 25, 9.8);
  auto right = make_aim_reference(-2, -epsilon, 0, los, 25, 9.8);
  check(std::abs(std::remainder(left.yaw - right.yaw, 2 * pi)) < 2e-6);
  check(make_aim_reference(2, 0, 0, ballistic, 25, 9.80665).pitch < level.pitch);
  auto ignored = make_aim_reference(1, 0, 1, los, 3, 100);
  check(ignored.pitch == above.pitch && ignored.yaw == above.yaw);
  check(std::abs(reference_prediction_time(.01, .03, 0, .2, los) - .04) < 1e-12);
  check(std::abs(reference_prediction_time(.01, .03, 0, .2, ballistic) - .24) < 1e-12);
  for (double x : {0.0, .049, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()})
  {
    rejected = false;
    try {(void)make_aim_reference(x, 0, 0, los, 25, 9.8);}
    catch (const std::domain_error &) {rejected = true;}
    check(rejected);
  }
  check(make_aim_reference(.05, 0, 0, los, 25, 9.8).pitch == 0.0);
  rejected = false;
  try {(void)make_aim_reference(1000, 0, 1000, ballistic, 25, 9.8);}
  catch (const std::domain_error &) {rejected = true;}
  check(rejected);
  std::cout << cases << " aim reference checks passed\n";
}
