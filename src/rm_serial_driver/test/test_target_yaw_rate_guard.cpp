#include <cassert>
#include <cmath>
#include <iostream>

#include "rm_serial_driver/target_yaw_rate_guard.hpp"

using rm_serial_driver::TargetYawRateGuard;
using rm_serial_driver::TargetYawRateGuardConfig;

int main()
{
  TargetYawRateGuardConfig config;
  config.reversal_window_ns = 500;
  config.unstable_hold_ns = 300;
  config.reversal_deadband_rad_s = 0.2;
  config.max_reversals = 2;
  TargetYawRateGuard guard(config);

  auto state = guard.update("3", 4, 0.5, 2.0, 1000);
  assert(!state.held && state.v_yaw == 2.0);
  state = guard.update("3", 4, 0.51, 2.1, 1100);
  assert(!state.held);
  state = guard.update("3", 4, 0.52, -2.0, 1200);
  state = guard.update("3", 4, 0.53, 2.0, 1300);
  assert(state.held && state.v_yaw == 0.0);
  state = guard.update("3", 4, 0.9, -2.0, 1400);
  assert(state.held && state.yaw == 0.52);
  state = guard.update("3", 4, 0.91, 2.0, 2101);
  assert(!state.held);

  guard.reset();
  state = guard.update("4", 4, 0.6, 0.0, 2000);
  assert(!state.held && state.yaw == 0.6);
  for (int i = 1; i <= 5; ++i) {
    state = guard.update("4", 4, 0.6 + 0.01 * i, 2.0, 2000 + 100 * i);
    assert(!state.held);
  }
  state = guard.update("5", 4, 0.7, 0.0, 3000);
  assert(!state.held);

  std::cout << "Target yaw-rate guard: stable spin/reversal hold/reset PASS\n";
}
