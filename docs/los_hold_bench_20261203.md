# Held tracked-armor LOS bench reference, 2026-12-03

Current state: the real C-mode trial failed motion acceptance (jitter, weak Yaw, reported reversed direction). The physical launch is stopped. The new baseline below is built and tested offline only; no new motion acceptance is claimed.

## Evidence from the failed run

The MCU C gate was open and DM4310 was enabled without a motor error. The 18.36-second C window contains 844 host frames: 582 valid, 238 no-tracking revocations and 24 feedback-estimated-speed revocations. The sampled Yaw command was -1968..1609 in raw CAN units, with -5..5 motor RPM. MCU debug reads were sequential and about 150..307 ms apart, not control-cycle measurements.

The old LineOfSight mode still selected the nearest virtual armor anew on each callback and forecast the vehicle over 100 x 0.01 seconds. Holding one candidate within a horizon did not prevent switching between callbacks. Nine adjacent-frame candidate changes produced LOS steps up to 17.705 degrees in about 20 ms. This is a proven reference-source discontinuity, not proof of a reversed motor or USB conversion.

## Explicit bench option

`aim.los_hold_tracked_armor` is startup-only and defaults to false. It requires line_of_sight mode. The paired test entry `bash tools/start_servo_reference.sh` explicitly enables it; default production/ballistic launches keep their behavior.

Tracker::getArmorPositionFromState identifies the currently tracked armor at index zero:

```
xa = target.x - radius_1*cos(target.yaw)
ya = target.y - radius_1*sin(target.yaw)
za = target.z
```

For each new, fresh target message the option computes that armor's current LOS and holds that point over the optimization horizon. It does not select other virtual armors, extrapolate their orbit, or apply delay/flight prediction to this bench reference. The existing delay value is retained for the normal path. This does not retain an old target beyond TTL: target age, tracking revocation, feedback validity, sequence, complete-write checks, MPC speed/acceleration bounds and the MCU gate remain in effect.

The normal path is untouched when the flag is false. New diagnostic JSON records the flag; historical records lacking it replay with false. A6/5A bytes, CRC, CAN IDs/fields, mechanical signs/zero/ratio, PID/feedback gains, gravity, motor limits and fire interlocks are unchanged. This tests the current MpcPlanner execution chain, not physical motor dynamics.

## Validation

- Python diagnostic/replay tests: 33/33 passed, including exact held-LOS fixture replay and legacy schema1/2/3 behavior.
- CTest functional suites: 7/7 passed; dedicated held-LOS test: 24,182 checks.
- ROS packages rm_serial_driver and rm_vision_bringup built successfully into install/servo_stage; existing dependency-overlay warnings remain.
- Real ROS node with PTY only: 4 scenes passed, including held LOS while the virtual model rotates around a fixed tracked plate. ROS_DOMAIN_ID=117, ROS_LOCALHOST_ONLY=1, /dev/pts only, no real USB/motors.
- World trajectory/actual matching MCU parser interface tests passed.
- All 1028 recorded frames replayed through the original behavior with zero mismatches. Held-LOS counterfactual reuse of the same observed feedback passed independent bounds/history checks; 372 no-tracking and 25 estimated-speed invalidations remain. This is not a new closed-loop simulation or hardware trial.
- Reference-only comparison over 615 valid adjacent pairs: maximum step 17.705 -> 3.967 degrees; steps over 5 degrees 10 -> 0. Tracking pose changes remain.

## Next acceptance

Keep S. First verify current-armor LOS and the camera/world/physical Yaw direction jointly. 5A roll near -2.96 rad and zero configured camera mount RPY are observations requiring a physical mounting check, not grounds to insert a pi offset or invert a PID. Only after the direction is established should the operator perform another short C trial. No automatic fire is added.

The feedback-speed estimator still revokes out-of-range states. Failed diagnostics may show default zero raw-fit fields, so those zeros are not evidence of zero physical velocity. Do not relax the bound to hide the fault. The MCU retains its own IMU/motor protections.

Runtime evidence stays local under logs/servo_reference_live_20261203_162313 and logs/servo-reference-20261203. PlotJuggler has the failed real C trial in explicitly labeled Yaw/Pitch tabs. Do not publish internal source, captures or artifacts.
