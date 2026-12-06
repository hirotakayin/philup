# Change notes: Dec 5, 2026 (branch `interim-return`)

All changes below are on the robot unless marked otherwise. For what to test next, see [HANDOFF.md](HANDOFF.md) → "Next: what to test on the next run".

## Heading and localization
- **Odometry heading now comes from the board's fused IMU yaw** (`get_imu_attitude_data`) instead of integrating the raw gyro rate in the driver. The raw integration over-counted slow turns by up to about 6%. Error over 3 full turns went from 9–65° to 4–8°, and end-of-run drift from about 28° to about 7–13°. Turning left increases the yaw, as before.
- **Square up before climbing:** at the ramp, the adapter turns to the saved ramp heading before yeehaw climbs.
- **Heading reset after each mid-route drop-off:** AMCL is re-localized with the saved ramp heading plus the IMU-measured turn since the top of the ramp, so a crooked roll-down doesn't carry over.
- **Lidar minimum range 0.25 m** in AMCL, both Nav2 costmaps and slam_toolbox. It ignores the robot body and the planned rear camera mount. It was effectively 0.2 m before.

## Route planning
- **`interim_returns` sets the number of trips home** (`-p interim_returns:=N`; 2–4 is typical). The planner tries every set of break points and keeps the one with the most even legs in metres, trips home included. Breaks can fall mid-row.
- **After a drop-off the robot returns to the same waypoint it left from**, so no stretch is skipped.
- Example on the current map: 1 return gives 12.5 / 12.6 m; 2 returns give 8.8 / 9.2 / 9.4 m.

## Nav2 and yeehaw tuning
| Setting | Was | Now | Why |
|---|---|---|---|
| `yaw_goal_tolerance` | 0.5 rad | 3.14 | No spin to a goal heading at every waypoint. The adapter squares up at the ramp itself. |
| Progress checker | 0.5 m / 10 s | 0.2 m / 20 s | False "Failed to make progress" recoveries went from 11 to 0–1 per run. |
| `rotate_to_heading_angular_vel` | 1.8 rad/s | 0.8 rad/s | Gentler in-place turns, less wheel slip. |
| `robot_radius` | 0.17 m | 0.20 m | The corners of an 11 in square robot reach 0.20 m. |
| Yeehaw climb retry | 5° | 9° | Fewer back-off-and-retry cycles on the ramp. |
| Yeehaw roll-down deadband | 8° | 8° | Unchanged. |

## Pi freezes (the SD card averages about 3 s per write)
- The run logger writes its CSV from a background thread, so slow writes no longer stall yeehaw's control loop. Logger freezes went from 31 to 3–5 per run.
- On the robot (manual, see README): ROS logs go to RAM (`ROS_LOG_DIR=/dev/shm/roslog` in `~/.bashrc`), and the CPU governor is set to `performance` (redo after every boot).
- **Real fix still to do:** an A2 SD card or a USB 3 SSD.

## Debugging tools
- Per-waypoint logs in the adapter: overshoot, degrees turned, `SPIN` and `JUMP` warnings, and the `At ramp` heading check.
- Run CSV in `~/philup_logs/` at 10 Hz. It now also records wheel targets, measured speeds, PWM and driver loop time (`/wheel_debug`), to diagnose steering lag on carpet.
- `tools/watch_run.ps1`: a live progress plot on the laptop. `plot_waypoints.py --track` draws the driven path.

## Docs and fixes
- README:
  - Map save now uses `save_map_timeout:=10.0`, because the default 2 s fails on the Pi.
  - New troubleshooting rows: boot time, servo order, SLAM without the lidar, smeared map, Nav2 stuck inactive, code not rebuilt, `scp` paths.
  - Simpler route preview steps.
- Simplify pass across the session's code. The planner and plot output are byte-identical.

## Known issues / next
- **Steering on carpet:** the robot achieves only about 40% of the commanded turn rate while driving, which causes the wiggle, overshoot and the occasional spin back to the path. Likely cause: the wheel speed control is too weak for the small speed difference steering needs. Proposed fix: feed-forward plus a minimum push in the driver. The new wheel logs will confirm it.
- **Right-wall clearance:** the robot touched the wall during a recovery spin. Check the map width against a tape measure, and consider `obstacle_clearance:=0.4`.
- **Optional:** start the run from the top of the ramp; set `rotate_to_heading_min_angle: 0.35`.
