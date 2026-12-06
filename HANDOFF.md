# Handoff: pending robot changes

This file lists work that's done in this repo but **not yet on the robot**, plus a few follow-ups. Do the steps in order and tick them off. Delete this file once everything is done.

Everything below was written and checked on a laptop **without** a robot. It's syntax-checked, but hasn't been run on PhilUp yet.

---

## Next: what to test on the next run (as of Dec 5)

**Already on the robot** (deployed and built):
- the board-yaw heading (driver)
- the even route split, with up to 4 returns (`interim_returns`), and returning to the same waypoint after a drop-off
- the heading reset after each drop-off (saved heading plus the turn since the top of the ramp)
- the Nav2 changes: any arrival heading counts, a 0.2 m in 20 s progress check, slower spins in place, `robot_radius 0.20`
- yeehaw's climb retry at 9°, roll-down at 8°
- the lidar ignoring returns closer than 0.25 m
- the run logger writing from a background thread, plus the wheel diagnostics

**Robot settings:**
- `ROS_LOG_DIR=/dev/shm/roslog` is set in `~/.bashrc`.
- The CPU `performance` setting resets on every boot, so run it again (README, Debugging a cleaning run).

**Next run: check these**
- [ ] Do the run with the freeze fixes applied. Afterwards, compare the logger freezes (gaps over 1 s in the CSV) and Nav2's `Control loop missed its desired rate` count with the last runs: 3–5 freezes and 2–10 missed-rate warnings.
- [ ] **Wheel diagnostics** (new CSV columns `tgt_l/r`, `meas_l/r`, `pwm_l/r`, `drv_dt`). On carpet, the robot only achieved about 40% of the turn rate Nav2 asked for while driving, against 89% when turning in place. That causes the wiggle, overshoot, and occasional spin back to the path. Check:
  - how long `meas_r - meas_l` takes to follow `tgt_r - tgt_l` when steering. About 0.5 s or more means the wheel speed control is too weak for carpet.
  - whether `meas_*` jumps around while `tgt_*` is steady. That means the speed measurement is noisy.
  - how often `drv_dt` is well over 0.05 s. That means the driver loop is late.
- [ ] **Right wall:** tape-measure the room's left-to-right width and compare it with the map. If the map is more than 5–10 cm off, remap slowly.

**Proposed fixes, waiting on the results above** (not built yet):
- **Driver:**
  - Feed-forward plus a minimum push (power based on the target speed straight away, plus enough to break the carpet's grip), with the PI only fine-tuning.
  - Measure wheel speed using the real loop time, not the 0.1 s cap.
  - Optionally ramp speed changes at about 0.5 m/s².
- **Nav2:** `rotate_to_heading_min_angle: 0.35` (20°, default 45°), so it finishes a turn before driving off.
- **Planner:** run with `-p obstacle_clearance:=0.4`, to keep waypoints further from walls.
- **Hardware:** replace the SD card with an A2-rated card, or boot from a USB 3 SSD. The real fix for the freezes.
- **Optional:** start the run from the top of the ramp, to remove placement error at the start.

---

## 0b. New (branch `interim-return`): empty the bin halfway through

**What it does:** the planner inserts a trip home halfway through the route (`interim_returns`, default 1). The waypoint adapter drives the route in legs. At each mid-route drop-off it navigates home, runs yeehaw, **reverses back to the start of the climb**, re-publishes the home pose to AMCL, and continues with the next leg.

**Why it reverses back to home:** yeehaw only backs off 0.65 m from the ramp switch. That can leave the robot inside the inflated ramp keep-out zone, where Nav2 can't plan a path out.

**Other changes:**

- The adapter now **stops the run (eyes `lost`)** if it can't reach the ramp, instead of running yeehaw from wherever it is.
- The adapter creates one `Yeehaw` for the whole run, instead of one per drop-off.
- The plot colours each leg differently and prints the waypoint count per leg.

**To deploy:** do the same as section 0, but also copy `waypoint_adapter.py` and `yeehaw.py`:

```powershell
scp philup_clean/philup_clean/coverage_planner.py philup_clean/philup_clean/waypoint_adapter.py philup_clean/philup_clean/yeehaw.py philup_clean/philup_clean/run_logger.py philup_clean/philup_clean/eyes_node.py philup@philup.wifi.local.cmu.edu:~/ros2_ws/src/philup_clean/philup_clean/
```

Then rebuild, rerun the planner, and preview the route. Check that it's blue, then green, and that the legs are roughly equal.

**Watch on the first run:**

- [ ] After the mid-route tip, the robot backs down to about where it started the climb, then heads out through the side exit point.
- [ ] Localization stays good after the re-localize. If the robot is noticeably off home when it re-localizes, the pose will be wrong. In that case, remove the `_relocalize` call in `waypoint_adapter.py` and let AMCL track on its own.
- [ ] The run still ends with yeehaw and the eyes going to party.

Tested on a laptop only: the planner ran with stubbed ROS on the old map, and the adapter and yeehaw were syntax-checked. **Not tested on the robot.**

---

## 0. Fix: route drives onto the ramp (do this first)

**Symptom:** the first waypoints, and Nav2's paths, go over the ramp. The low half of the ramp is invisible to the 2D lidar, so the map shows it as free floor. The planner's only exclusion was a 0.7 m square centred on home, not the ramp ahead of it.

**Fixed in the repo:**

- [`coverage_planner.py`](philup_clean/philup_clean/coverage_planner.py) treats a box ahead of home as a wall. It's set by the `ramp_gap`/`ramp_length`/`ramp_width` parameters, with defaults of 0.30/0.80/0.45 m.
- The route now leaves and returns to home through a **side exit point**.
- The planner writes `ramp_zone.json`, used by the plot, and `map_keepout.pgm/.yaml`, the map with the ramp painted in as a wall.
- [`nav.launch.py`](philup_clean/launch/nav.launch.py) loads `map_keepout.yaml` when it's newer than `map.pgm`, so Nav2's paths avoid the ramp too. It prints which map it used.
- [`tools/plot_waypoints.py`](tools/plot_waypoints.py) draws the ramp keep-out filled in red, and the home square as a red outline.

This was tested on a laptop with the old map in the repo, using stubbed ROS. It has **not been tested on the robot.**

**To deploy:**

- [ ] Copy the files to the robot. Run this from the repo folder on your laptop:
  ```powershell
  scp philup_clean/philup_clean/coverage_planner.py philup@philup.wifi.local.cmu.edu:~/ros2_ws/src/philup_clean/philup_clean/
  scp philup_clean/launch/nav.launch.py philup@philup.wifi.local.cmu.edu:~/ros2_ws/src/philup_clean/launch/
  copy tools\plot_waypoints.py $HOME\waypoint_test\
  ```
- [ ] Rebuild on the robot. The launch file is installed by the build, so this step is required:
  ```bash
  cd ~/ros2_ws && colcon build --packages-select philup_clean && source install/setup.bash
  ```
- [ ] Measure the real ramp: the distance from the robot's centre at home to the ramp's near edge, plus the ramp's length and width. Rerun the planner with `-p ramp_gap:=... -p ramp_length:=... -p ramp_width:=...` (see README step 3).
- [ ] Preview the route. The filled red box should cover the real ramp, and the route should leave home sideways.
- [ ] Restart Nav2. Check that it prints `[nav.launch] using map: .../map_keepout.yaml`.
- [ ] Watch the first run closely. If Nav2 refuses the final home goal, the box is too close to home: increase `ramp_gap`. Nav2 now treats the robot as a 0.20 m radius.
- [ ] Possible side effect: the localization (AMCL) now also "sees" the painted ramp as a wall in its map. Watch for worse localization near home.

---

## 1. Fix: eye LEDs ignore `off`

**Symptom:** `ros2 topic pub ... "{data: off}"` doesn't turn the eyes off. Other patterns work.

**Cause:** [`eyes_node.py`](philup_clean/philup_clean/eyes_node.py) had three problems that combine:

- On startup it assumed the LEDs were already off, but never cleared them.
- It ignores any pattern it thinks is already showing.
- On Ctrl+C, the animation thread could repaint one frame after the shutdown cleared the LEDs.

So after a restart, LEDs left lit from the last run could never be turned off.

**Fixed in the repo:** the node now clears the LEDs at startup, so its idea of "off" matches what the LEDs actually show. It also waits for the animation thread before blanking on shutdown.

**Workaround until it's deployed:** send any other pattern first, then `off`.

**To deploy:**

- [ ] Copy the fixed file to the robot. Run this from the repo folder on your laptop:
  ```powershell
  scp philup_clean/philup_clean/eyes_node.py philup@philup.wifi.local.cmu.edu:~/ros2_ws/src/philup_clean/philup_clean/eyes_node.py
  ```
- [ ] Rebuild on the robot:
  ```bash
  cd ~/ros2_ws && colcon build --packages-select philup_clean && source install/setup.bash
  ```
- [ ] Restart the eyes node with the command in [README → Eye LEDs](README.md#eye-leds).
- [ ] Check: the LEDs go dark on startup, `party` then `off` works, and `off` sent twice in a row works. Ctrl+C on the node should leave the LEDs dark.

---

## 2. Boot takes ~7.5 minutes (SSH unreachable until ~4 min)

**Measured with `systemd-analyze`:** 54 s kernel plus 6 min 37 s userspace. SSH waits on `network.target`, which arrives at about 3 min 43 s. Power is fine (`vcgencmd get_throttled` returned `0x0`).

Unneeded services that fight over the SD card:

| Service | Time |
|---|---|
| `snapd.seeded` | 3:18 |
| `rpi-eeprom-update` | 2:38 |
| `snapd` | 1:43 |
| `snap.lxd.activate` | 1:31 |
| `cloud-final` | 1:07 |
| `apport` | 0:57 |
| `pollinate` | 0:51 |

**Suspected SD card problem:** the 54-second kernel load and the 43-second mount of `mmcblk0p2` are far slower than normal. During one boot the green LED stayed solid for minutes.

### To do (when the robot isn't needed for a run)

- [ ] Check what's installed as a snap:
  ```bash
  snap list
  ```
  Continue only if it lists just `core*`, `snapd` and `lxd`. ROS is installed with apt, not snap.
- [ ] Disable the services:
  ```bash
  sudo snap remove --purge lxd
  sudo systemctl disable --now snapd.service snapd.socket snapd.seeded.service
  sudo systemctl disable rpi-eeprom-update.service apport.service pollinate.service
  ```
- [ ] Disable cloud-init. First check that `ls /etc/netplan/` lists a file with the Wi-Fi config, because otherwise the robot could lose Wi-Fi:
  ```bash
  ls /etc/netplan/
  sudo touch /etc/cloud/cloud-init.disabled
  ```
- [ ] Reboot, then run `systemd-analyze`. The boot should take well under 2 minutes.
- [ ] Test the SD card:
  ```bash
  sudo dmesg | grep -iE "mmc|voltage" | head -20
  sudo dd if=/dev/mmcblk0 of=/dev/null bs=4M count=50 iflag=direct
  dd if=/dev/zero of=~/ddtest bs=4M count=25 oflag=direct; rm ~/ddtest
  ```
  A healthy card reads at 40+ MB/s and writes at 10+ MB/s. If it's much slower, or `dmesg` shows `mmc` errors or timeouts, clone onto a new A2-rated card or a USB SSD.

**Undo:** `sudo systemctl enable <service>`, `sudo rm /etc/cloud/cloud-init.disabled`.

---

## 3. Optional: one-command script [`tools/philup.sh`](tools/philup.sh)

The script wraps the whole bring-up, map, plan, nav and clean sequence in a `tmux` session (`philup map`, `philup save`, `philup nav`, `philup clean`, `philup stop`, `philup eyes <pattern>`, and so on). **It hasn't been tested on the robot.** The manual commands in the README still work without it.

- [ ] Install it using the steps in [README → Quick start with the script](README.md#quick-start-with-the-script).
- [ ] Do a test run with someone ready to stop the robot. Check each step's output against the manual steps in the README.

---

## 4. Optional: faster driving during cleaning

Nav2 drives at `desired_linear_vel: 0.1` m/s (see [`nav2_params.yaml`](philup_clean/config/nav2_params.yaml)).

- [ ] Find a good speed live during a run:
  ```bash
  ros2 param set /controller_server FollowPath.desired_linear_vel 0.2
  ```
  Raise it in small steps. If the robot starts missing waypoints or losing its position, back off.
- [ ] Once you've settled on a speed, set it in `nav2_params.yaml`, both in this repo and on the robot. The robot reads its copy from `~/ros2_ws/src/philup_clean/config/`, so no rebuild is needed. Restart Nav2 afterward.
- [ ] Optionally, add `approach_velocity_scaling_dist: 0.2` under `FollowPath:` so the robot slows down less at each waypoint. The default is 0.6.

---

## 4b. Watching and debugging a run

**Live progress plot.** The run CSV (`~/philup_logs/run_*.csv`) is written to disk every 0.1 s, so it can be copied off the robot mid-run. On the laptop:

```powershell
powershell -ExecutionPolicy Bypass -File tools\watch_run.ps1
```

Every 10 s it fetches the newest CSV and redraws `$HOME\waypoint_test\live_plot.png`, in a browser page that reloads itself. The magenta line is the driven track and the magenta dot is where the robot is now. Copy the latest `tools/plot_waypoints.py` into `$HOME\waypoint_test` first.

- [ ] Set up an SSH key, or the script asks for the password on every refresh:
  ```powershell
  ssh-keygen
  type $HOME\.ssh\id_ed25519.pub | ssh philup@philup.wifi.local.cmu.edu "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys"
  ```

**Ctrl+C keeps the log.** Everything up to the last sample is saved, and the adapter closes the log first when it exits. Ctrl+C on the adapter does **not** cancel the goal Nav2 is running, so stop Nav2 as well.

**What happens when the robot is stuck.** Our code never calls Nav2's backup directly. Nav2 uses it on its own:

- `behavior_server` in [`nav2_params.yaml`](philup_clean/config/nav2_params.yaml) loads `spin`, `backup` and `wait`.
- There is no custom behavior tree, so Humble's default `navigate_to_pose_w_replanning_and_recovery` runs. When following or planning a path fails, it clears the costmaps and retries. After that it cycles: clear costmaps → spin 90° → wait 5 s → back up 0.30 m at 0.05 m/s, up to 6 retries.
- "Stuck" means the default progress checker, which isn't configured in the repo: the robot must move 0.5 m within 10 s.
- After the retries run out, the waypoint is skipped (`stop_on_failure: false`), and the adapter logs `Nav2 skipped route #[...]`.
- Yeehaw has its own separate wall recovery, sent straight on `/cmd_vel`: back 1.0 s, then forward 0.8 s.
- [x] Recovery spins were behind some of the 360s. A gentler `progress_checker` (0.2 m in 20 s) now cut the "Failed to make progress" count from 11 to 0–1 per run.

---

## 5. Other follow-ups

- [ ] **Password in the repo:** [`philup_ui.py`](philup_ui.py) has the robot password in `DEFAULT_PASSWORD`, and the GitHub repo may be public. Remove it and change the robot's password.
- [ ] **Route preview anti-aliasing** (from the team's notes): [`tools/plot_waypoints.py`](tools/plot_waypoints.py) draws pixel-sharp lines. Add smoothing if the plots need to look nicer.
- [ ] **Push:** `victordec4` and `interim-return` are pushed to the fork `hirotakayin/philup`. The later changes (board yaw, route split, Nav2 tuning, wheel diagnostics, docs) are uncommitted. Commit them, push to the fork, and open a PR to `MerylCode/philup`.
