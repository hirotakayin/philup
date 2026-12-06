# PhilUp

PhilUp is a ROS 2 Humble cleaning robot that runs on a Raspberry Pi. You map a room by driving the robot by hand, mark its ramp, and generate a coverage route. Then Nav2 drives the route and returns the robot to the ramp to empty its bin.

You can operate it three ways:

- **With the UI:** run [`philup_ui.py`](philup_ui.py) on a Linux laptop. It needs `python3-tk`, `ssh`, `scp` and `sshpass`. Follow the three tabs in order: **Map your space**, **Plan route**, **Clean**.
- **From the terminal:** follow the rest of this guide. You only need SSH.
- **With the script (shortest):** [`tools/philup.sh`](tools/philup.sh) wraps every step below into a few commands. See [Quick start with the script](#quick-start-with-the-script).

---

## Quick start with the script

**One-time install.** Run this from the repo folder on your laptop:

```bash
scp tools/philup.sh philup@philup.wifi.local.cmu.edu:~/philup.sh
```

Then on the robot:

```bash
sed -i 's/\r$//' ~/philup.sh && chmod +x ~/philup.sh
mkdir -p ~/.local/bin && ln -sf ~/philup.sh ~/.local/bin/philup
sudo apt install -y tmux
```

The `sed` step strips Windows line endings. Log out and back in once so `philup` is on your PATH. Until then, use `~/philup.sh` instead.

**Each session:**

| Command | What it does |
|---|---|
| `philup map` | Starts bring-up, SLAM and teleop in a tmux session, then opens teleop. Drive the room and park at home. Then press `Ctrl+b` `0` to switch to the command window. |
| `philup save` | Marks home, saves the map (retrying if needed), stops SLAM and teleop, and plans the route. |
| *(preview on laptop)* | See step 4. To replan with a different clearance, run `philup plan 0.4`. |
| `philup nav` | Starts Nav2, waits for it to be ready, and localizes at home. |
| `philup eyes searching` | Optional. Starts the eye LEDs (asks for the robot password). |
| `philup clean` | Starts the cleaning run. |
| `philup stop` | Stops the run. Use `philup home` to drive back home, or `philup speed 0.2` to change the speed. |
| `philup down` | Stops everything. |

Use `philup attach` to see the running windows. Inside tmux, `Ctrl+b n`/`p` switches windows and `Ctrl+b d` leaves tmux; everything keeps running after you leave. Run `philup` with no arguments for the full command list.

---

## What runs where

| Package | What it does |
|---|---|
| `philup_teleop` | `bringup.launch.py` starts the motor driver (`driver_node`), the lidar, and the robot model (URDF). |
| `philup_clean` | Ramp recording, coverage planner, Nav2 launch, waypoint runner (`waypoint_adapter`), bin drop-off (`yeehaw_node`), eye LEDs. |
| `tools/plot_waypoints.py` | Runs **on your laptop**. Draws the planned route on the map so you can check it. |

Map files live on the robot in `~/ros2_ws/src/philup_clean/map/`: `map.pgm`, `map.yaml`, `ramp_pose.json` and `waypoints.json`. The planner also writes:

- `ramp_zone.json`: the keep-out zones, for the plot.
- `map_keepout.pgm`/`.yaml`: the map with the ramp painted as a wall. Nav2 uses this file when it's newer than `map.pgm`.

## Terminal layout

You need four terminals on the robot. A long-running command keeps its terminal busy, so each one gets its own.

| Terminal | Mapping phase | Cleaning phase |
|---|---|---|
| **A** | Bring-up (always running) | Bring-up (always running) |
| **B** | SLAM | Nav2 |
| **C** | Keyboard driving (teleop) | Ramp initialize, then waypoint adapter |
| **D** | One-off commands: mark ramp, save map, plan route, stop commands | Same |

> **Tip:** use `tmux` so a dropped Wi-Fi connection doesn't kill anything.
> Run `tmux new -s philup` to start. `Ctrl+b c` opens a new window, `Ctrl+b n`/`p` switches windows, and `Ctrl+b d` detaches.
> Reconnect later with `tmux attach -t philup`.

---

## 0. Connect

**On CMU-SECURE (preferred).** Your laptop must be on the same network.

```bash
ssh philup@philup.wifi.local.cmu.edu
```

Ask the team for the password.

The first time you connect, SSH asks `Are you sure you want to continue connecting (yes/no)?`. Type `yes`. If it later says `REMOTE HOST IDENTIFICATION HAS CHANGED`, check with the team that the robot was reinstalled, then run `ssh-keygen -R philup.wifi.local.cmu.edu`.

**On a phone hotspot (fallback).** Find the Pi's IP with `sudo arp-scan --localnet`, then `ssh philup@<ip>`.

### Environment setup: run this in every terminal

```bash
source /opt/ros/humble/setup.bash; cd ~/ros2_ws && source install/setup.bash
export ROS_DOMAIN_ID=3; unset RMW_IMPLEMENTATION FASTRTPS_DEFAULT_PROFILES_FILE
```

**Don't skip this line.** A terminal on a different `ROS_DOMAIN_ID` can't see the other terminals' nodes. The usual symptom is that teleop runs but the robot doesn't move. To check a terminal, run `echo $ROS_DOMAIN_ID`. It must print `3`.

---

## 1. Turn on the robot (terminal A)

1. Make sure the motor board's power switch is on and the battery is charged.
2. Start bring-up. Leave it running the whole session.

```bash
ros2 launch philup_teleop bringup.launch.py
```

Look for `Yahboom encoder PI driver ready` in the output.

3. **Then**, in terminal D, close the bin servo:

```bash
ros2 run philup_clean servo_close
```

It should print `Servo closed (0)` with no warning. This must come after bring-up, because the servo is driven by bring-up's motor driver. If you see `Nothing is listening on /ramp_servo`, bring-up isn't running yet, or terminal D is missing `ROS_DOMAIN_ID=3`.

---

## 2. Map the room

### Start SLAM (terminal B)

```bash
ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file ~/ros2_ws/src/philup_teleop/config/mapper_params_online_async.yaml -p use_sim_time:=false
```

SLAM is ready when it prints `Registering sensor: [Custom Described Lidar]`. It doesn't exit on its own, so leave it running. The warning `minimum laser range setting (0.0 m) exceeds ...` is harmless.

### Drive (terminal C)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Click into this terminal and **hold** a key to move. The robot stops if no key arrives for 0.35 s.

```
   u    i    o        i = forward     , = backward
   j    k    l        j = turn left   l = turn right
   m    ,    .        k = stop
```

| Key | Speed change |
|---|---|
| `q` / `z` | faster / slower, all motion |
| `w` / `x` | linear speed only |
| `e` / `c` | turning speed only |

**Press `k` before changing speed.** `q`/`z` re-send your last movement at the new speed, so pressing them right after turning makes the robot twitch.

Drive slowly. Follow the edges of the room first, then cover the middle. Finish by parking the robot **on its ramp, in the exact position and direction it should return to.**

### Mark the ramp, then save the map (terminal D)

SLAM must still be running for both of these.

```bash
ros2 run philup_clean record_ramp save $HOME/ros2_ws/src/philup_clean/map/ramp_pose.json
```

`record_ramp` waits for you. Press **Enter** while the robot is sitting still on the ramp.

```bash
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/philup_clean/map/map --ros-args -p free_thresh_default:=0.196 -p save_map_timeout:=10.0
```

`save_map_timeout` gives the Pi 10 s to send the map; the default 2 s often fails with `Failed to spin map subscription`. If it still fails, run it again.

Now **stop SLAM (B) and teleop (C) with Ctrl+C.** Leave bring-up (A) running.

---

## 3. Plan the cleaning route (terminal D)

Paste this as **one line**. Splitting it with `\` makes it easy to lose half the command when pasting.

```bash
ros2 run philup_clean coverage_planner --ros-args -p map_path:=$HOME/ros2_ws/src/philup_clean/map/map.pgm -p output_path:=$HOME/ros2_ws/src/philup_clean/map/waypoints.json -p robot_width:=0.254 -p obstacle_clearance:=0.3 -p ramp_file:=$HOME/ros2_ws/src/philup_clean/map/ramp_pose.json
```

It should report the number of waypoints it saved. `obstacle_clearance` sets how far the route stays from walls, in meters. Useful values are 0.17 to 0.6.

**The ramp keep-out.** The low end of the ramp is invisible to the lidar, so the map shows it as free floor. The planner therefore treats a box **straight ahead of home** as a wall. The route stays clear of it, and the route leaves and returns to home **sideways**, through an exit point. The planner also writes `map_keepout.yaml`, which Nav2 loads so that its own paths avoid the ramp too. Set the box to match the real ramp by adding these to the planner command:

| Parameter | Default | Meaning |
|---|---|---|
| `ramp_gap` | 0.30 | Distance from the robot's centre at home to the near edge of the ramp, in m |
| `ramp_length` | 0.80 | How far the ramp extends forward from that edge, in m |
| `ramp_width` | 0.45 | Width of the ramp, in m |

For example: `... -p ramp_gap:=0.35 -p ramp_length:=0.7 -p ramp_width:=0.5`.

**Mid-route emptying.** By default, the planner adds **one trip home to empty the bin halfway through the route**. It splits the route into parts of roughly equal length **in metres driven**, counting the trips home and back. A break can fall partway along a row: the robot comes back to the same waypoint and finishes that row, so nothing is skipped. The sweep starts in the corner nearest home, and free runs shorter than `min_segment_length` (default 0.25 m) are skipped, so slivers along walls don't add back-and-forth hops. At that point the robot goes home through the exit point, runs the drop-off, reverses back to home, re-localizes, and carries on. Set the number of trips by adding `-p interim_returns:=N` to the planner command, for example `-p interim_returns:=3` (2–4 is typical). `0` means it only empties at the end, as before. Each part gets its own colour in the preview.

---

## 4. Check the route on your laptop

Run this **on your laptop, not over SSH**. It needs Python 3 and nothing else. Use the copy of [`tools/plot_waypoints.py`](tools/plot_waypoints.py) from this repo.

**Windows (PowerShell):**

```powershell
cd $HOME\waypoint_test
scp "philup@philup.wifi.local.cmu.edu:ros2_ws/src/philup_clean/map/*" .
python plot_waypoints.py --map map.yaml --waypoints waypoints.json --ramp ramp_pose.json --output waypoints_plot.png
start waypoints_plot.png
```

`plot_waypoints.py` must be in `$HOME\waypoint_test`. If it isn't yet, or if this repo has a newer version, copy it there from `tools\` in File Explorer.

**Linux/macOS:** run the same commands with `python3`, and `xdg-open` or `open`.

**Reading the plot:**

- Black is walls, white is free space, grey is unexplored.
- The blue line is the route, and orange dots are sweeping points.
- Green is the start and red is the end. Both are usually hidden under the ramp marker.
- The cyan dot with an arrow is the ramp pose and the direction it faces.
- The **filled red box** is the ramp keep-out, which both the route and Nav2 treat as a wall. It should cover the real ramp.
- The **red outline** is the no-sweep square around home.
- The route is **blue** until the mid-route drop-off and **green** after it. The script also prints the number of waypoints in each leg, e.g. `waypoints per leg: [10, 11]`.

**What to do if it looks wrong:**

| Problem | Fix |
|---|---|
| Route hugs walls | Rerun step 3 with a larger `obstacle_clearance`. |
| Areas left uncovered | Use a smaller clearance, or remap (step 2). |
| Ramp arrow faces the wrong way | Remap and mark the ramp again. |

Settle the route **before** starting Nav2. SLAM and Nav2 can't run at the same time.

---

## 5. Clean

### Start Nav2 (terminal B)

```bash
ros2 launch philup_clean nav.launch.py
```

Leave it running. Wait until the lifecycle manager reports that all nodes are active.

### Tell the robot where it is (terminal C)

Put the robot on the ramp in its marked pose, then run:

```bash
ros2 run philup_clean record_ramp initialize $HOME/ros2_ws/src/philup_clean/map/ramp_pose.json
```

### Optional: eye LEDs (terminal D)

Start the eyes node before cleaning. The waypoint adapter changes the pattern automatically during the run. See [Eye LEDs](#eye-leds) for the commands and how to set patterns by hand.

### Start cleaning (terminal C)

The robot will start moving.

```bash
ros2 run philup_clean waypoint_adapter $HOME/ros2_ws/src/philup_clean/map/waypoints.json
```

The adapter sends the route to Nav2, drives back to the ramp, and runs the bin drop-off.

---

## Stop, go home, run again

### Stop

Pressing Ctrl+C on the adapter alone **may not stop the robot**. Nav2 keeps driving any route it has already received. Use this sequence:

1. Press **Ctrl+C** in the waypoint adapter terminal (C).
2. Cancel Nav2's jobs and stop the motors, from terminal D:

```bash
ros2 service call /follow_waypoints/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}"
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}'
```

**Last resort:** press Ctrl+C in the Nav2 terminal (B). The robot stops within 0.35 s. Afterward, restart Nav2 and run the ramp initialize step again.

### Return to the ramp

With Nav2 running and no job active, this drives the robot to the saved ramp pose:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "$(python3 -c "import json,math;r=json.load(open('$HOME/ros2_ws/src/philup_clean/map/ramp_pose.json'));print('{pose: {header: {frame_id: map}, pose: {position: {x: %f, y: %f}, orientation: {z: %f, w: %f}}}}'%(r['x'],r['y'],math.sin(r['yaw']/2),math.cos(r['yaw']/2)))")"
```

You can also drive it back by hand with teleop, or carry it.

To run the bin drop-off by itself, use `ros2 run philup_clean yeehaw_node`. It drives forward to the ramp switch, tips the bin, then backs up about 0.6 m. Line the robot up first.

### Run again

Leave A and B running. With the robot on the ramp, run the **initialize** step, then the **waypoint adapter** again. The route always restarts from the beginning.

---

## Debugging a cleaning run

The waypoint adapter logs **one line when each waypoint starts and a summary when it ends**. The summary gives:

- the time taken, and how far off the target the robot finished;
- the distance driven compared with the straight-line distance, which shows overshoot;
- the **total degrees turned**, and the time spent spinning in place.

Waypoints with more than 300° of turning are logged as warnings starting with `SPIN`. Waypoint numbers (`wp #N`) are positions in `waypoints.json`, counting from 0. It also logs:

- **`JUMP` warnings** when the heading or position changes faster than the robot was commanded to move. Each says whether the jump came from **odometry** (the gyro or the wheels, via the driver) or from an **AMCL correction**.
- **`At ramp: ... off by X deg`** just before every drop-off. Nav2 counts the robot as arrived anywhere within ±28.6° (`yaw_goal_tolerance: 0.5`), and yeehaw climbs along whatever heading it starts at. If Nav2 skipped any waypoints, the adapter says so at the end of the leg.

Each run also writes a 10 Hz trace to `~/philup_logs/run_<date>_<time>.csv` on the robot, with the target, the robot's map pose and the velocity commands. It also records each wheel's target speed, measured speed and motor power, and the driver's loop time (`tgt_l/r`, `meas_l/r`, `pwm_l/r`, `drv_dt`), from the driver's `/wheel_debug` topic. To draw the path the robot actually drove on top of the plan, run this on your laptop:

```powershell
scp "philup@philup.wifi.local.cmu.edu:philup_logs/run_*.csv" .
python plot_waypoints.py --map map.yaml --waypoints waypoints.json --ramp ramp_pose.json --track <run_file>.csv --output run_plot.png
start run_plot.png
```

### Watch a run live

The CSV is written to disk every 0.1 s, so you can also watch a run as it happens. On your laptop, from this repo's folder:

```powershell
powershell -ExecutionPolicy Bypass -File tools\watch_run.ps1
```

A browser page opens with `live_plot.png`. Every 10 s the script fetches the newest run CSV and redraws the plot, and the page reloads itself. The **magenta line** is the path driven so far, and the **magenta dot** is where the robot is now. Press Ctrl+C to stop watching. It needs the latest `plot_waypoints.py` in `$HOME\waypoint_test`.

Without an SSH key, it asks for the robot's password on every refresh. Set one up once:

```powershell
ssh-keygen
type $HOME\.ssh\id_ed25519.pub | ssh philup@philup.wifi.local.cmu.edu "mkdir -p ~/.ssh && cat >> ~/.ssh/authorized_keys"
```

**Pi freezes.** The SD card writes very slowly (about 3 s per write), which stalls any node that writes. Before a run, keep ROS logs in RAM and the CPU at full speed:

```bash
grep -q ROS_LOG_DIR ~/.bashrc || echo 'export ROS_LOG_DIR=/dev/shm/roslog' >> ~/.bashrc   # once; then open new terminals
echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor        # after every boot
```

ROS logs in RAM are lost on reboot. Copy them off first if you need them.

**If you Ctrl+C the adapter mid-run,** the CSV is still saved up to that moment. Nav2 keeps driving to its current goal, though, so stop Nav2 too (see "Stop" above).

**When the robot gets stuck,** Nav2 retries on its own. If the robot makes less than 0.2 m of progress in 20 s, Nav2 clears its costmaps, spins 90°, waits 5 s, and backs up 0.30 m, retrying up to 6 times. After that it skips the waypoint. This spin can look like the "360s", so check the Nav2 terminal for `Running spin` / `Running backup`. Details are in HANDOFF.md section 4b.

---

## Eye LEDs

The eyes are 14 NeoPixels, two 7-LED eyes, on GPIO 18. They are driven by `eyes_node`, which listens on the `/eyes` topic. It takes two terminals: one runs the node, and the other sends it patterns.

### 1. Start the eyes node (leave it running)

It needs root, so it asks for the robot password:

```bash
sudo env ROS_DOMAIN_ID=3 bash -c 'printf "%s" "<?xml version=\"1.0\"?><profiles xmlns=\"http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles\"><transport_descriptors><transport_descriptor><transport_id>udp</transport_id><type>UDPv4</type></transport_descriptor></transport_descriptors><participant profile_name=\"udp\" is_default_profile=\"true\"><rtps><userTransports><transport_id>udp</transport_id></userTransports><useBuiltinTransports>false</useBuiltinTransports></rtps></participant></profiles>" > /tmp/udp.xml; export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/udp.xml; source /opt/ros/humble/setup.bash && source /home/philup/ros2_ws/install/setup.bash && PYTHONPATH=/home/philup/.local/lib/python3.10/site-packages:$PYTHONPATH ros2 run philup_clean eyes_node'
```

It prints `Eyes ready, listening on /eyes`. Press Ctrl+C to stop it, which also turns the LEDs off.

Why the command is this long:

- `sudo` resets the environment, so the command passes `ROS_DOMAIN_ID=3` back in. Without it, the node sits on domain 0 and never hears `/eyes`.
- It forces UDP, because a root node and a normal-user node can't share Fast DDS shared memory.

### 2. Set a pattern by hand

Run this in any terminal that has the environment setup from step 0:

```bash
ros2 topic pub -t 3 -r 2 /eyes std_msgs/msg/String "{data: party}"
```

Replace `party` with any pattern below. `-t 3 -r 2` sends the message three times, half a second apart, so it isn't lost while the two nodes are still finding each other.

| Pattern | What it looks like | Used automatically when |
|---|---|---|
| `party` | Rainbow cycling across both eyes | The cleaning run has finished |
| `searching` | Cyan eyes, held for about 4 s, then a short blink off | The robot is following the cleaning route |
| `ramp` | Solid green, all LEDs | The robot has reached the ramp for drop-off |
| `lowbattery` | Yellow eyes, same blink as `searching` | (manual only) |
| `lost` | Red ring spinning around each eye, with a fading trail | (manual only) |
| `off` | All LEDs off. The node keeps running. | (manual only) |

Pattern names aren't case-sensitive. An unknown name is ignored, and the node logs `Unknown eye pattern`. Sending the pattern that's already showing does nothing, so the animation doesn't restart. The patterns are defined in [`eyes_node.py`](philup_clean/philup_clean/eyes_node.py).

With the script installed, `philup eyes <pattern>` does both steps: it starts the node if needed, then sets the pattern. `philup eyes stop` stops the node.

---

## Troubleshooting

| Symptom | Cause and fix |
|---|---|
| Teleop runs but the robot doesn't move | Run `ros2 topic info /cmd_vel -v`. **Publisher count 0** means the teleop terminal is missing the environment line from step 0 (`ROS_DOMAIN_ID=3`). **No `yahboom_driver` subscriber** means the driver failed: check terminal A, and the motor board's power and USB. |
| Robot twitches when you press `q`/`z` | Press `k` first (see step 2). |
| SSH times out after turning the robot on | It takes several minutes to boot (about 7.5 min; see HANDOFF.md). Wait, then try again. |
| `servo_close` warns `Nothing is listening on /ramp_servo` | Bring-up isn't running. Start bring-up (terminal A) first, then `servo_close`. |
| SLAM never prints `Registering sensor: [Custom Described Lidar]` | It has no scans or odometry. Check that bring-up is running: `ros2 topic hz /scan` and `ros2 topic hz /odom`. |
| Map is smeared or doubled after turns | The heading is wrong. Turn the robot left by hand while watching `ros2 topic echo /odom --field pose.pose.orientation`: `z` must go **up**. If the heading moves the wrong way or drifts, fix the driver, then remap. Don't lift the robot or walk in front of the lidar while mapping. |
| Map save fails with `Failed to spin map subscription` | The map didn't arrive within the timeout. Use the step 2 command, which has `save_map_timeout:=10.0`. If it still fails, run `ros2 topic info /map`: **Publisher count 0** means SLAM isn't running or this terminal is missing `ROS_DOMAIN_ID=3`. |
| `record_ramp: command not found` | Prefix it: `ros2 run philup_clean record_ramp ...`. The same applies to every node. |
| `ValueError: Set ramp_file ...` from the planner | The command got cut off when pasting. Paste the one-line version from step 3. |
| `waypoint_adapter` prints `Goal rejected`, or `ros2 lifecycle get /planner_server` hangs | Nav2 hasn't finished starting. The planner waits for the robot's map position, which only exists after `record_ramp initialize`, and the navigator nodes wait behind it. Put the robot at home and run `initialize`. Check that `planner_server`, `bt_navigator` and `waypoint_follower` are `active [3]` before starting the adapter. **Stop the adapter right away**: older versions run the ramp drop-off even when Nav2 rejected the goals. |
| Nav2 nodes stuck at `unconfigured [1]` or `inactive [2]` | Nav2 gave up starting because `initialize` came too late. Stop Nav2, start it again, and run `record_ramp initialize` straight away. |
| A code change has no effect on the robot | The file was copied to `src/` but not built. Run `colcon build --packages-select <package>` on the robot, then restart that node. Config `.yaml` files don't need a rebuild, just a restart. |
| `scp` says `No such file or directory` for a local file | Run it from this repo's folder (`cd $HOME\OneDrive\Desktop\philup`), or give the full path. |
| Eyes don't change | Check that the eyes terminal printed `Eyes ready` and that the publishing terminal has `ROS_DOMAIN_ID=3`. If the eyes node was started with a plain `sudo ros2 run ...`, it's on the wrong domain. Restart it with the command in [Eye LEDs](#eye-leds). |
| Nodes can't see each other at all | Run `ros2 daemon stop && ros2 daemon start`, and recheck `echo $ROS_DOMAIN_ID` in every terminal. |
