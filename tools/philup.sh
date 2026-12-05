#!/usr/bin/env bash
# philup.sh - one-command bring-up, mapping and cleaning for PhilUp.
# Runs ON THE ROBOT. Long-running nodes live in a tmux session called "philup"
# (windows: cmd, bringup, slam, teleop, nav, clean) so they survive SSH drops.
#
#   philup map            start bring-up + SLAM + teleop, then drive
#   philup save [clr]     mark ramp, save map, stop SLAM/teleop, plan route
#   philup plan [clr]     re-run only the route planner (clearance, default 0.3)
#   philup nav            start Nav2 and localize at the ramp
#   philup clean          start the cleaning run
#   philup stop           stop the cleaning run (cancel Nav2 + zero velocity)
#   philup home           drive back to the ramp pose with Nav2
#   philup speed <m/s>    change Nav2 driving speed live (e.g. 0.2)
#   philup eyes <pattern> party|searching|ramp|lowbattery|lost|off (starts node)
#   philup eyes stop      stop the eyes node
#   philup attach         show the tmux session (Ctrl+b d to leave it)
#   philup status         what's running
#   philup down           stop everything

S=philup
M="$HOME/ros2_ws/src/philup_clean/map"
ROS_ENV='source /opt/ros/humble/setup.bash; cd ~/ros2_ws && source install/setup.bash; export ROS_DOMAIN_ID=3; unset RMW_IMPLEMENTATION FASTRTPS_DEFAULT_PROFILES_FILE'
eval "$ROS_ENV"

say()  { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }
warn() { printf '\033[1;33m!!  %s\033[0m\n' "$*"; }
die()  { printf '\033[1;31mxx  %s\033[0m\n' "$*"; exit 1; }

need_tmux() { command -v tmux >/dev/null || die "tmux missing: sudo apt install -y tmux"; }
has_session() { tmux has-session -t "$S" 2>/dev/null; }
has_win() { has_session && tmux list-windows -t "$S" -F '#W' | grep -qx "$1"; }

# start a window running a command (window stays open afterwards so errors stay visible)
win() {
  need_tmux
  has_win "$1" && stopwin "$1"
  if has_session; then tmux new-window -d -t "$S" -n "$1"
  else tmux new-session -d -s "$S" -n "$1"; fi
  tmux send-keys -t "$S:$1" "$ROS_ENV; $2" Enter
}

# Ctrl+C windows (all at once), wait until each is back at a bash prompt
# (max ~8 s, so ROS can shut down cleanly), then close them
stopwin() {
  local w live=()
  for w in "$@"; do has_win "$w" && { tmux send-keys -t "$S:$w" C-c; live+=("$w"); }; done
  [ ${#live[@]} -eq 0 ] && return 0
  local t=0 busy
  while [ "$t" -lt 16 ]; do
    busy=0
    for w in "${live[@]}"; do
      [ "$(tmux display -p -t "$S:$w" '#{pane_current_command}' 2>/dev/null)" = bash ] || busy=1
    done
    [ "$busy" = 0 ] && break
    sleep 0.5; t=$((t + 1))
  done
  for w in "${live[@]}"; do tmux kill-window -t "$S:$w" 2>/dev/null; done
}

wait_node() {  # wait_node <name> <seconds>
  local t=0
  until ros2 node list 2>/dev/null | grep -q "$1"; do
    sleep 2; t=$((t + 2))
    [ "$t" -ge "$2" ] && return 1
  done
}

show() {  # jump to a window: switch if inside tmux, otherwise attach
  tmux select-window -t "$S:$1"
  [ -n "$TMUX" ] || tmux attach -t "$S"
}

plan() {
  local clr="${1:-0.3}"
  say "Planning route (obstacle_clearance=$clr)"
  ros2 run philup_clean coverage_planner --ros-args \
    -p map_path:="$M/map.pgm" -p output_path:="$M/waypoints.json" \
    -p robot_width:=0.254 -p obstacle_clearance:="$clr" \
    -p ramp_file:="$M/ramp_pose.json" || die "Planner failed"
  echo
  echo "Preview it on your laptop (PowerShell):"
  echo "  cd \$HOME\\waypoint_test"
  echo "  scp \"philup@philup.wifi.local.cmu.edu:ros2_ws/src/philup_clean/map/*\" ."
  echo "  python plot_waypoints.py --map map.yaml --waypoints waypoints.json --ramp ramp_pose.json --output waypoints_plot.png; start waypoints_plot.png"
  echo
  echo "Happy with it?  ->  philup nav      Want different spacing from walls?  ->  philup plan 0.4"
}

cancel_nav() {  # each ros2 CLI call takes seconds on the Pi, so run them together
  ros2 service call /follow_waypoints/_action/cancel_goal action_msgs/srv/CancelGoal "{}" >/dev/null 2>&1 &
  ros2 service call /navigate_to_pose/_action/cancel_goal action_msgs/srv/CancelGoal "{}" >/dev/null 2>&1 &
  ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null 2>&1 &
  wait
}

# ---- eyes (NeoPixels need root; sudo wipes the env, so pass the domain through
#      and use UDP only: root and user nodes can't share Fast DDS shared memory)
eyes_running() { pgrep -f '[e]yes_node' >/dev/null; }
eyes_start() {
  eyes_running && return 0
  cat > /tmp/philup_udp_only.xml <<'XML'
<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors><transport_descriptor>
    <transport_id>udp_only</transport_id><type>UDPv4</type>
  </transport_descriptor></transport_descriptors>
  <participant profile_name="udp_only" is_default_profile="true"><rtps>
    <userTransports><transport_id>udp_only</transport_id></userTransports>
    <useBuiltinTransports>false</useBuiltinTransports>
  </rtps></participant>
</profiles>
XML
  local usp; usp=$(python3 -c 'import site; print(site.getusersitepackages())')
  say "Starting eyes node (asks for the robot password)"
  sudo env ROS_DOMAIN_ID=3 FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/philup_udp_only.xml \
       H="$HOME" USP="$usp" bash -c '
    source /opt/ros/humble/setup.bash && source "$H/ros2_ws/install/setup.bash" &&
    export PYTHONPATH="$USP:$PYTHONPATH" &&
    setsid nohup ros2 run philup_clean eyes_node > /tmp/philup_eyes.log 2>&1 < /dev/null &' \
    || die "sudo failed"
  local t=0
  until eyes_running; do
    sleep 0.5; t=$((t + 1))
    [ "$t" -ge 10 ] && die "Eyes node didn't start. Log: cat /tmp/philup_eyes.log"
  done
  sleep 2   # give it a moment to join ROS before patterns are sent
}

case "$1" in
  map)
    need_tmux
    if has_session; then
      read -rp "A philup session is already running. Restart everything? [y/N] " a
      [ "$a" = y ] || exit 0
      "$0" down
    fi
    tmux new-session -d -s "$S" -n cmd
    tmux send-keys -t "$S:cmd" "$ROS_ENV" Enter
    say "Bring-up"
    win bringup "ros2 launch philup_teleop bringup.launch.py"
    wait_node yahboom_driver 60 || warn "Driver not seen yet - check: philup attach, window 'bringup'"
    say "Closing bin servo"
    ros2 run philup_clean servo_close
    say "SLAM"
    win slam "ros2 run slam_toolbox async_slam_toolbox_node --ros-args --params-file ~/ros2_ws/src/philup_teleop/config/mapper_params_online_async.yaml -p use_sim_time:=false"
    wait_node slam_toolbox 30 || warn "SLAM not seen yet - check window 'slam'"
    win teleop "ros2 run teleop_twist_keyboard teleop_twist_keyboard"
    cat <<'TXT'

  Opening the teleop window. HOLD keys to drive:
     i forward   , back   j / l turn   k stop   (k first, then q faster / z slower)
  Map the walls, then the middle. Park at HOME facing the return direction.

  Then press  Ctrl+b  then  0  (the 'cmd' window) and run:   philup save
  (Ctrl+b n / p = next / previous window,  Ctrl+b d = leave tmux, all keeps running)
TXT
    read -rp "Press Enter to open teleop... " _
    show teleop
    ;;

  save)
    has_win slam || warn "SLAM window isn't running - the ramp save needs SLAM"
    say "Marking HOME / ramp pose - robot must be parked there"
    ros2 run philup_clean record_ramp save "$M/ramp_pose.json" || die "Ramp save failed"
    say "Saving map"
    for i in 1 2 3; do
      ros2 run nav2_map_server map_saver_cli -f "$M/map" --ros-args -p free_thresh_default:=0.196 && break
      [ "$i" = 3 ] && die "Map save failed 3 times"
      warn "Map save failed, retrying ($i/3)"; sleep 2
    done
    say "Stopping teleop and SLAM (bring-up keeps running). Don't move the robot."
    stopwin teleop slam
    plan "$2"
    ;;

  plan) plan "$2" ;;

  nav)
    need_tmux
    has_win bringup || die "Bring-up isn't running. Start with: philup map"
    has_win slam && warn "Stopping SLAM (can't run with Nav2)"
    stopwin slam teleop
    [ -f "$M/waypoints.json" ] || die "No route yet: philup plan"
    say "Starting Nav2"
    win nav "ros2 launch philup_clean nav.launch.py"
    t=0
    until ros2 lifecycle get /amcl 2>/dev/null | grep -q active; do
      sleep 3; t=$((t + 3))
      [ "$t" -ge 90 ] && die "AMCL not active after 90 s - check: philup attach, window 'nav'"
    done
    say "Localizing at HOME (robot must be on the ramp, as marked)"
    ros2 run philup_clean record_ramp initialize "$M/ramp_pose.json" || die "Initialize failed"
    echo; echo "Ready.  ->  philup clean     (optional first: philup eyes searching)"
    ;;

  clean)
    has_win nav || die "Nav2 isn't running: philup nav"
    say "Starting cleaning run - robot will move. Stop with: philup stop"
    win clean "ros2 run philup_clean waypoint_adapter $M/waypoints.json"
    if [ -n "$TMUX" ]; then show clean; else echo "Watch it with: philup attach  (window 'clean')"; fi
    ;;

  stop)
    has_win clean && tmux send-keys -t "$S:clean" C-c
    say "Cancelling Nav2 goals and stopping motors"
    cancel_nav
    ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist '{}' >/dev/null 2>&1   # in case Nav2 sent one more command
    echo "Stopped. If it still moves: philup down"
    ;;

  home)
    has_win nav || die "Nav2 isn't running: philup nav"
    has_win clean && { tmux send-keys -t "$S:clean" C-c; cancel_nav; }
    say "Driving back to HOME"
    goal=$(python3 - "$M/ramp_pose.json" <<'PY'
import json, math, sys
r = json.load(open(sys.argv[1]))
print('{pose: {header: {frame_id: map}, pose: {position: {x: %f, y: %f}, '
      'orientation: {z: %f, w: %f}}}}' % (r['x'], r['y'],
      math.sin(r['yaw'] / 2), math.cos(r['yaw'] / 2)))
PY
)
    ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "$goal"
    ;;

  speed)
    [ -n "$2" ] || die "Usage: philup speed 0.2   (m/s, default 0.1)"
    ros2 param set /controller_server FollowPath.desired_linear_vel "$2"
    ;;

  eyes)
    case "$2" in
      stop) sudo pkill -f '[e]yes_node' && echo "Eyes node stopped" ;;
      party|searching|ramp|lowbattery|lost|off)
        eyes_start
        ros2 topic pub -t 3 -r 2 /eyes std_msgs/msg/String "{data: $2}" >/dev/null
        echo "Eyes: $2" ;;
      *) die "Usage: philup eyes party|searching|ramp|lowbattery|lost|off|stop" ;;
    esac
    ;;

  attach) need_tmux; has_session || die "Nothing running"; tmux attach -t "$S" ;;

  status)
    has_session && { echo "tmux windows:"; tmux list-windows -t "$S" -F '  #W'; } || echo "No philup session"
    eyes_running && echo "eyes node: running" || echo "eyes node: off"
    ;;

  down)
    has_session || { echo "Nothing running"; exit 0; }
    has_win clean && { tmux send-keys -t "$S:clean" C-c; cancel_nav; }
    stopwin clean nav teleop slam
    stopwin bringup   # last, so the driver stops the motors after everything else
    tmux kill-session -t "$S" 2>/dev/null
    echo "All stopped. (Eyes node, if on: philup eyes stop)"
    ;;

  *) sed -n '2,19p' "$0" | sed 's/^# \{0,1\}//' ;;
esac
