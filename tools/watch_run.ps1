# Live progress view of a cleaning run (run on the laptop, from anywhere):
#   powershell -ExecutionPolicy Bypass -File tools\watch_run.ps1
# Every $Every seconds: fetch the newest ~/philup_logs/run_*.csv from the
# robot, redraw the route with the driven track (magenta, dot = robot now)
# into $HOME\waypoint_test\live_plot.png, shown by an auto-refreshing page.
# Set up an SSH key first or it asks for the password on every refresh.
param([string]$Robot = "philup@philup.wifi.local.cmu.edu", [int]$Every = 10)
Set-Location "$HOME\waypoint_test"
scp "${Robot}:ros2_ws/src/philup_clean/map/*" . | Out-Null
'<meta http-equiv="refresh" content="3"><img src="live_plot.png" style="max-width:100%">' | Set-Content live.html
Start-Process live.html
while ($true) {
    # one connection: print the newest run CSV (ASCII, not PowerShell's UTF-16 default)
    ssh $Robot 'cat "$(ls -t philup_logs/run_*.csv | head -1)"' | Set-Content -Encoding ascii live_run.csv
    python plot_waypoints.py --map map.yaml --waypoints waypoints.json --ramp ramp_pose.json --track live_run.csv --output live_plot.png | Out-Null
    Write-Host "$(Get-Date -Format T)  updated"
    Start-Sleep $Every
}
