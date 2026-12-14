#!/bin/bash
# Starts everything: the gesture app on Windows (its own window) and the simulation here.
#   tentapick                 (the alias the install command added to ~/.bashrc)
#   tentapick objects:=0      (any launch argument, e.g. an empty pick area, or gui:=false)
APP_DIR="${TENTAPICK_APP:-/mnt/c/Users/Jintu/TentaPick_gestures}"
cd ~/tentapick_ws || exit 1
source /opt/ros/jazzy/setup.bash
source install/setup.bash
if [ -f "$APP_DIR/run_gestures.bat" ]; then
    # in the background: Windows keeps this call open as long as the app runs
    (cd /mnt/c && cmd.exe /c start "" "$(wslpath -w "$APP_DIR/run_gestures.bat")" >/dev/null 2>&1 &)
    echo "[tentapick] gesture app starting in its own window"
else
    echo "[tentapick] gesture app not found in $APP_DIR (set TENTAPICK_APP to its folder)"
fi
exec ros2 launch tentapick sim.launch.py "$@"
