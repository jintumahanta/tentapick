# TentaPick gesture app (Windows)

Your laptop camera + MediaPipe hand tracking -> the TentaPick robot running in WSL (or later, the real one).

1. Python on Windows, once (3.9 or newer): `winget install -e --id Python.Python.3.12` in PowerShell, or
   python.org with "Add python.exe to PATH" ticked.
2. Start the simulation in WSL: `ros2 launch tentapick sim.launch.py`, wait for "at home".
3. Double-click `run_gestures.bat`. The first run makes a Python environment in this folder, installs
   MediaPipe and OpenCV and downloads the hand model (about 8 MB) next to the script.
4. Four objects are already in the pick area (**N** puts out new ones). Choose a mode.

Keys: F follow, P point, A auto, N new objects, U suction, S / Space stop, I idle, M map, + / - window
size, Q quit. In idle and point mode a V-sign held for 1 s goes to the next mode.

The window is 540 px wide (+ / - change it); in point and auto mode the map sits under a smaller
camera picture and stays on top at the right edge of the screen, so
Gazebo fits beside it. The panel under the picture shows the modes (the current one in green), what to
do in it, and the keys; H hides it.

Follow mode: your palm is a joystick. Hold your palm on the dot in the middle until the ring is full,
then move it away from the dot: right / left turns the arm, up / down moves the gripper up / down, the
further the faster. Hand towards the screen folds the arm in, away from the screen reaches out (R
swaps them). The robot's fingers copy yours; close your hand round an object to hold it, open it to let
go (over a shelf it lands there). If the camera loses your hand the robot waits, fingers held, and
carries on when it sees your hand again (after 4 s away: start at the dot). 1 / 2 / 3 / 4: speed x0.5 /
x1 / x1.5 / x2. Details in `~/tentapick_ws/README.md`.

If the window says "NOT connected" while the simulation runs: in WSL run `hostname -I`, then
`run_gestures.bat --host <that address>`.

`gestures.py` is the recogniser (21 MediaPipe landmarks -> open / pinch / fist / point / vsign /
thumbs_up), `joytrack.py` the follow-mode joystick (palm centre and hand size -> three speeds, hand
closure, One Euro filtered), `armtrack.py` the filter and the hand-closure measure it uses.
`python -m pytest tests` checks them on synthetic hands.
