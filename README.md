# TentaPick: a gesture-controlled 6-DOF pick-and-place arm

ROS 2 Jazzy + Gazebo Harmonic, with a five-finger tendon hand, a suction cup and a wrist depth camera.
The robot finds objects on a table with its camera, works out each one's shape and sorts it onto the
right shelf. You can also drive it with your hand through a laptop webcam (MediaPipe): your palm is a
joystick and the robot's fingers copy yours.

![The test lab: TentaPick, four shelves at different heights and distances, objects in the pick area](docs/images/lab_overview.png)

## What it does

* **Auto mode**: scans the pick area with the wrist depth camera, segments the objects, calls each one
  a ball, can, box or small part, and puts it on that shape's shelf (A-D). If an object is not where it
  was seen, it looks again; if it cannot be placed, it is put back.
* **Point mode**: point at an object on the map with your index finger, then at a shelf: the robot moves
  that object there.
* **Follow mode**: your palm is a joystick. Right / left of the dot turns the arm, up / down moves the
  gripper, towards / away from the screen folds it in or reaches out; the further from the dot, the
  faster. Close your hand round an object to hold it, open it to let go.

![Follow mode window (drawn here with synthetic test hands): start at the dot, drive, hold and carry](docs/images/follow_mode_window.png)

## Results (simulation)

| What | Result |
|---|---|
| Auto sorting in Gazebo, 6 random trials (seed 21) | **23 / 23** objects called right and on the right shelf |
| Auto sorting offline (fake robot, ray-cast depth, the real perception / planning / task code) | **35 / 35** (10 trials); earlier 139 / 140 over 40 trials |
| Follow mode in Gazebo with a scripted user (`tools/follow_check.py`) | **17 / 17** checks: every direction, steady speed (no dips), fingers follow at once, grab, lift, carry, place on the right shelf, slide over shelves instead of getting stuck |
| Follow mode response | half speed 0.16 s and 90 % speed 0.24 s after a command; slowest moment of a steady move 88 % of its typical speed |
| Mode switching in Gazebo (`tools/modes_check.py`) | **7 / 7**: P during auto stops it in 0.05-1.7 s, S in 0.05 s, every point request taken the first time |
| Hand | the five fingers stay at least 4 mm apart from open to closed (checked on the finger meshes) |
| Unit tests | package: IK round trip, tool pose, finger gaps, shape recognition, one full sort; gesture app: 16 tests |

![Gap between the fingers while the hand closes, before and after the fix](docs/images/finger_closing.png)

## How it is built

![System overview](docs/images/architecture.png)

* **Kinematics**: J4-J6 form a spherical wrist, so the inverse kinematics is closed-form.
* **Planning**: RRT-Connect in joint space against a sphere model of the arm, hand and held object,
  then cubic time scaling, so moves start and stop smoothly.
* **Perception** (no training): depth image from the wrist camera -> points -> the robot, table and
  shelves removed -> 6 mm voxel clusters -> sphere fit, height and top outline -> ball / can / box /
  small part -> shelf.
* **Follow mode**: rate control. Every 20 ms the gripper target moves at the commanded speeds in
  cylinder coordinates round the base, stays reachable and collision-free (a blocked axis stops, the
  others go on; a turn or fold into a shelf slides up and over it), and is streamed to the joint
  trajectory controller together with the speed it should have there.
* **Design of the arm and hand**: `docs/DESIGN.pdf` (joint modules, strain-wave gears, the tendon hand,
  load and torque sizing, electronics and safety).

![Point mode window: the map with the objects and shelves A-D](docs/images/point_mode_window.png)

## Limitations (said plainly)

* Everything here runs in simulation. Nothing has run on a real arm yet.
* Grasps in Gazebo use a simulated grasp lock (the object is fixed to the hand when the fingers or the
  cup really hold it), not contact friction.
* Follow mode's hints ("can below: go down 6 cm") use the simulator's object positions.
* The gesture app needs a webcam and good light; tracking can drop out for a moment (the robot then
  waits).

## Repository layout

```
src/tentapick_description/   URDF, meshes and controller settings of the arm and the hand
src/tentapick/               the brain (perception, planning, pick and place, gestures link), the world,
                             the lab and trial runner, offline tests
gesture_app/                 Windows: webcam + MediaPipe hand tracking -> robot
tools/                       start.sh, follow_check.py, modes_check.py, finger_gap.py,
                             fake_ros/ (the brain on a fake ROS), gz_direct/ (Gazebo without ROS)
docs/                        DESIGN.pdf, images
```

## Quick start

```bash
git clone https://github.com/jintumahanta/tentapick.git ~/tentapick_ws
cd ~/tentapick_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
cp -r ~/tentapick_ws/gesture_app/. /mnt/c/Users/<you>/TentaPick_gestures/     # the Windows app
TENTAPICK_APP=/mnt/c/Users/<you>/TentaPick_gestures bash ~/tentapick_ws/tools/start.sh
```

Packages to install first and every other detail are below.

## The lab

| Shelf | Where | Top height | Holds (auto mode) |
|---|---|---|---|
| A | left, near (0.36 m) | 4 cm | boxes |
| B | right (0.42 m) | 14 cm | cans |
| C | back left (0.36 m) | 24 cm | balls |
| D | back right, far (0.50 m) | 8 cm | small parts (and anything it can't classify) |

Every shelf top is a tray with a 15 mm rim (balls stay put). Objects start in the green pick area in
front of the arm. Change anything in `tentapick/config/scene.yaml`, then `ros2 run tentapick gen_world`.

## Set up (WSL Ubuntu 24.04, ROS 2 Jazzy)

```bash
sudo apt update
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-controller-manager ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui python3-numpy python3-scipy python3-yaml
cd ~/tentapick_ws && colcon build --symlink-install && source install/setup.bash
```

Quick check without Gazebo (fake robot, ray-cast depth camera, real perception and planning):

```bash
ros2 run tentapick offline_trials --trials 3
```

## Run

```bash
ros2 launch tentapick sim.launch.py            # Gazebo + controllers + brain + lab
#   gui:=false  headless (faster)      objects:=0  empty pick area (default: 4 random objects, put out
#                                                   once the arm is at home)
```

The Gazebo window opens close behind the robot. Mouse: left drag turns the view, wheel zooms, middle
drag pans.

Second terminal (`source ~/tentapick_ws/install/setup.bash` first):

```bash
ros2 run tentapick check_sim                                                # 1-minute self-test first
ros2 run tentapick trial_runner --ros-args -p trials:=10 -p objects:=4      # the automatic, scored test
```

By hand (each command prints what the robot says until it is done):

```bash
ros2 run tentapick cmd new 4       # 4 new random objects in the pick area (the arm moves out of the way)
ros2 run tentapick cmd auto        # sort them all by shape
ros2 run tentapick cmd scan        # look and list what is there, numbered
ros2 run tentapick cmd pick 2 C    # object 2 to shelf C
ros2 run tentapick cmd stop        # also: home, clear
```

Results of the trial runner go to `~/tentapick_trials/<date-time>/results.csv` and `summary.json`: for
every object, the shape the robot called it, the shelf it ended on, and whether that is the right shelf
for its true shape.

## Starting it again later

With the shortcut (`echo "alias tentapick='bash ~/tentapick_ws/tools/start.sh'" >> ~/.bashrc`), in a new
WSL terminal type:

```bash
tentapick                  # gesture app (Windows window) + simulation; Ctrl+C stops the simulation
tentapick objects:=0       # same, with an empty pick area (any launch argument works)
```

Without the shortcut it is `bash ~/tentapick_ws/tools/start.sh`. To stop: Ctrl+C in the WSL terminal and
Q in the gesture window.

## Gesture control (Windows)

1. Python on Windows, once (any 3.9 or newer; MediaPipe 1.x supports them all):
   `winget install -e --id Python.Python.3.12` in PowerShell, or python.org with "Add to PATH" ticked.
2. Start the simulation in WSL (`ros2 launch tentapick sim.launch.py`) and wait for "at home".
3. Start `run_gestures.bat` in the `gesture_app` folder on Windows (the update command copies it to
   `C:\Users\<you>\TentaPick_gestures`; from WSL: `cmd.exe /c start "" "C:\Users\<you>\TentaPick_gestures\run_gestures.bat"`).
   The first start installs MediaPipe and OpenCV and downloads the hand model (8 MB). The window is
   small and stays on top at the right edge of the screen, so Gazebo fits beside it.
4. Four objects are already in the pick area (**N** puts out new ones), then use the modes. Keys: **F** follow, **P** point, **A** auto, **N** new
   objects, **U** suction (follow mode), **S** stop, **I** idle, **Q** quit. Or hold a V-sign for 1 s
   to switch mode.

**Follow mode: your palm is a joystick.** Only your hand is tracked, not your arm. The window shows a
dot in the middle with a small green square round it (the dead zone) and a larger grey square (full
speed).

1. Hold your open palm on the dot for half a second: the orange ring fills, the dot turns green.
2. Move your palm away from the dot to drive. The further from the dot, the faster; nothing happens
   inside the green square, so you can rest there.

| You | Robot |
|---|---|
| palm right / left of the dot | the arm turns right / left round its base |
| palm above / below the dot | the gripper goes up / down |
| palm in a corner | both at once (up while turning, ...) |
| hand towards the screen | the arm folds in (gripper towards the base) |
| hand away from the screen | the arm reaches out (as far as it can) |
| close / open your hand | the robot's fingers close / open with yours, at once |
| close your hand round an object | the robot holds it (the window says "close your hand" when it is between the fingers) |
| open your hand | it lets go: over a shelf the object lands on the shelf |
| the camera loses your hand (fist, fast move, edge of the picture) | the robot waits, fingers as they were; it carries on when your hand is seen again |
| your hand away for more than 4 s | start again at the dot |
| turn or fold into a shelf | the gripper goes up and over it instead of stopping |

Towards / away from the screen has no fixed zero: it counts from the size your hand had when you started
at the dot (the bar on the right edge; its green middle does nothing), so sit however is comfortable and
start again at the dot if you move your chair. Speed grows with the square of the distance from the
dead zone, so small offsets give fine, slow moves. Keys: **R** swaps fold and reach, **1 / 2 / 3 / 4** speed
x0.5 / x1 / x1.5 / x2, **U** suction (small parts), **M** shows the map with the gripper on it, **+ / -** window
size, **H** hides the instructions panel under the picture. The window also says why the gripper stopped ("can't go further: down") and what is below it
("can 6 cm below: go down", "close your hand: the can is between the fingers"); in the simulation these
hints come from the simulator's object positions.

| Mode | Gesture | Robot |
|---|---|---|
| Point | point at an object on the map for 1 s, then at a shelf for 1 s | the robot picks that object and puts it there |
| Auto | (A key) | the robot sorts everything by shape; pointing still overrides an object's shelf |

The app talks to the robot over TCP port 5055. WSL forwards Windows' `localhost` to WSL by default; if
it says "NOT connected" while the simulation runs, run `hostname -I` in WSL and start the app with
`run_gestures.bat --host <that address>`.

What has been checked without a webcam: the recogniser and the palm tracker on synthetic hands (15
tests), and the robot side in Gazebo with a scripted user sending the app's messages over the same link:
17 of 17 checks (each direction of the stick, steady speed under a steady stick, fingers closing and
opening at once, closed fingers not overlapping, a full grab: steer over a can, go down, close, lift,
the hand lost for 1 s and the can still held, carry it to shelf B, open, the can lies on B; and turning
low into the shelves: the gripper goes up over them; `tools/follow_check.py`). The webcam itself, your lighting
and how it feels are the part only you can test.

## How it works (short)

* **Auto mode** (`tasks.py`, `sort_all`): one scan of the pick area, then the objects one after
  another, each straight from the shelf the last one went to: a close look at it (still there? what
  is it?), pick, place. The area is scanned again only when something did not go as planned, and once
  at the end to make sure it is empty.
* **Perception** (`perception.py`): depth image(s) -> points -> drop the robot, table, shelf tops and
  rims -> 6 mm voxel clusters -> per object: height, top outline (circularity, rectangle fill), sphere
  fit -> ball / can / box / small. The hand sits in front of the wrist camera, so the robot picks its
  camera poses by how much of the zone each one sees past the hand (2 views cover 95 %), and takes one
  close look at an object before it grasps it.
* **Planning** (`planner.py`, `collision.py`): closed-form IK, sphere model of the robot against boxes
  for the shelves and objects, RRT-Connect in joint space, straight-line approach and retreat. A
  collision check is one vectorised test of all 111 robot spheres against all boxes (0.2 ms), edges are
  checked end first and then by halving, so a plan takes milliseconds.
* **Motion** (`planner.py`, `smooth`): every planned path is resampled (at most 3 degrees per joint per
  point), timed so the arm slows down only where the path turns and ramps up and down at the ends, and
  sent with joint velocities, so the controller moves along a smooth spline instead of stopping and
  starting at every point. The mid-point of every spline segment is collision-checked too.
* **Follow mode** (`joytrack.py` in the app, `follow_loop` and `joy_step` in the brain): rate control.
  The app sends your palm's offset from the dot (and the change in your hand's size) as three speeds,
  turn, up / down and reach, plus how closed your hand is, 30 times a second; a One Euro filter takes
  out the jitter. Every 20 ms the brain moves the gripper target at those speeds in cylinder
  coordinates round the base (ramped over 0.25 s, so no jerk), keeps it reachable, out of the robot's
  own column and collision-free (an axis that cannot move stops, the others go on), solves the IK and
  streams the joint target 0.1 s ahead together with the joint speed it should have there. Holding and
  letting go use the simulated grasp lock below.
* **Camera** (URDF): the wrist camera renders only when the brain asks for a picture (a trigger
  message); rendering all the time was most of what slowed the simulation down.
* **Grasping** (`tasks.py`): balls, cans, boxes: fingers wide open, cup on top, cup pushed in 22 mm,
  fingers close. Small parts: suction only, then the fingers curl in for the trip. Placing: object
  lowered to 12 mm above the tray (higher if the fingertips would touch), released with the hand
  opened fully, lifted straight off; objects already on the shelves are obstacles for the planner.
* **Grasp lock in simulation** (`grasplock.py`): Gazebo cannot model the suction cup or the soft tendon
  grip, so when the cup really sits on an object's top, or the fingers really have closed round it, the
  object is fixed to the hand with a Gazebo detachable joint, and freed on release. If the robot is in
  the wrong place, nothing is locked and the pick fails, as it would for real.

## How the simulation is wired

Everything the robot software and the test tools do to Gazebo goes through ROS and the ros_gz bridge
(`config/bridge.yaml`, generated with the world by `gen_world`), except spawning and deleting with an
old bridge (below):

| What | ROS side | Gazebo side |
|---|---|---|
| spawn an object | service `/world/pick_lab/create` (`ros_gz_interfaces/srv/SpawnEntity`), pose always given | UserCommands |
| delete an object | service `/world/pick_lab/remove` (`DeleteEntity`) | UserCommands |
| where an object is | `/tentapick/obj_k/pose` (`PoseStamped`) | PosePublisher in the object's SDF |
| grasp lock | `/tentapick/obj_k/attach`, `/detach` (`Empty`); answer on `/tentapick/obj_k/state` | DetachableJoint in the object's SDF |
| arm and fingers | `arm_controller`, `hand_controller` (FollowJointTrajectory) | gz_ros2_control |
| camera, clock | `/wrist_camera/*`, `/clock` | rgbd camera on the wrist |

`lab.py` (LabClient) is the one place that spawns, releases, checks and removes objects; the trial
runner and the self-test both use it. ros_gz_bridge reads services from its config file only from
version 1.0.17 (July 2025) on. With an older bridge, `sim.launch.py` leaves the two service entries
out and LabClient sends the same create / remove requests (name, SDF, pose) with `gz service`
instead; `check_sim` and the trial log say which of the two is used.

Lessons from getting this running in Gazebo (each one cost a failed run):

* **A spawn request's pose wins over the SDF `<pose>`.** `ros_gz_sim create` always sends one (0 0 0
  unless `-x -y -z` are given), so every object appeared inside the robot base. The lab now spawns
  through the SpawnEntity service with the pose set.
* **ros_gz_bridge drops model names** when it turns `/world/<w>/dynamic_pose/info` into TF, so object
  poses come from a PosePublisher per object instead.
* **A DetachableJoint attaches as soon as its model appears.** New objects are locked to the hand until
  released, and the release is confirmed through the joint's state topic.
* **Real contact keeps objects in curled fingers.** The hand opens fully before it lifts off a shelf,
  and never curls its fingers while it is still down at the object.
* **Gazebo runs at 0.3-0.5 x real time on a laptop**, so motion time-outs are measured in simulation time.
* **Rendering is the expensive part of the simulation.** With the camera rendering 10 times a second
  the simulation ran at 0.43 x real time here; rendering on request brought it to 0.88.
* **Thinking time adds up.** The arm used to go back to a scan pose after every object, and between
  moves it spent seconds (half a minute on a busy laptop) choosing camera views and planning. Now it
  scans once and works from shelf to object, and the view search, IK and collision checks are much
  cheaper: the idle time between moves fell from about 25 s to 5 s per object here.
* **A trajectory of positions only is a chain of straight lines.** The arm controller interpolates
  linearly between points that have no velocities, so the arm sped up and slowed down at every
  waypoint (it looked like moving in steps). With velocities it fits a smooth spline. Same layout and
  objects, before and after: drops in joint speed in the middle of a move 12 -> 0, 99th percentile of the
  joint accelerations 12.3 -> 5.7 rad/s2.
* **Jerky motion in the Gazebo window is usually the window, not the arm.** Measured on /joint_states,
  v6's follow mode already moved continuously (no stops; the slowest moment of a steady move at 53 % of
  the typical speed with the tracker at 10 frames a second); v7's joystick at 77 %, and its speed no
  longer depends on the camera's frame rate (the brain moves the target every 20 ms). What makes
  motion look like a low frame rate is the window drawing few frames: shadows (now off), or WSL
  drawing it on the CPU. `sim.launch.py` prints which renderer draws the window and warns if it is the
  CPU (llvmpipe).
* **Streamed targets must carry their speed, and Jazzy must be told to accept it.** Each follow target is
  sent 0.1 s ahead with the speed the arm should still have there, so the controller does not brake
  towards it. Jazzy's trajectory controller rejects such targets unless
  `allow_nonzero_velocity_at_trajectory_end` is true: the first test logged "Velocity of last trajectory
  point ... is not zero" 600 times, and the arm only moved once the stick was released.
* **A mode change must stop what is running, and stop must not wait for the planner.** Pressing P
  during auto did not stop auto (only follow was stopped on a mode change), a point request that came
  while auto was still finishing was filed as an auto override and lost, and a stop only took effect
  at the next move, seconds later while the planner was searching. Now any mode change stops the job,
  the planner checks for stop every 20 iterations, the camera wait too, and point mode skips the
  extra scan when the objects are already known. `tools/modes_check.py` in Gazebo: P during auto
  stopped it in 0.05-1.7 s, S in 0.05 s, both point requests were taken at once, the arm moved within
  a second, and the objects went to their shelves (7/7).
* **A joystick that stops at every obstacle feels stuck.** First webcam test: folding in near a shelf
  stopped dead, because the fingertips would have gone into the shelf, and after a tracking drop-out of
  0.35 s the app wanted the dot again (and reported the hand open, so a held object fell). Now a turn
  or fold that would hit something slides up and over it, a drop-out of up to 4 s just pauses (fingers
  held), and the speeds are smoothed (0.12 s) and gentler near the dot.
* **Five fingers that curl towards one axis meet early.** With the old closing schedule the fingertips
  touched at 32 % of the tendon pull, and Gazebo (which does not collide a robot's own links) let them
  pass through each other from there on, in the travel pose too. Stopping them where they touch made
  the hand longer than the planner was used to (10 of 10 offline trials failed); the closing schedule
  that is free of overlap all the way and compact enough is base 40, middle 30, tip 90 degrees
  (`hand.py`, `tools/finger_gap.py`).
* **An object put out while the arm swings home gets knocked away.** The lab now waits for "at home"
  before it puts the start-up objects out.
* **Shadows are the dearest thing the Gazebo window draws.** They are off; the wrist camera never
  needed them.
* **Gazebo's window starts 6 m away from the world.** `config/gui.config` starts it close behind the
  robot's right shoulder, with a lighter background and without the side panels.
* **Gazebo answers create / remove when it has queued the request, not when it is done.** A new object
  with the name of one still being removed is refused, so LabClient counts an object as gone when its
  pose messages stop, and as spawned when they start.

## Offline tests

```bash
cd ~/tentapick_ws/src/tentapick && python3 -m pytest -q test      # kinematics vs CAD, IK, shapes, one full sort
python3 ~/tentapick_ws/tools/fake_ros/run_brain_fake.py               # brain_node's ROS code on a fake ROS
python3 ~/tentapick_ws/tools/finger_gap.py                            # gap between the fingers, open to closed
```

Follow mode in Gazebo with a scripted user (simulation running, second terminal):

```bash
python3 ~/tentapick_ws/tools/follow_check.py
python3 ~/tentapick_ws/tools/modes_check.py      # auto -> point without S, stop during auto
```

Offline results (fake robot, noise-free ray-cast depth, the real perception / planning / task code):
v6, 40 random trials, 140 objects: shape called right 140/140, on the right shelf 139/140. v7 (new
finger closing): 10 trials (seed 5), 35 objects: **35/35 called right and on the right shelf**, the same
as v6 on the same trials.

Results in Gazebo (ROS 2 Jazzy, Gazebo Harmonic, ros_gz 1.0.25, `sim.launch.py` headless):

* v6 on the laptop (real-time factor about 0.9): check_sim passed, 6 trials (seed 21), 23 objects: all 23
  called right and put on the right shelf at the first attempt, 664 s for the six trials.
* v7, on a machine where Gazebo ran at 0.57 x real time on the CPU: check_sim passed, the same 6 trials
  (seed 21): **23/23 on the right shelf**, 98-204 s per trial (slower here only because the simulation
  ran slower). Follow mode, `tools/follow_check.py`: **17/17** (directions, steady speed: no dips, slowest
  moment 88 % of the typical speed, half speed 0.16 s and 90 % speed 0.24 s after the command; fingers closing in 0.8 s and opening in 0.7 s wall clock with the
  simulation at 0.57; closed fingers 5.1 mm apart; grab a can, lift, hand lost 1 s and still held, carry,
  put it on shelf B; turn low into the shelves: up and over).

These are simulation results with a simulated grasp lock, not hardware.

## If something does not work in Gazebo

**First run the self-test** (simulation running and "at home", second terminal):

```bash
ros2 run tentapick check_sim
```

It checks the chain in order (one simulation running, clock, joint states, depth camera, brain, spawning
a test box, Gazebo confirming its grasp-lock release, the box staying where it was put, the robot's own
scan finding it) and stops at the first broken link with what to do. It uses the same LabClient as the
trial runner, so once it says ALL CHECKS PASSED the trials can run.

* **Leftovers of an earlier run**: `sim.launch.py` stops old Gazebo servers, bridges, brains and
  spawners before it starts (it prints what it found). An old Gazebo that survived Ctrl+C would answer
  requests too.
* **How objects are spawned**: line 5 of check_sim and the trial log say it: ROS services through the
  bridge, or the gz command line when ros_gz_bridge is older than 1.0.17. To force one, run
  `export TENTAPICK_LAB_BACKEND=gz` (or `ros`) in the terminal of check_sim / trial_runner.
* **Trial log says SETUP PROBLEM**: the objects were not ready (not spawned, grasp lock not released, or
  not where they were put). That trial is not scored; the reason is in `setup_note` in results.csv.
* **Scan finds nothing**: the brain's scan line ends with `[depth points .., off the robot .., in the
  zone .., above the table .., clusters ..]`. The first number that is 0 shows where the points are lost.
* **Robot does not move**: `ros2 control list_controllers` should show three active controllers.
* **No depth images, or empty ones**: in WSL, rendering sensors needs the GPU driver for WSLg
  (`wsl --update`); `export LIBGL_ALWAYS_SOFTWARE=1` before launching is the slow fallback.
* **Motion in the Gazebo window looks like a low frame rate**: the launch prints "Gazebo window drawn
  by: ..." near the top. `llvmpipe` means the CPU draws it: in Windows PowerShell `wsl --update`, then
  `wsl --shutdown`, update the graphics driver, start again. A smaller Gazebo window also draws faster.
* **Gazebo window crashes in WSL**: run `gui:=false`, and watch with
  `GZ_PARTITION=tentapick gz sim -g --gui-config $(ros2 pkg prefix tentapick)/share/tentapick/config/gui.config`
  in a second terminal.
* **Gazebo problem or ROS problem?** `tools/gz_direct/run_sort.py` runs the same sorter in real Gazebo
  without ROS and saves before/after pictures in `~/tentapick_direct` (needs
  `sudo apt install python3-gz-transport13 python3-gz-msgs10` once, then
  `/usr/bin/python3 tools/gz_direct/run_sort.py --seed 1`).
