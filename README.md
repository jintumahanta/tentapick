# TentaPick: a 6-DOF arm with a five-finger tendon hand, from CAD to gesture-controlled sorting

I designed a self-contained 6-DOF robot arm with a five-finger tendon hand and a suction cup in
Fusion 360, sized every joint, the hand and the power supply, and built a ROS 2 / Gazebo lab around
it. In simulation the arm finds objects with its wrist depth camera, works out each one's shape and
sorts it onto the right shelf. It can also be driven by hand through a laptop webcam: your palm is a
joystick and the robot's fingers copy yours.

<p align="center"><img src="docs/images/cad/arm_iso.jpg" width="720"></p>

| | |
|---|---|
| **Sorting by shape** | **34 / 34** objects classified and put on the right shelf at the first attempt in Gazebo (9 random trials, two machines); **35 / 35** in 10 offline trials |
| **Gesture control** | Palm-joystick follow mode: **17 / 17** scripted checks in Gazebo, the arm at half speed **0.16 s** after a command. Point mode and mode switching: **7 / 7** |
| **Arm** | 6 DOF, **16.4 kg**, **0.87 m** reach, **0.5 kg** rated payload. Strain-wave gears on J1-J3, smart servos on J4-J6; every joint sized with a margin of at least 1.5 |
| **Hand** | 5 tendon-driven fingers on **one servo**, plus a suction cup: safe lift **0.24-1.58 kg** depending on the grasp (safety factor 2) |
| **CAD** | **94 parts, 272 bodies, 21 joints, 0 interferences**; matches my calculations within **0.6 %** in volume and **1.1 mm** in centre of mass |

**Contents:** [Demo](#demo) · [The arm](#the-arm) · [The hand](#the-hand) · [Sizing](#sizing) ·
[Simulation](#simulation-and-software) · [Results](#results) ·
[Design decisions](#design-decisions-and-what-went-wrong) · [Limitations](#limitations) · [Run it](#run-it)

## Demo

| Follow mode: steer over the box, grab it, carry it, put it down | Point mode: choose the ball, then shelf C |
|---|---|
| ![follow mode](docs/images/demo/follow_grab_and_place.webp) | ![point mode](docs/images/demo/point_mode_ball_to_shelf_c.webp) |
| [full video (42 s)](docs/videos/follow_grab_and_place.mp4) | [full video (35 s)](docs/videos/point_mode_ball_to_shelf_c.mp4) |

<p align="center"><img src="docs/images/demo/follow_driving.webp" width="560"><br>
Follow mode, driving: palm right / left turns the arm, up / down lifts it, towards / away from the
screen folds it in or reaches out (<a href="docs/videos/follow_driving.mp4">full video</a>). Previews run at 3x speed.</p>

## The arm

| Side | Front | Top |
|---|---|---|
| ![side](docs/images/cad/arm_side.jpg) | ![front](docs/images/cad/arm_front.jpg) | ![top](docs/images/cad/arm_top.jpg) |

The arm is a self-contained module: everything it needs (drives, controller, power conversion,
safety relay, vacuum pump) is inside the arm and its 200 mm round base, so the same arm can be bolted
to a table today and to a mobile robot later. Three connectors on the back: 24 V in, the E-stop loop
and one USB-C cable to the host computer.

| Joint | Drive | Ratio | Peak torque needed | Margin |
|---|---|---|---|---|
| J1 base | NEMA 23 closed-loop stepper (CAN) + CSF-20-50 strain-wave gear | 50:1 | 5.4 N·m | motor 4.1, gear 10.5 (peak) |
| J2 shoulder | same stepper with 0.5 N·m brake + 2:1 HTD belt + strain-wave gear | 100:1 | 28.8 N·m | motor 1.5, gear 1.8, brake 2.0 |
| J3 elbow | same stepper with 1.0 N·m brake + 1:1 belt + strain-wave gear | 50:1 | 12.5 N·m | motor 2.3, gear 4.4, brake 5.1 |
| J4 forearm roll | Feetech STS3250 servo + GT2 belt | 4:1 | 3.6 N·m | 2.1 |
| J5 wrist pitch | STS3250 + spur gears (m 0.8) | 3:1 | 3.7 N·m | 1.6 |
| J6 tool roll | STS3250, direct through a jaw coupling | 1:1 | 0.07 N·m | 75 |

* **One joint module, used three times.** J1-J3 share the same CSF-20-50 strain-wave gear with a
  crossed-roller output bearing (zero backlash, 43 N·m rated). The J2 and J3 motors sit low (inside
  the turret, at the bottom of the upper arm) and drive through belts, so the arm carries less
  weight far from the shoulder.
* **Bearings carry the loads, not the servos.** The forearm turns in two 6808 bearings, the wrist
  hangs on two 6800 bearings and the tool flange on two 6802 bearings; the servos only give torque.
* **Wrist:** an Intel RealSense D405 depth camera on the wrist (7-50 cm range, tilted 12° down) and an
  ISO 9409-1-31.5 tool flange, so any gripper can be fitted.
* **Electronics in the base:** Teensy 4.1 controller, CAN bus (1 Mbit/s) to the three steppers, two
  servo buses to the four servos, a USB 3 hub for the controller and the camera, the vacuum pump and
  vent valve. Three rails from one 24 V input: 5 V logic, 12 V for the hand and vacuum, and the 24 V
  motion rail for the motors, brakes and a 12 V buck for the wrist servos.
* **Safety (E-stop category 1):** the pendant opens two channels of a safety relay; the controller
  ramps every joint to a stop at once and 0.5 s later the relay cuts the motion rail. J2 and J3 have
  power-off brakes (margins 2.0 and 5.1), so the arm does not fall. The hand stays powered, so the
  arm stops without dropping what it holds.
* **Mass:** 16.4 kg in total, 11.0 kg of it moving. Full parts list with masses: [`cad/README.md`](cad/README.md).

<p align="center"><img src="docs/images/cad/pose_ready.jpg" width="32%"> <img src="docs/images/cad/pose_pick.jpg" width="32%"> <img src="docs/images/cad/pose_grasp.jpg" width="32%"><br>
Ready, pick and grasp poses (my pose check found no collisions between parts in any of them).</p>

## The hand

| Hand, assembled | Cover off: the tendon drive |
|---|---|
| ![hand](docs/images/cad/hand_closeup.jpg) | ![hand inside](docs/images/cad/hand_cover_off.jpg) |

* **One servo closes five fingers.** The servo turns a spool; a Dyneema cable pulls a carriage on
  three guide rods straight along the tool axis. Each finger hangs on the carriage through its own
  extension spring (1.36 N/mm), so **every finger stops on its own when it touches** and the others
  keep closing: the hand wraps round boxes, cans and balls without any sensing.
* **Fingers:** three PA12 phalanges with silicone pads, POM pulleys and two torsion springs per joint
  that hold the finger open against its stop. The springs' preload (24.5 N·mm per joint) is larger than each
  phalanx's own weight (margins 1.4, 4.0 and 22), so the fingers stand open in any pose, and it sets
  the closing order: base first, then middle, then tip.
* **Grip force is a setting:** the servo runs in torque-limited position mode. At the default 35 N
  per tendon it uses 57 % of its rated torque; the tendons have a safety factor of 20.
* **Suction cup in the palm:** a spring-loaded cartridge (15 mm) plus a bellows cup (about 15 mm) give
  30 mm of give, so the cup can seal on a box top while the fingers close round it.

| Finger mechanics | What each grasp can lift |
|---|---|
| ![finger mechanics](docs/images/analysis/finger_mechanics.jpg) | ![grasp cases](docs/images/analysis/grasp_cases.jpg) |

| Grasp | Contacts | Squeeze | Safe lift |
|---|---|---|---|
| can, 66 mm, from the top | 2 per finger plane | 20 N | 0.41 kg |
| carton 60 mm, cup sealed + fingers (caged) | 8 | 26 N | 0.76 kg |
| ball / fruit, 70 mm (caged) | 13 | 14 N | 0.54 kg |
| ball, 100 mm | 2 | 14 N | 0.24 kg |
| small part, 30 mm (caged, carriage at its end stop) | 15 | 9 N | 0.33 kg |
| suction only: cardboard / smooth plastic | - | - | 0.72 / 1.17 kg |
| suction and fingers together: carton / can (cup on the lid) | - | - | 1.48 / 1.58 kg |

All lifts include a safety factor of 2 and 5 m/s² of vertical acceleration. Data:
[`docs/design/gripper.json`](docs/design/gripper.json).

## Sizing

<img src="docs/images/analysis/joint_torque_sizing.jpg" width="900">

* **Worst case, not typical case.** For every joint I searched the poses for the worst gravity torque
  with a 0.5 kg payload 261 mm past the wrist, then added all joints accelerating at their maximum at
  once. J2 needs 28.8 N·m at its worst pose (24.5 N·m of it gravity).
* **Steppers checked at speed, not at standstill.** A stepper's torque falls with speed, so I modelled
  the pull-out curve at 24 V (with a 0.7 derating) and checked each joint's operating point against
  it (right plot): J2 has a margin of 1.5 at 500 rpm.
* **Payload limits.** At its worst pose each joint could hold: J2 2.16 kg, J3 5.06 kg, J4 1.38 kg,
  J5 0.95 kg. The wrist (J5) sets the static limit, so the rated payload is 0.5 kg.
* **Mounting.** The worst overturning moment is 31.5 N·m and the arm alone only resists 16.6 N·m, so
  it **must be bolted** (4 x M8 on a 170 mm circle). A table or mobile robot carrying it must resist
  47 N·m about its tipping edge.
* **Power.** Peak 6.5 A, average 3.1 A at 24 V: a 24 V 10 A supply (or the host robot's 24 V battery)
  with a margin of 1.5.

<p align="center"><img src="docs/images/analysis/workspace.jpg" width="620"></p>

With the tool pointing straight down, the cup reaches 130-590 mm from the base axis on the table and
40-560 mm at 20 cm height. Full stretch is 0.87 m from the shoulder. Design notes: [`docs/design/DESIGN.pdf`](docs/design/DESIGN.pdf);
numbers: [`docs/design/`](docs/design/).

## Simulation and software

![The test lab](docs/images/lab_overview.png)

The robot model in Gazebo is the same arm: URDF, meshes and the mass and inertia of each link come
from the CAD. The lab has a pick area and four shelves at different heights and distances (A: boxes,
B: cans, C: balls, D: small parts).

![System overview](docs/images/architecture.png)

* **Perception, no training.** Depth image from the wrist camera -> points -> the robot, table and
  shelves removed -> 6 mm voxel clusters -> sphere fit, height and top outline -> ball / can / box /
  small part -> shelf. Before each pick the arm looks again; if the object is not where it was seen,
  it updates its plan.
* **Planning.** J4-J6 form a spherical wrist, so the inverse kinematics is closed-form. Moves are
  planned with RRT-Connect against a sphere model of the arm, the hand and the held object, then
  time-scaled with cubic splines so they start and stop smoothly.
* **Grasping.** Fingers for balls, cans and boxes, suction for small parts; if a pick or place fails,
  the object is put back, the area is scanned again and the object gets another try.
* **Gesture app (Windows, MediaPipe).** Follow mode is rate control: the palm's offset from the
  centre dot sets the turn and lift speeds (the further, the faster, with a dead zone), the change in
  the hand's apparent size sets fold / reach, and the hand's closure drives the fingers. The brain
  moves the target every 20 ms and streams it to the joint trajectory controller with the speed it
  should have there. Point mode: point at an object on the map, then at a shelf.
* **Testing.** Offline trials on a fake robot with a ray-cast depth camera run the real perception,
  planning and task code; in Gazebo a trial runner spawns random objects and scores every trial
  against the simulator's true poses; scripted users test follow mode and mode switching through
  the same link as the app.

| Follow mode window | Point mode window |
|---|---|
| ![follow window](docs/images/follow_mode_window.png) | ![point window](docs/images/point_mode_window.png) |

## Results

### Sorting by shape (auto mode, Gazebo)

| Run | Trials | Objects | Shape called right | On the right shelf | First attempt | Time per trial |
|---|---|---|---|---|---|---|
| my laptop | 3 | 11 | 11 | **11** | 11 | 362-397 s |
| test machine (v7) | 6 | 23 | 23 | **23** | 23 | 98-204 s |
| offline (fake robot, 10 trials) | 10 | 35 | 35 | **35** | - | - |

All four shapes (6 balls, 6 cans, 6 boxes, 5 small parts in the v7 run) were sorted without a miss.
Times are wall-clock and depend on how fast Gazebo runs on the machine. Data:
[`docs/results/`](docs/results/).

### Follow mode (Gazebo, scripted user through the app's link)

| Check | Result |
|---|---|
| every stick direction moves the arm that way, nothing else moves | 6 / 6 |
| steady stick -> steady speed | no dips; slowest moment 74 % of the typical speed |
| response | half speed 0.16 s, 90 % speed 0.24 s after the command (simulation time) |
| fingers follow the hand | close in 0.8 s, open in 0.7 s (wall clock, simulation at 0.57x real time) |
| closed fingers | 5.1 mm apart, never overlapping |
| full task | steer over a can, go down, close the hand, lift, hand lost for 1 s and the can still held, carry to shelf B, open: the can lies on B |
| turning low into the shelves | the gripper goes up and over them instead of stopping |

The finger times are wall-clock, so they depend on how fast the machine runs Gazebo: one run while
the same two CPU cores were busy encoding video measured 1.01 s for opening, just over my 1.0 s limit.
Logs: [`docs/results/checks/`](docs/results/checks/).

### Mode switching (Gazebo)

Pressing P during auto sorting ended the auto job within 0.1 s and the arm stood still within 0.3 s;
S stopped it at once. Every point request was taken the first time, the arm was moving 0.7 s later
and the ball reached shelf C both times (7 / 7).

### The hand closing without overlap

<img src="docs/images/finger_closing.png" width="620">

## Design decisions and what went wrong

* **Five fingers that curl towards one axis meet early.** My finger analysis models one finger in
  its own plane. With five fingers round one axis, the tips meet long before the full curl, and in
  Gazebo (which does not collide a robot's own links) they passed through each other, in the travel
  pose too. Simply stopping them where they touch made the hand
  longer and every offline trial failed, because the planner had been relying on an impossible pose.
  I searched the finger angles on the meshes for the most compact pose without overlap and changed
  the free-air closing to base 40°, middle 30°, tip 90° (still base first): 35 / 35 again.
* **"It looks like a low frame rate."** Measured on the joint states, the arm was already moving
  continuously; the jerky look was the Gazebo window drawing few frames, so I turned shadows off and
  made the launch report whether the GPU or the CPU draws the window. Then streaming each target
  with the speed the arm should still have there showed that ROS 2 Jazzy's trajectory controller
  rejects such targets unless `allow_nonzero_velocity_at_trajectory_end` is set: 600 rejections in
  one test, and the arm only moved when the stick was released.
* **Whole-arm tracking was hard to use.** My first follow mode copied the shoulder, elbow and wrist.
  Kim, Tendick, Ellis and Stark (IEEE J. Robotics and Automation 3(5), 1987) found position control
  better when the robot's workspace is about as large as the operator's hand space, and rate control
  better for a slower robot in a larger one. A webcam sees a hand space much smaller than the arm's
  reach, so I switched to a palm joystick: speed grows with the distance from a centre dot, and only
  the hand needs to be seen.
* **A joystick that stops at every obstacle feels stuck.** Folding in near a shelf stopped dead,
  because the fingertips would have gone into it. Now a turn or fold that would hit something slides
  up and over it; a sweep over all directions and heights found no stuck spots left.
* **Tracking drop-outs.** A closed fist is often lost by the hand tracker for a moment. The app
  reported it as an open hand, so the robot opened and dropped what it held. Now the robot waits with
  its fingers as they were and carries on when the hand is seen again.
* **Grabbing must not block the fingers.** Closing the fist used to start a whole pick routine, so the
  fingers could not open again until it had finished. Now the fingers copy the hand at once, and an
  object is held only when it is really between them as the hand closes.
* **A mode change must stop what is running.** Pressing P during auto did not stop auto, a point
  request made while auto was finishing was filed as an auto override and lost, and a stop waited
  for the planner to finish. Now any mode change stops the job, the planner checks for stop every
  20 iterations and point requests are never dropped.
* **Small things that cost hours.** Objects put out while the arm swung home were knocked away (the
  lab now waits for "at home"). A held object's collision spheres reached into the table it stood on,
  so the arm could never lift it (now spheres inside the object, and up is always allowed when
  already touching).

## Limitations

* Everything here runs in simulation; the arm has not been built yet.
* Grasps in Gazebo use a simulated grasp lock (the object is fixed to the hand when the fingers or the
  cup really hold it), not contact friction, and the fingers are position-controlled joints, not a
  simulated tendon.
* Follow mode's hints ("can below: go down 6 cm") use the simulator's object positions.
* One lab layout, four object shapes, no clutter or stacked objects.
* The gesture app needs a webcam and reasonable light.

## Repository layout

```
cad/                         Fusion 360 archive, STEP, model check, parts list (cad/README.md)
docs/design/                 design notes (DESIGN.pdf), sizing, gripper, pose and mass data
docs/results/                trial results (CSV + JSON) and test logs
docs/images, docs/videos     pictures, plots and the demo videos
src/tentapick_description/   URDF, meshes, ros2_control and controller settings
src/tentapick/               perception, planning, pick and place, modes, gesture link, lab, trial runner, tests
gesture_app/                 Windows app: webcam + MediaPipe -> follow, point and auto modes
tools/                       start script, follow and mode checks in Gazebo, finger gap check, fake ROS
```

## Run it

ROS 2 Jazzy and Gazebo Harmonic on Ubuntu 24.04 (tested under WSL2); the gesture app runs on
Windows with Python 3:

```bash
git clone https://github.com/jintumahanta/tentapick.git ~/tentapick_ws
cd ~/tentapick_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install
bash ~/tentapick_ws/tools/start.sh          # Gazebo + the arm + 4 random objects (+ the gesture app)
```

Packages, every launch option, the gesture keys and troubleshooting: [`docs/USAGE.md`](docs/USAGE.md).
