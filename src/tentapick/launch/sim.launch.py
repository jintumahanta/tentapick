"""
TentaPick in Gazebo: the shelf lab, the arm with its controllers, the ROS <-> Gazebo bridge and the brain.

  ros2 launch tentapick sim.launch.py              (Gazebo window + everything)
  ros2 launch tentapick sim.launch.py gui:=false   (headless, e.g. for long trial runs)
  ros2 launch tentapick sim.launch.py objects:=0   (empty pick area; the default is 4 random objects,
                                                   put out once the arm is at home)

Start-up, each step after the previous one has finished:
  Gazebo (pick_lab world)  ->  robot spawned from robot_description  ->  joint_state_broadcaster  ->
  arm_controller  ->  hand_controller  ->  brain (goes home, prints "at home") and lab_node (puts objects
  out at start-up (objects:=N, default 4) and on request: gesture app key N, 'ros2 run tentapick cmd new 4')
The bridge (config/bridge.yaml) starts with Gazebo: clock, wrist camera, the lab services used to spawn
and delete objects, and per object its grasp-lock topics and its pose. ros_gz_bridge reads services from
a config file only from version 1.0.17 on; with an older bridge the two service entries are left out
(no error lines) and the lab spawns objects with the gz command line instead (lab.py).

Before anything starts, processes left over from an earlier run are stopped: an old Gazebo server that
survived Ctrl+C would answer requests too, and its controllers would take the arm commands.
Gazebo's own messages stay on this machine's loopback interface (GZ_IP, needed on WSL2) and in their own
partition (GZ_PARTITION=tentapick). To use the gz command line yourself: export GZ_PARTITION=tentapick
"""
import os
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WORLD = "pick_lab"

# leftovers of earlier runs (the [x]yz patterns do not match the pgrep command line itself)
STALE = [("Gazebo", "[g]z sim"), ("ROS-Gazebo bridge", "ros_gz_bridge/[p]arameter_bridge"),
         ("TentaPick brain", "lib/tentapick/[b]rain"), ("TentaPick lab", "lib/tentapick/[l]ab"),
         ("controller spawner", "controller_manager/[s]pawner"),
         ("robot spawner", "ros_gz_sim/[c]reate")]


def stop_leftovers():
    found = []
    for what, pattern in STALE:
        try:
            pids = subprocess.run(["pgrep", "-f", pattern], capture_output=True, text=True).stdout.split()
        except FileNotFoundError:
            return
        pids = [p for p in pids if int(p) != os.getpid()]
        if pids:
            found.append("%d %s" % (len(pids), what))
            subprocess.run(["kill", "-9"] + pids, capture_output=True)
    if found:
        print("[tentapick] stopped leftovers of an earlier run: " + ", ".join(found), flush=True)
        time.sleep(1.0)
    else:
        print("[tentapick] no leftovers of earlier runs", flush=True)


def package_version(pkg):
    """(major, minor, patch) of an installed ROS package, or None"""
    try:
        v = ET.parse(os.path.join(get_package_share_directory(pkg), "package.xml")).getroot().findtext("version")
        return tuple(int(x) for x in v.strip().split(".")[:3])
    except Exception:
        return None


def bridge_config(tp):
    """config/bridge.yaml, or a copy without its service entries when this bridge cannot read them"""
    path = os.path.join(tp, "config", "bridge.yaml")
    ver = package_version("ros_gz_bridge")
    forced = os.environ.get("TENTAPICK_LAB_BACKEND", "").strip().lower() == "gz"
    if not forced and (ver is None or ver >= (1, 0, 17)):
        return path
    try:
        import yaml
        with open(path) as f:
            entries = [e for e in yaml.safe_load(f) if "service_name" not in e]
        out = os.path.join(tempfile.gettempdir(), "tentapick_bridge_%d.yaml" % os.getuid())
        with open(out, "w") as f:
            yaml.safe_dump(entries, f, sort_keys=False)
    except Exception as e:
        print("[tentapick] could not write a bridge config without services (%s), using bridge.yaml" % e, flush=True)
        return path
    why = "TENTAPICK_LAB_BACKEND=gz" if forced else "ros_gz_bridge %s cannot bridge services from a config file (1.0.17+ can)" % ".".join(map(str, ver))
    print("[tentapick] %s: objects will be spawned with the gz command line" % why, flush=True)
    return out


def check_renderer():
    """which OpenGL renderer draws the Gazebo window. On WSL it should be the GPU (D3D12 / your graphics card);
    'llvmpipe' means the CPU draws it, and the window then shows motion at a few frames a second"""
    if os.environ.get("LIBGL_ALWAYS_SOFTWARE", "") not in ("", "0"):
        print("[tentapick] LIBGL_ALWAYS_SOFTWARE is set: the CPU draws the Gazebo window, so motion looks jerky. "
              "Run 'unset LIBGL_ALWAYS_SOFTWARE' unless the window does not start without it.", flush=True)
        return
    try:
        out = subprocess.run(["glxinfo", "-B"], capture_output=True, text=True, timeout=10).stdout
    except (FileNotFoundError, subprocess.TimeoutExpired):
        print("[tentapick] to see whether the GPU draws the Gazebo window: sudo apt install -y mesa-utils "
              "(then this line shows the renderer)", flush=True)
        return
    r = next((ln.split(":", 1)[1].strip() for ln in out.splitlines() if "OpenGL renderer" in ln), None)
    if r is None:
        return                                   # no display (headless): nothing to say
    if "llvmpipe" in r.lower() or "softpipe" in r.lower():
        print("[tentapick] the Gazebo window is drawn by the CPU (%s): motion will look like a low frame rate. "
              "In Windows PowerShell: wsl --update, then wsl --shutdown, and update the graphics driver" % r, flush=True)
    else:
        print("[tentapick] Gazebo window drawn by: %s" % r, flush=True)


def generate_launch_description():
    stop_leftovers()
    check_renderer()
    desc = get_package_share_directory("tentapick_description")
    tp = get_package_share_directory("tentapick")
    world = os.path.join(tp, "worlds", WORLD + ".sdf")
    gui = LaunchConfiguration("gui")
    robot_description = ParameterValue(Command(["xacro ", os.path.join(desc, "urdf", "tentapick.urdf.xacro"), " sim:=true"]),
                                       value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": PythonExpression(["'-r -v 2 ", world, " --gui-config ", os.path.join(tp, "config", "gui.config"),
                                                       "' if '", gui, "' == 'true' else '-r -s -v 2 ", world, "'"]),
                          "on_exit_shutdown": "true"}.items())
    state_publisher = Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
                           parameters=[{"robot_description": robot_description, "use_sim_time": True}])
    bridge = Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                  parameters=[{"config_file": bridge_config(tp), "use_sim_time": True}])
    # the robot stands at the world origin (its base is fixed there by the URDF's world joint)
    spawn_robot = Node(package="ros_gz_sim", executable="create", output="screen",
                       arguments=["-world", WORLD, "-topic", "robot_description", "-name", "tentapick",
                                  "-x", "0", "-y", "0", "-z", "0"])

    def spawner(name):
        return Node(package="controller_manager", executable="spawner", output="screen",
                    arguments=[name, "--controller-manager", "/controller_manager", "--controller-manager-timeout", "120"])

    jsb, arm, hand = spawner("joint_state_broadcaster"), spawner("arm_controller"), spawner("hand_controller")
    brain = Node(package="tentapick", executable="brain", output="screen", parameters=[{"use_sim_time": True, "sim": True}])
    lab = Node(package="tentapick", executable="lab", output="screen",
               parameters=[{"objects": ParameterValue(LaunchConfiguration("objects"), value_type=int)}])

    def after(first, *then):
        return RegisterEventHandler(OnProcessExit(target_action=first, on_exit=list(then)))

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("objects", default_value="4", description="random objects to put out at start-up (0 = none)"),
        SetEnvironmentVariable("GZ_IP", EnvironmentVariable("GZ_IP", default_value="127.0.0.1")),
        SetEnvironmentVariable("GZ_PARTITION", EnvironmentVariable("GZ_PARTITION", default_value="tentapick")),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.dirname(desc)),
        gazebo, state_publisher, bridge, spawn_robot,
        after(spawn_robot, jsb), after(jsb, arm), after(arm, hand), after(hand, brain, lab),
    ])
