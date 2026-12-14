"""
Robot SDF for the ROS-free Gazebo run: the real URDF, with gz_ros2_control replaced by Gazebo's own
JointPositionController (velocity mode, like gz_ros2_control's position interface) on all 21 joints
and a JointStatePublisher.  Writes robot_direct.sdf next to this file.  Needs the 'gz sdf' tool.
"""
import os, re, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.abspath(os.path.join(HERE, "..", "..", "src"))
sys.path.insert(0, os.path.join(SRC, "tentapick"))
from tentapick.kinematics import Robot


def main():
    R = Robot()
    s = open(os.path.join(SRC, "tentapick_description", "urdf", "tentapick.urdf.xacro")).read()
    s = re.sub(r'<ros2_control.*?</ros2_control>', '', s, flags=re.S)
    s = re.sub(r'<gazebo>\s*<plugin filename="gz_ros2_control.*?</gazebo>', '', s, flags=re.S)
    s = re.sub(r'<xacro:arg[^>]*/>', '', s).replace('xmlns:xacro="http://www.ros.org/wiki/xacro"', '')
    add = '\n  <gazebo><plugin filename="gz-sim-joint-state-publisher-system" name="gz::sim::systems::JointStatePublisher"/></gazebo>'
    for j in R.arm_joints + R.finger_joints:
        add += ('\n  <gazebo><plugin filename="gz-sim-joint-position-controller-system" '
                'name="gz::sim::systems::JointPositionController"><joint_name>%s</joint_name><topic>/direct/cmd/%s</topic>'
                '<use_velocity_commands>true</use_velocity_commands><cmd_max>3</cmd_max><cmd_min>-3</cmd_min></plugin></gazebo>' % (j, j))
    s = s.replace('</robot>', add + '\n</robot>')
    urdf = os.path.join(HERE, "robot_direct.urdf")
    open(urdf, "w").write(s)
    sdf = subprocess.run(["gz", "sdf", "-p", urdf], capture_output=True, text=True, check=True).stdout
    open(os.path.join(HERE, "robot_direct.sdf"), "w").write(sdf)
    print("wrote", os.path.join(HERE, "robot_direct.sdf"))


if __name__ == "__main__":
    main()
