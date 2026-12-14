"""Random object sets for the trials, and their Gazebo SDF (with the grasp-lock joint)."""
import math
import numpy as np

SHAPES = ("ball", "can", "box", "small")


def shelf_distance(shelf, xy):
    d = np.asarray(xy, float) - shelf.center
    a = max(abs(d @ shelf.u) - shelf.size[0] / 2, 0.0)
    b = max(abs(d @ shelf.v) - shelf.size[1] / 2, 0.0)
    return float(np.hypot(a, b))


def random_objects(scene, rng, n=4, shapes=None):
    """n objects in the pick area, at least min_spacing apart. Each: name, shape, pos (centre), size
    (sx, sy, h), yaw, mass, color."""
    shapes = shapes or SHAPES
    out, tries = [], 0
    c, half = scene.pick_center, scene.pick_size / 2
    while len(out) < n and tries < 2000:
        tries += 1
        xy = c + rng.uniform(-half, half)
        if any(np.linalg.norm(xy - o["pos"][:2]) < scene.min_spacing for o in out):
            continue
        if any(shelf_distance(s, xy) < 0.16 for s in scene.shelves):     # room for the open hand
            continue
        shape = shapes[len(out) % len(shapes)] if len(out) < len(shapes) else rng.choice(shapes)
        f = scene.objects[shape]
        u = lambda r: float(rng.uniform(*r))
        if shape == "ball":
            d = u(f["diameter"])
            size = (d, d, d)
        elif shape == "can":
            d = u(f["diameter"])
            size = (d, d, u(f["height"]))
        elif shape == "box":
            size = (u(f["size_x"]), u(f["size_y"]), u(f["height"]))
        else:
            s = u(f["size"])
            size = (s, s, s)
        col = f["colors"][int(rng.integers(len(f["colors"])))]
        out.append(dict(name="obj_%d" % len(out), shape=str(shape), pos=np.array([xy[0], xy[1], size[2] / 2]),
                        size=np.array(size), yaw=float(rng.uniform(-math.pi, math.pi)) if shape in ("box", "small") else 0.0,
                        mass=u(f["mass"]), color=col))
    return out


def _inertia(shape, m, size):
    sx, sy, h = size
    if shape == "ball":
        i = 0.4 * m * (sx / 2) ** 2
        return i, i, i
    if shape == "can":
        r = sx / 2
        ixx = m * (3 * r * r + h * h) / 12
        return ixx, ixx, 0.5 * m * r * r
    return m * (sy * sy + h * h) / 12, m * (sx * sx + h * h) / 12, m * (sx * sx + sy * sy) / 12


def object_sdf(o, robot_model="tentapick", hand_link="link_6"):
    """SDF of one lab object, with two Gazebo systems:
      * DetachableJoint, the simulated grasp lock (the real hand holds by suction and tendon fingers, which
        Gazebo cannot simulate): brain_node attaches it when the cup or the closed fingers really are on the
        object, and detaches it on release. It starts ATTACHED when the object appears (that is how the
        system works), so LabClient.release() frees every new object. Gazebo answers on .../state.
      * PosePublisher: the object's world pose on /tentapick/<name>/pose.
    The <pose> here is only a default: LabClient sends the pose with the spawn request, and Gazebo uses that.
    """
    sx, sy, h = o["size"]
    if o["shape"] == "ball":
        geo = "<sphere><radius>%.4f</radius></sphere>" % (sx / 2)
    elif o["shape"] == "can":
        geo = "<cylinder><radius>%.4f</radius><length>%.4f</length></cylinder>" % (sx / 2, h)
    else:
        geo = "<box><size>%.4f %.4f %.4f</size></box>" % (sx, sy, h)
    ixx, iyy, izz = _inertia(o["shape"], o["mass"], o["size"])
    r, g, b = o["color"]
    n = o["name"]
    x, y, z = (float(v) for v in o["pos"])
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <model name="{n}">
    <pose>{x:.4f} {y:.4f} {z + 0.002:.4f} 0 0 {o['yaw']:.4f}</pose>
    <link name="link">
      <inertial><mass>{o['mass']:.4f}</mass>
        <inertia><ixx>{ixx:.3e}</ixx><iyy>{iyy:.3e}</iyy><izz>{izz:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <collision name="c"><geometry>{geo}</geometry>
        <surface><friction><ode><mu>0.9</mu><mu2>0.9</mu2></ode></friction>
          <contact><ode><kp>1e5</kp><kd>20</kd><max_vel>0.1</max_vel><min_depth>0.001</min_depth></ode></contact></surface>
      </collision>
      <visual name="v"><geometry>{geo}</geometry>
        <material><ambient>{r:.2f} {g:.2f} {b:.2f} 1</ambient><diffuse>{r:.2f} {g:.2f} {b:.2f} 1</diffuse></material>
      </visual>
    </link>
    <plugin filename="gz-sim-detachable-joint-system" name="gz::sim::systems::DetachableJoint">
      <parent_link>link</parent_link>
      <child_model>{robot_model}</child_model>
      <child_link>{hand_link}</child_link>
      <detach_topic>/tentapick/{n}/detach</detach_topic>
      <attach_topic>/tentapick/{n}/attach</attach_topic>
      <output_topic>/tentapick/{n}/state</output_topic>
    </plugin>
    <plugin filename="gz-sim-pose-publisher-system" name="gz::sim::systems::PosePublisher">
      <topic>/tentapick/{n}/pose</topic>
      <publish_model_pose>true</publish_model_pose>
      <publish_link_pose>false</publish_link_pose>
      <use_pose_vector_msg>false</use_pose_vector_msg>
      <update_frequency>20</update_frequency>
    </plugin>
  </model>
</sdf>
"""
