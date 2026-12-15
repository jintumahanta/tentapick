"""
Hand model used by the controller and the simulation.

The real hand has one motor: a closure value c (0 = open, 1 = fully closed) is a tendon pull. In free air
the base joints move first, then the middle, then the tips (see docs/design/DESIGN.pdf, section 6.4). In Gazebo each
finger joint is position-controlled with a small effort limit, so a finger that touches stops there,
like the real tendon finger.

The five fingers curl towards the same axis, so they can only curl so far before they touch each other.
The free-air curl ends at TOUCH_CLOSURE in the most compact pose where they do not: base 40 deg, middle
30 deg, tips 90 deg (the tips turn in under the palm), at least 4 mm apart all the way from open to
closed (checked on the finger meshes in test_kinematics.py). Past it the tendon only squeezes: closure
values above TOUCH_CLOSURE (grip 0.85) still mean a harder pull, and the grasp lock uses them. Gazebo
does not collide a robot's own links, so without this limit the fingers passed through each other.
"""
import numpy as np

# (end angle in deg, closure where the joint starts moving, closure where it reaches the end angle)
SCHEDULE = ((40.0, 0.00, 0.25),      # base
            (30.0, 0.10, 0.40),      # middle
            (90.0, 0.20, 0.60))      # tip
TOUCH_CLOSURE = 0.60       # free air: fully curled here (the travel pose); more only squeezes
PRE_CURL = 0.45            # fingers mostly in: the hand fits into a 32 cm shelf gap


def finger_angles_deg(c):
    c = float(np.clip(c, 0.0, 1.0))
    return tuple(a * float(np.clip((c - c0) / (c1 - c0), 0.0, 1.0)) for a, c0, c1 in SCHEDULE)


def closure_to_fingers(c, n_fingers=5):
    """15 finger joint angles (rad), order finger1_joint1..3, finger2_joint1..3, ..."""
    b, m, t = np.radians(finger_angles_deg(c))
    return np.array([b, m, t] * n_fingers)


def hand_radius(c):
    """rough radius (m) of the hand envelope around the tool axis, for planning clearance"""
    b, m, t = finger_angles_deg(c)
    splay = 55.0 - b                       # base phalanx angle from the tool axis
    r = 0.042 + 0.05 * np.sin(np.radians(max(splay, -30))) + 0.04 * np.sin(np.radians(splay - m)) \
        + 0.03 * np.sin(np.radians(splay - m - t))
    return float(np.clip(max(r, 0.05) + 0.012, 0.05, 0.16))
