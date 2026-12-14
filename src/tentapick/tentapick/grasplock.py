"""
The simulated 'grasp lock'. Gazebo cannot hold an object reliably by suction (no vacuum model) or by
the friction of position-controlled fingers, so when the hand REALLY holds an object - the cup lip is
on its top, or the fingers have closed round it - the object is fixed to the hand with a detachable
joint, and freed again on release. Same rule in the offline fake simulation and in Gazebo.
"""
import numpy as np

GRIP_LOCK = 0.8          # closure at which the fingers count as gripping (the travel pose is 0.6)


def grasp_candidate(robot, q, closure, suction, objects):
    """the grasp-lock rule (also used by brain_node in Gazebo): returns the object index the hand
    really holds, or None. Suction: the cup lip touches the object's top (within 15 mm). Fingers:
    closure >= GRIP_LOCK (a real grip, not the curled travel pose) and the object's centre is inside the
    finger cage."""
    T = robot.fk_all(q)
    cup, grasp = T["cup_tcp"], T["grasp_tcp"]
    ax = cup[:3, 0]
    best = None
    for i, o in enumerate(objects):
        c = np.asarray(o["pos"], float)
        h = o["size"][2]
        if suction:
            top = c + np.array([0, 0, h / 2]) if o["shape"] != "ball" else c + np.array([0, 0, o["size"][0] / 2])
            d = top - cup[:3, 3]
            along = d @ ax
            lateral = np.linalg.norm(d - along * ax)
            if -0.03 <= along <= 0.015 and lateral < max(0.012, min(o["size"][:2]) / 2):
                best = i
        if closure >= GRIP_LOCK:
            d = c - grasp[:3, 3]
            along = d @ grasp[:3, 0]
            lateral = np.linalg.norm(d - along * grasp[:3, 0])
            if -0.03 <= along <= 0.09 and lateral < 0.035:
                best = i
    return best


