"""Frames and poses (mm, 4x4 homogeneous matrices).

table frame T : on the turntable axis at the rim top, z up, x toward the camera's side (+x in the CAD)
object frame O: fixed to the turntable; equals T when the table angle is 0 (defined by the rim tags)
camera frame C: OpenCV optical frame of the D436 colour camera (x right, y down, z forward)

A point on the object: p_T = Rz(theta) p_O, so the camera seen from the object is
    T_O_C = Rz(-theta) @ T_T_C
"""
import math

import numpy as np


def rot_z(deg):
    a = math.radians(deg)
    c, s = math.cos(a), math.sin(a)
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    return T


def inv_T(T):
    R, t = T[:3, :3], T[:3, 3]
    Ti = np.eye(4)
    Ti[:3, :3] = R.T
    Ti[:3, 3] = -R.T @ t
    return Ti


def apply(T, pts):
    pts = np.asarray(pts, dtype=float)
    return pts @ T[:3, :3].T + T[:3, 3]


def nominal_cam_pose(tilt_deg, cfg):
    """T_T_C from the CAD: the arm pivot sits on the axis line (x = 0) at pivot_above_rim, the camera
    is cam_dist out along the arm, looking back at the pivot. Tilt raises the camera (rotation about y)."""
    g = cfg["geometry"]
    a = math.radians(tilt_deg)
    out = np.array([math.cos(a), 0.0, math.sin(a)])     # pivot -> camera
    f = -out                                             # optical axis
    r = np.array([0.0, 1.0, 0.0])                        # image right = +y (toward the tower)
    d = np.cross(f, r)                                   # image down
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2] = r, d, f
    T[:3, 3] = np.array([0.0, 0.0, g["pivot_above_rim"]]) + g["cam_dist"] * out
    return T


def rim_tags(cfg):
    """{tag id: (nominal angle deg, centre (3,), corners (4, 3))} in the object frame.
    Corners in ArUco order (top-left, top-right, bottom-right, bottom-left) with each tag's top edge outward."""
    a = cfg["aruco"]
    s = a["tag"] / 2
    out = {}
    for i in range(a["count"]):
        al = a["first_deg"] + i * a["spacing_deg"]
        c_, s_ = math.cos(math.radians(al)), math.sin(math.radians(al))
        up, right = np.array([c_, s_, 0.0]), np.array([s_, -c_, 0.0])
        ctr = a["ring"] * up + np.array([0.0, 0.0, a["tag_z"]])
        corners = np.array([ctr + s * (-right + up), ctr + s * (right + up),
                            ctr + s * (right - up), ctr + s * (-right - up)])
        if a["first_id"] + i in a.get("flipped", ()):   # glued with its top edge inward
            corners = corners[[2, 3, 0, 1]]
        out[a["first_id"] + i] = (al, ctr, corners)
    return out


def circular_mean_deg(angles, weights=None):
    a = np.radians(np.asarray(angles, dtype=float))
    w = np.ones_like(a) if weights is None else np.asarray(weights, dtype=float)
    return math.degrees(math.atan2((w * np.sin(a)).sum(), (w * np.cos(a)).sum()))


def wrap_deg(a):
    """Into [-180, 180)."""
    return (np.asarray(a) + 180.0) % 360.0 - 180.0
