"""Fiducials: the 12 rim tags (table angle) and the ChArUco board on the calibration puck (camera pose)."""
import math

import cv2
import numpy as np

from .geometry import apply, circular_mean_deg, inv_T, rim_tags, rot_z, wrap_deg


def _dict(name):
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))


def _gray(img):
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


# ------------------------------------------------------------------ rim tags -> table angle
def detect_rim_tags(img, cfg):
    """{tag id: (4, 2) pixel corners} for the rim tags visible in a colour image."""
    # Tuned 2026-12-03 on a real 10 deg frame: the tags are seen squashed (~30 x 10 px), so sample each
    # cell more finely and accept smaller, rougher outlines. Corners refined to sub-pixel for pose fitting.
    p = cv2.aruco.DetectorParameters()
    p.adaptiveThreshWinSizeMax, p.adaptiveThreshWinSizeStep = 53, 4
    p.minMarkerPerimeterRate, p.polygonalApproxAccuracyRate = 0.01, 0.05
    p.perspectiveRemovePixelPerCell, p.perspectiveRemoveIgnoredMarginPerCell = 8, 0.2
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    det = cv2.aruco.ArucoDetector(_dict(cfg["aruco"]["dictionary"]), p)
    corners, ids, _ = det.detectMarkers(_gray(img))
    layout = rim_tags(cfg)
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2) for i, c in zip(ids.ravel(), corners) if int(i) in layout}


def table_angle(tags, K, dist, T_T_C, cfg, max_radius_err=6.0):
    """Table angle (deg) from the visible rim tags, given the calibrated camera pose.
    Each tag centre's pixel ray is cut with the tag plane; the point's azimuth minus the tag's nominal
    angle is the table angle. Returns (angle, number of tags used), or (None, 0)."""
    layout = rim_tags(cfg)
    a = cfg["aruco"]
    if not tags:
        return None, 0
    ids = list(tags)
    ctr_px = np.array([tags[i].mean(0) for i in ids], dtype=np.float64)
    rays = cv2.undistortPoints(ctr_px.reshape(-1, 1, 2), K, dist).reshape(-1, 2)
    o = T_T_C[:3, 3]
    d = np.c_[rays, np.ones(len(rays))] @ T_T_C[:3, :3].T
    s = (a["tag_z"] - o[2]) / d[:, 2]
    p = o + s[:, None] * d
    est = []
    for i, pt, si in zip(ids, p, s):
        r = math.hypot(pt[0], pt[1])
        if si <= 0 or abs(r - a["ring"]) > max_radius_err:
            continue   # misdetection or wrong calibration
        est.append(math.degrees(math.atan2(pt[1], pt[0])) - layout[i][0])
    if not est:
        return None, 0
    return circular_mean_deg(est), len(est)


def rim_pose(tags, K, dist, cfg, min_tags=2, max_err=3.0):
    """Camera pose in the object frame (T_O_C) from the visible rim tags' corners, or None.
    Returns (T_O_C, mean reprojection error in px). Rejected when fewer than min_tags or a poor fit."""
    layout = rim_tags(cfg)
    ids = [i for i in tags if i in layout]
    if len(ids) < min_tags:
        return None, None
    obj = np.concatenate([layout[i][2] for i in ids]).astype(np.float64)
    img = np.concatenate([tags[i] for i in ids]).astype(np.float64)
    K, dist = np.asarray(K, dtype=np.float64), np.asarray(dist, dtype=np.float64)
    ok, rv, tv = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        return None, None
    ok, rv, tv = cv2.solvePnP(obj, img, K, dist, rv, tv, True, cv2.SOLVEPNP_ITERATIVE)
    proj, _ = cv2.projectPoints(obj, rv, tv, K, dist)
    err = float(np.linalg.norm(proj.reshape(-1, 2) - img, axis=1).mean())
    T_C_O = np.eye(4)
    T_C_O[:3, :3], T_C_O[:3, 3] = cv2.Rodrigues(rv)[0], tv.ravel()
    T_O_C = inv_T(T_C_O)
    if err > max_err or T_O_C[2, 3] <= 0:   # poor fit, or the mirror solution with the camera under the plate
        return None, err
    return T_O_C, err


def fit_rim_poses(poses):
    """T_T_C for one tilt from rim-tag poses (T_O_C) at several table angles.
    Each pose is turned about the axis until the camera sits on +x (azimuth 0, the convention of
    nominal_cam_pose), then they are averaged. Returns (T_T_C, position spread mm, view-direction spread deg)."""
    turned = []
    for T in poses:
        phi = math.degrees(math.atan2(T[1, 3], T[0, 3]))
        turned.append(rot_z(-phi) @ T)
    turned = np.array(turned)
    # drop outliers (a frame where the object hid most tags): over 3x the median distance from the median, min 3 mm
    dev = np.linalg.norm(turned[:, :3, 3] - np.median(turned[:, :3, 3], 0), axis=1)
    keep = dev <= max(3.0, 3 * np.median(dev))
    if keep.sum() >= 3:
        turned = turned[keep]
    pos = turned[:, :3, 3].mean(0)
    U, _, Vt = np.linalg.svd(turned[:, :3, :3].sum(0))
    R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    T_T_C = np.eye(4)
    T_T_C[:3, :3], T_T_C[:3, 3] = R, pos
    pos_spread = float(np.linalg.norm(turned[:, :3, 3] - pos, axis=1).max())
    ang = [math.degrees(math.acos(np.clip(t[:3, 2] @ R[:, 2], -1, 1))) for t in turned]
    return T_T_C, pos_spread, float(max(ang))


def tag_sheet(cfg, dpi=600):
    """Printable sheet of the rim tags, each exactly `tag` mm wide, id written under it."""
    a = cfg["aruco"]
    px = int(round(a["tag"] / 25.4 * dpi))
    gap = px
    n = a["count"]
    cols = 6
    rows = math.ceil(n / cols)
    sheet = np.full((rows * (px + 2 * gap) + gap, cols * (px + gap) + gap), 255, np.uint8)
    for k in range(n):
        i = a["first_id"] + k
        r, c = divmod(k, cols)
        x, y = gap + c * (px + gap), gap + r * (px + 2 * gap)
        sheet[y:y + px, x:x + px] = cv2.aruco.generateImageMarker(_dict(a["dictionary"]), i, px)
        cv2.putText(sheet, str(i), (x, y + px + gap // 2 + 20), cv2.FONT_HERSHEY_SIMPLEX, 1.5, 0, 3)
    return sheet


# ------------------------------------------------------------------ ChArUco board -> camera pose
def charuco_board(cfg):
    b = cfg["board"]
    return cv2.aruco.CharucoBoard((b["squares"], b["squares"]), b["square"], b["marker"], _dict(b["dictionary"]))


def board_sheet(cfg, dpi=600):
    b = cfg["board"]
    px = int(round(b["squares"] * b["square"] / 25.4 * dpi))
    return charuco_board(cfg).generateImage((px, px), marginSize=0)


def board_pose(img, K, dist, cfg, min_corners=8):
    """T_C_B of the ChArUco board (board frame: origin at a corner, in the board plane), or None."""
    board = charuco_board(cfg)
    ch_corners, ch_ids, _, _ = cv2.aruco.CharucoDetector(board).detectBoard(_gray(img))
    if ch_ids is None or len(ch_ids) < min_corners:
        return None
    obj, imgp = board.matchImagePoints(ch_corners, ch_ids)
    ok, rvec, tvec = cv2.solvePnP(obj, imgp, K, dist)
    if not ok:
        return None
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rvec)[0]
    T[:3, 3] = tvec.ravel()
    return T


def fit_table_frame(board_poses, cfg):
    """T_T_C for one tilt, from board poses at several table angles.
    The board normal gives the turntable axis; the board centre's circle (it is never perfectly centred)
    gives the axis position; x points toward the camera."""
    b = cfg["board"]
    half = b["squares"] * b["square"] / 2
    normals = np.array([T[:3, 2] for T in board_poses])
    centres = np.array([apply(T, [[half, half, 0]])[0] for T in board_poses])
    axis = normals.mean(0)
    axis /= np.linalg.norm(axis)
    if axis @ (-centres.mean(0)) < 0:      # point up, toward the camera side
        axis = -axis
    # circle fit in the plane normal to the axis
    e1 = np.cross(axis, [1.0, 0, 0])
    if np.linalg.norm(e1) < 0.1:
        e1 = np.cross(axis, [0, 1.0, 0])
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(axis, e1)
    q = np.c_[centres @ e1, centres @ e2]
    if len(q) >= 3 and np.ptp(q, axis=0).max() > 1.0:
        A = np.c_[2 * q, np.ones(len(q))]
        sol = np.linalg.lstsq(A, (q ** 2).sum(1), rcond=None)[0]
        c2 = sol[:2]
    else:
        c2 = q.mean(0)
    h = (centres @ axis).mean()
    origin = c2[0] * e1 + c2[1] * e2 + h * axis - b["z"] * axis   # rim-top height
    v = -origin                                                       # toward the camera
    x = v - (v @ axis) * axis
    x /= np.linalg.norm(x)
    T_C_T = np.eye(4)
    T_C_T[:3, 0], T_C_T[:3, 1], T_C_T[:3, 2], T_C_T[:3, 3] = x, np.cross(axis, x), axis, origin
    return inv_T(T_C_T)


def angle_residuals(thetas_tag, thetas_servo):
    """Offset between tag and servo angles and the spread around it (servo cross-check)."""
    pairs = [(t, s) for t, s in zip(thetas_tag, thetas_servo) if t is not None]
    if not pairs:
        return None, None
    diff = [t - s for t, s in pairs]
    off = circular_mean_deg(diff)
    res = wrap_deg(np.array(diff) - off)
    return off, float(np.abs(res).max())
