"""Camera-to-turntable calibration, one pose per arm tilt, stored in calib.json.

Two ways (`scanner calibrate --method tags|board`):
- tags (default): plate empty, the 12 rim tags in place. At each scan tilt the table makes one slow
  turn in `calib.tag_stops` stops; the tags give the camera pose at each stop (rim_pose) and
  fit_rim_poses() averages them into T_T_C for that tilt.
- board: the calibration puck on the plate with its ChArUco board. At each tilt the table stops at
  `board.stops` angles, the board pose is measured at each, and fit_table_frame() turns them into T_T_C.
"""
import json
from pathlib import Path

import numpy as np

from .geometry import nominal_cam_pose
from .markers import board_pose, detect_rim_tags, fit_rim_poses, fit_table_frame, rim_pose


class Calibration:
    def __init__(self, cfg, poses=None, source="nominal", K=None):
        self.cfg, self.poses, self.source, self.K = cfg, poses or {}, source, K
        self._warned = set()

    def pose(self, tilt):
        """T_T_C for a tilt: the calibrated one if it was measured within 0.5 deg, else the CAD pose."""
        for t, T in self.poses.items():
            if abs(t - tilt) < 0.5:
                return T
        if self.source != "nominal" and tilt not in self._warned:
            self._warned.add(tilt)
            print(f"warning: tilt {tilt} was not calibrated, using the CAD pose")
        return nominal_cam_pose(tilt, self.cfg)

    def to_json(self):
        return {"source": self.source, "K": None if self.K is None else np.asarray(self.K).tolist(),
                "poses": {str(t): np.asarray(T).tolist() for t, T in self.poses.items()}}

    def save(self, path):
        Path(path).write_text(json.dumps(self.to_json(), indent=1))

    @classmethod
    def load(cls, cfg, path):
        path = Path(path)
        if not path.exists():
            return cls(cfg)
        d = json.loads(path.read_text())
        poses = {float(t): np.array(T) for t, T in d["poses"].items()}
        return cls(cfg, poses, d.get("source", "file"), d.get("K"))


def calibrate_tags(rig, cfg, tilts=None, log=print):
    """Measure T_T_C at each tilt from the rim tags over one turn of the table (works on the fake rig too)."""
    tilts = tilts or cfg["scan"]["tilts"]
    stops = cfg["calib"]["tag_stops"]
    poses = {}
    base = rig.table.angle()
    for ti, t in enumerate(tilts):
        rig.tilt.move_to(t)
        seen, ntags = [], []
        for k in range(stops):
            rig.table.move_to(base + ti * 360.0 + k * 360.0 / stops)   # keep turning the same way, as capture does
            rig.bus.sleep(cfg["camera"]["settle_s"])
            tags = detect_rim_tags(rig.cam.grab().color, cfg)
            T, err = rim_pose(tags, rig.cam.K, rig.cam.dist, cfg)
            ntags.append(len(tags))
            if T is not None:
                seen.append(T)
        msg = f"tilt {t}: pose from the tags at {len(seen)}/{stops} stops (tags per stop {min(ntags)}-{max(ntags)})"
        if len(seen) >= 3:
            T_T_C, dpos, dang = fit_rim_poses(seen)
            poses[float(t)] = T_T_C
            r, z = float(np.hypot(*T_T_C[:2, 3])), float(T_T_C[2, 3])
            msg += f": camera {r:.1f} mm from the axis, {z:.1f} mm above the rim; stops agree within {dpos:.1f} mm, {dang:.2f} deg"
            if dpos > 5 or dang > 1.5:
                msg += "  <- loose: check the tags are flat and the arm isn't sagging"
        else:
            msg += ": too few, this tilt keeps the CAD pose"
        log(msg)
    return Calibration(cfg, poses, "rim tags", rig.cam.K)


def calibrate_from_scan(scan_dir, cfg, log=print, min_frames=3):
    """Rim-tag calibration from a saved scan's colour frames (no hardware): every stop of every tilt is used."""
    import cv2
    d = Path(scan_dir)
    meta = json.loads((d / "meta.json").read_text())
    K, dist = np.array(meta["K"]), np.array(meta["dist"])
    by_tilt = {}
    for line in (d / "frames.jsonl").read_text().splitlines():
        if not line.strip():
            continue
        f = json.loads(line)
        T, _ = rim_pose(detect_rim_tags(cv2.imread(str(d / f["color"])), cfg), K, dist, cfg)
        by_tilt.setdefault(float(f["tilt"]), []).append(T)
    poses = {}
    for t, Ts in sorted(by_tilt.items()):
        seen = [T for T in Ts if T is not None]
        msg = f"tilt {t}: pose from the tags in {len(seen)}/{len(Ts)} frames"
        if len(seen) >= min_frames:
            T_T_C, dpos, dang = fit_rim_poses(seen)
            poses[t] = T_T_C
            msg += (f": camera {float(np.hypot(*T_T_C[:2, 3])):.1f} mm from the axis, {T_T_C[2, 3]:.1f} mm above the rim;"
                    f" frames agree within {dpos:.1f} mm, {dang:.2f} deg")
        else:
            msg += ": too few, this tilt keeps its pose from calib.json (or the CAD pose)"
        log(msg)
    return Calibration(cfg, poses, f"rim tags (from scan {d.name})", K)


def calibrate(rig, cfg, tilts=None, method="tags"):
    """Measure T_T_C at each tilt. Board method: the fake rig has no board, so it gets the CAD poses."""
    if method == "tags":
        return calibrate_tags(rig, cfg, tilts)
    tilts = tilts or cfg["scan"]["tilts"]
    if rig.fake:
        return Calibration(cfg, {float(t): nominal_cam_pose(t, cfg) for t in tilts}, "nominal (fake rig)", rig.cam.K)
    stops = cfg["board"]["stops"]
    poses = {}
    for t in tilts:
        rig.tilt.move_to(t)
        seen = []
        base = rig.table.angle()
        for k in range(stops):
            rig.table.move_to(base + k * 360.0 / stops)
            rig.bus.sleep(cfg["camera"]["settle_s"])
            T = board_pose(rig.cam.grab().color, rig.cam.K, rig.cam.dist, cfg)
            if T is not None:
                seen.append(T)
        print(f"tilt {t}: board seen at {len(seen)}/{stops} stops")
        if len(seen) >= 3:
            poses[float(t)] = fit_table_frame(seen, cfg)
    return Calibration(cfg, poses, "charuco", rig.cam.K)
