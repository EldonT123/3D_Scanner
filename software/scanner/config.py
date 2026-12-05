"""Settings: config.yaml merged over these defaults. Lengths in mm, angles in degrees."""
import copy
from pathlib import Path

import yaml

SOFTWARE_DIR = Path(__file__).resolve().parents[1]

DEFAULTS = {
    "servo": {
        "port": "COM5", "baud": 1_000_000, "table_id": 1, "tilt_id": 2,
        "table_ratio": 7.0, "table_direction": -1, "table_speed": 1500, "table_tol": 0.2,
        "tilt_center": 2048, "tilt_direction": 1, "tilt_limits": [-5, 85], "tilt_speed": 600,
        "tilt_range": None,
    },
    "camera": {"depth_size": [848, 480], "color_size": [1280, 720], "fps": 30,
               "frames_per_stop": 3, "settle_s": 0.4},
    # Table frame: origin on the turntable axis at the rim's top face, z up, x toward the camera.
    "geometry": {"pivot_above_rim": 70.0, "cam_dist": 255.0},
    # 12 rim tags in 9 mm pockets at r = 98, at 15 + 30 i degrees. Each tag is stuck with its top edge
    # facing outward. The paper face sits ~0.3 mm below the rim top.
    "aruco": {"dictionary": "DICT_4X4_50", "first_id": 0, "count": 12, "tag": 9.0, "ring": 98.0,
              "first_deg": 15.0, "spacing_deg": 30.0, "tag_z": -0.3},
    # ChArUco board printed at 120 x 120 mm into the calibration puck's pocket (its face ~1.5 mm above the rim top)
    "board": {"dictionary": "DICT_5X5_100", "squares": 8, "square": 15.0, "marker": 11.0, "z": 1.5,
              "stops": 8},
    "calib": {"tag_stops": 12},   # rim-tag calibration: stops per turn at each tilt
    # continuous capture: plate deg/s while capturing, a frame every step_deg, skip ramp_deg of speed-up
    # (its own tilt list: rings are cheap, so more of them; each scan calibrates itself from its rim tags)
    "sweep": {"tilts": [10, 24, 38, 52, 66, 80], "speed": 10.0, "step_deg": 5.0, "ramp_deg": 5.0,
              "self_calib_min": 6},
    "scan": {"tilts": [10, 35, 60], "steps": 36},
    "recon": {"voxel": 1.0, "trunc": 4.0, "plate_radius": 86.0, "min_z": 1.0, "max_depth": 600.0},
    "paths": {"scans": "scans", "calib": "calib.json"},
}


def _merge(base, over):
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _merge(base[k], v)
        else:
            base[k] = v
    return base


def load_config(path=None):
    cfg = copy.deepcopy(DEFAULTS)
    path = Path(path) if path else SOFTWARE_DIR / "config.yaml"
    if path.exists():
        _merge(cfg, yaml.safe_load(path.read_text()) or {})
    return cfg


def resolve(cfg, key):
    """A path from cfg['paths'], relative to the software folder."""
    p = Path(cfg["paths"][key])
    return p if p.is_absolute() else SOFTWARE_DIR / p
