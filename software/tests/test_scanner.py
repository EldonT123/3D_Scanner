import numpy as np
import pytest

from scanner.config import load_config
from scanner.geometry import inv_T, nominal_cam_pose, rot_z
from scanner.hw import open_rig
from scanner.hw.bus import FakeBus, _decode, _encode
from scanner.hw.servos import TableAxis
from scanner.markers import detect_rim_tags, fit_table_frame, table_angle


@pytest.fixture(scope="module")
def cfg():
    return load_config()


def test_sign_magnitude():
    for v in (0, 5, -5, 1500, -1500):
        assert _decode("Goal_Velocity", _encode("Goal_Velocity", v)) == v
    assert _encode("Goal_Velocity", -10) == 0x8000 | 10


def test_nominal_pose_looks_at_pivot(cfg):
    for tilt in (0, 35, 80):
        T = nominal_cam_pose(tilt, cfg)
        pivot = np.array([0, 0, cfg["geometry"]["pivot_above_rim"]])
        to_pivot = pivot - T[:3, 3]
        assert np.allclose(to_pivot / np.linalg.norm(to_pivot), T[:3, 2])
        assert np.isclose(np.linalg.det(T[:3, :3]), 1)


def test_table_multi_turn(cfg):
    bus = FakeBus([1])
    t = TableAxis(bus, 1, ratio=7.0, direction=-1)
    t.enable()
    for target in (90, 400, 1000, 30):   # several servo turns each way
        got = t.move_to(target)
        assert abs(got - target) <= 0.3
        true = -(bus.true_ticks(1) - 2048) * 360 / (4096 * 7)
        assert abs(true - got) < 0.05


def test_tag_angle_from_fake_image(cfg):
    rig = open_rig(cfg, fake=True)
    rig.tilt.move_to(35)
    for target in (0, 77, 200):
        rig.table.move_to(target)
        theta, tilt = rig.cam.truth()
        tags = detect_rim_tags(rig.cam.grab().color, cfg)
        est, n = table_angle(tags, rig.cam.K, rig.cam.dist, nominal_cam_pose(35, cfg), cfg)
        assert n >= 3
        assert abs((est - theta + 180) % 360 - 180) < 0.3


@pytest.mark.parametrize("z_down", [False, True])
def test_fit_table_frame(cfg, z_down):
    """Board poses made from a known camera pose and an off-centre board give that camera pose back."""
    b = cfg["board"]
    half = b["squares"] * b["square"] / 2
    T_T_C = nominal_cam_pose(30, cfg)
    off = np.array([2.0, -1.5, b["z"]])
    R = np.diag([1.0, -1.0, -1.0]) if z_down else np.eye(3)
    T_B = np.eye(4)
    T_B[:3, :3] = R
    T_B[:3, 3] = off - R @ [half, half, 0]
    poses = [inv_T(T_T_C) @ rot_z(a) @ T_B for a in np.arange(0, 360, 45)]
    fit = fit_table_frame(poses, cfg)
    assert np.allclose(fit, T_T_C, atol=1e-6)


def test_fake_scan_reconstructs(cfg, tmp_path):
    from scanner.calib import calibrate
    from scanner.capture import capture
    from scanner.hw.fake import ground_truth_error
    from scanner.recon import reconstruct
    rig = open_rig(cfg, fake=True)
    tilts = [20, 50]
    capture(rig, cfg, calibrate(rig, cfg, tilts), tmp_path, tilts=tilts, steps=12, log=lambda *_: None)
    mesh = reconstruct(tmp_path, cfg, log=lambda *_: None)
    mean, p95 = ground_truth_error(mesh)
    assert len(mesh.triangles) > 10000
    assert mean < 0.5 and p95 < 1.0
    assert np.asarray(mesh.vertices)[:, 2].min() > 0.5   # the plate was cut away



def test_rim_tag_calibration_fake(cfg):
    """One turn per tilt on the fake rig: the rim tags alone give back the camera pose it renders from."""
    from scanner.calib import calibrate_tags
    rig = open_rig(cfg, fake=True)
    cal = calibrate_tags(rig, cfg, [10, 35], log=lambda m: None)
    for t in (10, 35):
        T = cal.poses[float(t)]
        true = nominal_cam_pose(t, cfg)
        assert np.linalg.norm(T[:3, 3] - true[:3, 3]) < 2.0
        assert np.degrees(np.arccos(np.clip(T[:3, 2] @ true[:3, 2], -1, 1))) < 0.5


def test_continuous_capture_fake(cfg, tmp_path):
    """A non-stop ring: frames every step, servo angles interpolated to the frame times match the truth."""
    import json
    from scanner.calib import Calibration
    from scanner.capture import capture_continuous
    rig = open_rig(cfg, fake=True)
    cal = Calibration(cfg, {35.0: nominal_cam_pose(35, cfg)}, "test")
    out = capture_continuous(rig, cfg, cal, tmp_path, tilts=[35], speed=10, step=30, log=lambda m: None)
    frames = [json.loads(l) for l in (out / "frames.jsonl").read_text().splitlines()]
    assert len(frames) == 12
    off = rig.cam.offset
    for f in frames:
        assert f["tag_deg"] is not None
        assert abs((f["tag_deg"] - (f["servo_deg"] + off) + 180) % 360 - 180) < 0.3
