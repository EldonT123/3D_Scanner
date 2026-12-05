"""Capture: tilt the arm, step the table round, save a depth + colour frame at every stop.

Scan folder layout (everything reconstruction needs, so it never touches the hardware):
    meta.json          camera intrinsics, depth units, calibration, config snapshot
    frames.jsonl       one line per stop: tilt, servo angle, tag angle, tags seen, file names
    NNNN_depth.png     16-bit, counts of meta.depth_units mm (0 = no data)
    NNNN_color.png
"""
import json
import time
from pathlib import Path

import cv2
import numpy as np

from .markers import detect_rim_tags, table_angle


def capture(rig, cfg, calib, out_dir, tilts=None, steps=None, log=print):
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    tilts = tilts or cfg["scan"]["tilts"]
    steps = steps or cfg["scan"]["steps"]
    cam = rig.cam
    meta = {"camera": cam.name, "fake": rig.fake, "K": cam.K.tolist(), "dist": np.asarray(cam.dist).tolist(),
            "size": list(cam.size), "depth_units": cam.depth_units, "calib": calib.to_json(), "config": cfg,
            "started": time.strftime("%Y-%m-%d %H:%M:%S")}
    (out / "meta.json").write_text(json.dumps(meta, indent=1))
    n = 0
    with open(out / "frames.jsonl", "w") as fl:
        for ti, tilt in enumerate(tilts):
            tilt_meas = rig.tilt.move_to(tilt)
            T_T_C = calib.pose(tilt)
            for k in range(steps):
                target = ti * 360.0 + k * 360.0 / steps     # keep turning the same way, never unwind
                servo_deg = rig.table.move_to(target)
                rig.bus.sleep(cfg["camera"]["settle_s"])
                fr = cam.grab(cfg["camera"]["frames_per_stop"])
                tags = detect_rim_tags(fr.color, cfg)
                tag_deg, used = table_angle(tags, cam.K, cam.dist, T_T_C, cfg)
                name = f"{n:04d}"
                cv2.imwrite(str(out / f"{name}_depth.png"), fr.depth)
                cv2.imwrite(str(out / f"{name}_color.png"), fr.color)
                rec = {"i": n, "tilt": tilt, "tilt_meas": tilt_meas, "servo_deg": servo_deg,
                       "tag_deg": tag_deg, "tags_used": used, "depth": f"{name}_depth.png",
                       "color": f"{name}_color.png"}
                if rig.fake:
                    rec["true_pose"] = rig.cam.true_pose().tolist()
                fl.write(json.dumps(rec) + "\n")
                n += 1
                tag_txt = "no tags" if tag_deg is None else f"tags {tag_deg:7.2f} ({used})"
                log(f"[{n:3d}/{len(tilts) * steps}] tilt {tilt:5.1f}  servo {servo_deg:8.2f}  {tag_txt}")
    return out


def capture_continuous(rig, cfg, calib, out_dir, tilts=None, speed=None, step=None, log=print, on_moved=None):
    """Continuous rings: at each tilt the arm holds still while the table turns non-stop through a full
    turn; a frame is saved every `step` degrees of table travel (colour as JPEG to keep scans small).

    Each saved frame gets the bus-clock time it was exposed (grab time minus the camera's frame age) and the
    servo angle interpolated to that time from the servo reads around it. The rim-tag angles are measured
    after the motors stop (tag detection is too slow to run between frames) and written into frames.jsonl.
    Then the scan calibrates itself: every tilt with at least `sweep.self_calib_min` frames showing enough
    tags gets its camera pose from this scan's own frames (others keep calib.json's pose), and that
    calibration is what meta.json stores and the tag angles use.
    """
    from concurrent.futures import ThreadPoolExecutor
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    sw = cfg["sweep"]
    tilts = tilts or sw["tilts"]
    speed = speed or sw["speed"]
    step = step or sw["step_deg"]
    cam, bus, table = rig.cam, rig.bus, rig.table
    sgn = 1.0 if speed > 0 else -1.0
    meta = {"camera": cam.name, "fake": rig.fake, "K": cam.K.tolist(), "dist": np.asarray(cam.dist).tolist(),
            "size": list(cam.size), "depth_units": cam.depth_units, "calib": calib.to_json(), "config": cfg,
            "mode": "continuous", "speed_dps": speed, "step_deg": step,
            "started": time.strftime("%Y-%m-%d %H:%M:%S")}
    (out / "meta.json").write_text(json.dumps(meta, indent=1))
    records, n = [], 0
    writer = ThreadPoolExecutor(max_workers=2)   # PNG writing off the capture loop
    pending = []
    try:
        for tilt in tilts:
            tilt_meas = rig.tilt.move_to(tilt)
            samples = []                 # (bus time, servo angle)

            def sample():
                t0 = bus.now()
                table.update()
                samples.append(((t0 + bus.now()) / 2, table.angle()))
                return samples[-1][1]

            start = sample()
            table.spin(speed)
            t_start = bus.now()
            # skip the speed-up: wait until the table has turned a little before the ring starts
            while abs(sample() - start) < sw["ramp_deg"]:
                cam.skip()
                if bus.now() - t_start > 10:
                    raise TimeoutError("the table did not start turning")
            ring0 = samples[-1][1]
            ring = []
            next_at = 0.0
            limit = 1.5 * (360.0 + sw["ramp_deg"]) / abs(speed) + 10.0
            while True:
                travelled = sgn * (sample() - ring0)
                if next_at >= 360.0 - 1e-6:   # the frame at 360 would repeat the first one
                    break
                if bus.now() - t_start > limit:
                    raise TimeoutError(f"the ring at tilt {tilt} took over {limit:.0f} s")
                if travelled + abs(speed) / 30.0 < next_at:   # the next frame wouldn't reach the next save angle
                    cam.skip()
                    continue
                fr = cam.grab()
                t_frame = bus.now() - fr.age
                true_pose = rig.cam.true_pose().tolist() if rig.fake else None
                sample()                  # a servo read right after the frame, to interpolate between
                name = f"{n:04d}"
                pending.append(writer.submit(cv2.imwrite, str(out / f"{name}_depth.png"), fr.depth))
                pending.append(writer.submit(cv2.imwrite, str(out / f"{name}_color.jpg"), fr.color,
                                             [cv2.IMWRITE_JPEG_QUALITY, 95]))
                ring.append({"i": n, "tilt": tilt, "tilt_meas": tilt_meas, "t": t_frame,
                             "depth": f"{name}_depth.png", "color": f"{name}_color.jpg"})
                if true_pose:
                    ring[-1]["true_pose"] = true_pose
                n += 1
                next_at += step
            end = table.stop()
            ts, angs = np.array(samples).T
            for r in ring:
                r["servo_deg"] = float(np.interp(r["t"], ts, angs))
            dur = samples[-1][0] - t_start
            log(f"tilt {tilt:5.1f}: {len(ring)} frames over one turn in {dur:.0f} s "
                f"({abs(end - start):.0f} deg turned, {len(samples) / max(dur, 1e-6):.0f} servo reads/s)")
            records += ring
    finally:
        try:
            table.stop()
        except Exception as e:
            log("could not stop the table: " + str(e))
        for f in pending:
            f.result()
        writer.shutdown()
    if on_moved:   # e.g. park the arm before the slow tag pass, so it isn't left up for a minute
        on_moved()
    log("finding the rim tags in every frame and calibrating from them (the motors are done)...")
    # self-calibration from this scan's own frames, now that nothing is moving
    from .calib import Calibration, calibrate_from_scan
    with open(out / "frames.jsonl", "w") as fl:
        for r in records:
            fl.write(json.dumps(r) + "\n")
    own =calibrate_from_scan(out, cfg, log=log, min_frames=sw["self_calib_min"])
    calib = Calibration(cfg, {**calib.poses, **own.poses},
                        f"{own.source} + {calib.source}" if own.poses else calib.source, cam.K)
    meta["calib"] = calib.to_json()
    (out / "meta.json").write_text(json.dumps(meta, indent=1))
    for r in records:
        tags = detect_rim_tags(cv2.imread(str(out / r["color"])), cfg)
        r["tag_deg"], r["tags_used"] = table_angle(tags, cam.K, cam.dist, calib.pose(r["tilt"]), cfg)
    with open(out / "frames.jsonl", "w") as fl:
        for r in records:
            fl.write(json.dumps(r) + "\n")
    seen = sum(r["tag_deg"] is not None for r in records)
    log(f"{len(records)} frames saved; rim tags seen in {seen}")
    return out
