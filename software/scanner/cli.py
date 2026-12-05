"""uv run scanner <command> [--fake]   (run from the software/ folder)

  ping                    list the servos on the bus with their positions
  jog --table D --tilt D  move the table (deg, relative) and/or the arm (deg, absolute)
  tilt-gui                small window with a slider to move the arm by hand (opens with torque off)
  tags / board            write printable rim tags / calibration-puck ChArUco board (PNG, 600 dpi)
  calibrate               measure the camera pose at each scan tilt -> calib.json
                          (default: rim tags, plate empty; --method board uses the calibration puck)
  capture                 run a scan -> scans/<time>/  (--continuous: the table turns non-stop at each tilt)
  reconstruct DIR         scan folder -> mesh.ply + mesh.stl + mesh.glb in that folder
  finish DIR              post-process a scan into a clean, textured model -> finished.glb (+ .obj/.ply)
  demo                    fake capture + reconstruct, compared against the true test object
"""
import argparse
import sys
import time

from .config import SOFTWARE_DIR, load_config, resolve


def cmd_ping(cfg, a):
    from .hw import open_bus
    bus = open_bus(cfg, a.fake)
    s = cfg["servo"]
    found = 0
    for sid in range(0, 254 if a.scan_all else 11):
        model = bus.ping(sid)
        if model is None:
            continue
        found += 1
        role = {s["table_id"]: " (table)", s["tilt_id"]: " (tilt)"}.get(sid, "")
        print(f"id {sid:3d}{role}: model {model}, position {bus.read(sid, 'Present_Position')}")
    if not found:
        print("no servos answered: check power, the port in config.yaml, and the baud rate")
    bus.close()


def cmd_jog(cfg, a):
    from .hw import open_rig
    axes = tuple(n for n, v in (("table", a.table), ("tilt", a.tilt)) if v is not None)
    rig = open_rig(cfg, a.fake, camera=False, axes=axes)   # only power the servo being moved
    if a.speed:   # table speed in degrees per second at the plate -> servo ticks per second
        rig.table.speed = max(rig.table.min_speed, a.speed * rig.table.ratio * 4096 / 360.0)
        print(f"table speed {a.speed:g} deg/s at the plate ({rig.table.speed:.0f} servo ticks/s)")
    try:
        if a.tilt is not None:
            print(f"tilt now {rig.tilt.move_to(a.tilt):.2f} deg")
        if a.table is not None:
            print(f"table moved {rig.table.move_to(a.table):.2f} deg")
        if a.hold:
            input("holding position; press Enter to release")
    finally:
        rig.close()


def cmd_tilt_gui(cfg, a):
    from .tilt_gui import run
    run(cfg, a.fake, a.config)


def cmd_tags(cfg, a):
    import cv2
    from .markers import board_sheet, tag_sheet
    if a.cmd == "tags":
        out, img = a.out or "rim_tags.png", tag_sheet(cfg)
        note = f"each tag must print {cfg['aruco']['tag']} mm wide; stick them in with the top edge facing outward"
    else:
        out, img = a.out or "calib_board.png", board_sheet(cfg)
        side = cfg["board"]["squares"] * cfg["board"]["square"]
        note = f"print at 100 % so the board is {side:.0f} x {side:.0f} mm, then glue it into the puck's pocket"
    cv2.imwrite(out, img)
    print(f"wrote {out} (600 dpi): {note}")


def park_arm(rig):
    """End of a scan or calibration: bring the arm back to level and keep holding it there,
    so it doesn't drop onto the board when the program ends. Only the table servo is released."""
    if "tilt" not in rig.enabled:   # already parked
        return
    try:
        print(f"parking the arm level: {rig.tilt.move_to(0.0):+.1f} deg (tilt servo left holding; tilt-gui can release it)")
        rig.enabled = tuple(n for n in rig.enabled if n != "tilt")
    except Exception as e:   # e.g. Ctrl+C or a bus error mid-move: fall back to releasing as before
        print("could not park the arm:", e)


def cmd_calibrate(cfg, a):
    from .calib import calibrate, calibrate_from_scan
    if a.from_scan:   # no hardware: use the tags in a saved scan's frames
        cal = calibrate_from_scan(a.from_scan, cfg)
        if cal.poses:
            cal.save(resolve(cfg, "calib"))
            print(f"saved {resolve(cfg, 'calib')} ({cal.source}, tilts {sorted(cal.poses)})")
        return
    from .hw import open_rig
    rig = open_rig(cfg, a.fake)
    try:
        cal = calibrate(rig, cfg, a.tilts, a.method)
    finally:
        park_arm(rig)
        rig.close()
    if a.fake:
        print(f"fake rig: {cal.source} poses for tilts {sorted(cal.poses)} (calib.json left alone)")
        return
    if not cal.poses:
        print("no tilt was calibrated, calib.json left alone")
        return
    path = resolve(cfg, "calib")
    cal.save(path)
    print(f"saved {path} ({cal.source}, tilts {sorted(cal.poses)})")


def _capture(cfg, a):
    from .calib import Calibration, calibrate
    from .capture import capture, capture_continuous
    from .hw import open_rig
    out = a.out or resolve(cfg, "scans") / (("fake-" if a.fake else "") + time.strftime("%Y%m%d-%H%M%S"))
    rig = open_rig(cfg, a.fake)
    try:
        cal = calibrate(rig, cfg, a.tilts) if a.fake else Calibration.load(cfg, resolve(cfg, "calib"))
        if not a.fake and cal.source == "nominal":
            print("warning: no calib.json yet, using the CAD camera pose (run `scanner calibrate`)")
        if a.continuous:
            return capture_continuous(rig, cfg, cal, out, a.tilts, a.speed, a.step, on_moved=lambda: park_arm(rig))
        return capture(rig, cfg, cal, out, a.tilts, a.steps)
    finally:
        park_arm(rig)
        rig.close()


def cmd_capture(cfg, a):
    print("scan saved to", _capture(cfg, a))


def cmd_reconstruct(cfg, a):
    from .recon import reconstruct, save_mesh
    calib = resolve(cfg, "calib") if a.recalib else None
    mesh = reconstruct(a.dir, None if a.use_scan_config else cfg, calib=calib)
    print("wrote", *save_mesh(mesh, a.dir))


def cmd_finish(cfg, a):
    from .finish import finish
    out = finish(a.dir, None if a.use_scan_config else cfg, align=not a.no_align,
                 triangles=a.triangles, tex_size=a.tex)
    print("wrote", *out)


def cmd_demo(cfg, a):
    from .hw.fake import ground_truth_error
    from .recon import reconstruct, save_mesh
    a.fake = True
    d = _capture(cfg, a)
    mesh = reconstruct(d, cfg)
    mean, p95 = ground_truth_error(mesh)
    print("wrote", *save_mesh(mesh, d))
    print(f"error against the true object: mean {mean:.2f} mm, 95 % within {p95:.2f} mm")


def main(argv=None):
    p = argparse.ArgumentParser(prog="scanner", description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--config", default=str(SOFTWARE_DIR / "config.yaml"))
    p.add_argument("--port", help="servo adapter's serial port (e.g. COM7), overriding config.yaml")
    sub = p.add_subparsers(dest="cmd", required=True)

    def add(name, fn, fake=True):
        sp = sub.add_parser(name)
        sp.set_defaults(fn=fn)
        if fake:
            sp.add_argument("--fake", action="store_true", help="simulated servos and camera")
        return sp

    sp = add("ping", cmd_ping)
    sp.add_argument("--scan-all", action="store_true", help="try every id 0-253, not just 0-10")
    sp = add("jog", cmd_jog)
    sp.add_argument("--table", type=float, help="turn the table by this many degrees")
    sp.add_argument("--tilt", type=float, help="tilt the arm to this angle")
    sp.add_argument("--hold", action="store_true", help="keep torque on until Enter")
    sp.add_argument("--speed", type=float, help="table speed in deg/s at the plate (default from config, about 19)")
    add("tilt-gui", cmd_tilt_gui)
    for name in ("tags", "board"):
        add(name, cmd_tags, fake=False).add_argument("--out")
    sp = add("calibrate", cmd_calibrate)
    sp.add_argument("--method", choices=("tags", "board"), default="tags",
                    help="tags: plate empty, rim tags only (default); board: calibration puck on the plate")
    sp.add_argument("--tilts", type=float, nargs="+", help="tilts to calibrate (default: the scan tilts)")
    sp.add_argument("--from-scan", metavar="DIR", help="calibrate from the rim tags in a saved scan (no motors move)")
    for name, fn in (("capture", cmd_capture), ("demo", cmd_demo)):
        sp = add(name, fn, fake=(name == "capture"))
        sp.add_argument("--out")
        sp.add_argument("--tilts", type=float, nargs="+")
        sp.add_argument("--steps", type=int)
        sp.add_argument("--continuous", action="store_true", help="turn the table non-stop at each tilt instead of stopping")
        sp.add_argument("--speed", type=float, help="--continuous: plate speed in deg/s (default sweep.speed, 10)")
        sp.add_argument("--step", type=float, help="--continuous: save a frame every this many degrees (default 4)")
    sp = add("reconstruct", cmd_reconstruct, fake=False)
    sp.add_argument("dir")
    sp.add_argument("--use-scan-config", action="store_true", help="use the settings saved with the scan")
    sp.add_argument("--recalib", action="store_true", help="use the current calib.json instead of the scan's own calibration")
    sp = add("finish", cmd_finish, fake=False)
    sp.add_argument("dir")
    sp.add_argument("--use-scan-config", action="store_true", help="use the settings saved with the scan")
    sp.add_argument("--no-align", action="store_true", help="skip the ring-to-ring ICP alignment")
    sp.add_argument("--triangles", type=int, help="triangle budget of the finished mesh (default 100000)")
    sp.add_argument("--tex", type=int, help="texture size in px (default 2048: already finer than the camera resolves)")

    a = p.parse_args(argv)
    cfg = load_config(a.config)
    if a.port:
        cfg["servo"]["port"] = a.port
    a.fn(cfg, a)


if __name__ == "__main__":
    sys.exit(main())
