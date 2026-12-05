# scanner (software)

Servo control, calibration, capture, reconstruction and post-processing for the turntable scanner.
Python 3.12, managed with [uv](https://docs.astral.sh/uv/).

```
cd software
uv run scanner demo            # simulated scan + reconstruction, no hardware needed
uv run pytest                  # 9 tests, all on simulated hardware
uv sync --extra hw             # before using the real servos and D436 (pyrealsense2, feetech-servo-sdk)
uv run scanner --help
```

## Commands

Every hardware command takes `--fake`. That swaps in a simulated servo bus on a virtual clock and a ray-casting
camera that renders a test object and paints the rim tags into its images.

| Command | What it does |
| --- | --- |
| `ping` | List the servos on the bus with their positions |
| `jog --table D --tilt D` | Turn the table D degrees (relative) and/or move the arm to D degrees (absolute) |
| `tilt-gui` | A slider window to move the arm by hand (opens with torque off) |
| `tags` / `board` | Printable rim tags / ChArUco board for the calibration puck (600 dpi PNG) |
| `calibrate` | Camera pose at each arm angle from the rim tags, with the plate empty → `calib.json`. `--method board` uses the puck; `--from-scan DIR` uses a saved scan, with no motors |
| `capture` | Stop-and-go scan → `scans/<time>/`. `--continuous`: the table turns non-stop at each arm angle, and the scan calibrates itself |
| `reconstruct DIR` | TSDF fusion → `mesh.ply`, `mesh.stl`, `mesh.glb`. `--recalib` re-fuses with the current `calib.json` |
| `finish DIR` | Clean, textured model → `finished.glb` (metres, Y up), `finished.obj` + PNG texture, `finished.ply`, `finished_preview.png` |

## Modules

```
scanner/
  config.py      defaults, merged with config.yaml
  geometry.py    frames, nominal camera pose from the CAD, rim-tag layout
  hw/bus.py      STS3215 registers, FeetechBus, FakeBus
  hw/servos.py   TableAxis (velocity mode, multi-turn tracking / 7), TiltAxis (position mode)
  hw/cameras.py  RealSenseCamera (depth aligned to colour, disparity shift, frame age), UsbCamera
  hw/fake.py     FakeCamera: ray-cast test object + painted tags
  markers.py     rim-tag detection, table angle from tags, rim-tag and ChArUco poses
  calib.py       Calibration (calib.json), calibration from rim tags, the board, or a saved scan
  capture.py     stop-and-go and continuous capture
  recon.py       scan folder -> poses -> TSDF mesh
  finish.py      depth cleanup, ring ICP, mesh cleanup, UV atlas, best-view texture baking, export
  tilt_gui.py    Tk slider for the arm
  cli.py         the `scanner` command
```

## The scan folder

Capture and reconstruction only talk through the scan folder, so a scan can be reprocessed later or on another
machine without the hardware.

| File | Contents |
| --- | --- |
| `meta.json` | Camera intrinsics, depth units, calibration, a snapshot of the config |
| `frames.jsonl` | One line per frame: arm angle, servo angle, tag angle, tags seen, file names |
| `NNNN_depth.png` | 16-bit depth, in units of `meta.depth_units` mm (0 = no data) |
| `NNNN_color.jpg` | Colour (`.png` in stop-and-go scans) |
