# Turntable 3D Scanner

A low-cost DIY 3D scanner. Put an object on a clear turntable and get back a textured, colour 3D model
(`.glb` / `.obj`) a few minutes later.

It's built from two Feetech STS3215 servos, an Intel RealSense D436 depth camera, about 1 kg of PLA, a wooden board
and a 7" acrylic disc. Everything you need to build one is here: print-ready parts, a build guide, and the software
that runs the scan.

![The scanner with a mug on the turntable](docs/img/rig.jpg)

| CAD model | A finished scan |
| --- | --- |
| ![Assembled scanner, CAD render](cad/guide_img/01_overview.png) | ![Finished scan of a ceramic mug](examples/mug/preview.png) |

## How it works

1. **Turntable.** The object sits on a clear acrylic plate held in a 140-tooth ring gear. The gear rides on steel
   BBs on top of a fixed cone, and a servo turns it through a 20-tooth pinion.
2. **Swing arm.** A second servo tilts an arm that carries the depth camera. The camera swings in an arc from level
   to nearly overhead, staying the same distance from the object.
3. **Scanning.** At each of six arm angles the table turns non-stop through a full turn while the camera records
   depth and colour. A full scan takes about 4 minutes.
4. **Tracking.** Twelve small ArUco tags around the rim tell the software exactly where the camera was for every
   frame. The scanner calibrates itself from them, so no separate calibration step is needed.
5. **Processing.** `scanner finish` fuses the depth frames into a mesh, cleans it up, and textures it from the best
   photo of each spot. On a laptop CPU this takes about 5 minutes.

## Build one

Follow **[docs/BUILD.md](docs/BUILD.md)**. It covers the parts list, printing, assembly, wiring, servo setup and
calibration.

- **Printed parts.** The STLs are in `cad/stl/`, already in print orientation. None needs supports. Fit-test
  coupons are in `cad/stl/test_prints/` and plate shims in `cad/stl/plate_shims/`.
- **3D assembly viewer.** In `cad/`, run `python -m http.server`, then open `http://localhost:8000/viewer/`. The
  viewer lets you turn the model, move the arm, and step through the drilling guide for the base board.

## Hardware

| Part | Qty |
| --- | --- |
| Feetech STS3215 servo (7.4 V version) | 2 |
| Feetech USB bus-servo adapter + 5 V 4 A supply | 1 |
| Intel RealSense D436 + USB 3 cable | 1 |
| Clear acrylic disc, 7" × 1/8" | 1 |
| 6 mm BBs | 24 |
| Wooden board, about 427 × 388 × 20 mm | 1 |
| PLA or PETG | about 1 kg |
| M2/M3 screws, nuts, heat-set inserts, #4 wood screws | see the build guide |
| USB camera board (optional, mounted under the plate) | 1 |

## Run a scan

Install [uv](https://docs.astral.sh/uv/), then from `software/`:

```
uv sync --extra hw                        # first time only
uv run scanner ping                       # both servos answer
uv run scanner calibrate                  # plate empty
uv run scanner capture --continuous       # object on the plate, about 4 minutes
uv run scanner finish scans/<folder>      # -> finished.glb / .obj / .ply
```

To try the software without any hardware, run `uv run scanner demo`, which does a simulated scan. Every command
also takes `--fake`. [software/README.md](software/README.md) lists all the commands.

## Example

`examples/mug/mug.glb` is a finished scan of a ceramic mug: 100k triangles with a 2048 px texture. Open it in
Blender, Windows 3D Viewer, or any online glTF viewer.

## Tips and limitations

- Matte objects scan best. Shiny, black or transparent surfaces need a light matte spray, as with any depth camera.
- Soft, even lighting gives cleaner colour, because the room's lighting is baked into the texture.
- The underside comes out as a flat cap. To capture it, flip the object and scan again.

## License

[MIT](LICENSE) © 2026 EldonT123
