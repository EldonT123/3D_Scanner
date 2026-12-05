# Build guide

How to print, assemble, wire and calibrate the scanner. Directions use the table centre as the origin, with
+x toward the depth camera and +y toward the tower.

Plan on 3–4 evenings of printing (about 30 printer hours for the core parts) and an afternoon of assembly.

![Assembled scanner](../cad/guide_img/01_overview.png)

## What you need

### Parts

| Item | Qty | Notes |
| --- | --- | --- |
| Feetech STS3215 servo with round horn | 2 | Table drive and arm tilt. The 7.4 V version runs fine on 5 V |
| Feetech USB bus-servo adapter | 1 | Both servos share one daisy-chained bus |
| 5 V 4 A power supply | 1 | Never 12 V for the 7.4 V servos |
| Servo cables | 2 | Adapter → table servo → tilt servo. The tilt lead runs down the tower (30–40 cm) |
| Intel RealSense D436 + USB 3 cable | 1 | On USB 2 it falls back to low resolution |
| USB camera board, 38 mm, 34 mm hole square | 1 | Optional. Sits in the cone, looking up through the plate |
| Clear acrylic disc, 7" × 1/8" | 1 | Any disc of 168–183.5 mm fits (see "Fit the plate") |
| 6 mm BBs | 24 | Steel or plastic |
| Wooden board, about 427 × 388 × 20 mm | 1 | The base |

### Hardware

| Item | Qty | Used for |
| --- | --- | --- |
| #4 × 5/8" wood screws | 15 | Parts to the base board |
| M3 × 8 + M3 nuts | 3 | Camera post under the cone floor |
| M3 × 10 + M3 heat-set inserts | 2 | Table servo seat to riser |
| M3 × 12 + M3 nuts | 4 | Tilt cradle to tower |
| M3 × 20 + nuts + washers | 2 | Outer arm to inner arm |
| M3 × 8 + M3 heat-set inserts | 2 | Counterweight lid |
| M3 × 12 | 2 | D436 to the 10 mm crossbar (about 2 mm into the camera; 3 mm at most) |
| M2 × 6 | 8 | Servos into their seats (four each) |
| M3 × 6 | 8 | Pinion and arm onto the servo horns |
| M2 × 8 self-tapping | 4 | Camera board onto its standoffs |
| Coins, nuts or lead shot | a handful | Counterweight |

### Tools

- 3D printer with a bed of at least 220 × 220 mm
- Calipers, to measure the disc
- Drill with a 2 mm (5/64") bit
- Small screwdrivers and M2/M3 hex keys
- Soldering iron, for the heat-set inserts
- Hot glue or superglue

## 1. Print

Every STL in `cad/stl/` is already in its print orientation and none needs supports. Default settings: PLA or
PETG, 0.2 mm layers, 3 walls, 20 % infill.

**Print the fit tests first** (`cad/stl/test_prints/`), then check each one before printing the long parts:

| Coupon | What to check |
| --- | --- |
| `test1_bb_track` | A BB rolls freely in the V-groove |
| `test2_gear_fixture` + `test2_gear_pinion` | The pinion meshes with a little play, neither tight nor sloppy |
| `test3_servo_fit` | The servo drops into the seat, and its M2 screws line up with the servo's pilot holes |

**Then the parts:**

| File | Qty | Notes |
| --- | --- | --- |
| `cone_1_base`, `cone_2_middle`, `cone_3_top` | 1 each | Matte black if you have it. Supports OFF |
| `rim_ring_gear` (or 3 × `rim_ring_gear_segment`) | 1 | 40 % infill, brim. One piece needs a 215 mm bed. Light filament makes the tags easier to read |
| `plate_shims/plate_shim_for_<size>mm_disc` | 1 | See "Fit the plate" |
| `bb_cage` | 1 | Slow first layer |
| `pinion_20t` | 1 | 100 % infill |
| `table_servo_riser`, `table_servo_seat` | 1 each | |
| `bottom_cam_post` | 1 | Only if you fit the bottom camera |
| `tower_lower`, `tower_upper`, `tilt_servo_cradle` | 1 each | |
| `arm_inner`, `arm_outer`, `counterweight_lid` | 1 each | 4 walls on the arms. Turn `arm_inner` diagonally on a 220 mm bed |
| `backdrop_post` ×2, `backdrop_panel` | 3 | Optional. Black poster board works too |

## 2. Base board

![Base drilling map](../cad/guide_img/06_base_map.png)

1. Mark the table centre on the board: 185 mm from the left (−x) edge, centred front to back.
2. Drill the 15 pilot holes (2 mm, 13 mm deep) from the map above. The assembly viewer (`cad/viewer/`) has an
   interactive version that lists each hole's distance from the board edges.

## 3. Cone and bottom camera

![Cone cutaway](../cad/guide_img/03_cone_cutaway.png)

1. If you're using the bottom camera, press three M3 nuts into the hex traps under the floor of `cone_1_base`.
   Bolt `bottom_cam_post` on from inside with 3 × M3 × 8. Once the cone is screwed down, the base board keeps the
   nuts in.
2. Screw the camera board onto the post's standoffs (M2 × 8 self-tapping), with its connector edge facing +x over
   the cable notch.
3. Screw `cone_1_base` to the board with three wood screws, cable slot toward +x.
4. Stack `cone_2_middle` and then `cone_3_top`. Each spigot slides into the socket above. A drop of glue holds them.
5. Check the top lip is level all round. If the board isn't flat, shim under the cone with paper, or the plate will wobble.

## 4. Bearing, rim and plate

![Table stack, exploded](../cad/guide_img/02_table_stack.png)

1. Roll a BB round the cone-lip groove and the groove under the rim. Wherever it catches, scrape off the seam
   or stringing.
2. Lay the `bb_cage` on the lip and drop a BB into each of its 24 holes.
3. Lower the rim on, groove side down and teeth outward. It should coast for a turn or more when spun by hand.
4. **Fit the plate.**
   - Measure the disc in three places and use the smallest reading.
   - Print the matching shim from `cad/stl/plate_shims/`, rounding up: printed holes come out about 0.2 mm small.
   - Press the shim onto the disc, then drop both into the rim's recess.
   - A disc of 181–183.5 mm glues straight into the recess with no shim.
5. **Rim tags.** Run `uv run scanner tags` in `software/` and print `rim_tags.png` at 100 % scale. Check that a
   tag measures 9 mm, then cut out tags 0–11 and glue them into the 12 pockets on top of the rim.
   - **Order.** Anticlockwise from above matches the default config. If you glue them clockwise, set
     `aruco.spacing_deg: -30` in `config.yaml`.
   - **Upside-down tags.** Any tag glued upside down goes in `aruco.flipped`. Calibration reports a large error
     for that tag, so it's easy to find.

## 5. Table drive

![Table drive](../cad/guide_img/04_table_drive.png)

1. Screw the table servo into `table_servo_seat` on the bench (4 × M2 × 6 from behind into the servo's pilot holes).
2. Fit the horn, then screw the pinion onto it (M3 × 6).
3. Melt two M3 heat-set inserts into the ears of `table_servo_riser`, then bolt the seat on (2 × M3 × 10).
4. Set the riser on its four holes with the wood screws loose. Fold a strip of printer paper into the teeth.
   Slide the riser toward the cone until the pinion pinches the paper, then tighten the screws and roll the paper
   out. That leaves about 0.1 mm of backlash.

With the servo unpowered, the rim turns stiffly by hand because it back-drives the servo's gearbox at 7×. That's normal.

## 6. Tower, tilt servo and arm

![Tower and arm](../cad/guide_img/05_tower_arm.png)

1. Screw `tower_lower` to the board, front face toward the table (−y). Slide `tower_upper` onto it.
2. Pick a hole set for the pivot: 40, 70 or 100 mm above the plate. Choose the one nearest half the height of what
   you usually scan; 70 mm suits a mug.
3. Screw the tilt servo into `tilt_servo_cradle`. Put nuts into the hex traps inside the tower's front wall. Bolt
   the cradle on with 4 × M3 × 12, threading the servo lead through the cable window and down the tower.
4. Before fitting the arm, power the servo and set the arm-level position (see section 8).
5. Screw `arm_inner` to the horn with the long side pointing to +x (level).
6. Clamp `arm_outer` to it with 2 × M3 × 20 and washers through the slot. The slot sets the crossbar 255–325 mm
   from the pivot. 300 mm suits a mug.
7. Screw the D436 to the crossbar (2 × M3 × 12). Don't use longer screws: the camera takes at most 3 mm of thread. Leave a loose cable loop at the
   pivot so the arm can swing to 85°.
8. With the servo unpowered, hold the arm level and let go. Add weight to the counterweight box until it hardly
   drops, then close the lid.

## 7. Wiring

| From | To | Notes |
| --- | --- | --- |
| 5 V 4 A supply | Bus adapter power input | Check the polarity |
| Bus adapter | Table servo → tilt servo | Daisy-chained |
| Bus adapter USB | Laptop | Shows up as a COM port (Device Manager, or `lerobot-find-port`) |
| D436 | Laptop USB 3 port | Directly, not through a hub |
| Bottom camera | Any USB port | Optional |

## 8. Servo setup

Both servos ship with ID 1. Connect them one at a time and give each its own ID with the Feetech tool or
lerobot's `lerobot-setup-motors`. Then put the IDs and the COM port in `software/config.yaml` (`servo.table_id`,
`servo.tilt_id`, `servo.port`).

From `software/`:

```
uv sync --extra hw
uv run scanner ping           # both servos answer, with their positions
uv run scanner tilt-gui       # a slider window to move the arm by hand; opens with torque off
```

1. **Arm level.** In `tilt-gui`, level the arm and copy the tilt servo's position into `servo.tilt_center`.
2. **Directions.** `scanner jog --tilt 20` should raise the camera, and `scanner jog --table 30` should turn the
   plate. If either goes the wrong way, flip `tilt_direction` or `table_direction`.
3. **Go slowly the first time.** Watch the cable loop and the backdrop as the arm moves, and listen for clicks at
   the rim-segment joints as the table turns.

## 9. Calibrate and scan

```
uv run scanner calibrate                    # plate empty: 12 stops per arm angle, camera pose from the rim tags -> calib.json
uv run scanner capture --continuous         # object on the plate: 6 rings, about 4 minutes
uv run scanner finish scans/<folder>        # about 5 minutes -> finished.glb, finished.obj, finished.ply
```

- **When to recalibrate.** After moving the tower hole set or the arm slot. Each continuous scan also
  recalibrates itself from its own frames.
- **Re-processing an old scan.** `uv run scanner reconstruct scans/<folder> --recalib` re-fuses it with the
  current `calib.json`.

## Troubleshooting

| Symptom | Likely cause | Fix |
| --- | --- | --- |
| Disc rattles in the rim | Shim too big | Print the next size down |
| Shim cracks when pressing the disc in | Shim too small | Print the next size up |
| Rim grinds or stops in one spot | Seam or blob in a groove, or a step at a segment joint | Find it with a BB and scrape it smooth |
| Gears skip under load | Mesh too loose | Slide the riser in a little and retighten |
| Plate wobbles | Board not flat, or cone not level | Shim under the cone with paper |
| Arm sags or jitters | Arm not balanced | Add counterweight |
| Calibration puts the camera under the plate | Tags glued clockwise | `aruco.spacing_deg: -30` |
| One tag has a large calibration error | Tag glued upside down | Add its ID to `aruco.flipped` |
| Parts of the object close to the camera are missing | Inside the D436's minimum range | Keep `camera.disparity_shift: 40`, or slide the arm out |
| Servo not found | Wrong COM port, no power, or two servos with the same ID | Check `servo.port` and power; redo the IDs one servo at a time |
