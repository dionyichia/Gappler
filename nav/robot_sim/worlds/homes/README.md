# Unseen Singapore homes (T0.25n)

Furnished homes traced from real floor plans. They exist to check, once, settings that were chosen elsewhere.

**Rule: once a setting has been changed because of a home, that home counts as used.** Choose settings on known rooms,
freeze them, then run here. Do not widen a door or move a wall to help or trip the robot.

## Run

From the repository root:

```bash
python3 nav/robot_sim/scripts/fetch_furniture.py      # once per machine: furniture models, about 22 MB
./build.sh nav && source install_nav/setup.bash
ros2 launch robot_sim robot_sim.launch.py world:=homes/hdb_4room
```

Set the ROS environment as in [`../../README.md`](../../README.md). The launch refuses a world whose models are
missing. Each home gets its own map folder, `~/maps_sim/homes/<name>`.

| Command (`python3 nav/robot_sim/scripts/homes.py ...`) | What it does |
|---|---|
| (nothing) | rewrite the worlds, `goals.json` and the top-down pictures |
| `report` | which rooms the robot outline can reach, on paper |
| `view hdb_4room out.svg` | 3D picture, walls cut at 1 m |
| `variant hdb_4room 7` | arrangement number 7 of the loose things, then `world:=homes/hdb_4room_seed7` after a build |

## The 20 homes

10 HDB flats, 6 condos, 4 landed floors. Every door width per home is printed by `homes.py report` and drawn on
`<name>.svg`. "Out of reach" is the paper test with the robot outline, not a drive.

| Home | Plan | Scale: px/m, from | Door widths, m | Out of reach |
|---|---|---|---|---|
| `hdb_4room` | [image 581059](https://d1hy6t2xeg0mdl.cloudfront.net/image/581059/d8f437041c/2100-width) | 77, assumed 93 m2 | 0.69 to 1.10 | none |
| `condo_3bed` | [Provence C1a](https://stacked-editorial.sgp1.digitaloceanspaces.com/editorial/wp-content/uploads/2024/12/06235642/provence-residence-3-bedder.png) | 52.8, 883 sq ft | 0.68 to 1.06 | none |
| `terrace_ground` | [T1 draft](https://belgraviagreenofficial.wordpress.com/wp-content/uploads/2018/08/bg-draft-floor-plan-it-t1-7aug18.jpg) | 140 (4x), assumed | 0.86 to 0.96 | rooms: none. goals: powder_room |
| `hdb_2room_a` | [image 581038](https://d1hy6t2xeg0mdl.cloudfront.net/image/581038/8be71368d7/2100-width) | 79.1, 38 m2 | 0.67 to 0.89 | none |
| `hdb_2room_b` | [image 581039](https://d1hy6t2xeg0mdl.cloudfront.net/image/581039/c99485737c/2100-width) | 67.7, 47 m2 | 0.66 to 1.30 | none |
| `hdb_3room_a` | [image 581054](https://d1hy6t2xeg0mdl.cloudfront.net/image/581054/c7bb326929/2100-width) | 71.7, 69 m2 | 0.71 to 1.07 | none |
| `hdb_3room_b` | [image 581055](https://d1hy6t2xeg0mdl.cloudfront.net/image/581055/32e30c45a6/2100-width) | 71.3, 69 m2 | 0.72 to 1.01 | rooms: kitchen, yard. goals: kitchen, yard |
| `hdb_4room_b` | [image 581057](https://d1hy6t2xeg0mdl.cloudfront.net/image/581057/830af2176e/2100-width) | 74.3, 95 m2 | 0.74 to 0.93 | none |
| `hdb_4room_c` | [image 581058](https://d1hy6t2xeg0mdl.cloudfront.net/image/581058/d512760a98/2100-width) | 74.5, 93 m2 | 0.71 to 1.01 | none |
| `hdb_5room` | [image 581063](https://d1hy6t2xeg0mdl.cloudfront.net/image/581063/b379c7db53/2100-width) | 76.4, 113 m2 | 0.73 to 1.05 | none |
| `hdb_3gen_a` | [image 581066](https://d1hy6t2xeg0mdl.cloudfront.net/image/581066/86abf4ebe4/2100-width) | 66.5, 120 m2 | 0.71 to 0.95 | none |
| `hdb_3gen_b` | [image 581068](https://d1hy6t2xeg0mdl.cloudfront.net/image/581068/04587f5208/2100-width) | 71.3, 119 m2 | 0.67 to 0.98 | none |
| `condo_1bed` | [drawing](https://stacked-editorial.sgp1.digitaloceanspaces.com/editorial/wp-content/uploads/2023/02/12171830/liv-mb-1-bedroom-floorplan.png) | 57.5, 46 m2 | 0.82 to 0.85 | none |
| `condo_2bed` | [drawing](https://stacked-editorial.sgp1.digitaloceanspaces.com/editorial/wp-content/uploads/2023/02/12172220/forett-2-bedroom-floorplan.png) | 58.8, 68 m2 | 0.66 to 0.95 | none |
| `condo_3bed_b` | [drawing](https://stacked-editorial.sgp1.digitaloceanspaces.com/editorial/wp-content/uploads/2023/02/12174529/perfect-ten-3-bedroom-floorplan.png) | 57.75, scale bar | 0.80 to 1.13 | none |
| `condo_4bed_a` | [drawing](https://stacked-editorial.sgp1.digitaloceanspaces.com/editorial/wp-content/uploads/2023/02/12171240/terra-hill-4-bedroom-floorplan-1.png) | 52.5, 176 m2 | 0.44 to 1.14 | none |
| `condo_4bed_b` | [drawing](https://stacked-editorial.sgp1.digitaloceanspaces.com/editorial/wp-content/uploads/2023/02/12171540/midtown-modern-4-bedroom-floorplan.png) | 53.2, 168 m2 | 0.75 to 1.43 | rooms: wc. goals: none |
| `terrace_t2_ground` | [drawing](https://belgraviagreenofficial.wordpress.com/wp-content/uploads/2018/08/bg-draft-floor-plan-it-t2-7aug18.jpg) | 70.4, assumed | 0.78 to 0.85 | rooms: none. goals: powder_room |
| `semid_ground` | [drawing](https://belgraviagreenofficial.wordpress.com/wp-content/uploads/2018/08/bg-draft-floor-plan-sd-s1-7aug18.jpg) | 70.4, assumed | 0.64 to 0.82 | rooms: powder_room. goals: powder_room |
| `semid_upper` | [drawing](https://belgraviagreenofficial.wordpress.com/wp-content/uploads/2018/08/bg-draft-floor-plan-sd-s1-7aug18.jpg) | 70.4, assumed | 0.65 to 0.71 | none |

Sources: HDB plans from [this article](https://qanvast.com/sg/articles/a-guide-to-every-modern-day-hdb-bto-flat-type-you-can-apply-for-2806), condos from [this article](https://stackedhomes.com/5-almost-perfect-new-launch-condo-layouts-smaller-but-more-efficient/) (and Provence from
[this one](https://stackedhomes.com/3-bedroom-new-launch-condo-units-you-can-still-buy-in-2024-from-1-248m/)),
landed floors from Belgravia Green draft drawings.

- **Scale from area:** the drawing is scaled so its walls and rooms (plus balcony and ledges) cover the stated area.
  Perfect Ten has its own scale bar: 57.8 px/m, against 60.7 from its area, a 5% difference.
- **Belgravia:** no stated size. A stair tread of 0.25 m is assumed.
- **HDB 4-room (581059 and 581058):** no caption states an area. 93 m2 is assumed. That the Provence 883 sq ft unit
  is type C1a is assumed too.
- Traced by eye from screen pictures. Expect a few centimetres of error. No official door width was found.
- No door or corridor was widened or narrowed.

## Furniture

Large items follow the plan's outlines. All heights are assumed. Household things the plans lack (slippers, fan,
plant, bin, shoe rack, toy box, laundry rack, stool) are placed as follows:

- In the first three homes: by hand, never in a door's swing.
- In the other 17: at random with a fixed seed, long side against a wall, clear of door swings and frames, with
  0.6 m of clear floor in front (assumed walkway). Code: `homes.place`. These rules were tightened after looking at
  the reach report, because early versions stood things across kitchen openings.
- Dining chairs stand pulled fully clear of the table. Real ones tuck partly under, so aisles by dining tables are
  narrower here than in a real home.
The downloaded models are stretched to the footprint. The collision shape is the box around each one, and the LiDAR
sees the model itself.

Models (listed with checksums in [`../../config/furniture.json`](../../config/furniture.json)):
[AWS RoboMaker Small House World](https://github.com/aws-robotics/aws-robomaker-small-house-world) (MIT-0).
From Gazebo Fuel, by Open Robotics: Toilet, Sofa, NormalBed, VisitorChair, OfficeChairGrey (CC BY 4.0) and
WoodenChair (CC0).

Loose things move between seeds by up to 0.3 m (chairs) and 0.5 m (others), both assumed
([`../../config/home_variants.json`](../../config/home_variants.json)).

## Low things the scan does not see

The robot's body starts 0.035 m up and `/scan` at 0.10 m, so a fan's foot (0.04 m) and slippers (0.06 m) are
invisible to it. In a T3.10 drive two runs stuck on the fan in `hdb_4room`. Nothing was moved.

Checked on paper (2026-12-25) for the other 17 homes. All have such things. Paths from the start to each goal,
and from goal to goal in order, were planned without them, then the robot outline was tested against them:

| Home | Outline touches, on a likely path |
|---|---|
| `condo_1bed` | living room fan, from master bathroom to entry |
| `semid_ground` | patio slippers, from start to patio (within 0.01 m when the path keeps off walls) |
| the other 15 | none |

Both path models agree on these: shortest, and one that keeps off walls (inflation 0.4 m, scaling 3.0 from
`nav2_params.yaml`, weight 3 assumed). Grid 0.05 m. These are not Nav2's paths, so a drive can still hit a low
thing elsewhere. Goals with no path on paper were skipped (`hdb_3room_b`, `terrace_t2_ground`, `semid_ground`).

## Goals

`goals.json` holds five per home and the rule that chose them, written before the points were computed.

## Not covered

- Load check, 2026-12-25, on the 3090 compute box, all 20 homes: each loads with the arm, no log errors, the robot
  rests at the start (moved under 1 mm, no tilt), simulated speed 0.96 to 0.97, and 99.8% of the `/scan` returns lie
  within 0.10 m of a drawn outline. Robot standing still, windows off, `slam:=true` only to get `/scan`, no Nav2,
  no goal, nothing drove. The wrist camera image was not checked.
  Per-home numbers: `docs/bench-runs/2026-12-25-3090box-t0.25n-home-load-check.txt`.
- No door leaves, sills, steps or drop-offs. Stairs and lift are solid.
- Balconies behind closed sliding doors and air-con ledges are left out.
- Out-of-reach rooms in the table stay as they are.
- Balcony doors and main doors are closed. Lifts and stairs are solid blocks.
- The reach report lets the outline slide sideways, which the real robot cannot. It is an upper bound.
