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

## The homes

| Home | Plan | Scale | Door widths, m |
|---|---|---|---|
| `hdb_4room` | [Qanvast image 581059](https://d1hy6t2xeg0mdl.cloudfront.net/image/581059/d8f437041c/2100-width), from [this article](https://qanvast.com/sg/articles/a-guide-to-every-modern-day-hdb-bto-flat-type-you-can-apply-for-2806) | 77 px/m, assumed 93 m2. A bed gives 2.05 m | bedrooms 0.91, 0.91, 0.92; bathrooms 0.90, 0.94; shelter 0.69; yard 1.10 |
| `condo_3bed` | [Provence Residence C1a](https://stacked-editorial.sgp1.digitaloceanspaces.com/editorial/wp-content/uploads/2024/12/06235642/provence-residence-3-bedder.png) | 52.8 px/m from 883 sq ft (82 m2), [listed here](https://stackedhomes.com/3-bedroom-new-launch-condo-units-you-can-still-buy-in-2024-from-1-248m/). A bed gives 1.82 m | bedrooms 1.00, 0.98, 1.06; bathrooms 0.89, 0.97; WC 0.68; shelter 0.85 |
| `terrace_ground` | [Belgravia Green T1, 1st storey, a draft](https://belgraviagreenofficial.wordpress.com/wp-content/uploads/2018/08/bg-draft-floor-plan-it-t1-7aug18.jpg) | 140 px/m of a 4x enlargement, assumed: stair tread 0.25 m. Dining table gives 2.43 m, back door 0.90 m | powder room 0.86; patio 0.96 |

- **HDB plan:** it states no area. The article's Tampines GreenVine caption belongs to another drawing.
- **Condo area:** that the 883 sq ft unit is type C1a is assumed. Strata area includes balcony and air-con ledge.
- Door and wall widths are traced from the plans. No official figure was found.
- No corridor was widened or narrowed.

## Furniture

Large items follow the plan's outlines. Household things the plans lack (slippers, fan, plant, bin, shoe rack, toy
box, laundry rack, stools, desk) are placed by hand, and never in a door's swing. All heights are assumed.
The downloaded models are stretched to the footprint. The collision shape is the box around each one, and the LiDAR
sees the model itself.

Models (listed with checksums in [`../../config/furniture.json`](../../config/furniture.json)):
[AWS RoboMaker Small House World](https://github.com/aws-robotics/aws-robomaker-small-house-world) (MIT-0).
From Gazebo Fuel, by Open Robotics: Toilet, Sofa, NormalBed, VisitorChair, OfficeChairGrey (CC BY 4.0) and
WoodenChair (CC0).

Loose things move between seeds by up to 0.3 m (chairs) and 0.5 m (others), both assumed
([`../../config/home_variants.json`](../../config/home_variants.json)).

## Goals

`goals.json` holds five per home and the rule that chose them, written before the points were computed.

## Not covered

- Never loaded in Gazebo so far.
- No door leaves, sills, steps or drop-offs. Stairs and lift are solid.
- Balconies behind closed sliding doors and air-con ledges are left out.
- Terrace: the powder room goal is out of reach even on paper.
- The reach report lets the outline slide sideways, which the real robot cannot. It is an upper bound.
