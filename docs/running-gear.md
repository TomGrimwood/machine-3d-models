# Running gear: from a mod to the MJCF, and the doctor

## For an agent: which tool first

| Symptom | Run first |
|---|---|
| pulls to one side | `machines doctor wheels <m>` (pairs), `contact` (friction), `drive` (ratios) |
| bounces or jitters at rest | `wheels` (plane), `mass` (timescale, ratio), `contact` (hull) |
| will not climb or push, slow | `drive` (force, losses, speed), `mass` (com) |
| wheels spin | `drive` (force), `contact` (friction), `wheels` (axle) |
| looks sunk or floats | `wheels` (drawn), `render` |
| tips or rocks | `mass` (com), `wheels` (plane, axle), `tree` |
| turns badly | `steer`, `drive` (ratios) |

```text
machines doctor [tree|wheels|mass|drive|steer|contact|render|names|all|fix] <name | file.xml | mod.zip | mod folder>
                [--assets DIR] [--out DIR] [--driven DIR] [--json] [--all]
machines doctor explain <check id>       # what it measures, and the past fault it would have caught
machines new <mod.zip | folder> --bundle <asset-packs.zip> [--name NAME] [-o DIR]
```

`all` prints a dozen lines (worst first, the subcommand that shows each) and
writes `<out>/<stem>/report.md`, `report.json` and `outline.svg` (side view and
plan: wheels, contact points, ground line, centre of mass; red is off the
line). A finding is one line: check, part (as the MJCF names it), measured,
expected, what to fix where. `--driven` merges earth-sim's
`cargo xtask machines --out DIR` results (`<DIR>/<stem>/driven.json`). Every
build runs the static checks on what it built and fails on a `FAIL`
(`<assets>/doctor/<stem>/report.md`); the whole set takes well under a
second.

The doctor reads any MJCF: `model.rs` turns it into bodies with world frames,
joints, shapes, actuators, couplings and `<custom>` numerics; `gear.rs` tells
the parts apart by rule (a wheel is a round collision shape on a body spinning
on a horizontal hinge that reaches the ground; a belt of mocap shoes makes the
machine tracked; a vertical hinge over wheels steers, over both sides
articulates; an x hinge over two wheels is an axle, a y hinge a bogie or a
track frame); `checks.rs` is one function a check, listed in `CHECKS` with its
explanation and past fault. Adding a check is a function and a row. The build
writes `<assets>/provenance/<stem>.json` beside each MJCF: what the mod states,
each spec line marked, and every rule's decision (`Forge::note`), so a finding
names its source.

### The sheets and the render set

earth-sim's `cargo xtask machines --sheets --out DIR` draws and measures each
machine as built with its tools fitted (`fleet`'s `sheets` example, `MuJoCo`
alone, no window), into `DIR/<stem>/`: an excavator's working range (the
bucket tip swept through the arm's joint ranges, its envelope on a metre grid,
the poses, the nine figures) and lift chart (87% of what the rams hold at their
force limits, 75% of tipping, over the front and side); a loader's arm (hinge
pin height, dump clearance and reach at 45°, rollback, tipping straight and
turned, the pin's path); a dozer's or grader's blade; a truck's body; and for
every machine its dimensions, turning circles, stability (the centre of mass
through the tool's travel, empty and loaded) and eight render pictures in five
fixed views (meshes; collision shapes over them; inertia boxes; mass and
density colouring; centres of mass; joints; contacts at rest), SVG with a PNG
beside each. `machines doctor --driven DIR` sets each figure against the
spec's `[published]` (lengths ±4% or 0.1 m, angles ±2°, loads, volumes and
pressures ±10%; past that it fails), `machines doctor range` prints them,
`machines doctor render` lists the pictures, and `report.md` embeds them.

### The gate

The build fails a machine the static doctor fails, and writes its verdict
into `provenance/<stem>.json`: `doctor.green`, `doctor.fails` (one line each)
and `build.commit` (this repo's, `build.dirty` if the tree had changes), which
earth-sim's picker reads. Beyond the checks above:

- `published.required`: the figures its class's checks judge it by
  (`published::REQUIRED`) are stated, not a scaffold's estimate left marked
  `TODO`; a figure no maker's sheet gives is named in `[published] unpublished
  = [..]` and left unjudged. A missing one fails with the doctor's estimate.
- `figure.static`, `figure.tipping`: what the MJCF alone gives (gauge, track on
  ground, wheelbase, height, a blade's width, lift and drop, ground pressure)
  against `[published]`, and the static tipping angles against the class's
  least (a crawler 25° fore-aft, 35° to the side).
- `sized.*`: a rule that sizes a value no one states records what for
  (`Forge::require`, `provenance.requirements`), and the doctor recomputes it
  from the MJCF: a dozer's rams' hold at the edge and about their hinges, a
  track servo's creep on 15°, the drive's pull against the published, each
  belt's pivot speed, the hull's centre of mass under its hood line.
- `fit.pack`, `fit.width`: each tool the catalog offers is the machine's own
  pack's, a tool pack's, of its class, or named in its spec's `takes`; a
  blade or loader's bucket as wide as its tracks or tyres, a ripper no wider.
  A tool of a machine that takes only its own is marked `own` in the catalog.
- `render.boxes`, `render.twice`, `render.floating`: each collision shape in
  the art drawn on its body and none an FS helper (trigger, shadow box,
  strap); nothing drawn twice in one place; no drawn part apart from the rest.

### New mods

`machines new <zip, rar or folder>` unpacks a RAR (with `unrar`) and archives
inside archives, scaffolds one spec per motorized vehicle in a pack, and tells
the class from what the mod states: running gear (tracks, an articulated frame,
tyres) and tool (an arm on a slewing house, a blade on its own tools, a blade
on an attacher, a loader arm, a tipper), what hangs at the back noted. A
dozer's blade may lift alone, or angle and tilt on tools of its own; the rule
finds its rollers (the crawler wheels), hull and moldboard itself. The
template's part masses and track servo scale to the mod's weight; a weight no
machine of its size has (`mass.size`) is reported, as is a joint whose range
runs backwards (`names.ranges`). Its `[published]` lists every figure the
class's checks want: those the build cannot do without filled from the mod and
marked `TODO`, the rest blank (`# gauge = ?  # REQUIRED ...`) with the doctor's
estimate written beside each once it has built the machine.

## What is read from where

| Figure | From | Spec may state |
|---|---|---|
| tyre radius, width | the mod's `<wheel><physics radius width>`, a tyre file, or `dimensions` (`20.5R25`); else the drawn tyre, half its height | `tyre_radius` only where the mod states none and draws none |
| contact width | the drawn tyre beyond 0.7 of its radius (`tyres.rs`, the skid steer's hubs too) | `[loader.wheels] half_width` |
| track wheel radius, shoe width | the mod's crawler wheels' `<physics radius width>` (`tireType="crawler"` or named by `<crawler wheelNodes>`) | `[track] radius`, `shoe_width`, `[loader.tracks] shoe_width` where the maker's differs (the 335P's 450 mm) |
| wheel physics | `restLoad`, `suspTravel`, `spring`, `damper`, `frictionScale`, `tireType` (read, shown; not yet used) | |
| engine, gears | `motorConfiguration hp`, `<motor maxForwardSpeed>`, `forwardGear maxSpeed / gearRatio`, `<differential>` (read, shown and checked against the spec) | `[published] power`, `[transmission]` (the maker's gears; FS's are game tuning) |
| axles that give | the mod's component joints' `rotLimit` (the R924's rear axle) | `[axle]` where the mod hangs it on springs |
| articulation | `<articulatedAxis>` | |
| track frames | rigid to the chassis | `[dozer] frame_swing`, `frame_damping` only with the maker's published travel |
| weight, speed, pump, pull, power | the spec: `[published]` mass (kg), top_speed (km/h), turn_radius (m), power (kW), rimpull (kN), pump (l/min), each stated once with its source | always |
| drive limit | one: a tyred machine's `[transmission]` (`drive.*`), a tracked one's `drive.power` / `drive.rimpull` | |
| track drag | 0.06 of the weight on a side (excavators, loaders), the dozer's `track_drag`; viscous drag a sixth of it at top speed | `[dozer] track_drag` |

The MJCF's `<custom>` carries what earth-sim reads: `published.mass`,
`published.top_speed` (m/s), `published.turn_radius`, `hydraulics.pump`
(m³/s), `drive.*`, `reversed.<function>`, `built.tool_mass`. Nothing in
earth-sim's Rust rates a machine's drive or pump any more.

## Past faults, by class

52 hand fixes across earth-sim, this repo and `i3d-to-mjcf` (and the notes
carried in with the Python generators); every one was noticed by driving.

| Class | Faults | Usually | Mod states it? | Caught now by |
|---|---|---|---|---|
| Wheel or track radius against the ground and the drawn tyre | 6 | importer misread | yes: `physics radius`, `dimensions` | `wheels.drawn`, `wheels.plane` |
| Contact width and shape | 5 | rule, soil | yes: `physics width` | `wheels.width`, `tracks.shoes` |
| Tyre mesh missing or facing in | 4 | importer, rule | partly | `render.meshes`, `wheels.drawn` |
| Track wheel coupling and losses | 6 | rule | no | `tracks.sync`, `drive.losses` |
| Axle not rocking, a wheel unloaded | 6 | importer, rule | yes: `rotLimit` | `axle.rocks`, driven `bump.wheel_load` |
| Drive line, open differential | 3 | rule | yes: `<differential>` | driven climb with the locks set |
| Drive force or power too high | 3 | rule, importer | power yes: `hp` | `drive.force`, `drive.power`, `drive.once` |
| Top speed and gearing | 4 | figure not stated | game figures | `drive.speed`, driven `speed.gear*` |
| Brakes and park | 3 | rule, rig | partly | `drive.brakes`, driven `ramp.park`, `ramp.descend` |
| Mass, centre of mass, hull boxes | 4 | rule, soil | masses yes | `mass.com`, `mass.density`, `contact.hull` |
| A name or sign the rig expects | 3 | binding | no | `names.*`, `names.treads` |
| Soil-side tyre and track laws | 7 | earth-sim | no | earth-sim's soil set (`scripts/doctor_soil.py`) |
| Steering linkage and turning friction | 2 | importer, rule | partly | `steer.*`, driven `turn.*` |
| Track frames pivoting (26 Nov) | 1 | rule | no | `tracks.frames` |

Some of the faults: the JD335P's 0.42 m radius typed against a 0.468 m mesh;
the R924's and ECR145's rollers a link proud (7 cm high); the L90's rims with
no tyre and no radius; the D71's roller coupling inverted (40% of its speed);
12 kN m of roller drag out-driving the drive; the EWR's 200 kN m drive (twice
its weight) and unbraked hubs; the R924's rear axle welded though its mod gives
4°; the L90 limited by its transmission's 97 kW and earth-sim's 184 hp; the
D71's frames pitching 2° (taken from a Cat D6). The full table with commits is
in [running-gear-faults.md](running-gear-faults.md).

## Adding a machine

As it went for the Bobcat 863 (`FS25_Bobcat863Pack.zip`, not in the bundle):

1. `machines new FS25_Bobcat863Pack.zip --bundle asset-packs.zip --name bobcat_863 -o out/new`
2. It found `bobcat863.xml` (motorized, wheels and four crawler options), took
   the class from its `skidSteer` attacher (loader), started from the
   JD334P's spec, found the mod's own `bobcatShovel.xml` for the bucket, and
   wrote 46 lines: 6 marked TODO (the published mass, top speed, power, pump,
   pull, taken from the mod's store text and components where it has them)
   and 23 marked FROM the JD334P (masses, bores, pins to check).
3. The build stopped in the loader rule: it finds the arm from a two-hinge
   lift `<animation>` (the 335P's vertical lift); the 863's radial arm is two
   `movingTool`s with FS's delayed-mesh nodes. That is the next rule to write
   (`loader.rs` `rig` and its two-stage `Linkage`); no spec line can stand in.
4. Once it builds: fill the TODO lines from the spec sheet,
   `machines --mods out/new/mods -o <assets> --machines out/new/machines bobcat_863`,
   and read what `machines doctor` says is red; then `cargo xtask machines
   --assets <assets> bobcat_863` in earth-sim for the driven half.
5. Give the mod its table in `packs.toml` (its link too) and add it to the bundle under
   `asset-packs/assets/fs_packs/` (a ZIP or a RAR, of files or of ZIPs;
   prefer a ZIP, which needs no `unrar`). Until it is in the bundle, build
   with `--packs <folder>` beside `--bundle` (`cargo xtask assets --packs`).
6. earth-sim's roster: a `ChassisKind` variant with its token (the spec's
   `picture`, so the build's `icons/<token>.png` is its icon), MJCF and
   MRPI id, a `MachineClass::of` arm and its `ClassSpec` (a dozer is one
   `dozer!` line in `machine`'s `class.rs`); its pack carriers and added
   fittings in `visuals`' `fittings` (a dozer's from its eye and cab glass),
   its HUD theme, a row in `scripts/icons.py` (`--only <token> --out <dir>`
   pictures just it) and in `scripts/doctor_soil.py`.

### What the dozers taught (27 Nov: Cat D4, D7, D11, Komatsu D375A)

- A mod's component masses are a game's: weigh it by the maker's sheet
  (`[published] mass`); `mass.size` says what its box suggests when the sheet
  is not to hand, and the scaffold's part masses follow the weight
  (`FROM dozer_d71, ×k`). Fill the sheet's gauge, track on ground, blade,
  speeds and power as `[published]`; a shoe the mod draws narrower is a
  stated correction (`shoe_width`).
- None of the template's geometry carries over: the gauge, the track hold
  (`track_kv`) and the rams' bores come from the mod and the weight (a bore
  holds the D71's torque per weight on its own lever).
- A blade on its lift alone is drawn from the lift's frontmost child; a
  blade that draws nothing is its own item (the D11's `Blade.xml`, bundled
  by its store file). A spec's `bundle` names that store file (`store.rs`):
  its items are built onto the vehicle at the attachers `<attacherInfo>`
  names, their tools and parts merged, both sides' `objectChange`s applied,
  and the class rule reads one vehicle (the D11's blade, ripper and ROPS;
  the LR636's arm). An item the catalog builds as a tool (the LR636's
  bucket, in `tools.toml`) is left to it, its attacher a mount.
- A ripper on the machine's own tools (the D11's `RipperArms` and
  `RipperAttach`) is `ripper.rs`: `ripper_lift`, `ripper_tilt` at the
  hinges, its shanks `ripper.shank_<n>` as a catalog ripper's (read in the
  pose the mod draws); `[ripper]` holds its mass and the maker's reach and
  forces, which `ripper.reach` checks.
- A machine is built in the pose it starts in: its working tool at the
  front on the ground (the dozer rule lays its blade; `crawler_loader::lay`
  levels a crawler loader's bucket and lets its boom down, past the mod's
  stop to `dig_depth`), a tool at its back raised to carry, its lift at the
  stop that holds the shanks highest, where its oil holds it
  (`ripper::carry` for a machine's own ripper, the LR636's on its component
  too; `carry_fold` for a catalog ripper's fold). FS's kinematics pose the
  scene before the build reads it (`pose.rs`), so the rams re-aim and every
  stop is of the built pose. Earth-sim takes a dozer as built and raises a
  loader's bucket to carry as it spawns. The LR636's mod draws its shanks
  on the ground: it ripped through a whole loading cycle. `ripper.rest`
  checks the tips' clearance as built.
- The doctor drives the machine as the app has it (tool boxes on the
  ground, the tool raised to carry): `rest.track_contact` says what the
  tracks carry of the weight roller by roller, `rest.jitter` names the
  joints that move at rest, and earth-sim's `scripts/doctor_soil.py` adds
  `soil.stand`, the machine left on other ground.
- A dozer's track wheels stand on 3 mm of give (`dozer.rs` `GIVE`, slide
  joints `<wheel>_give`): rigid, the contact solver chose how the weight
  split between the treads and, pivoting, put three quarters of it on the
  sprockets and idlers, and every dozer counter-rotated at 2 to 10 deg/s.
  On its springs each wheel carries its share, the friction follows the
  slip, and the turn is what the drive's power buys: earth-sim's doctor
  `turn.pivot` (18 to 36 deg/s), its raw `pivot_trace` the pull against
  its cap, the sideways friction's moment and the load on each tread.
- Look at it on the soil from the start and from the work area
  (`--at=-12,-15,0`): the start's deep duff hides what thin dirt over
  moraine shows.
