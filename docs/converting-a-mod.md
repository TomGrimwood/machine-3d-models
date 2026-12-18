# Converting an FS mod into a machine

One machine at a time, start to finish, before the next. A conversion that
goes well is under an hour and touches four things: the bundle, `packs.toml`,
one spec in `machines/`, and one roster line in earth-sim. If it is touching
anything else, stop and read "What an import may change".

## 1. The archive goes in the bundle first

The bundle (`asset-packs.zip`) carries every mod. Not a side folder.

```sh
mkdir -p stage/asset-packs/assets/fs_packs && cp <Mod>.zip stage/asset-packs/assets/fs_packs/
unzip -p asset-packs.zip asset-packs/URLS.txt > stage/asset-packs/URLS.txt   # add the mod's entry: file, url, size
(cd stage && zip -0 -r ../asset-packs.zip asset-packs)
sha256sum asset-packs.zip          # earth-sim's assets.json: bundle_sha256
```

A RAR is repacked as a ZIP of the same files (`unrar x` into an empty folder,
`zip -0 -j`); the build reads either, but a ZIP needs nothing installed. Give
it its table in `packs.toml`: title, author, link, size. `--packs <folder>` is only for trying a mod before this.

## 2. The maker's spec sheet, before any building

`machines new <archive> --bundle asset-packs.zip --name <stem> -o out/new`
writes the spec and says which published figures the class needs (weight,
drawbar pull or rimpull, speeds, gauge, track on ground or wheelbase, height,
blade or bucket width and capacity, lift, drop, tilt, dump angle, pivot or
turning circle). Get all of them from the maker's sheet in one sitting and
fill them in. A mod's masses are a game's (a 74 t dozer came as 18 t).

## 3. Look before you drive

Most of what went wrong on the first five dozers was visible in one picture
or one listing, hours before it was found by driving. Before any run:

- `machines inspect <mod>`: what the mod is made of, before anything is built.
- `machines doctor tree <stem>`: the bodies, joints and what each is taken
  for. Is every function the real machine has there (lift, tilt, angle,
  ripper)? Is anything the machine needs a separate store item of the mod
  (a blade, a ripper, a ROPS bundled by a store XML)?
- Its picture, which the build has already drawn: `icons/<name>.png` in the
  assets (`thumbs/<tool>.png` for a tool). Paint, glass, tracks or tyres, the
  arm out of its front, its own bucket on it the right way round.
- The render set (`cargo xtask machines --sheets <stem>` in earth-sim):
  `render_drawn`, `render_collision`, `render_com`. Open them.
  - The tool on the machine is this mod's own, the right way round, drawn once.
  - Every collision box sits inside the art it stands for; none runs down
    the chassis or below the hull.
  - The centre of mass is between the tracks or axles and low.
  - The machine rests on its treads or tyres, not on sprockets or the tool.

## The game's own reference, and `machines inspect`

`~/code/FS25-Community-LUADOC` (github.com/umbraprior/FS25-Community-LUADOC)
is the game's Lua, documented: for every XML key a mod may carry, its
`schema:register(type, key, "meaning", default)` line and the code that uses
it. It is GIANTS' code: read where it is checked out, never copied here.
What a key means is looked up there, not inferred from one mod.

`machines inspect <mod>` reads it for you (it finds the checkout at
`$FS25_LUADOC`, else `~/code/FS25-Community-LUADOC`):

```sh
machines inspect Mod.zip                      # a line a vehicle XML: its type, the items it BUNDLES,
                                              # each section as keys / keys our source never mentions
machines inspect Mod.zip --section crawlers   # those keys, a value of each, and what the game says it means
machines inspect Mod.zip --key disabledByAttacherJoints   # every meaning of one key, and where the mod sets it
```

Run it first. A store item that BUNDLES others (a dozer whose blade, ripper
and ROPS are separate items; a loader whose arm and bucket are) is on its
first screen. When the importer does not read something a mod states (a
crawler's width and link wheels, a moving tool's speeds, a motor's torque
curve), read it from the mod before writing a rule that guesses it.

### What a mod states that is the machine's, and what is the game's

Read from the mod, because the game draws or moves the machine by it: its
shapes and joints, a track's path and links (`trackArray`, the belt strip), a
tyre's radius and width, the gears' speeds, a moving tool's ranges.

Not the machine's, though the mod states them (checked on all fourteen mods,
27 Nov 2026): they are tuned so the game's own physics stands the machine up.

- **Mass** (`component#mass`): a D11 is 4 t, a D7 10 t.
- **Centre of mass** (`component#centerOfMass`): the D71's is 0.5 m under its
  origin, the D4, D7, D375A and D11 all state `0 0.3 0`, the EWR170E's is
  0.2 m off the ground. Ours is placed by the class rule from the published
  mass and is 0.8 to 1.6 m up.
- **Wheel springs and dampers** (`physics#spring`, in 10 kN/m, `#damper`,
  `#suspTravel`): every wheel sits 20 to 30 mm down on a spring damped at or
  over critical, a truck's leaf spring as stiff as a loader's tyre (850 kN/m
  a wheel; a real one is nearer 250). A crawler's are invisible wheels under
  a track.
- **Grip** (`physics#frictionScale`): a multiplier on the game's own table.

A published figure or a class rule that states what it sized for stands in
for these; `machines inspect` shows them so the choice is made knowingly.

## 4. Make it green, in this order of suspicion

`machines doctor <stem>` says what to do, one line a job. For each:

1. **The importer read the mod wrongly** (a default copied from another
   machine, bounds over the wrong nodes, a flag read backwards, a part drawn
   twice): fix the read, for every machine.
2. **The mod is off the real machine** (art oversize, a shank short, a
   function not animated): state the published figure in the spec, marked as
   a correction.
3. **A class rule sized something wrongly**: the rule states what it sized
   for (a hold at the edge, the published pull), and is fixed there.

Never by changing the simulator, and never by tuning until a run looks right.

## 5. Drive it, then offer it

The driven doctor (`cargo xtask machines <stem>`, MuJoCo alone), then one
short drive on the soil from a scratch assets folder (`--into`,
`EARTH_SIM_ASSETS`): stand, pivot, push or crowd, back out. Then the roster
line in earth-sim, its token as the spec's `picture` (the build draws
`icons/<picture>.png`, the icon earth-sim shows), the pin, and `cargo xtask
scripts` (its history says whether any stock machine moved).

## The cab

`machines doctor cab <name>` says what the mod has in its cab that the build
left out or standing still:

| Check | What it found | What to do |
|---|---|---|
| `cab.mirrors` | no mirror glass | The importer takes the mod's `<mirrors>`, and where it lists none finds the glasses itself, cut from any shape named a mirror that faces the seat. Nodes named otherwise go in the spec's `mirrors = ["node"]`. Never a rectangle laid over the art |
| `cab.levers` | levers or pedals nothing turns | The mod turns them by a script: read it as `pedals_on_load` in `shown.rs` does |
| `cab.parts` | i3ds only the mod's own script links in | Look at each element it names: what the machine is seen with is a graft in `shown.rs`, the mod's own screens and stickers are let be |
| `cab.paint` | `body_color` copied from the mod as it stands | The mod's colours are linear, ours sRGB; the fix gives the figure. Then hold it against the maker's photographs |

Then look: earth-sim's `scripts/sim.py cab-look --machine <chassis>` takes
five pictures from the seat into `out/cab-look/` (ahead, each side, the
controls let go and held), about 20 s.

## The lock: an import must not move another machine

Every build ends with one line: `models: 43 as locked`, or the models it
changed against `machines/models.lock`. A change made for the new machine
(to the importer, a class rule, the tool catalogue) that moves another
machine's MJCF is named there at once, with nothing driven. If it was meant,
build with `--relock` and commit the lock with the change; if not, it is a
regression: undo it. The doctor only reads what was built: it never fails a
build and never changes one.

## What an import may change

The bundle, `packs.toml`, the machine's spec, a tool's table, the roster
line. An importer fault found on the way is fixed in the importer, alone, and
every other machine's MJCF is compared before and after. A fault in
earth-sim's soil or rig that a new machine shows up (it sinks, it will not
pivot) is written down as its own job and the machine waits for it: it is
not fixed inside the import, where nobody is measuring the stock machines.

## Stop rules

- The same symptom after two fixes: stop fixing. Look at the pictures and
  the force and contact read-outs (`sim.state` `tool.parts`, `sim.tyres`,
  a report's `where.txt`) until the cause is a sentence.
- Three rounds on one machine without it green: stop and say what is in the
  way.
- One report a machine, when it is green or stopped: a table, not a stream.

## What bit us, and where it showed first

| Symptom | Cause | Where it was visible at once |
|---|---|---|
| Rests on its sprockets, jitters, creeps | the blade drawn twice, a box down the chassis | `render_collision` |
| Loader carries 1 m3, bucket looks wrong | another machine's bucket (an attacher flag read backwards) | `render_drawn`, the icon |
| Bucket buried on lowering, cannot crowd | the tool hung 90 deg out (a pack's frame not applied) | `render_drawn`, the icon |
| Tips on a 20 deg bank | hull mass placed halfway up the art | `render_com` |
| No blade, "lift range backwards" | blade, ripper and ROPS are separate store items | `doctor tree`, the mod's store XMLs |
| Dump stuck at 5 or 31 deg | a linkage driven past its toggle, stops from the mod's art | the arm sheet |
| 18 t for a 74 t machine | game masses | the first doctor line |
| Tiny shoes on a giant, belt cutting through the sprocket | the belt laid round guessed wheels, one machine's shoe worn by all | `render_drawn`. The mod bakes both: its belt's material carries the path (`trackArray`, a half-float texture of the loop's points; `motion_path.rs`), and its belt strip is the chain (one link cut from it, `parts::own_shoe`). Nothing about a track is stated or guessed now |
| Stalls on a small step | drive capped at its weight; the maker publishes 1.57x | the spec sheet |
| Blade slips under load | lift rams sized from another machine by weight | the sized hold at the edge |
| Sinks, rolls into its cut (earth-sim) | the soil laid the blade off its centre; plates bearing from their own rut | a sim fault: its own job |
| Pivots at 5 deg/s (earth-sim) | rigid track wheels; sideways grip too high | a red on the D71 for days: a red on a stock machine is a job, not a baseline |
| Mirror like a panel stuck in front of the machine | a rectangle placed by hand over a mirror the mod draws | `doctor cab`, `cab-look` |
| No travel pedals | a script of the mod's adds them, from an i3d with its shapes written as text | `doctor cab` |
| Orange too red and strong | the mod's linear colour copied as sRGB | `doctor cab` |
| Everything drawn twice, flickering where the copies cross | the mod's coarser level of detail (`lodDistance`) drawn over the fine one | the triangle count; the importer now takes the first level only |
| No windows from the seat | glass modelled from outside only | `cab-look`; the build now draws a one-sided pane's other side |
| A picture crooked in its monitor | the screen's corners fitted level, not to its own sides | `cab-look` |
