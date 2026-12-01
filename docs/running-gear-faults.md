# Running-gear faults fixed by hand, to 26 Nov 2026

The evidence the doctor's checks were written from. ES = earth-sim, M3M =
this repo, I2M = i3d-to-mjcf, Py = a note in the Python generators this
repo began from. Origin: a the importer
misread or ignored the mod, b a figure the mod does not state, c a generic
rule that did not fit, d a name the rig expected, e earth-sim read it wrong.

| # | Where | Machine | What was wrong | Origin |
|---|---|---|---|---|
| 1 | Py | D71 | roller spin coupling inverted: the treads scrubbed it to 40% of its speed | c |
| 2 | Py | D71 | 12 kN m roller drag from the excavator rule out-dragged the drive | c |
| 3 | Py | D71 | belt wrapped at the tread radius: the bottom run a shoe in the ground | c |
| 4 | Py | D71 | 2° frame oscillation taken from a Cat D6; speed and shoe from the sheet | b |
| 5 | Py | C-frame crawler | hull box at z 0 scraped; a 2 mm proud bogie see-sawed | c |
| 6 | Py | JD335P | radius typed 0.42 against a 0.468 mesh: the tread sank 5 cm | a |
| 7 | Py | JD334P | 0.42 against `physics radius` 0.46 (FS's is the loaded radius) | a |
| 8 | Py | JD335P | 12 kN m a roller against a 6.5 kN m drive: it crept | c |
| 9 | Py | JD334P | hub friction 2.0 and 20 kN m a hub blocked the skid turn | c |
| 10 | Py | EWR170E | 200 kN m on every machine (twice its weight); stopped at 2 g | c |
| 11 | Py | EWR170E | the drive tendon an open differential at a stand: walked 0.6 m | c |
| 12 | Py | EWR170E | brake damper at its limit buzzed; unlimited it threw the machine | c |
| 13 | Py | EWR170E | front pendulum axle given the class's ±8° | b |
| 14 | Py | EWR170E | the mod's rim `widthAndDiam` wrong | a |
| 15 | Py | R924 tracked | tread μ 1.1 hopped in a counter-rotation | c |
| 16 | Py | R924 tracked | CoM from the mesh box behind the bogie: rocked (`carrier_com_x`) | c |
| 17 | Py | R924 wheeled | twin colliders yawed the kingpin | c |
| 18 | Py | GD655 | tie rod and lean bar drawn on one wheel only | a |
| 19 | Py | GD655 | the mod's masses and speeds unused | b |
| 20 | Py | FH16 | front tyre not in the bundle; springs assumed | b |
| 21 | M3M 33a8920 | R924, ECR145 | track wheels at FS radius + a link: 7 cm high | a |
| 22 | M3M 927c2bd | R924, ECR145 | sprocket at a generic 2.5 rad/s, not 5 km/h | b |
| 23 | M3M 0b716f9 | R924 | synced idler and bogie kept full drag: the engine gone at 2 km/h | c |
| 24 | M3M cc73d85 | R924 wheeled | oscillating axle always at the front | c, d |
| 25 | M3M 21eb53f | R924 wheeled | rear axle welded; the mod's rotLimit 4° typed by hand | a |
| 26 | M3M 58c0b9e | every tyred | one tyre of four unloaded over a 20 cm bump on a rigid frame | c |
| 27 | M3M e8d9a79 | every tyred | per-class drive constants; a 7 cm knife-edge tread; μ 2; 20 kN m hub drag | c |
| 28 | M3M ee215a0 | L90, GD655, FH16, EWR, R924 | one work speed at full lever, not the gears | b |
| 29 | M3M 3844cfe | L90 | the made tyre faced inward | c |
| 30 | M3M 1b087d2, I2M f14bb21 | L90 | rims only, no radius: `dimensions` now read | a |
| 31 | M3M 1f1c052 | L90, any | no tyre mesh: a made tyre | a |
| 32 | ES 85b4c1a | EWR170E | the soil bore on the thin contact disk: twins sank | e |
| 33 | ES f8133db | FH16 | a tyre beside a heap stood on it in one step | e |
| 34 | ES 5b10d6d | FH16 | ground rising under a still tyre threw the truck | e |
| 35 | ES 9b0273f | FH16 | crept while dumping | e |
| 36 | ES 7a6b69c | wheeled excavator | +steer turned left | d, e |
| 37 | ES 9ca1ba3 | all | body speeds read at the CoM | e |
| 38 | ES 769d71b | JD335P | tracks not bound: no side frames | d, c |
| 39 | ES 6d7ea56 | crawlers | the soil had no shoe width | e |
| 40 | ES 46718c9 | JD335P | plate spring at the D71's: dug itself in | c |
| 41 | ES 24083cd | tyred | a tyre in the air told it bore a load | e |
| 42 | ES a48d0d7 | GD655 | tandem an open differential: a light wheel spun | c |
| 43 | ES de29574 | L90 | hubs took 1.4 MW; held to 137 kW from the mod's 184 hp | a |
| 44 | ES d9243ea | L90 | boom hull box in the ground at spawn | e |
| 45 | ES 845c530 | crawlers | explicit track pull swung grip to grip | e |
| 46 | ES f457b65 | every tyred | drive tendon open across axles | c |
| 47 | ES 8c6213a | tyred | pull peaked near 50% slip | e |
| 48 | ES 95522ba | tyred | park brake judged against the top gear; a saturated damper overshot | e |
| 49 | ES e847a97 | R924 wheeled | axle lock bound the front axle only | d |
| 50 | ES edb8f48 | R924 | crawler chassis box below the belly | e |
| 51 | ES 906e852 | tyred | round geoms bore by their faces; a tyre ran into a kerb | e |
| 52 | ES 8a4abba | D71 | track drive scaled once a frame: half the push at speed | e |
| 53 | 26 Nov | D71 | track frames pitched 2° against the chassis | c |
| 54 | 26 Nov | D71, R924, ECR145, JD335P | track losses ate the engine at top speed (the doctor's `drive.losses`) | c |
| 55 | M3M 0bd8e71 | D4, D7, D11, D375A | the mods' weights a game's (D7 10.2 t for 30.7, D11 4 t for 106.6): `mass.size` now sets a weight against its class's for its box | b |
| 56 | M3M d9a9c4e | D7, D375A | a blade on its lift alone drawn twice, its box down the chassis: the chassis rested on its blade and sprockets | c |
| 57 | M3M d9a9c4e | D4, D7, D11, D375A | the D71's gauge copied: now the crawler wheels' own | c |
| 58 | M3M 211c452 | D375A, D7 | the track hold scaled by weight alone crept on 15° (`ramp.park`): now by weight and sprocket radius | c |
| 59 | M3M 211c452 | D4, D7 | ram eyes at 4 ms rang against a blade on the ground (`rest.jitter` named `function.lift`) | c |
| 60 | M3M 7e4e3f3 | D7, D375A | the D71's bores on longer levers: blades lifted at a third of the speed | c |
| 61 | ES e4a4c3b | D375A | a leaning moldboard's box stood on the ground under its edge | e |
| 62 | ES 6c7fd1c | D71 and the new dozers | added mirrors hung ahead of the cab on nothing | e |
| 63 | open | D7, D375A | on the work area's thin dirt they walk off standing still (`soil.stand`) | e |
