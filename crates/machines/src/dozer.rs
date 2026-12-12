//! The dozer class: a hull on two track frames, rigid unless its spec
//! publishes a pivot, a C-frame lifting
//! a blade that angles and tilts, every function worked by its rams.

use std::collections::BTreeMap;
use std::f64::consts::PI;

use anyhow::{Context, Result};
use i3d_to_mjcf::i3d::NodeId;
use i3d_to_mjcf::math::Frame;
use i3d_to_mjcf::vehicle::Motion;
use glam::{DQuat, DVec3};
use serde::Deserialize;

use crate::belt;
use crate::el::El;
use crate::excavator::{Hinge, cab_levers, exhaust, joint_eq, levers, limited, masts, site, sweep, track_wheel, type_slug};
use crate::doctor::provenance::Requirement;
use crate::forge::{Forge, Inertial, mass_box, quat, v3};
use crate::mesh::Mesh;
use crate::motion_path::MotionPath;
use crate::ram::{self, Cylinder, Fit, Oil, Servo};

/// One ram, as the mod's `<movingPart>` rigs it.
#[derive(Clone, Debug)]
pub struct RamSpec {
    pub name: String,
    pub barrel: String,
    pub eye: String,
    pub rod: Option<String>,
    pub base: String,
    pub eye_body: String,
    /// Sees two freedoms at its eye, so a ball at its base.
    pub ball: bool,
    pub mass: f64,
    pub bore: Option<f64>,
    pub count: Option<u32>,
    /// The function it works: `lift`, `angle` or `tilt`. None follows.
    pub drives: Option<String>,
    /// Its base and eye, world, where they are not its nodes' (a ram the
    /// mod does not draw: [`published_tilt_ram`]; one of a pair drawn as
    /// one: [`mirrored_pair`]).
    pub pins: Option<(DVec3, DVec3)>,
    /// One of a pair drawn as one: the drawn pin line's y and the side of
    /// it, +1 or -1, whose faces are this ram's art.
    pub half: Option<(f64, f64)>,
    /// Whether it draws its nodes' art: not a pair's drive between them
    /// ([`centre_drives`]).
    pub drawn: bool,
}

/// What a dozer's mod does not state.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Spec {
    /// From `[published]`.
    #[serde(skip)]
    pub total_mass: f64,
    pub blade_mass: f64,
    pub cframe_mass: f64,
    pub frame_mass: f64,
    pub roller_mass: f64,
    pub track_roller_mass: f64,
    /// N m a side: a sixteenth of the weight on that side at the sprocket
    /// unless stated.
    #[serde(default)]
    pub track_drag: Option<f64>,
    /// N m s a side: a sixth of the drag at top speed unless stated.
    #[serde(default)]
    pub track_damping: Option<f64>,
    pub track_armature: f64,
    /// How far the edge rises over the ground line and drops under it, m,
    /// and the angle's and tilt's stops either way, rad: stated only to
    /// override. Unstated, each is the maker's figure, else the mod's tool's
    /// stops ([`reach`]), never another machine's: copied from the D71 as
    /// the scaffold's start, the D7's and D375A's blades lifted the D71's
    /// 1.09 m where their makers publish 1.21 and 1.69.
    #[serde(default)]
    pub max_lift: Option<f64>,
    #[serde(default)]
    pub max_drop: Option<f64>,
    #[serde(default)]
    pub max_tilt: Option<f64>,
    #[serde(default)]
    pub max_angle: Option<f64>,
    /// From `[published]`.
    #[serde(skip)]
    pub top_speed: f64,
    pub traction: f64,
    /// N, both tracks at the ground: `[published]` `rimpull`, the maker's
    /// drawbar pull, where it states one.
    #[serde(skip)]
    pub rimpull: Option<f64>,
    /// The tracks' speed servo, N m s: by default as stiff as holds the
    /// machine on a 15 degree slope to a centimetre a second ([`HOLD`]).
    #[serde(default)]
    pub track_kv: Option<f64>,
    pub relief: f64,
    /// From `[published]`.
    #[serde(skip)]
    pub pump: f64,
    pub retract: f64,
    pub bulk_modulus: f64,
    pub line_volume: f64,
    pub valve_delay: f64,
    pub back_pressure: f64,
    pub rate: f64,
    /// Half the gauge: the mod's crawler wheels' mean |y| unless stated.
    #[serde(default)]
    pub track_y: f64,
    #[serde(skip)]
    pub idler: [String; 2],
    #[serde(skip)]
    pub sprocket: [String; 2],
    /// The mod's crawler wheels' `<physics width>` unless stated.
    #[serde(default)]
    pub shoe_width: f64,
    /// A link's length, m: unless stated, sized from the machine's weight
    /// ([`pitch_for`]).
    #[serde(default)]
    pub shoe_pitch: f64,
    /// The belt's height, links and grousers, m: unless stated, what the
    /// mod's drawn track wheels leave between their art and the ground line
    /// ([`belt_height`]). The D71's 0.17 under the D11's drawn rollers stood
    /// their contacts 0.13 m past the art.
    #[serde(default)]
    pub shoe_thickness: f64,
    /// Radians each track frame pitches on its pivot, and the pivot's
    /// damping: only where the maker publishes a pivoting undercarriage.
    /// Without them the frames are rigid to the chassis, as on most dozers.
    pub frame_swing: Option<f64>,
    pub frame_damping: Option<f64>,
    pub frame_inner_y: f64,
    #[serde(skip)]
    pub rollers_left: Vec<String>,
    #[serde(skip)]
    pub rollers_right: Vec<String>,
    /// How many of each side's rollers run along the bottom; the rest carry
    /// the return run.
    #[serde(skip)]
    pub track_rollers: usize,
    pub carrier_radius: f64,
    /// Whether the track wheels are the mod's drawn ones it spins, grouped
    /// under one node (the D71's, the D11's), not its crawler wheels: by
    /// default wherever it so groups them. A mod's crawler wheels are its
    /// physics' and need not stand on its drawn track: the D11's stood 2.02
    /// to -1.90 m, its drawn idlers 2.32 to -2.19, and it came out 0.53 m
    /// short on the ground.
    #[serde(default)]
    pub rollers_spin: Option<bool>,
    /// The node whose faces split into the hull's and the track frames' by
    /// `frame_inner_y`, where the mod draws them as one; none splits nothing.
    #[serde(default)]
    pub undercarriage: Option<String>,
    /// The engine bay and cab the belly box is sized from: the mod's root
    /// component unless stated.
    #[serde(default)]
    pub main_body: Option<String>,
    #[serde(skip)]
    pub camera: String,
    #[serde(skip)]
    pub lift_node: String,
    #[serde(skip)]
    pub frame_node: String,
    #[serde(skip)]
    pub blade_node: String,
    #[serde(skip)]
    pub blade_mesh: String,
    /// The moldboard the cutting edge is measured off: the blade's innermost
    /// tool's node unless stated.
    #[serde(default)]
    pub moldboard: Option<String>,
    #[serde(default)]
    pub edge_skip: Vec<String>,
    /// Function → damping, friction, armature of its pin.
    pub pins: BTreeMap<String, [f64; 3]>,
    /// Ram → kg, and for a driven ram its bore (m) and cylinder count.
    pub ram_mass: BTreeMap<String, f64>,
    pub bore: BTreeMap<String, f64>,
    pub cylinders: BTreeMap<String, u32>,
    #[serde(skip)]
    pub ram: Vec<RamSpec>,
    /// Whether the mod's blade angles and tilts on tools of its own: a
    /// blade on its lift alone is welded to its C-frame.
    #[serde(skip)]
    pub angles: bool,
    #[serde(skip)]
    pub tilts: bool,
    /// `"published"`: the mod's blade rides its lift alone, but the maker
    /// publishes a tilt (`[published] blade_tilt`, with `blade_width`). A
    /// correction of the mod: the moldboard tilts on a hinge about the push
    /// arms' (forward) axis through its pin on them, as far as the
    /// published corner rise over the blade's width, by a ram over a push
    /// arm ([`published_tilt_ram`]).
    #[serde(default)]
    pub tilt: Option<String>,
    /// `"published"`: the mod's tracks stand off the maker's gauge (the D7's
    /// 2.35 m for 1.98, the D375A's 2.69 for 2.50). A correction of the mod:
    /// the tracks run at `[published] gauge`, the drawn undercarriage where
    /// the mod draws it; the doctor sets the mod's figure beside the built.
    #[serde(default)]
    pub gauge: Option<String>,
    /// The mod's gauge, m, where `gauge` corrects it.
    #[serde(skip)]
    pub mod_gauge: Option<f64>,
    /// The turn the blade is laid down by ([`lay_blade`]): the C-frame's
    /// and blade's bodies keep the mod's axes turned by it, and so do the
    /// blade's hinges.
    #[serde(skip)]
    pub lay: DQuat,
}

/// Fill in what the mod states: the three nested tools that lift, angle and
/// tilt the blade, the frame beside them, the rams, the rollers, the camera.
fn rig(f: &Forge, mut spec: Spec, lay: DQuat) -> Result<Spec> {
    spec.lay = lay;
    let v = &f.loaded.vehicle;
    let scene = &f.loaded.scene;
    // The blade's tools: the outermost lifts; nested under it, one turning
    // about the up axis angles the blade, one about the forward axis tilts
    // it. A rear tool (a ripper, a winch) is not the blade's.
    let rear = |t: &i3d_to_mjcf::vehicle::MovingTool| ["ripper", "winch"].iter().any(|w| t.node.to_lowercase().contains(w));
    let tools: Vec<(NodeId, usize)> = v
        .tools
        .iter()
        .filter(|t| !rear(t))
        .filter_map(|t| match t.motion {
            Some(Motion::Rotation { axis, .. }) => f.node(&t.node).ok().map(|n| (n, axis)),
            _ => None,
        })
        .collect();
    let &(lift, _) = tools.first().with_context(|| format!("{}: no blade tool (a rotating `<movingTool>`) to lift the blade", f.machine.name))?;
    let nested = |axis: usize| tools.iter().skip(1).find(|(n, a)| *a == axis && scene.is_under(*n, lift)).map(|t| t.0);
    let angle = nested(1);
    let tilt = nested(2);
    // The blade rides on its outermost turning tool, or on the lift alone.
    // On the lift alone the moldboard is drawn as the lift's frontmost child
    // (the C-frame's push arms are the lift's own art): drawn on the frame
    // too, the blade was drawn twice and its box ran back along the chassis,
    // pressing on it.
    let moldboard = (angle.is_none() && tilt.is_none())
        .then(|| {
            scene
                .node(lift)
                .children
                .iter()
                .copied()
                .filter(|&c| !f.collect(c, Frame::IDENTITY, false).is_empty())
                .max_by(|&a, &b| f.pos(a).x.total_cmp(&f.pos(b).x))
                .filter(|&c| f.pos(c).x > f.pos(lift).x)
        })
        .flatten();
    let corrected = published_tilt(f, &mut spec, tilt.is_some(), moldboard.is_some())?;
    let tilt = tilt.or(moldboard.filter(|_| corrected));
    spec.angles = angle.is_some();
    spec.tilts = tilt.is_some();
    let blade = angle.or(tilt).unwrap_or(lift);
    let mesh = tilt.or(angle).or(moldboard).unwrap_or(lift);
    // A tilt the mod lacks hinges its moldboard off the lift's own art.
    let frame = if blade == lift || corrected {
        lift
    } else {
        scene.node(lift).children.iter().copied().find(|&c| !scene.is_under(blade, c)).unwrap_or(lift)
    };
    spec.lift_node = scene.path_of(lift);
    spec.blade_node = scene.path_of(blade);
    spec.blade_mesh = scene.path_of(mesh);
    spec.frame_node = scene.path_of(frame);
    spec.camera = v.inside_camera.clone().context("a cab camera")?;

    let body_of = |n: NodeId| {
        if blade != lift && scene.is_under(n, blade) {
            "blade"
        } else if scene.is_under(n, lift) {
            "c_frame"
        } else {
            "chassis_tilt"
        }
    };
    let mut rams = Vec::new();
    for part in &v.parts {
        let Some(eye) = &part.reference_point else { continue };
        let (Ok(barrel), Ok(eye_node)) = (f.node(&part.node), f.node(eye)) else { continue };
        let (base, eye_body) = (body_of(barrel), body_of(eye_node));
        if eye_body == "chassis_tilt" || base == eye_body {
            continue;
        }
        let y = f.pos(barrel).y;
        let (name, drives) = match (eye_body, part.rods.is_empty()) {
            ("c_frame", _) => ("lift", Some("lift")),
            _ if base == "chassis_tilt" => ("lift", Some("lift")),
            (_, true) => ("top", None),
            _ if spec.angles && y > SIDE_Y => ("angle_l", Some("angle")),
            _ if spec.angles && y < -SIDE_Y => ("angle_r", None),
            _ if spec.tilts && !corrected => ("tilt", Some("tilt")),
            _ => ("top", None),
        };
        rams.push(RamSpec {
            name: name.to_owned(),
            barrel: part.node.clone(),
            eye: eye.clone(),
            rod: part.rods.first().map(|r| r.node.clone()),
            base: base.to_owned(),
            eye_body: eye_body.to_owned(),
            // A drawn ram to a moldboard tilted by the correction follows it
            // sideways too.
            ball: part.limited_axis.is_none() || (corrected && eye_body == "blade"),
            mass: *spec.ram_mass.get(name).with_context(|| format!("the mass of ram `{name}`"))?,
            bore: spec.bore.get(name).copied(),
            count: spec.cylinders.get(name).copied(),
            drives: drives.map(str::to_owned),
            pins: None,
            half: None,
            drawn: true,
        });
    }
    let rams = split_pairs(f, &spec, rams, corrected)?;
    let mut rams = centre_drives(f, &spec, rams)?;
    let rank = |n: &str| ["lift", "angle_l", "angle_r", "tilt", "top"].iter().position(|x| *x == n);
    rams.sort_by_key(|r| rank(&r.name));
    // A function's second ram (a mod that draws both lift rams as its own
    // parts) follows the first, which stands for both by its cylinder
    // count; each ram has its own name.
    let mut seen: BTreeMap<String, usize> = BTreeMap::new();
    for r in &mut rams {
        let n = seen.entry(r.name.clone()).or_insert(0);
        *n += 1;
        if *n > 1 {
            r.name = format!("{}_{n}", r.name);
            r.drives = None;
        }
    }
    spec.ram = rams;

    // Everything FS spins hangs off one node. Each side's frontmost is its
    // idler, its rearmost its sprocket; of the rest, those on the lowest line
    // run under the belt and those above carry its return.
    // The rollers: a node holding what FS spins, where the mod groups its
    // rollers so (their art hangs there); else the crawler wheels FS rolls
    // the tracks on; each by its index path.
    let spinning: std::collections::HashSet<NodeId> = v.speed_rotating.iter().filter_map(|n| f.node(n).ok()).collect();
    // The nodes grouping them: one for both tracks (the D71's) or one a
    // track (the D11's), each mostly what spins.
    let mut groups: Vec<NodeId> = spinning.iter().filter_map(|&n| scene.node(n).parent).collect();
    groups.sort_by_key(|n| n.0);
    groups.dedup();
    groups.retain(|h| {
        let kids = &scene.node(*h).children;
        kids.len() >= 6 && 2 * kids.iter().filter(|c| spinning.contains(c)).count() >= kids.len()
    });
    if spec.rollers_spin == Some(false) {
        groups.clear();
    }
    anyhow::ensure!(!groups.is_empty() || spec.rollers_spin != Some(true), "{}: `[dozer] rollers_spin = true`, but the mod groups no spinning rollers under one node", f.machine.name);
    let mut sides: [Vec<(String, DVec3)>; 2] = [Vec::new(), Vec::new()];
    let mut put = |id: NodeId| {
        let p = f.pos(id);
        sides[usize::from(p.y < 0.0)].push((scene.path_of(id), p));
    };
    if !groups.is_empty() {
        // What spins, and what stands in line with it (a roller the mod
        // forgot to spin, the D71's seventh): a group's frames and track
        // nodes (the D11's) are no wheels.
        for &h in &groups {
            let kids = &scene.node(h).children;
            let spun: Vec<DVec3> = kids.iter().filter(|c| spinning.contains(c)).map(|&c| f.pos(c)).collect();
            let in_line = |p: DVec3| spun.iter().any(|s| (s.z - p.z).abs() < 0.02 && s.y.signum() == p.y.signum() && (s.y - p.y).abs() < 0.05);
            for &c in kids.iter().filter(|&&c| spinning.contains(&c) || in_line(f.pos(c))) {
                put(c);
            }
        }
    } else {
        for w in v.wheels.iter().filter(|w| w.physics.tire_type.as_deref() == Some("crawler") || w.physics.crawler.is_some()) {
            if let Ok(id) = f.node(&w.repr) {
                put(id);
            }
        }
    }
    // The chain is the mod's own: its belt strip gives a link's length and
    // height. Where it draws none, a chain sized to the machine.
    let strip = own_shoe(f).map(|(_, size)| size);
    if spec.shoe_pitch <= 0.0 {
        spec.shoe_pitch = match (strip, mod_motion(f, true)) {
            // The game lays the strip's whole length once round the mod's
            // path: its links, stretched to fit.
            (Some(s), Some((motion, _))) => motion.length() / (motion.scroll / s[0]).round().max(1.0),
            (Some(s), None) => s[0],
            (None, _) => pitch_for(spec.total_mass),
        };
    }
    if spec.shoe_thickness <= 0.0 {
        if let Some(s) = strip {
            spec.shoe_thickness = s[2];
        }
    }
    if spec.track_y <= 0.0 {
        let ys: Vec<f64> = sides.iter().flatten().map(|w| w.1.y.abs()).collect();
        anyhow::ensure!(!ys.is_empty(), "no crawler wheels to take the gauge from");
        spec.track_y = ys.iter().sum::<f64>() / ys.len() as f64;
    }
    match spec.gauge.as_deref() {
        None => {}
        Some("published") => {
            let gauge = f.machine.published.figures.get("gauge").copied().with_context(|| format!("{}: `[dozer] gauge = \"published\"` wants `[published] gauge`", f.machine.name))?;
            spec.mod_gauge = Some(2.0 * spec.track_y);
            spec.track_y = gauge / 2.0;
        }
        Some(other) => anyhow::bail!("{}: `[dozer] gauge = \"{other}\"`: the one correction is \"published\"", f.machine.name),
    }
    for (k, side) in sides.iter_mut().enumerate() {
        side.sort_by(|a, b| b.1.x.total_cmp(&a.1.x));
        anyhow::ensure!(side.len() >= 3, "a track has an idler, a sprocket and rollers");
        spec.idler[k] = side.remove(0).0;
        spec.sprocket[k] = side.pop().context("checked")?.0;
        let low = side.iter().map(|w| w.1.z).fold(f64::INFINITY, f64::min);
        let (bottom, top): (Vec<_>, Vec<_>) = side.iter().cloned().partition(|w| w.1.z < low + ROLLER_LINE);
        spec.track_rollers = bottom.len();
        let row: Vec<String> = bottom.into_iter().chain(top).map(|w| w.0).collect();
        if k == 0 {
            spec.rollers_left = row;
        } else {
            spec.rollers_right = row;
        }
    }
    if spec.shoe_thickness <= 0.0 {
        // Measured under the drawn track wheels where the mod draws them;
        // else a chain's usual build: the D4's stands 0.88 of its pitch, the
        // D71's 0.83, the D11's 0.94.
        spec.shoe_thickness = if groups.is_empty() { 0.85 * spec.shoe_pitch } else { belt_height(f, &spec)? };
    }
    // A tilt with no ram driving it: the spec's correction, or a mod that
    // tilts its blade on a tool but draws its cylinder as a part that only
    // turns to its eye (the D4's `bladeTubesRot`, no rod), whose hinge
    // stood with no actuator.
    if spec.tilts && !spec.ram.iter().any(|r| r.drives.as_deref() == Some("tilt")) {
        let ram = published_tilt_ram(f, &spec)?;
        spec.ram.push(ram);
    }
    Ok(spec)
}

/// The belt's height under the drawn track wheels the belt runs under, m:
/// the mean of how high each one's art stops over the ground line, each
/// wheel standing on the ground at its centre's height.
/// A side's track as its mod makes it: its own link with its size (length,
/// width, height, m), the links' ends round its baked path (their grousers
/// on the ground) and the link length that fits the loop.
pub(crate) struct ModTrack {
    pub shoe: Mesh,
    pub size: [f64; 3],
    pub ring: Vec<belt::Point>,
    pub pitch: f64,
}

/// The mod's own track on a side, where it bakes a path and draws a belt
/// strip, or draws the belt pad by pad ([`crate::pads`]): any tracked class
/// wears it in place of a belt laid round wheels.
pub(crate) fn mod_track(f: &Forge, left: bool) -> Option<ModTrack> {
    if f.loaded.vehicle.crawlers.is_empty() {
        return crate::pads::track(f, left);
    }
    let (shoe, size) = own_shoe(f)?;
    let (motion, place) = mod_motion(f, left)?;
    let points: Vec<belt::Point> = motion
        .points
        .iter()
        .map(|p| {
            let w = place.transform_point3(i3d_to_mjcf::math::z_up(*p));
            (w.x, w.z)
        })
        .collect();
    let low = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    // The game lays the strip's whole length once round the path.
    let links = (motion.scroll / size[0]).round().max(1.0);
    let (ring, pitch) = belt::round_path(&points, low - size[2] / 2.0, motion.length() / links);
    Some(ModTrack { shoe, size, ring, pitch })
}

/// What the shoes wear: the palette's dark track. Where the spec asks
/// (`belt_painted`) and the mod paints its belt (a Cat's is its body's
/// yellow), the mod's own links wear that paint, lightly chipped and bare on
/// the grousers' tips.
pub(crate) fn belt_paint(f: &mut Forge) -> Result<String> {
    let dark = || Ok("exc_tracks".to_owned());
    if !f.machine.belt_painted {
        return dark();
    }
    let link = f.loaded.vehicle.crawlers.iter().find(|c| c.left).map(|c| c.link.clone());
    let Some(link) = link.and_then(|l| f.node(&l).or_else(|_| f.named(&l)).ok()).filter(|_| own_shoe(f).is_some()) else {
        return dark();
    };
    let painted = f.most_paint(link).filter(|c| c.iter().copied().fold(0.0, f64::max) - c.iter().copied().fold(1.0, f64::min) > 0.25);
    let Some(paint) = painted else {
        return dark();
    };
    f.note("tracks", "paint", format!("{:.2} {:.2} {:.2}, worn", paint[0], paint[1], paint[2]), "what most of the mod's own belt is painted");
    f.paint.worn_track(paint)
}

/// The mod's own shoe written beside the machine's meshes: its file.
///
/// # Errors
/// The mesh cannot be written.
pub(crate) fn save_shoe(f: &Forge, shoe: &Mesh) -> Result<String> {
    let file = format!("track/shoe_{}.msh", f.machine.name);
    for tree in ["downscaled", "full_detail"] {
        shoe.save(&f.out.join(tree).join(&file))?;
    }
    Ok(file)
}

/// A side's motion path as the mod bakes it, and the placement of the belt
/// shape whose frame it is in.
fn mod_motion(f: &Forge, left: bool) -> Option<(MotionPath, glam::DAffine3)> {
    let v = &f.loaded.vehicle;
    let crawler = v.crawlers.iter().find(|c| c.left == left)?;
    let motion = crate::motion_path::read(&v.mod_root, crawler.file.as_deref()?)?;
    let link = f.node(&crawler.link).or_else(|_| f.named(&crawler.link)).ok()?;
    Some((motion, f.world[f.first_shape(link)?.index()]))
}

/// The mod's own shoe and its size (length, width, height, m): a link cut
/// from the belt strip its left `<crawler>` links in.
fn own_shoe(f: &Forge) -> Option<(Mesh, [f64; 3])> {
    let crawler = f.loaded.vehicle.crawlers.iter().find(|c| c.left)?;
    let link = f.node(&crawler.link).or_else(|_| f.named(&crawler.link)).ok()?;
    let (points, faces) = f.mesh_shown_or_not(link);
    crate::parts::own_shoe(&points, &faces)
}

/// A track link's length for a crawler of `mass` kg, m: the makers size the
/// chain to the machine, and from a 13 t D4 (171 mm) through the D71 (203),
/// the D7 (216) and the D375A (280) to a 107 t D11 (318) their pitches lie
/// within 3 % of 73 mm times the tonnes to the power 0.32.
#[must_use]
pub fn pitch_for(mass: f64) -> f64 {
    0.073 * (mass / 1000.0).powf(0.32)
}

fn belt_height(f: &Forge, spec: &Spec) -> Result<f64> {
    let mut gaps = Vec::new();
    for k in 0..2 {
        let rollers = if k == 0 { &spec.rollers_left } else { &spec.rollers_right };
        // Not the sprocket: its teeth reach into the belt.
        for name in std::iter::once(&spec.idler[k]).chain(rollers.iter().take(spec.track_rollers)) {
            let low = f.points(f.named(name)?, &[]).iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
            if low.is_finite() {
                gaps.push(low);
            }
        }
    }
    anyhow::ensure!(!gaps.is_empty(), "{}: its drawn track wheels draw nothing to take the belt's height under: state `[dozer] shoe_thickness`", f.machine.name);
    let height = gaps.iter().sum::<f64>() / gaps.len() as f64;
    anyhow::ensure!(height > 0.03, "{}: its drawn track wheels reach {height:.3} m over the ground line: no belt under them; state `[dozer] shoe_thickness`", f.machine.name);
    Ok(height)
}

/// Whether the blade's tilt is the spec's correction of the mod (`[dozer]
/// tilt = "published"`): its stops then from the published corner rise.
fn published_tilt(f: &Forge, spec: &mut Spec, tool: bool, on_lift: bool) -> Result<bool> {
    let name = f.machine.name.clone();
    match spec.tilt.as_deref() {
        None => return Ok(false),
        Some("published") => {}
        Some(other) => anyhow::bail!("{name}: `[dozer] tilt = \"{other}\"`: the one correction is \"published\""),
    }
    anyhow::ensure!(!tool, "{name}: `[dozer] tilt = \"published\"` on a mod whose blade tilts on a tool of its own: take the line out");
    anyhow::ensure!(on_lift, "{name}: `[dozer] tilt = \"published\"` hinges a moldboard on the lift alone; this mod's blade rides other tools");
    let figure = |k: &str| f.machine.published.figures.get(k).copied().with_context(|| format!("{name}: `[dozer] tilt = \"published\"` wants `[published] {k}`"));
    let (rise, width) = (figure("blade_tilt")?, figure("blade_width")?);
    anyhow::ensure!(rise > 0.0 && rise < width, "{name}: `[published] blade_tilt` {rise} m over a {width} m blade");
    spec.max_tilt = Some((rise / width).asin());
    Ok(true)
}

/// The tilt's correction written down: its stops and its ram.
fn note_published_tilt(f: &mut Forge, spec: &Spec) {
    let figure = |k: &str| f.machine.published.figures.get(k).copied().unwrap_or_default();
    let (rise, width) = (figure("blade_tilt"), figure("blade_width"));
    f.note(
        "dozer",
        "blade_tilt",
        format!("±{:.2}° on `blade_tilt`, a correction of the mod (its blade rides its lift alone)", spec.max_tilt.unwrap_or_default().to_degrees()),
        format!("[dozer] tilt = \"published\": [published] blade_tilt {rise} m over blade_width {width} m"),
    );
    let drawn = spec.ram.iter().find(|r| r.drives.as_deref() == Some("tilt") && r.half.is_some());
    match drawn.and_then(|r| Some((r, r.pins?))) {
        Some((r, (base, _))) => f.note(
            "dozer",
            "ram.tilt",
            format!(
                "the left of `{}` (y {:.2} m), its right `ram.{}` following",
                r.barrel,
                base.y,
                spec.ram.iter().find(|o| o.barrel == r.barrel && o.name != r.name).map_or("?", |o| o.name.as_str())
            ),
            "[dozer] tilt = \"published\": the mod draws the pair over its push arms on one node, which a tilt strokes each its own way",
        ),
        None => f.note("dozer", "ram.tilt", format!("over the left push arm (y {:.2} m), drawing nothing", spec.track_y), "[dozer] tilt = \"published\": the mod draws no tilt ram"),
    }
}

/// Each drawn ram to a blade that tilts or angles that is a mirrored pair
/// drawn as one ([`mirrored_pair`]), as its two rams: each on its own side's
/// pins, drawing its own side's faces. Where the tilt is the spec's
/// correction the left of a pair from the C-frame is the tilt ram, its rod
/// driven, as a dozer's tilt cylinder stands over its left push arm; the
/// right follows. A driven pair's drive is set between them
/// ([`centre_drives`]).
fn split_pairs(f: &Forge, spec: &Spec, rams: Vec<RamSpec>, corrected: bool) -> Result<Vec<RamSpec>> {
    let mut out = Vec::new();
    let mut tilt_taken = !corrected;
    for ram in rams {
        let turns = spec.tilts || spec.angles;
        let pair = if turns && ram.eye_body == "blade" { mirrored_pair(f, &ram)? } else { None };
        let Some(sides) = pair else {
            out.push(ram);
            continue;
        };
        let (base, eye) = (f.pos(f.node(&ram.barrel)?), f.pos(f.node(&ram.eye)?));
        for dy in sides {
            let shift = DVec3::Y * dy;
            let mut half = RamSpec { pins: Some((base + shift, eye + shift)), half: Some((base.y, dy.signum())), ..ram.clone() };
            if !tilt_taken && dy > 0.0 && ram.base == "c_frame" {
                tilt_taken = true;
                half.name = "tilt".to_owned();
                half.drives = Some("tilt".to_owned());
                half.mass = *spec.ram_mass.get("tilt").context("the mass of ram `tilt`")?;
                half.bore = spec.bore.get("tilt").copied();
                half.count = spec.cylinders.get("tilt").copied();
            }
            out.push(half);
        }
    }
    Ok(out)
}

/// A driven ram to a blade that tilts or angles, with its mirror twin (both
/// drawn, or a pair drawn as one split by [`split_pairs`]): the function is
/// driven by a ram between them, on the mean of their pins and drawing
/// nothing, and both drawn rams follow, the pair's mass shared by the
/// three. The two cylinders work in parallel on one oil supply, so their
/// pushes are equal and turn the blade on its tilt hinge none; driven on
/// one side alone, at both cylinders' force, the D11's lift ram pushed its
/// side of the blade up, and lifting the blade tilted it to its stop, where
/// its tilt ram could not bring it back. A tilt or angle ram is one side's
/// by design and is left as it is.
fn centre_drives(f: &Forge, spec: &Spec, mut rams: Vec<RamSpec>) -> Result<Vec<RamSpec>> {
    if !(spec.tilts || spec.angles) {
        return Ok(rams);
    }
    let pins = |r: &RamSpec| -> Result<(DVec3, DVec3)> {
        match r.pins {
            Some(p) => Ok(p),
            None => Ok((f.pos(f.node(&r.barrel)?), f.pos(f.node(&r.eye)?))),
        }
    };
    let mirror = |a: DVec3, b: DVec3| (a - DVec3::new(b.x, -b.y, b.z)).length() < MIRROR * a.y.abs().max(b.y.abs()).max(1.0);
    let mut k = 0;
    while k < rams.len() {
        let r = &rams[k];
        let Some(function) = r.drives.clone().filter(|d| d != "tilt" && d != "angle" && r.eye_body == "blade") else {
            k += 1;
            continue;
        };
        let (base, eye) = pins(r)?;
        let mut twin = None;
        for (j, o) in rams.iter().enumerate() {
            if j == k || o.name != r.name || o.eye_body != r.eye_body || o.base != r.base {
                continue;
            }
            let (b, e) = pins(o)?;
            if base.y.abs() > SIDE_Y && mirror(base, b) && mirror(eye, e) {
                twin = Some((j, b, e));
                break;
            }
        }
        let Some((j, b, e)) = twin else {
            k += 1;
            continue;
        };
        let share = (r.mass + rams[j].mass) / 3.0;
        let drive = RamSpec {
            barrel: r.eye.clone(),
            rod: None,
            ball: true,
            mass: share,
            drives: Some(function),
            pins: Some(((base + b) / 2.0, (eye + e) / 2.0)),
            half: None,
            drawn: false,
            ..r.clone()
        };
        for i in [k, j] {
            rams[i].drives = None;
            rams[i].mass = share;
        }
        rams.insert(k, drive);
        k += 2;
    }
    Ok(rams)
}

/// How far a ram's pin may stand from its twin's mirrored across the centre
/// line, as a share of its distance off it (at least a metre's).
const MIRROR: f64 = 0.1;

/// How far each of the two cylinders a drawn ram's art draws as a mirrored
/// pair about its pin line stands off it, m, left (+y) then right, where it
/// is such a pair: its pin line on the centre line, its art in two halves
/// either side of it, each further from it than it is wide, mirroring each
/// other. FS turns the node to its one eye and moves the pair as one, which
/// holds while the blade only lifts or pitches; tilted or angled, each side
/// strokes its own way (the D375A's and D7's `bladeTubesLow`, their pitch
/// cylinders over both push arms on one centre-line node: drawn as one ram,
/// they swung off the tilted blade's brackets).
fn mirrored_pair(f: &Forge, ram: &RamSpec) -> Result<Option<[f64; 2]>> {
    let barrel = f.node(&ram.barrel)?;
    let (base, eye) = (f.pos(barrel), f.pos(f.node(&ram.eye)?));
    if base.y.abs() > SIDE_Y || (eye.y - base.y).abs() > SIDE_Y {
        return Ok(None);
    }
    let points = f.points(barrel, &[]);
    // A side's art across the line, m: its nearest and furthest.
    let side = |sign: f64| {
        points
            .iter()
            .map(|p| (p.y - base.y) * sign)
            .filter(|y| *y > 0.0)
            .fold(None, |span: Option<(f64, f64)>, y| Some(span.map_or((y, y), |(a, b)| (a.min(y), b.max(y)))))
    };
    let (Some(left), Some(right)) = (side(1.0), side(-1.0)) else { return Ok(None) };
    let clear = |(near, far): (f64, f64)| near > far - near;
    let (l, r) = ((left.0 + left.1) / 2.0, (right.0 + right.1) / 2.0);
    if !clear(left) || !clear(right) || (l - r).abs() > 0.1 * l.max(r) {
        return Ok(None);
    }
    Ok(Some([l, -r]))
}

/// The tilt ram a mod that tilts nothing does not draw: alongside the drawn
/// member between the C-frame and the moldboard that would stroke most for
/// the tilt (the D7's and D375A's draw theirs on the centre line, where a
/// tilt hardly strokes them), moved out over the left push arm (the track's
/// line), as a dozer's tilt cylinder stands. It has no art of its own.
fn published_tilt_ram(f: &Forge, spec: &Spec) -> Result<RamSpec> {
    let flat = DVec3::new(1.0, 0.0, 1.0);
    let out = DVec3::Y * spec.track_y;
    let mut best: Option<(f64, RamSpec)> = None;
    for drawn in spec.ram.iter().filter(|r| r.base == "c_frame" && r.eye_body == "blade") {
        let (base, eye) = (f.pos(f.node(&drawn.barrel)?), f.pos(f.node(&drawn.eye)?));
        let ram = RamSpec {
            name: "tilt".to_owned(),
            // Its art: the drawn eye's reference node, which draws nothing.
            barrel: drawn.eye.clone(),
            eye: drawn.eye.clone(),
            rod: None,
            base: drawn.base.clone(),
            eye_body: drawn.eye_body.clone(),
            ball: true,
            mass: *spec.ram_mass.get("tilt").context("the mass of ram `tilt`")?,
            bore: spec.bore.get("tilt").copied(),
            count: spec.cylinders.get("tilt").copied(),
            drives: Some("tilt".to_owned()),
            pins: Some((base * flat + out, eye * flat + out)),
            half: None,
            drawn: true,
        };
        let h = 1e-4;
        let stroke = (ram_length(f, spec, &ram, [0.0, 0.0, h])? - ram_length(f, spec, &ram, [0.0, 0.0, -h])?).abs() / (2.0 * h);
        if best.as_ref().is_none_or(|b| stroke > b.0) {
            best = Some((stroke, ram));
        }
    }
    let (stroke, ram) = best.with_context(|| format!("{}: no drawn member between the C-frame and the moldboard to set a tilt ram by", f.machine.name))?;
    anyhow::ensure!(stroke > 0.05, "{}: the tilt ram set by the drawn members strokes {stroke:.3} m a radian", f.machine.name);
    Ok(ram)
}

/// Every dozer is built with its blade just over the ground line
/// ([`EDGE_CLEARANCE`]), as the D71's and D4's mods draw theirs: a mod that
/// draws its blade raised (the D7's 0.31 m up) is posed down first.
/// Everything the lift carries turns about its pin, and each ram from the
/// chassis to it turns and stretches to its moved eye as FS's `<movingPart>`
/// would, so the rams' rest lengths and the lift's stops are of the laid pose
/// and nothing jumps at the first step. Returns the turn and the edge as
/// drawn, turned with it: the C-frame's and blade's bodies keep the mod's
/// axes turned by it, so what is measured in them (the edge's lean, the
/// soil's plates off the moldboard, the boxes) is as drawn.
fn lay_blade(f: &mut Forge, spec: &Spec) -> Result<(DQuat, Edge)> {
    let edge = measure_edge(f, spec)?;
    let lift = f.node(&spec.lift_node)?;
    let pivot = f.pos(lift);
    // The lift's turn (+ lowers) that brings the lowest corner of the
    // blade's box to the clearance, the first to reach it as it lowers.
    // Earth-sim stands a blade on rigid ground on that box, in the drawn
    // axes its body keeps: laid by its edge's middle, the D375A bore 40 % of
    // its weight on the box (its corners stand lower), and laid by its drawn
    // points the D7 a quarter on the box's front corner.
    let lower = |p: DVec3| {
        let (dx, dz) = (p.x - pivot.x, p.z - pivot.z);
        dz.atan2(dx) - ((EDGE_CLEARANCE - pivot.z) / dx.hypot(dz)).clamp(-1.0, 1.0).asin()
    };
    let board = f.node(&spec.blade_mesh)?;
    let (lo, hi) = f.points(board, &[]).into_iter().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, b), p| (a.min(p), b.max(p)));
    let corners = (0..8).map(|k| DVec3::new(if k & 1 == 0 { lo.x } else { hi.x }, 0.0, if k & 2 == 0 { lo.z } else { hi.z }));
    let angle = corners.filter(|p| p.x > pivot.x).map(lower).reduce(f64::min).unwrap_or_else(|| lower(DVec3::new(edge.x, 0.0, edge.z)));
    if angle.abs() < 1e-4 {
        return Ok((DQuat::IDENTITY, edge));
    }
    let mut eyes = Vec::new();
    let mut turned = std::collections::HashSet::new();
    // Each drawn barrel once: a pair drawn as one is two rams on one node.
    for r in spec.ram.iter().filter(|r| r.base == "chassis_tilt" && r.drawn && turned.insert(r.barrel.clone())) {
        let (barrel, eye) = (f.node(&r.barrel)?, f.node(&r.eye)?);
        eyes.push((barrel, r.rod.as_deref().map(|n| f.node(n)).transpose()?, f.pos(eye) - f.pos(barrel), eye));
    }
    let lay = DQuat::from_axis_angle(DVec3::Y, angle);
    turn_subtree(f, lift, pivot, lay, DVec3::ZERO);
    for (barrel, rod, was, eye) in eyes {
        let at = f.pos(barrel);
        let now = f.pos(eye) - at;
        turn_subtree(f, barrel, at, DQuat::from_rotation_arc(was.normalize(), now.normalize()), DVec3::ZERO);
        if let Some(rod) = rod {
            turn_subtree(f, rod, at, DQuat::IDENTITY, now.normalize() * (now.length() - was.length()));
        }
    }
    f.note("dozer", "function.lift", format!("built {:+.2}° down, its blade {EDGE_CLEARANCE} m over the ground line (its edge {:+.3} m drawn)", angle.to_degrees(), edge.z), "every dozer starts with its blade on the ground, as the D71's mod draws it");
    let at = pivot + lay * (DVec3::new(edge.x, 0.0, edge.z) - pivot);
    Ok((lay, Edge { x: at.x, z: at.z, ..edge }))
}

/// How far over the ground line a dozer is built with its blade, m: the
/// D71's mod draws it 0.010 m up, the D4's 0.019; on the line, the treads
/// settled onto the ground and the blade bore 12 % of the D71's weight (the
/// driven doctor's `rest.track_contact`).
const EDGE_CLEARANCE: f64 = 0.015;

/// Turn `root` and all under it about `pivot` by `rot`, then move it by
/// `shift`: its nodes' frames and its art.
fn turn_subtree(f: &mut Forge, root: NodeId, pivot: DVec3, rot: DQuat, shift: DVec3) {
    let scene = &f.loaded.scene;
    let moved: std::collections::HashSet<NodeId> = (0..scene.nodes.len()).map(|i| NodeId(i as u32)).filter(|&n| n == root || scene.is_under(n, root)).collect();
    let place = |p: DVec3| pivot + rot * (p - pivot) + shift;
    let whole = glam::DAffine3::from_translation(shift + pivot) * glam::DAffine3::from_quat(rot) * glam::DAffine3::from_translation(-pivot);
    for &n in &moved {
        let fr = &mut f.frames[n.index()];
        (fr.pos, fr.rot) = (place(fr.pos), (rot * fr.rot).normalize());
        f.world[n.index()] = whole * f.world[n.index()];
    }
    for piece in f.pieces.iter_mut().filter(|p| moved.contains(&p.home)) {
        for v in &mut piece.positions {
            *v = place(*v);
        }
    }
}

/// A ram further off the centre line than this works one side, m.
const SIDE_Y: f64 = 0.1;
/// Rollers within this of the lowest run under the belt, m.
const ROLLER_LINE: f64 = 0.1;

/// The cutting edge, off the moldboard.
#[derive(Clone, Copy)]
struct Edge {
    x: f64,
    z: f64,
    half: f64,
    lean: f64,
}

/// A ram's solved motion.
#[derive(Clone, Copy, Default)]
struct Solved {
    stroke: (f64, f64),
    speed: f64,
    /// Rod speed in at full flow: the pump over its rod side.
    retract: f64,
    stiffness: f64,
}

/// Limits of the three blade functions: lift, angle, tilt.
#[derive(Clone, Copy)]
struct Limits {
    lift: [f64; 2],
    angle: [f64; 2],
    tilt: [f64; 2],
}

fn pin_hinge(spec: &Spec, joint: &str, function: &str, axis: DVec3, range: [f64; 2]) -> Result<El> {
    let [damping, friction, armature] = *spec.pins.get(function).context("a pin's drag")?;
    Ok(limited(
        crate::excavator::hinge_joint(joint, axis, Hinge(damping, armature, Some(friction))),
        range[0],
        range[1],
    ))
}

fn turn(p: DVec3, centre: DVec3, axis: DVec3, angle: f64) -> DVec3 {
    centre + DQuat::from_axis_angle(axis, angle) * (p - centre)
}

/// Build a dozer.
///
/// # Errors
/// The spec names a node the mod does not have, or a file cannot be written.
pub fn build(f: &mut Forge) -> Result<()> {
    let m = f.machine;
    let mut stated = m.dozer.clone().context("a dozer has a [dozer] table")?;
    let belt_stated = stated.shoe_thickness > 0.0;
    let mut laid = rig(f, stated.clone(), DQuat::IDENTITY)?;
    reach(f, &mut laid)?;
    (stated.max_lift, stated.max_drop, stated.max_angle, stated.max_tilt) = (laid.max_lift, laid.max_drop, laid.max_angle, laid.max_tilt);
    let (lay, edge) = lay_blade(f, &laid)?;
    let spec = &rig(f, stated, lay)?;
    if let Some(was) = spec.mod_gauge {
        f.note("dozer", "gauge", format!("{:.3} m, the mod's {was:.3} m corrected", 2.0 * spec.track_y), "[dozer] gauge = \"published\": [published] gauge");
        f.custom.push(El::new("numeric").with("name", "mod.gauge").with("data", format!("{was:.4}")));
    }
    if !belt_stated {
        f.note("dozer", "track_shoe", format!("{:.3} m high", spec.shoe_thickness), "under the mod's drawn track wheels: their art over the ground line");
    }
    if spec.tilt.is_some() {
        note_published_tilt(f, spec);
    } else if spec.ram.iter().any(|r| r.drives.as_deref() == Some("tilt") && r.pins.is_some()) {
        f.note(
            "dozer",
            "ram.tilt",
            format!("over the left push arm (y {:.2} m), drawing nothing", spec.track_y),
            "the mod tilts its blade on a tool but draws its tilt cylinder as a part that only turns (no rod): the drawn members follow",
        );
    }
    for name in [&spec.lift_node, &spec.frame_node, &spec.blade_node, &spec.blade_mesh] {
        let id = f.node(name)?;
        f.claimed.insert(id);
    }
    for name in spec.idler.iter().chain(&spec.sprocket) {
        let id = f.named(name)?;
        f.claimed.insert(id);
    }
    for ram in &spec.ram {
        let id = f.node(&ram.barrel)?;
        f.claimed.insert(id);
        if let Some(rod) = &ram.rod {
            let id = f.node(rod)?;
            f.claimed.insert(id);
        }
    }
    for (node, _) in levers(f) {
        f.claimed.insert(node);
    }
    let undercarriage = spec.undercarriage.as_ref().map(|u| f.named(u)).transpose()?;
    if let Some(u) = undercarriage {
        f.claimed.insert(u);
    }
    for name in spec.rollers_left.iter().chain(&spec.rollers_right) {
        let id = f.named(name)?;
        f.claimed.insert(id);
    }

    let chassis = f.add_body("chassis_tilt", None, Frame::IDENTITY);
    f.bodies[chassis].items.push(El::new("freejoint").with("name", "chassis_free"));
    // A ripper on its own tools, before the hull sweeps up the rest.
    let ripper = crate::ripper::build(f, chassis)?;
    let inner = spec.frame_inner_y;
    if let Some(u) = undercarriage {
        f.dress_faces(chassis, u, "exc_brand", &|y| y.abs() <= inner);
    }
    let mut hull = Vec::new();
    // What the hull carries: the spec's nodes, or all the mod's own art the
    // other bodies have not claimed.
    let root = ["0>".to_owned()];
    let carrier: &[String] = if m.carrier.is_empty() { &root } else { &m.carrier };
    for name in carrier {
        let id = f.node(name)?;
        hull.extend(sweep(f, id, Frame::IDENTITY));
    }
    f.dress(chassis, &hull, "exc_brand");
    let rollers = spec.track_rollers * 2;
    let wheels = 4.0 * spec.roller_mass + rollers as f64 * spec.track_roller_mass;
    let rams: f64 = spec.ram.iter().map(|r| r.mass).sum();
    let moving = spec.blade_mass + spec.cframe_mass + rams + wheels + 2.0 * spec.frame_mass + ripper;
    anyhow::ensure!(
        spec.total_mass > 1.3 * moving,
        "{}: its mass, {:.0} kg, hardly outweighs its blade, frames, rams and rollers ({moving:.0} kg): state the maker's operating weight as `[published] mass` (a mod's component mass is often a game's, not the machine's), or lighten the parts in [dozer]",
        m.name,
        spec.total_mass
    );
    let (mut lo, mut hi) = if hull.is_empty() { mass_box(&f.collect(f.node("0>")?, Frame::IDENTITY, false)) } else { mass_box(&hull) };
    if m.carrier.is_empty() {
        // The hull's weight between the tracks' ends, as the D71's carrier
        // nodes put it: the whole mod's art reaches its blade and rear tools.
        let (a, b) = (f.pos(f.named(&spec.idler[0])?).x, f.pos(f.named(&spec.sprocket[0])?).x);
        lo.x = lo.x.max(a.min(b));
        hi.x = hi.x.min(a.max(b));
    }
    // Between its tracks' outer edges, and under its hood line: its engine,
    // frame, final drives and tanks; the cab and its guard over them are a
    // light shell. Weighed to the roof of all its art (the D375A's 8 m
    // wide), the D375A stood its centre of mass 2.46 m up, 0.59 of its
    // height, the D4 1.21 m, and both rolled over on the hills' 20 degree
    // bank, where a real dozer works 30; now 1.49 and 0.81 m.
    let outer = spec.track_y + spec.shoe_width / 2.0;
    lo.y = lo.y.max(-outer);
    hi.y = hi.y.min(outer);
    hi.z = under_hood(m, lo.z, hi.z);
    f.bodies[chassis].inertial = Some(Inertial::solid_box(spec.total_mass - moving, lo, hi));
    hull_requirement(f, "dozer::build", (lo.z + hi.z) / 2.0);

    // The belly the soil can bear on, under the engine bay and cab.
    let main = match &spec.main_body {
        Some(n) => f.named(n)?,
        None => f.node("0>")?,
    };
    let main_pieces = f.collect(main, Frame::IDENTITY, false);
    let (mut main_lo, mut main_hi) = main_pieces
        .iter()
        .fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, b), p| (a.min(p.lo), b.max(p.hi)));
    // The belly lies between the tracks' ends: a whole mod's art reaches the
    // blade and what hangs at the back.
    if spec.main_body.is_none() {
        let (front, back) = (f.pos(f.named(&spec.idler[0])?).x, f.pos(f.named(&spec.sprocket[0])?).x);
        main_lo.x = main_lo.x.max(back.min(front));
        main_hi.x = main_hi.x.min(front.max(back));
    }
    // 0.42 m up, or no lower than the hull's art: the D375A's mod draws its
    // undercarriage from 0.55 m, and its belly box stood 0.13 m under it.
    let art_low = hull.iter().flat_map(|p| f.pieces[p.piece].positions.iter().map(|v| v.z)).fold(f64::INFINITY, f64::min);
    let belly = if art_low.is_finite() { 0.42_f64.max(art_low) } else { 0.42 };
    let half = DVec3::new((main_hi.x - main_lo.x) / 2.0, 0.80, 0.30);
    f.bodies[chassis].items.push(
        El::new("geom")
            .with("name", "hull")
            .with("type", "box")
            .with("pos", v3(DVec3::new((main_hi.x + main_lo.x) / 2.0, 0.0, belly + half.z)))
            .with("size", v3(half))
            .with("condim", "3")
            .with("friction", "0.8 0.005 0.0001")
            .with("group", "3")
            .with("rgba", "0.9 0.7 0.1 0.3")
            .with("contype", "2")
            .with("conaffinity", "3"),
    );
    let eye = f.named(&spec.camera).map_or(DVec3::new(-0.733, 0.0, 2.74), |n| f.pos(n));
    f.bodies[chassis].items.push(
        El::new("camera")
            .with("name", "cab")
            .with("pos", v3(eye))
            .with("xyaxes", "0 -1 0  0.208 0 0.978")
            .with("fovy", "65"),
    );
    cab_levers(f, chassis);
    cab_mounts(f, chassis, eye);

    tracks(f, spec, chassis)?;
    let limits = joint_limits(f, spec, edge)?;
    let sized = size_bores(f, spec, limits, edge)?;
    let spec = &sized;
    let solved = solve(f, spec, limits)?;
    let c_frame = blade_bodies(f, spec, chassis, limits, edge, lay)?;
    let blade = f.body("blade").context("the blade's body")?;
    crate::plates::place(f, blade);
    if spec.frame_swing.is_some() {
        let mut equaliser = joint_eq("track_equaliser", "left_frame", Some("right_frame"), [0.0, -1.0, 0.0, 0.0, 0.0], true);
        equaliser.set("solref", "0.01 1");
        f.equality.push(equaliser);
    }
    ram_bodies(f, spec, chassis, c_frame, &solved)?;
    mounts(f, spec)?;
    exhaust(f);
    for side in ["left", "right"] {
        let mut names = vec![side.to_owned(), format!("{side}_idler"), format!("{side}_sprocket")];
        names.extend((1..=spec.track_rollers).map(|k| format!("{side}_roller{k}")));
        for body in names {
            f.contact.push(El::new("exclude").with("body1", "chassis_tilt").with("body2", body));
        }
    }
    servos(f, spec, &solved);
    track_drive(f, spec)?;
    // Each machine wears its own mod's shoe where the mod draws a belt.
    let shoe_file = match own_shoe(f) {
        Some((shoe, _)) => {
            let file = format!("track/shoe_{}.msh", f.machine.name);
            for tree in ["downscaled", "full_detail"] {
                shoe.save(&f.out.join(tree).join(&file))?;
            }
            f.note("dozer", "track_shoe", format!("{:.3} m links", spec.shoe_pitch), "a link cut from the mod's own belt strip");
            file
        }
        None => "track/shoe.msh".to_owned(),
    };
    f.assets.push(
        El::new("mesh")
            .with("name", "track_shoe")
            .with("file", shoe_file)
            .with("scale", format!("{} {} {}", spec.shoe_pitch, spec.shoe_width, spec.shoe_thickness)),
    );
    masts(f);
    Ok(())
}

/// How far a track wheel gives under an even share of the machine's weight,
/// m: the belt's links and pads and the ground's skin under it.
///
/// Rigid, a dozer's twenty treads in two straight lines stood on the ground
/// as one body on twenty points, and how the weight split between them was
/// the contact solver's to choose. Pivoting, it chose the track ends, where
/// the sideways friction holds the turn longest: the sprockets and idlers
/// carried three quarters of the weight, the rollers between them chattered
/// off the ground half the steps, and the D71 counter-rotated at 5 deg/s
/// with its engine's whole power going into its belts' slip. On 3 mm of
/// give each wheel carries what its spring says, the friction lies along the
/// slip as Coulomb's does, and the same power turns it at 33 deg/s, as the
/// sum of every wheel's friction says it should. A millimetre turned it as
/// well, but buzzed a Cat's light wheels on their springs at rest.
const GIVE: f64 = 0.003;
/// How far a wheel may give before its stop, m.
const GIVE_TRAVEL: f64 = 0.02;
/// The share of its published height a dozer's hull is weighed under: the
/// hood line, over which the cab and its guard weigh little.
const HOOD_LINE: f64 = 0.6;

/// What a crawler's hull is weighed for: its centre of mass at most `top`
/// over the ground line, half way up to its hood line ([`under_hood`]).
pub(crate) fn hull_requirement(f: &mut Forge, rule: &str, top: f64) {
    let height = f.machine.published.figures.get("height").copied();
    let why = height.map_or_else(
        || "no [published] height: weighed to the top of its art".to_owned(),
        |h| format!("weighed under its hood line, {HOOD_LINE} of its published {h:.2} m height"),
    );
    let file = format!("machines/{}.toml [published] height", f.machine.name);
    f.require(Requirement { kind: "hull_com".into(), rule: rule.into(), part: "chassis_tilt".into(), want: top, unit: "m".into(), why, fix: file, ..Default::default() });
}

/// The top of a hull weighed from `lo` to `hi` high, m, held under its
/// hood line ([`HOOD_LINE`] of its published height, where stated).
pub(crate) fn under_hood(m: &crate::Machine, lo: f64, hi: f64) -> f64 {
    m.published.figures.get("height").map_or(hi, |h| hi.min(HOOD_LINE * h).max(lo + 0.1))
}

/// A track wheel's spring and damper for a `share` of the weight, N: stiff
/// enough to give [`GIVE`] under it, damped to three quarters of critical
/// with the share's mass on it. At half, the LR636 hopped on its wheels
/// pivoting on rigid ground, at 16 deg/s; at three quarters it turns at 21
/// and the dozers as they did.
fn give(share: f64) -> (f64, f64) {
    let stiffness = share / GIVE;
    (stiffness, 1.5 * (stiffness * share / 9.81).sqrt())
}

/// The track wheel `name` (its body `body`) on its give ([`GIVE`]) for a
/// `share` of the weight, N, so its share of the weight is its own and not
/// the solver's: a dozer's wheels, a crawler loader's.
pub(crate) fn give_wheel(f: &mut Forge, body: usize, name: &str, share: f64) {
    let (stiffness, damping) = give(share);
    f.bodies[body].items.insert(
        0,
        limited(El::new("joint").with("name", format!("{name}_give")).with("type", "slide").with("axis", "0 0 1"), -GIVE_TRAVEL, GIVE_TRAVEL)
            .with("stiffness", format!("{stiffness:.0}"))
            .with("damping", format!("{damping:.0}")),
    );
}

fn tracks(f: &mut Forge, spec: &Spec, chassis: usize) -> Result<()> {
    for (k, side) in ["left", "right"].into_iter().enumerate() {
        let sign = if k == 0 { 1.0 } else { -1.0 };
        let idler = f.pos(f.named(&spec.idler[k])?);
        let sprocket = f.pos(f.named(&spec.sprocket[k])?);
        let names = if k == 0 { &spec.rollers_left } else { &spec.rollers_right };
        let (bottom, carriers) = names.split_at(spec.track_rollers);
        let pivot = DVec3::new(sprocket.x, sign * spec.track_y, sprocket.z);
        let frame = Frame { rot: DQuat::IDENTITY, pos: pivot };
        let side_body = f.add_body(side, Some(chassis), frame);
        let length = idler.x - sprocket.x;
        let height = f.pos(f.named(&bottom[0])?).z - sprocket.z;
        let bend = spec.frame_mass * length * length / 12.0;
        f.bodies[side_body].inertial = Some(Inertial {
            pos: DVec3::new(length / 2.0, 0.0, height),
            mass: spec.frame_mass,
            diagonal: DVec3::new(spec.frame_mass * 0.15, bend, bend),
        });
        if let Some(swing) = spec.frame_swing {
            let damping = spec.frame_damping.context("a pivoting track frame states its frame_damping")?;
            f.note("dozer", side, format!("pivots ±{:.1}° on `{side}_frame`, damping {damping:.0}", swing.to_degrees()), "the spec's [dozer] frame_swing and frame_damping");
            f.bodies[side_body].items.push(
                limited(
                    El::new("joint")
                        .with("name", format!("{side}_frame"))
                        .with("type", "hinge")
                        .with("axis", "0 1 0"),
                    -swing,
                    swing,
                )
                .with("damping", damping.to_string())
                .with("armature", "50"),
            );
        }
        if let Some(u) = &spec.undercarriage {
            let undercarriage = f.named(u)?;
            let inner = spec.frame_inner_y;
            f.dress_faces(side_body, undercarriage, "exc_brand", &move |y| y * sign > inner);
        }
        for name in carriers {
            let id = f.named(name)?;
            let pieces = sweep(f, id, frame);
            f.dress(side_body, &pieces, "exc_brand");
        }

        // Every wheel the belt runs under stands on the ground at its centre's
        // height, in one line: a dozer skid-steers on its whole track.
        let mut wheels: Vec<(String, DVec3, NodeId, f64)> = vec![
            ("idler".into(), DVec3::new(idler.x, sign * spec.track_y, idler.z), f.named(&spec.idler[k])?, spec.roller_mass),
            (
                "sprocket".into(),
                DVec3::new(sprocket.x, sign * spec.track_y, sprocket.z),
                f.named(&spec.sprocket[k])?,
                spec.roller_mass,
            ),
        ];
        for (n, name) in bottom.iter().enumerate() {
            let id = f.named(name)?;
            let p = f.pos(id);
            wheels.push((format!("roller{}", n + 1), DVec3::new(p.x, sign * spec.track_y, p.z), id, spec.track_roller_mass));
        }
        let count = wheels.len() as f64;
        let driven = format!("{side}_sprocket_spin");
        for (role, pos, mesh, mass) in &wheels {
            let name = format!("{side}_{role}");
            let radius = pos.z;
            track_wheel(f, side_body, &name, *pos, radius, false, 0.0);
            let body = f.body(&name).context("just added")?;
            if let Some(i) = &mut f.bodies[body].inertial {
                i.mass = *mass;
            }
            let ratio = radius / sprocket.z;
            for item in &mut f.bodies[body].items {
                if item.tag == "joint" {
                    let r_s = sprocket.z.max(0.1);
                    let drag = spec.track_drag.unwrap_or(0.06 * spec.total_mass * 9.81 / 2.0 * r_s);
                    let damp = spec.track_damping.unwrap_or(drag / (6.0 * spec.top_speed / r_s));
                    item.set("frictionloss", format!("{:.4}", drag / count * ratio));
                    item.set("damping", format!("{:.4}", damp / count * ratio * ratio));
                    item.set("armature", format!("{:.4}", spec.track_armature / count * ratio * ratio));
                } else if item.attr("name").is_some_and(|n| n.ends_with("_tread")) {
                    item.set("user", format!("{}", spec.shoe_width / 2.0));
                }
            }
            // Each wheel gives on the belt and the ground under it.
            give_wheel(f, body, &name, spec.total_mass * 9.81 / (2.0 * count));
            let at = Frame { rot: DQuat::IDENTITY, pos: *pos };
            let pieces = sweep(f, *mesh, at);
            f.dress(body, &pieces, "exc_brand");
            if *role != "sprocket" {
                let joint = format!("{name}_spin");
                f.equality.push(joint_eq(
                    &format!("{side}_track_sync_{joint}"),
                    &driven,
                    Some(&joint),
                    [0.0, (ratio * 1e6).round() / 1e6, 0.0, 0.0, 0.0],
                    true,
                ));
            }
        }

        // The treads touch at the wheel centre's height, the grousers' tips;
        // the links' centre line stands half a shoe off the steel, up the
        // idler, over the carriers and down onto the sprocket.
        let t = spec.shoe_thickness;
        let steel = |p: DVec3, r: f64| ((p.x, p.z), r + t / 2.0);
        let mut over = Vec::new();
        for name in carriers {
            over.push(steel(f.pos(f.named(name)?), spec.carrier_radius));
        }
        // The belt runs where the mod says it does: the path baked into its
        // belt's material, in the belt shape's frame, set out so the links'
        // grousers stand on the ground. Only a mod that bakes none has its
        // belt laid round the wheels this rule found.
        let path = match mod_motion(f, side == "left") {
            Some((motion, place)) => {
                let points: Vec<belt::Point> = motion
                    .points
                    .iter()
                    .map(|p| {
                        let w = place.transform_point3(i3d_to_mjcf::math::z_up(*p));
                        (w.x, w.z)
                    })
                    .collect();
                let low = points.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
                f.note("dozer", &format!("{side}_belt"), format!("{:.2} m round", motion.length()), "the mod's own motion path (its belt's track array)");
                belt::round_path(&points, low - t / 2.0, spec.shoe_pitch).0
            }
            None => belt::over_carriers(steel(sprocket, sprocket.z - t), steel(idler, idler.z - t), over, spec.shoe_pitch),
        };
        let shoe_paint = crate::dozer::belt_paint(f)?;
        for (i, (x, z, heading)) in belt::links(&path).into_iter().enumerate() {
            f.worldbody.push(
                El::new("body")
                    .with("name", format!("shoe_{side}_{i:02}"))
                    .with("mocap", "true")
                    .with("pos", format!("{x:.5} {:.5} {z:.5}", sign * spec.track_y))
                    .with("euler", format!("0 {:.5} 0", -heading))
                    .child_el(
                        El::new("geom")
                            .with("mesh", "track_shoe")
                            .with("class", format!("{}_visual", f.machine.name))
                            .with("material", &shoe_paint),
                    ),
            );
        }
    }
    Ok(())
}

fn measure_edge(f: &Forge, spec: &Spec) -> Result<Edge> {
    let board = match &spec.moldboard {
        Some(n) => f.named(n)?,
        None => f.node(&spec.blade_mesh)?,
    };
    let points = f.points(board, &spec.edge_skip);
    let strip: Vec<DVec3> = points.iter().copied().filter(|p| p.y.abs() < 0.2).collect();
    let z0 = strip.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let front = |z: f64| {
        strip
            .iter()
            .filter(|p| (p.z - z).abs() < 0.025)
            .map(|p| p.x)
            .fold(f64::NEG_INFINITY, f64::max)
    };
    let x = front(z0 + 0.01);
    let lean = (x - front(z0 + 0.2)).atan2(0.2);
    let half = points
        .iter()
        .filter(|p| p.z < z0 + 0.05)
        .map(|p| p.y.abs())
        .fold(0.0, f64::max);
    Ok(Edge { x, z: z0, half, lean })
}

/// End stops from the blade's published reach: the lift hinge's solved so the
/// edge rises and drops as far as it should (+ lowers).
fn joint_limits(f: &Forge, spec: &Spec, edge: Edge) -> Result<Limits> {
    let pivot = f.pos(f.node(&spec.lift_node)?);
    let (dx, dz) = (edge.x - pivot.x, edge.z - pivot.z);
    let (reach, rest) = (dx.hypot(dz), dz.atan2(dx));
    let stop = |height: f64| rest - ((height - pivot.z) / reach).asin();
    let need = |v: Option<f64>, what: &str| v.with_context(|| format!("{}: the blade's {what} unresolved ([`reach`] runs first)", f.machine.name));
    let (up, down) = (need(spec.max_lift, "lift")?, need(spec.max_drop, "drop")?);
    Ok(Limits {
        lift: [stop(up), stop(-down)],
        angle: if spec.angles { need(spec.max_angle, "angle").map(|a| [-a, a])? } else { [0.0, 0.0] },
        tilt: if spec.tilts { need(spec.max_tilt, "tilt").map(|t| [-t, t])? } else { [0.0, 0.0] },
    })
}

/// A blade tool's hinge as the mod rigs it: its world axis and its stops
/// about the pose as drawn, rad. None where `node` is no rotating tool's.
fn tool_stops(f: &Forge, node: NodeId) -> Option<(DVec3, [f64; 2])> {
    let scene = &f.loaded.scene;
    f.loaded.vehicle.tools.iter().find_map(|t| {
        let Some(Motion::Rotation { axis, min, max, .. }) = t.motion else { return None };
        if f.node(&t.node).ok()? != node {
            return None;
        }
        let n = scene.node(node);
        let parent = n.parent.map_or(Frame::IDENTITY, |p| f.frame(p));
        let world = (parent.rot * i3d_to_mjcf::math::z_up(n.euler_axis(axis))).normalize();
        let rest = n.rotation[axis.min(2)].to_radians();
        Some((world, [min? - rest, max? - rest]))
    })
}

/// Each blade function's reach the spec leaves unstated, written into it:
/// the maker's figure (`[published] blade_lift`, `blade_drop`, `blade_angle`
/// in degrees, `blade_tilt` over `blade_width`), else what the mod's tool's
/// stops give, the edge turned to each about the lift's pin. Run on the
/// scene as drawn, before the blade is laid down.
fn reach(f: &mut Forge, spec: &mut Spec) -> Result<()> {
    let m = f.machine;
    let name = m.name.clone();
    let figure = |k: &str| m.published.figures.get(k).copied();
    let lift = f.node(&spec.lift_node)?;
    let pivot = f.pos(lift);
    let edge = measure_edge(f, spec)?;
    let edge = DVec3::new(edge.x, 0.0, edge.z);
    let lift_tool = tool_stops(f, lift);
    let heights = lift_tool.map(|(axis, [lo, hi])| (turn(edge, pivot, axis, lo).z, turn(edge, pivot, axis, hi).z));
    let half = |node: &str| f.node(node).ok().and_then(|n| tool_stops(f, n)).map(|(_, [lo, hi])| (hi - lo).abs() / 2.0);
    let tilt_published = figure("blade_tilt").zip(figure("blade_width")).filter(|(r, w)| *r > 0.0 && r < w).map(|(r, w)| (r / w).asin());
    let lift_name = f.loaded.scene.path_of(lift);
    // Function, its published key, the maker's figure, the mod's, and how
    // the mod's was read.
    type Row<'a> = (&'a str, &'a str, Option<f64>, Option<f64>, String);
    let rows: [Row; 4] = [
        ("lift", "blade_lift", figure("blade_lift"), heights.map(|(a, b)| a.max(b)), format!("the mod's `{lift_name}` stops, its edge turned to them")),
        ("drop", "blade_drop", figure("blade_drop"), heights.map(|(a, b)| (-a.min(b)).max(0.0)), format!("the mod's `{lift_name}` stops, its edge turned to them")),
        ("angle", "blade_angle", figure("blade_angle").map(f64::to_radians), spec.angles.then(|| half(&spec.blade_node)).flatten(), "the mod's angle tool's stops".to_owned()),
        ("tilt", "blade_tilt", tilt_published, spec.tilts.then(|| half(&spec.blade_mesh)).flatten(), "the mod's tilt tool's stops".to_owned()),
    ];
    for (function, key, published, from_mod, how) in rows {
        // A tilt the spec corrects has its stops and its note of its own.
        let skip = match function {
            "angle" => !spec.angles,
            "tilt" => !spec.tilts || spec.tilt.is_some(),
            _ => false,
        };
        if skip {
            continue;
        }
        let slot = match function {
            "lift" => &mut spec.max_lift,
            "drop" => &mut spec.max_drop,
            "angle" => &mut spec.max_angle,
            _ => &mut spec.max_tilt,
        };
        let (value, from) = match (*slot, published, from_mod) {
            (Some(v), ..) => (v, format!("the spec's [dozer] max_{function}")),
            (None, Some(v), _) => (v, format!("[published] {key}{}", if key == "blade_tilt" { " over blade_width" } else { "" })),
            (None, None, Some(v)) => (v, how),
            (None, None, None) => anyhow::bail!("{name}: the blade's {function} is neither published nor rigged by the mod: state `[published] {key}` from the maker's sheet"),
        };
        *slot = Some(value);
        let shown = if matches!(function, "lift" | "drop") { format!("{value:.3} m") } else { format!("±{:.2}°", value.to_degrees()) };
        let theirs = from_mod.filter(|_| !from.starts_with("the mod")).map_or(String::new(), |m| {
            if matches!(function, "lift" | "drop") { format!(" (the mod's {m:.3} m)") } else { format!(" (the mod's ±{:.2}°)", m.to_degrees()) }
        });
        f.note("dozer", &format!("blade.{function}"), format!("{shown}{theirs}"), from);
    }
    Ok(())
}

fn barrel_at(f: &Forge, spec: &Spec, ram: &RamSpec) -> Result<DVec3> {
    if let Some((base, _)) = ram.pins {
        return Ok(base);
    }
    let p = f.pos(f.node(&ram.barrel)?);
    if ram.name == "tilt" {
        let ball = f.pos(f.node(&spec.blade_node)?);
        return Ok(DVec3::new(ball.x, ball.y, p.z));
    }
    Ok(p)
}

/// A ram's pin-to-pin length at `(lift, angle, tilt)`.
fn ram_length(f: &Forge, spec: &Spec, ram: &RamSpec, q: [f64; 3]) -> Result<f64> {
    let origin = barrel_at(f, spec, ram)?;
    let mut eye = eye_at(f, ram)?;
    if ram.eye_body == "c_frame" {
        eye = turn(eye, f.pos(f.node(&spec.lift_node)?), DVec3::Y, q[0]);
    } else {
        // Both ends ride the C-frame: only the blade's own hinges move the
        // eye, angle outermost as FS nests them, each about its axis as the
        // laid blade's body turns it. About the drawn axes, the D375A's
        // tilt cylinders' strokes came out 0.02 m short of their stops.
        let ball = f.pos(f.node(&spec.blade_node)?);
        eye = turn(eye, ball, spec.lay * DVec3::X, q[2]);
        eye = turn(eye, ball, spec.lay * DVec3::Z, q[1]);
        // From the chassis (a lift ram to a tilting moldboard) the lift
        // moves it as well.
        if ram.base == "chassis_tilt" {
            eye = turn(eye, f.pos(f.node(&spec.lift_node)?), DVec3::Y, q[0]);
        }
    }
    Ok((eye - origin).length())
}

fn eye_at(f: &Forge, ram: &RamSpec) -> Result<DVec3> {
    match ram.pins {
        Some((_, eye)) => Ok(eye),
        None => Ok(f.pos(f.node(&ram.eye)?)),
    }
}

/// `(retract, extend)` force at relief, N.
fn force(spec: &Spec, ram: &RamSpec) -> (f64, f64) {
    let (bore, count) = (ram.bore.unwrap_or(0.0), f64::from(ram.count.unwrap_or(1)));
    let full = spec.relief * PI * (bore / 2.0).powi(2);
    if ram.drives.as_deref() == Some("angle") {
        let both = full * (1.0 + spec.retract);
        return (-both, both);
    }
    (-spec.retract * full * count, full * count)
}

/// The oil face a rod extends against and the one it retracts against, m².
fn areas(spec: &Spec, ram: &RamSpec) -> (f64, f64) {
    let (bore, count) = (ram.bore.unwrap_or(0.0), f64::from(ram.count.unwrap_or(1)));
    let head = PI * (bore / 2.0).powi(2);
    if ram.drives.as_deref() == Some("angle") {
        return (head * (1.0 + spec.retract), head * (1.0 + spec.retract));
    }
    (head * count, spec.retract * head * count)
}

/// Each ram's stroke over its pins' whole range, and each driven ram's
/// full-flow rod speed and oil-column stiffness.
/// What each function's rams hold, as torque at the blade's joint over the
/// machine's weight, m: the D71's, its bores (Komatsu's) at relief on its
/// own levers. A ram whose spec states no bore is given the one that holds
/// as much for its own machine on its own lever: the D71's 120 mm lift rams
/// on the D7's long lever held three times what they need, and at its pump's
/// flow lifted its blade at a third of the D71's speed.
const HOLDS: [(&str, f64); 3] = [("lift", 2.08), ("angle", 1.37), ("tilt", 0.86)];
/// The D71's lift hinge to its edge, m: its lift rams hold [`HOLDS`]' torque
/// over this reach at the edge, a share of its weight. Held as torque per
/// weight alone, a dozer whose push arms reach further held less at its edge
/// (the D11's 5.9 m, a third of its weight to the D71's 0.8): cutting, its
/// blade pulled its 108 mm rams out to their retract relief and sank 0.5 m
/// under its tracks.
const LIFT_REACH: f64 = 2.6;

/// The spec with each driven ram's bore: stated, else sized by [`HOLDS`].
fn size_bores(f: &mut Forge, spec: &Spec, l: Limits, edge: Edge) -> Result<Spec> {
    let mut out = spec.clone();
    let weight = spec.total_mass * 9.81;
    let pivot = f.pos(f.node(&spec.lift_node)?);
    let reach = (edge.x - pivot.x).hypot(edge.z - pivot.z);
    for k in 0..out.ram.len() {
        let ram = &out.ram[k];
        let (Some(function), None) = (ram.drives.clone(), ram.bore) else { continue };
        let Some(&(_, mut holds)) = HOLDS.iter().find(|(n, _)| *n == function) else { continue };
        if function == "lift" {
            holds *= reach / LIFT_REACH;
        }
        let lever = lever(f, spec, ram, &function, l)?;
        let count = f64::from(ram.count.unwrap_or(1));
        let shared = if function == "angle" { 1.0 + spec.retract } else { count };
        let head = holds * weight / (spec.relief * shared * lever.max(1e-3));
        let bore = (4.0 * head / PI).sqrt();
        let name = ram.name.clone();
        out.ram[k].bore = Some((bore * 1e4).round() / 1e4);
        f.note("bore", &format!("ram.{name}"), format!("{:.0} mm", bore * 1e3), format!("its lever {lever:.3} m/rad, to hold {holds:.2} m of torque per its weight, as the D71's do at its edge {reach:.2} m out"));
        let spec_line = format!("machines/{}.toml [dozer.bore] {name}, or the [dozer] relief", f.machine.name);
        f.require(if function == "lift" {
            Requirement {
                kind: "edge".into(),
                rule: "dozer::size_bores".into(),
                part: format!("ram.{name}"),
                function: function.clone(),
                want: holds / reach,
                given: reach,
                unit: "of its weight".into(),
                why: format!("the D71's lift rams hold {:.2} m of torque per its weight over its {LIFT_REACH} m reach: {:.2} of its weight at the edge", HOLDS[0].1, holds / reach),
                fix: spec_line,
            }
        } else {
            Requirement {
                kind: "torque".into(),
                rule: "dozer::size_bores".into(),
                part: format!("ram.{name}"),
                function: function.clone(),
                want: holds,
                unit: "m of torque per its weight".into(),
                why: format!("the D71's {function} rams hold {holds:.2} m of torque per its weight"),
                fix: spec_line,
                ..Default::default()
            }
        });
    }
    Ok(out)
}

/// How far `ram` strokes per radian of its function about its rest, m.
fn lever(f: &Forge, spec: &Spec, ram: &RamSpec, function: &str, _l: Limits) -> Result<f64> {
    let h = 1e-4;
    let at = |s: f64| match function {
        "lift" => [s, 0.0, 0.0],
        "angle" => [0.0, s, 0.0],
        _ => [0.0, 0.0, s],
    };
    Ok((ram_length(f, spec, ram, at(h))? - ram_length(f, spec, ram, at(-h))?).abs() / (2.0 * h))
}

fn solve(f: &Forge, spec: &Spec, l: Limits) -> Result<BTreeMap<String, Solved>> {
    let steps = 6;
    let mix = |r: [f64; 2], t: usize| r[0] + (r[1] - r[0]) * t as f64 / steps as f64;
    let mut out = BTreeMap::new();
    for ram in &spec.ram {
        let rest = ram_length(f, spec, ram, [0.0; 3])?;
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for i in 0..=steps {
            for j in 0..=steps {
                for k in 0..=steps {
                    let length = ram_length(f, spec, ram, [mix(l.lift, i), mix(l.angle, j), mix(l.tilt, k)])?;
                    lo = lo.min(length);
                    hi = hi.max(length);
                }
            }
        }
        let mut solved = Solved { stroke: (lo - rest, hi - rest), ..Solved::default() };
        if let Some(function) = &ram.drives {
            let h = 1e-4;
            let at = |s: f64| match function.as_str() {
                "lift" => [s, 0.0, 0.0],
                "angle" => [0.0, s, 0.0],
                _ => [0.0, 0.0, s],
            };
            let rate = (ram_length(f, spec, ram, at(h))? - ram_length(f, spec, ram, at(-h))?).abs() / (2.0 * h);
            let (bore, count) = (ram.bore.context("a driven ram's bore")?, f64::from(ram.count.unwrap_or(1)));
            let head = PI * (bore / 2.0).powi(2);
            let displaced = if function == "angle" { head * (1.0 + spec.retract) } else { head * count };
            solved.speed = (rate * spec.rate).min(spec.pump / displaced);
            // A rod comes in on the pump's flow over its smaller rod side: a
            // big dozer raising its blade on its lift rams' rods (the D11's
            // 163 mm pair) took 6.3 s at the head side's speed.
            let rod = areas(spec, ram).1;
            solved.retract = (rate * spec.rate).min(spec.pump / rod.max(1e-9));
            let oil = Oil {
                relief: spec.relief,
                retract: spec.retract,
                bulk_modulus: spec.bulk_modulus,
                line_volume: spec.line_volume,
                valve_delay: spec.valve_delay,
                back_pressure: spec.back_pressure,
            };
            solved.stiffness = count * oil.column(head, (solved.stroke.1 - solved.stroke.0) / 2.0);
        }
        out.insert(ram.name.clone(), solved);
    }
    Ok(out)
}

fn blade_bodies(f: &mut Forge, spec: &Spec, chassis: usize, l: Limits, edge: Edge, lay: DQuat) -> Result<usize> {
    let lift_at = f.pos(f.node(&spec.lift_node)?);
    let c_world = Frame { rot: lay, pos: lift_at };
    let c_frame = f.add_body("c_frame", Some(chassis), c_world);
    let hinge = pin_hinge(spec, "function.lift", "lift", DVec3::Y, l.lift)?;
    f.bodies[c_frame].items.push(hinge);
    let id = f.node(&spec.frame_node)?;
    let pieces = sweep(f, id, c_world);
    f.dress(c_frame, &pieces, "exc_brand");
    let (lo, hi) = mass_box(&pieces);
    f.bodies[c_frame].inertial = Some(Inertial::solid_box(spec.cframe_mass, lo, hi));

    let ball = f.pos(f.node(&spec.blade_node)?);
    let b_world = Frame { rot: lay, pos: ball };
    let blade = f.add_body("blade", Some(c_frame), b_world);
    if spec.angles {
        let angle = pin_hinge(spec, "blade_angle", "angle", DVec3::Z, l.angle)?;
        f.bodies[blade].items.push(angle);
    }
    if spec.tilts {
        let tilt = pin_hinge(spec, "blade_tilt", "tilt", DVec3::X, l.tilt)?;
        f.bodies[blade].items.push(tilt);
    }
    let id = f.node(&spec.blade_mesh)?;
    let pieces = sweep(f, id, b_world);
    // A blade that draws nothing is its own item in the mod, hung on the
    // tool that lifts it (the D11's `Blade.xml`, bundled by its store file):
    // its edge and lift range measured off nothing came out as one angle.
    anyhow::ensure!(
        !pieces.is_empty(),
        "{}: the blade on `{}` draws nothing: the mod's blade is its own attachable item (see its store file's <bundleElements>), which a dozer's build does not attach yet",
        f.machine.name,
        spec.blade_mesh
    );
    f.dress(blade, &pieces, "exc_brand");
    let (lo, hi) = mass_box(&pieces);
    f.bodies[blade].inertial = Some(Inertial::solid_box(spec.blade_mass, lo, hi));
    if f.machine.mast.is_empty() {
        blade_mounts(f, blade, lo, hi);
    }

    let local = |p: DVec3| b_world.local_point(p);
    let Edge { x, z, half, lean } = edge;
    // Its lean is the drawn blade's, in the blade's (turned) axes.
    let centre = site("edge_c", local(DVec3::new(x, 0.0, z)), 2, 0.05).with("euler", format!("0 {:.6} 0", -lean));
    let back = DVec3::new(x, 0.0, z) + lay * DVec3::new(-0.3 * lean.sin(), 0.0, 0.3 * lean.cos());
    let items = &mut f.bodies[blade].items;
    items.push(centre);
    items.push(site("edge_l", local(DVec3::new(x, half - 0.05, z)), 2, 0.05));
    items.push(site("edge_r", local(DVec3::new(x, -(half - 0.05), z)), 2, 0.05));
    items.push(site("edge_back", local(back), 2, 0.05));
    Ok(c_frame)
}

/// Attachers of one type this near each other on one body are one mount, m.
const MOUNT_MERGE: f64 = 0.02;

/// A `mount_<type>` site per FS attacher, on the body that carries it: the
/// chassis's at the back (a ripper's, a winch's), the blade's or C-frame's
/// in front. A tool from the catalog hangs there by its input of that type
/// (earth-sim's scene `attach_chain`), as an excavator's bucket does.
fn mounts(f: &mut Forge, spec: &Spec) -> Result<()> {
    let (lift, blade) = (f.node(&spec.lift_node)?, f.node(&spec.blade_node)?);
    let mut placed: Vec<(String, usize, DVec3)> = Vec::new();
    for joint in f.loaded.vehicle.attachers.clone() {
        let Ok(node) = f.node(&joint.node) else { continue };
        let scene = &f.loaded.scene;
        let body = if blade != lift && scene.is_under(node, blade) {
            "blade"
        } else if scene.is_under(node, lift) {
            "c_frame"
        } else {
            "chassis_tilt"
        };
        let body = f.body(body).context("a dozer's bodies are built before its mounts")?;
        let world = f.frame(node);
        if let Some(twin) = placed
            .iter()
            .position(|(t, b, at)| *t == joint.joint_type && *b == body && (*at - world.pos).length() < MOUNT_MERGE)
        {
            let port = &mut f.ports[twin];
            port.sub_types.extend(joint.sub_types.iter().cloned());
            port.sub_types.sort();
            port.sub_types.dedup();
            continue;
        }
        let base = format!("mount_{}", type_slug(&joint.joint_type));
        let count = f.ports.iter().filter(|p| p.site == base || p.site.starts_with(&format!("{base}_"))).count();
        let name = if count == 0 { base } else { format!("{base}_{}", count + 1) };
        let relative = f.bodies[body].world.relative(world);
        f.bodies[body].items.push(site(&name, relative.pos, 5, 0.05).with("quat", quat(relative.rot)).with("rgba", "0 0.5 1 0.5"));
        let at = f.bodies[body].name.clone();
        f.note("mounts", &name, format!("on `{at}`"), format!("the mod's `{}` attacher, `{}`", joint.joint_type, joint.node));
        f.ports.push(crate::tool::Port { joint_type: joint.joint_type.clone(), sub_types: joint.sub_types.clone(), site: name, tips: false });
        placed.push((joint.joint_type, body, world.pos));
    }
    Ok(())
}

/// The blade rams' eyes: at 4 ms a D4's and a lighter D7's lift rams
/// rang against the blade on the ground (the doctor's `rest.jitter` named
/// `function.lift`); 8 ms holds them still.
const EYE_TIMECONST: f64 = 0.008;
/// A blade's mast mounts where its spec places none: each side on the
/// moldboard's back near its top corner, the middle on its top, as the D71's
/// measured ones stand on its blade (in its box: 0.45 and 0.64 of the way
/// back to front, 0.73 of the half width out, 0.19 m under the top). The
/// masts stand up, turned a quarter as the D71's.
fn blade_mounts(f: &mut Forge, blade: usize, lo: DVec3, hi: DVec3) {
    let at = |share: f64| lo.x + share * (hi.x - lo.x);
    let quarter = "0.707107 0 0 0.707107";
    for (slot, pos) in [
        ("left", DVec3::new(at(0.45), 0.73 * hi.y, hi.z - 0.19)),
        ("right", DVec3::new(at(0.45), 0.73 * lo.y, hi.z - 0.19)),
        ("middle", DVec3::new(at(0.64), 0.0, hi.z)),
    ] {
        f.bodies[blade].items.push(site(&format!("mount.mast_{slot}"), pos, 5, 0.01).with("quat", quarter));
    }
    f.note("masts", "blade", "mount.mast_left, _right, _middle", "the moldboard's box, as the D71's measured mounts stand on its own (the spec states no [[mast]])");
}

/// The mast cable's mount on the cab and the display's before the operator,
/// where the spec places neither: off the eye as the D71's measured ones
/// stand off its own.
fn cab_mounts(f: &mut Forge, chassis: usize, eye: DVec3) {
    if f.machine.mast_cable.is_none() {
        f.bodies[chassis].items.push(site("mount.mast_cable", eye + DVec3::new(0.63, 0.62, -0.29), 5, 0.01));
        f.note("masts", "chassis_tilt", "mount.mast_cable", "the cab's eye, as the D71's stands off its own (the spec states no [mast_cable])");
    }
    if f.machine.display.is_none() {
        let display = site("mount.display", eye + DVec3::new(0.75, -0.22, -0.44), 5, 0.01).with("quat", "0.56242 0.26896 -0.42858 -0.65396");
        f.bodies[chassis].items.push(display);
        f.note("masts", "chassis_tilt", "mount.display", "the cab's eye, as the D71's stands off its own (the spec states no [display])");
    }
}

const FIT: Fit =
    Fit { barrel_bend: 0.06, rod_bend: 0.04, barrel_floor: 0.2, rod_floor: 0.1, pivot_damping: 2000.0, pivot_armature: 10.0, idle_slide: (1500.0, 5.0), eye_timeconst: EYE_TIMECONST };
const ROD_ARMATURE: f64 = 5.0;

fn ram_bodies(f: &mut Forge, spec: &Spec, chassis: usize, c_frame: usize, solved: &BTreeMap<String, Solved>) -> Result<()> {
    for r in &spec.ram {
        let barrel = f.node(&r.barrel)?;
        let rod = r.rod.as_deref().map(|n| f.node(n)).transpose()?;
        let s = solved.get(&r.name).context("a solved ram")?;
        let keep: Option<Box<dyn Fn(DVec3) -> bool>> = match r.half {
            _ if !r.drawn => Some(Box::new(|_| false)),
            Some((line, sign)) => Some(Box::new(move |p: DVec3| (p.y - line) * sign > 0.0)),
            None => None,
        };
        ram::place(
            f,
            &Cylinder {
                name: &r.name,
                barrel,
                rod,
                origin: barrel_at(f, spec, r)?,
                eye: eye_at(f, r)?,
                base: if r.base == "chassis_tilt" { chassis } else { c_frame },
                eye_body: if r.eye_body == "c_frame" { "c_frame" } else { "blade" },
                ball: r.ball,
                mass: r.mass,
                stroke: Some(s.stroke),
                fit: FIT,
                driven: r.drives.is_some().then(|| (ROD_ARMATURE, force(spec, r))),
                keep: keep.as_deref(),
            },
        )?;
    }
    Ok(())
}

fn servos(f: &mut Forge, spec: &Spec, solved: &BTreeMap<String, Solved>) {
    let oil = Oil {
        relief: spec.relief,
        retract: spec.retract,
        bulk_modulus: spec.bulk_modulus,
        line_volume: spec.line_volume,
        valve_delay: spec.valve_delay,
        back_pressure: spec.back_pressure,
    };
    for r in spec.ram.iter().filter(|r| r.drives.is_some()) {
        let Some(s) = solved.get(&r.name) else { continue };
        let speed = (s.speed * 1e4).round() / 1e4;
        let retract = (s.retract * 1e4).round() / 1e4;
        let push = force(spec, r);
        ram::servo(
            f,
            &Servo {
                function: r.drives.as_deref().unwrap_or_default(),
                ram: &r.name,
                speed,
                retract,
                stroke: s.stroke,
                stiffness: s.stiffness,
                force: push,
                areas: areas(spec, r),
                // Holds its rod speed against a tenth of its push.
                meter_kv: push.1 / (10.0 * speed),
                oil: &oil,
            },
        );
    }
}

/// The slope a centred lever holds the machine on, degrees, and how fast it
/// may creep down it, m/s.
const HOLD: (f64, f64) = (15.0, 0.01);

/// What a crawler's track drive is sized for, for the doctor: the slope its
/// servo holds at [`HOLD`]'s creep (where the spec states no `track_kv`),
/// and the published drawbar pull past its tracks' `drag` a sprocket.
pub(crate) fn track_requirements(f: &mut Forge, rule: &str, mass: f64, rimpull: Option<f64>, drag: f64, sized_kv: bool) {
    let (slope, creep) = HOLD;
    let file = format!("machines/{}.toml", f.machine.name);
    if sized_kv {
        f.require(Requirement {
            kind: "creep".into(),
            rule: rule.into(),
            part: "function.track_left".into(),
            want: creep,
            given: slope,
            unit: "m/s".into(),
            why: format!("each side holds half its {:.0} kg on a {slope:.0} deg slope, centred lever, creeping at most {creep} m/s", mass),
            fix: format!("the rule's servo kv over the sprocket's radius; or {file} track_kv"),
            ..Default::default()
        });
    }
    if let Some(pull) = rimpull {
        f.require(Requirement {
            kind: "pull".into(),
            rule: rule.into(),
            part: "function.track_left".into(),
            want: pull,
            given: drag,
            unit: "N".into(),
            why: format!("[published] rimpull {:.0} kN, the maker's drawbar pull, past {drag:.0} N m of track drag a sprocket", pull / 1000.0),
            fix: format!("{file} [published] rimpull; the rule's sprocket_torque"),
            ..Default::default()
        });
    }
}

/// A crawler's sprocket torque a side, N m: `traction` of its weight at the
/// ground, or where the maker publishes a drawbar pull above that, half the
/// pull at the ground past the track's own drag (`drag`, N m at the
/// sprocket). earth-sim's drive rating holds it to the published pull and
/// never makes it stronger than built: held to its weight, the D4 (205 kN
/// published, 1.57 of its weight) stalled at 0.9 of its weight against the
/// 0.29 m face of its own first cut.
#[must_use]
pub fn sprocket_torque(weight: f64, traction: f64, rimpull: Option<f64>, drag: f64, radius: f64) -> f64 {
    let grip = traction * weight / 2.0 * radius;
    rimpull.map_or(grip, |pull| grip.max(pull / 2.0 * radius + drag)).round()
}

fn track_drive(f: &mut Forge, spec: &Spec) -> Result<()> {
    let radius = f.pos(f.named(&spec.sprocket[0])?).z;
    let w = (spec.top_speed / radius * 1e4).round() / 1e4;
    let drag = spec.track_drag.unwrap_or(0.06 * spec.total_mass * 9.81 / 2.0 * radius.max(0.1));
    let torque = sprocket_torque(spec.total_mass * 9.81, spec.traction, spec.rimpull, drag, radius);
    // Each side holds half the machine's weight down the slope at the creep
    // speed: torque m g sin(slope) r / 2 at an angular speed creep / r. Scaled
    // by weight alone (the D71's servo times the weight's ratio), a lighter
    // or taller-sprocketed machine crept down a 15 degree ramp.
    let (slope, creep) = HOLD;
    let kv = spec.track_kv.unwrap_or_else(|| (spec.total_mass * 9.81 * slope.to_radians().sin() * radius * radius / (2.0 * creep)).round());
    track_requirements(f, "dozer::track_drive", spec.total_mass, spec.rimpull, drag, spec.track_kv.is_none());
    for side in ["left", "right"] {
        f.actuator.push(
            El::new("velocity")
                .with("name", format!("function.track_{side}"))
                .with("joint", format!("{side}_sprocket_spin"))
                .with("kv", kv.to_string())
                .with("ctrlrange", format!("{} {w}", -w))
                .with("forcerange", format!("{} {torque}", -torque)),
        );
    }
    Ok(())
}
