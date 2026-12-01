//! The skid-steer loader class: a chassis on tracks or four chained wheels, a
//! lift linkage the mod animates as one freedom, and a coupler that tilts the
//! tool. Rams are sized from the published breakout through the drawn pins.

use std::collections::BTreeMap;
use std::f64::consts::PI;

use anyhow::{Context, Result, bail};
use i3d_to_mjcf::art;
use i3d_to_mjcf::i3d::NodeId;
use i3d_to_mjcf::math::{Frame, affine_z_up, z_up};
use i3d_to_mjcf::vehicle::Motion;
use i3d_to_mjcf::{Options, StartPose, assemble};
use glam::{DQuat, DVec3};
use serde::Deserialize;

use crate::belt;
use crate::el::El;
use crate::excavator::{Hinge, cab_levers, exhaust, hinge_joint, joint_eq, levers, limited, masts, site, sweep, track_wheel, type_slug};
use crate::forge::{Forge, Inertial, mass_box, quat, v3};
use crate::ram::{self, Cylinder, Fit, Oil, Servo};
use crate::skins;

/// Rod face over head face [ASM, rod 0.6 x bore].
const RETRACT: f64 = 0.64;
const BULK_MODULUS: f64 = 1.0e9;
const LINE_VOLUME: f64 = 0.0005;
const VALVE_DELAY: f64 = 0.06;
const BACK_PRESSURE: f64 = 1.0e6;
/// The oil moving in a driven rod's lines, reflected through bore over hose
/// area, kg: a lower bound.
const ROD_ARMATURE: f64 = 50.0;
const TIMESTEP: f64 = 0.001;
/// The most a driven rod's meter may outweigh its inertia, in steps: more and
/// the pins closing the linkage put energy in, and a raised bucket shakes.
const METER_STEPS: f64 = 8.5;
/// The meter's force at a full-flow deviation, as a share of relief.
const METER_SHARE: f64 = 1.5;
/// The least of a wheeled machine's weight on its front axle at rest.
const FRONT_AXLE_SHARE: f64 = 0.30;
const TRACK_DRAG_FRACTION: f64 = 0.06;
/// The tracks' viscous drag costs this share of their rolling drag at top
/// speed: a fixed 470 N m s took 120 kW of the 335P's 74 kW engine at 13.7 km/h.
const TRACK_DAMPING_SHARE: f64 = 1.0 / 6.0;
const TRACK_ARMATURE: f64 = 63.0;
const TRACK_KV: f64 = 150_000.0;
/// Sprocket torque pulls this x the weight, so a track slips first.
const TRACTION: f64 = 1.0;
const TRACK_LINK: f64 = 0.07;
const DRIVE_MASS: f64 = 40.0;
const SKID_HUB: Hinge = Hinge(8.0, 4.0, Some(150.0));
const SKID_TYRE_FRICTION: &str = "1 0.005 0.0001";
const TYRE_CONTACT_HALF_WIDTH: f64 = 0.035;
const BRAKE_KV: &str = "5e7";
const BRAKE_SHARE: f64 = 2.0 / 3.0;
pub(crate) const FIT: Fit =
    Fit { barrel_bend: 0.06, rod_bend: 0.04, barrel_floor: 0.05, rod_floor: 0.03, pivot_damping: 200.0, pivot_armature: 2.0, idle_slide: (300.0, 1.0), eye_timeconst: 0.004 };

/// One ram, as the mod's `<movingPart>` rigs it.
#[derive(Clone, Debug)]
pub struct RamSpec {
    pub name: String,
    pub barrel: String,
    pub eye: String,
    pub rod: Option<String>,
    pub base: String,
    pub eye_body: String,
    pub mass: f64,
    pub count: Option<u32>,
    pub breakout: Option<f64>,
    pub bore_limit: Option<f64>,
    /// Its oil column only pulls: the meter alone presses the tool down.
    pub pulls_only: bool,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tracks {
    pub shoe_width: f64,
    pub link_pitch: f64,
    pub roller_mass: f64,
    /// Read off the mod's wheels: per side, front to rear.
    #[serde(skip)]
    pub left: Vec<String>,
    #[serde(skip)]
    pub right: Vec<String>,
    /// The drive sprockets standing proud of each row, and their radius.
    #[serde(skip)]
    pub raised: [String; 2],
    #[serde(skip)]
    pub raised_radius: f64,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Wheels {
    /// The contact's half width, m: the drawn tyre's unless stated.
    #[serde(default)]
    pub half_width: Option<f64>,
    pub wheel_mass: f64,
    /// N, at the tyres: from `[published]` `rimpull`.
    #[serde(skip)]
    pub tractive_force: f64,
    /// Read off the mod's wheels: front and rear hub, per side.
    #[serde(skip)]
    pub left: [String; 2],
    #[serde(skip)]
    pub right: [String; 2],
}

/// A bucket from the mod, to find where a tool's edge sits.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Bucket {
    pub source: std::path::PathBuf,
    pub attacher: String,
    pub root: String,
    /// Its edge and heel in its attacher's frame, where its mesh misleads
    /// [`crate::tips::estimate`].
    pub tip: Option<crate::tips::Tip>,
}

/// What a loader's mod does not state: published figures. The rest is read
/// off the mod by [`rig`].
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Spec {
    #[serde(default)]
    pub claim: Vec<String>,
    /// From `[published]`.
    #[serde(skip)]
    pub operating_mass: f64,
    pub tool_mass: f64,
    /// `boom`, `lift_arm`, `coupler`.
    pub part_mass: BTreeMap<String, f64>,
    /// `lift`, `tilt`, `strut`.
    pub ram_mass: BTreeMap<String, f64>,
    /// Edge force each driven ram's bore is solved from, N.
    pub breakout: BTreeMap<String, f64>,
    /// The largest bore a solve may give, m.
    pub bore_limit: BTreeMap<String, f64>,
    /// How many cylinders each drawn driven ram stands for.
    pub cylinders: u32,
    /// `boom`, `lift_arm`, `coupler_tilt` → damping, friction, armature.
    pub pins: BTreeMap<String, [f64; 3]>,
    pub hinge_pin_height: f64,
    pub tipping_load: f64,
    pub com_height: f64,
    pub relief: f64,
    /// From `[published]`.
    #[serde(skip)]
    pub pump: f64,
    /// From `[published]`.
    #[serde(skip)]
    pub top_speed: f64,
    /// x from, x to, half width, top.
    pub belly: [f64; 4],
    pub bucket: Bucket,
    pub tracks: Option<Tracks>,
    pub wheels: Option<Wheels>,
    #[serde(skip)]
    pub lift_animation: String,
    #[serde(skip)]
    pub coupler: String,
    #[serde(skip)]
    pub attacher: String,
    #[serde(skip)]
    pub camera: String,
    #[serde(skip)]
    pub ram: Vec<RamSpec>,
}

/// Fill in what the mod states: the attacher, the coupler above it, the tool
/// that plays the lift, the cab camera, every ram, and the wheels.
fn rig(f: &Forge, mut spec: Spec) -> Result<Spec> {
    let v = &f.loaded.vehicle;
    let scene = &f.loaded.scene;
    let attacher = v.attachers.first().context("a loader has an attacher")?;
    let at = f.node(&attacher.node)?;
    let depth = |mut n: NodeId| {
        let mut d = 0;
        while let Some(p) = scene.node(n).parent {
            n = p;
            d += 1;
        }
        d
    };
    let coupler = v
        .tools
        .iter()
        .filter(|t| matches!(t.motion, Some(Motion::Rotation { .. })))
        .filter_map(|t| f.node(&t.node).ok().filter(|&n| scene.is_under(at, n)).map(|n| (depth(n), t, n)))
        .max_by_key(|c| c.0)
        .context("a rotating tool above the attacher")?;
    let (coupler_node, coupler_name) = (coupler.2, coupler.1.node.clone());
    let (name, animation) = v
        .animations
        .iter()
        .find(|(_, a)| {
            a.parts.len() >= 2
                && a.parts.iter().all(|p| {
                    p.start_rot.is_some() && f.node(&p.node).is_ok_and(|n| scene.is_under(coupler_node, n))
                })
        })
        .context("an animation turning the hinges above the coupler")?;
    spec.lift_animation = name.clone();
    let stages: Vec<(NodeId, &str)> = ["boom", "lift_arm"]
        .into_iter()
        .zip(&animation.parts)
        .filter_map(|(body, p)| f.node(&p.node).ok().map(|n| (n, body)))
        .collect();
    let body_of = |n: NodeId| -> String {
        if scene.is_under(n, coupler_node) {
            return "coupler".to_owned();
        }
        stages
            .iter()
            .rev()
            .find(|(s, _)| scene.is_under(n, *s))
            .map_or_else(|| "chassis_tilt".to_owned(), |(_, b)| (*b).to_owned())
    };
    spec.attacher = attacher.node.clone();
    spec.coupler = coupler_name;
    spec.camera = v.inside_camera.clone().context("a cab camera")?;

    let mut rams = Vec::new();
    for part in &v.parts {
        let Some(eye) = &part.reference_point else { continue };
        let (Ok(barrel), Ok(eye_node)) = (f.node(&part.node), f.node(eye)) else { continue };
        let (base, eye_body) = (body_of(barrel), body_of(eye_node));
        if eye_body == "chassis_tilt" {
            continue;
        }
        let name = match (eye_body.as_str(), part.rods.is_empty()) {
            ("coupler", _) => "tilt",
            (_, false) => "lift",
            _ => "strut",
        };
        let driven = name != "strut";
        rams.push(RamSpec {
            name: name.to_owned(),
            barrel: part.node.clone(),
            eye: eye.clone(),
            rod: part.rods.first().map(|r| r.node.clone()),
            base,
            eye_body,
            mass: *spec.ram_mass.get(name).with_context(|| format!("the mass of ram `{name}`"))?,
            count: driven.then_some(spec.cylinders),
            breakout: spec.breakout.get(name).copied(),
            bore_limit: spec.bore_limit.get(name).copied(),
            pulls_only: name == "tilt",
        });
    }
    let rank = |n: &str| ["lift", "tilt", "strut"].iter().position(|x| *x == n);
    rams.sort_by_key(|r| rank(&r.name));
    spec.ram = rams;

    // The physics wheels say where each side's line runs; on tracks, what FS
    // spins in that line are the rollers, and the one standing proud of them
    // is the drive sprocket.
    let mut sides: [Vec<(String, DVec3)>; 2] = [Vec::new(), Vec::new()];
    for wheel in &v.wheels {
        let p = f.pos(f.named(&wheel.repr)?);
        sides[usize::from(p.y < 0.0)].push((wheel.repr.clone(), p));
    }
    let by_x = |row: &mut Vec<(String, DVec3)>| row.sort_by(|a, b| b.1.x.total_cmp(&a.1.x));
    let names = |row: &[(String, DVec3)]| row.iter().map(|w| w.0.clone()).collect::<Vec<_>>();
    if let Some(t) = &mut spec.tracks {
        let mut raised: [String; 2] = Default::default();
        for (k, side) in sides.iter_mut().enumerate() {
            let y = side.first().context("a track has wheels")?.1.y;
            let mut row = Vec::new();
            for name in &v.speed_rotating {
                let p = f.pos(f.node(name)?);
                if (p.y - y).abs() < t.shoe_width / 2.0 {
                    row.push((name.clone(), p));
                }
            }
            let top = (0..row.len())
                .max_by(|&a, &b| row[a].1.z.total_cmp(&row[b].1.z))
                .context("a track has rollers")?;
            raised[k] = row.remove(top).0;
            by_x(&mut row);
            *side = row;
        }
        let points = f.points(f.node(&raised[0])?, &[]);
        let (lo, hi) = points.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| (a.min(p.z), b.max(p.z)));
        anyhow::ensure!(lo < hi, "{}: the drive sprocket `{}` draws nothing", f.machine.name, raised[0]);
        t.raised_radius = (hi - lo) / 2.0;
        t.raised = raised;
        t.left = names(&sides[0]);
        t.right = names(&sides[1]);
    }
    if let Some(w) = &mut spec.wheels {
        for side in &mut sides {
            by_x(side);
        }
        let pair = |row: Vec<String>| -> Result<[String; 2]> {
            row.try_into().map_err(|_| anyhow::anyhow!("a skid steer has two wheels a side"))
        };
        w.left = pair(names(&sides[0]))?;
        w.right = pair(names(&sides[1]))?;
    }
    Ok(spec)
}

/// One hinge of the lift linkage.
struct Stage {
    body: &'static str,
    node: NodeId,
    pivot: DVec3,
    axis: DVec3,
    sweep: f64,
}

/// The linkage's kinematics, from the drawn pose.
struct Linkage {
    stages: Vec<Stage>,
    pin: DVec3,
    tilt_axis: DVec3,
    tilt_range: [f64; 2],
}

fn turned(p: DVec3, centre: DVec3, axis: DVec3, angle: f64) -> DVec3 {
    centre + DQuat::from_axis_angle(axis.normalize(), angle) * (p - centre)
}

impl Linkage {
    fn read(f: &Forge, spec: &Spec) -> Result<Self> {
        let v = &f.loaded.vehicle;
        let animation = v.animations.get(&spec.lift_animation).context("the lift's <animation>")?;
        let mut stages = Vec::new();
        for (body, part) in ["boom", "lift_arm"].into_iter().zip(&animation.parts) {
            let (start, end) = part.start_rot.zip(part.end_rot).context("a lift part that turns")?;
            let delta = (end - start).to_array();
            let moved: Vec<usize> = (0..3).filter(|&i| delta[i].abs() > 1e-6).collect();
            let [i] = moved[..] else { bail!("animation part {} does not turn about one axis", part.node) };
            let local = [DVec3::X, DVec3::Y, DVec3::Z][i];
            let node = f.node(&part.node)?;
            stages.push(Stage {
                body,
                node,
                pivot: f.pos(node),
                axis: f.frame(node).rot * z_up(local),
                sweep: delta[i].to_radians(),
            });
        }
        if stages.len() != 2 {
            bail!("{}: a lift of two hinges", f.machine.name);
        }
        let coupler = f.node(&spec.coupler)?;
        let tool = v
            .tools
            .iter()
            .find(|t| v.node(&f.loaded.scene, &t.node) == Some(coupler))
            .context("the coupler's <movingTool>")?;
        let Some(Motion::Rotation { axis, min, max, .. }) = tool.motion else { bail!("the coupler is a hinge") };
        let local = [DVec3::X, DVec3::Y, DVec3::Z][axis];
        let (min, max) = min.zip(max).context("the coupler's stops")?;
        Ok(Self {
            stages,
            pin: f.pos(coupler),
            tilt_axis: f.frame(coupler).rot * z_up(local),
            tilt_range: [min.min(max), min.max(max)],
        })
    }

    /// World point `p`, drawn on `body`, with the lift at `lift` of its
    /// animation and the coupler at `tilt` radians.
    fn carry(&self, p: DVec3, body: &str, lift: f64, tilt: f64) -> DVec3 {
        if body == "chassis_tilt" {
            return p;
        }
        let last = self.stages.iter().position(|s| s.body == body).unwrap_or(self.stages.len() - 1);
        let mut point = p;
        let mut moved: Vec<(DVec3, DVec3, f64)> = Vec::new();
        for (i, stage) in self.stages.iter().enumerate() {
            let pivot = moved.iter().fold(stage.pivot, |at, &(c, a, s)| turned(at, c, a, s));
            let angle = stage.sweep * lift;
            if i <= last {
                point = turned(point, pivot, stage.axis, angle);
            }
            moved.push((pivot, stage.axis, angle));
        }
        if body == "coupler" {
            let pin = moved.iter().fold(self.pin, |at, &(c, a, s)| turned(at, c, a, s));
            point = turned(point, pin, self.tilt_axis, tilt);
        }
        point
    }

    /// The share of the animation that puts the coupler pin at `height`.
    fn top(&self, height: f64) -> f64 {
        if self.carry(self.pin, "lift_arm", 1.0, 0.0).z <= height {
            return 1.0;
        }
        let (mut lo, mut hi) = (0.0, 1.0);
        for _ in 0..60 {
            let mid = (lo + hi) / 2.0;
            if self.carry(self.pin, "lift_arm", mid, 0.0).z < height {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        lo
    }
}

/// The oil a loader's rams work in, at `relief` Pa.
pub(crate) const fn oil(relief: f64) -> Oil {
    Oil {
        relief,
        retract: RETRACT,
        bulk_modulus: BULK_MODULUS,
        line_volume: LINE_VOLUME,
        valve_delay: VALVE_DELAY,
        back_pressure: BACK_PRESSURE,
    }
}

/// A ram's solved sizing.
#[derive(Clone, Copy, Default)]
pub(crate) struct Solved {
    pub stroke: (f64, f64),
    pub bore: f64,
    pub count: f64,
    pub speed: f64,
    pub stiffness: f64,
}

impl Solved {
    pub(crate) fn head(&self) -> f64 {
        PI * (self.bore / 2.0).powi(2)
    }

    pub(crate) fn areas(&self) -> (f64, f64) {
        (self.head() * self.count, RETRACT * self.head() * self.count)
    }

    pub(crate) fn force(&self, relief: f64) -> (f64, f64) {
        let (extend, retract) = self.areas();
        (-relief * retract, relief * extend)
    }

    pub(crate) fn meter_kv(&self, relief: f64) -> f64 {
        self.force(relief).1 / (METER_SHARE * self.speed)
    }

    pub(crate) fn armature(&self, relief: f64) -> f64 {
        ROD_ARMATURE.max((self.meter_kv(relief) * TIMESTEP / METER_STEPS).round())
    }
}

/// The cutting edge and centre of the mod's own bucket, on this machine.
pub(crate) fn reference_bucket(f: &Forge, bucket: &Bucket, mount: &str) -> Result<(DVec3, DVec3)> {
    let options = Options { pose: StartPose::Authored, data_dirs: f.data.clone(), ..Options::default() };
    let loaded = assemble(&f.mods.join(&bucket.source), &options, &()).context("the reference bucket")?;
    let world: Vec<_> = loaded.scene.worlds().into_iter().map(affine_z_up).collect();
    let attacher = loaded
        .vehicle
        .node(&loaded.scene, &bucket.attacher)
        .context("the bucket's attacher")?;
    let root = loaded.vehicle.node(&loaded.scene, &bucket.root).context("the bucket's root")?;
    let frame = Frame::rigid(world[attacher.index()]);
    let visible = loaded.scene.visibility();
    let local: Vec<DVec3> = art::gather(&loaded.scene, &loaded.shapes, &world)
        .iter()
        .filter(|p| !p.collision && visible[p.node.index()] && loaded.scene.is_under(p.node, root))
        .flat_map(|p| p.positions.iter().map(|v| frame.local_point(*v)))
        .collect();
    let tip = match bucket.tip {
        Some(tip) => tip,
        None => crate::tips::estimate(&local).context("too little bucket geometry to find its edge")?,
    }
    .j();
    let (lo, hi) = local
        .iter()
        .fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, b), p| (a.min(*p), b.max(*p)));
    let mount = f.frame(f.node(mount)?);
    Ok((mount.point(tip), mount.point((lo + hi) / 2.0)))
}

struct Build<'s> {
    spec: &'s Spec,
    linkage: Linkage,
    top: f64,
    oil: Oil,
    edge: DVec3,
    bucket_cg: DVec3,
    /// `(body, kg, world point at rest)` of what the arm carries.
    carried: Vec<(String, f64, DVec3)>,
    /// `(kg, world point)` of what stays put.
    fixed: Vec<(f64, DVec3)>,
    solved: BTreeMap<String, Solved>,
}

/// Build a loader.
///
/// # Errors
/// The spec names a node the mod does not have, or a file cannot be written.
pub fn build(f: &mut Forge) -> Result<()> {
    let m = f.machine;
    let spec = &rig(f, m.loader.clone().context("a loader has a [loader] table")?)?;
    let linkage = Linkage::read(f, spec)?;
    let top = linkage.top(spec.hinge_pin_height);
    let (edge, bucket_cg) = reference_bucket(f, &spec.bucket, &spec.attacher)?;
    let oil = oil(spec.relief);
    let mut b =
        Build { spec, linkage, top, oil, edge, bucket_cg, carried: vec![], fixed: vec![], solved: BTreeMap::new() };
    claim(f, &b)?;
    let hoses = skins::discover(f);

    let chassis = f.add_body("chassis_tilt", None, Frame::IDENTITY);
    f.bodies[chassis].items.push(El::new("freejoint").with("name", "chassis_free"));
    let mut hull = Vec::new();
    for name in &m.carrier {
        let id = f.node(name)?;
        hull.extend(sweep(f, id, Frame::IDENTITY));
    }
    f.dress(chassis, &hull, "exc_brand");
    belly(f, chassis, spec.belly);
    let eye = f.pos(f.node(&spec.camera)?);
    f.bodies[chassis].items.push(
        El::new("camera")
            .with("name", "cab")
            .with("pos", v3(eye))
            .with("xyaxes", "0 -1 0  0.208 0 0.978")
            .with("fovy", "70"),
    );
    cab_levers(f, chassis);

    arm(f, &mut b, chassis)?;
    solve(f, &mut b)?;
    couple_lift(f, &b);
    rams(f, &mut b, chassis)?;
    let wheels = match (&spec.tracks, &spec.wheels) {
        (Some(t), None) => tracks(f, &mut b, chassis, t)?,
        (None, Some(w)) => hubs(f, &mut b, chassis, w)?,
        _ => bail!("{}: a loader has tracks or wheels", m.name),
    };

    let parts: f64 = spec.part_mass.values().sum();
    let moving = parts + spec.ram.iter().map(|r| r.mass).sum::<f64>() + wheels;
    let (lo, hi) = mass_box(&hull);
    let mass = spec.operating_mass - spec.tool_mass - moving;
    let mut inertial = Inertial::solid_box(mass, lo, hi);
    inertial.pos = balance(f, &b, mass)?;
    f.bodies[chassis].inertial = Some(inertial);

    servos(f, &b);
    drive(f, spec)?;
    skins::emit(f, &hoses);
    exhaust(f);
    if spec.tracks.is_some() {
        let track = spec.tracks.as_ref().context("tracks")?;
        let (file, pitch, height) = match crate::dozer::mod_track(f, true) {
            Some(own) => (crate::dozer::save_shoe(f, &own.shoe)?, own.pitch, own.size[2]),
            None => ("track/shoe.msh".to_owned(), shoe_pitch(f, track)?, TRACK_LINK),
        };
        f.assets.push(
            El::new("mesh")
                .with("name", "track_shoe")
                .with("file", file)
                .with("scale", format!("{pitch:.5} {} {height}", track.shoe_width)),
        );
    }
    masts(f);
    Ok(())
}

fn claim(f: &mut Forge, b: &Build) -> Result<()> {
    let spec = b.spec;
    for stage in &b.linkage.stages {
        f.claimed.insert(stage.node);
        f.owners.insert(stage.node, stage.body.to_owned());
    }
    let coupler = f.node(&spec.coupler)?;
    f.claimed.insert(coupler);
    f.owners.insert(coupler, "coupler".to_owned());
    for name in &spec.claim {
        let id = f.node(name)?;
        f.claimed.insert(id);
    }
    for ram in &spec.ram {
        let id = f.node(&ram.barrel)?;
        f.claimed.insert(id);
        f.owners.insert(id, format!("ram.{}.barrel", ram.name));
        if let Some(rod) = &ram.rod {
            let id = f.node(rod)?;
            f.claimed.insert(id);
            f.owners.insert(id, format!("ram.{}.rod", ram.name));
        }
    }
    for (node, _) in levers(f) {
        f.claimed.insert(node);
    }
    let names: Vec<&String> = match (&spec.tracks, &spec.wheels) {
        (Some(t), _) => t.left.iter().chain(&t.right).chain(&t.raised).collect(),
        (_, Some(w)) => w.left.iter().chain(&w.right).collect(),
        _ => Vec::new(),
    };
    for name in names {
        let id = f.named(name)?;
        f.claimed.insert(id);
    }
    Ok(())
}

fn belly(f: &mut Forge, chassis: usize, [x0, x1, half_y, top]: [f64; 4]) {
    let half = DVec3::new((x1 - x0) / 2.0, half_y, (top - 0.25) / 2.0);
    f.bodies[chassis].items.push(
        El::new("geom")
            .with("name", "hull")
            .with("type", "box")
            .with("pos", v3(DVec3::new((x0 + x1) / 2.0, 0.0, 0.25 + half.z)))
            .with("size", v3(half))
            .with("condim", "3")
            .with("friction", "0.8 0.005 0.0001")
            .with("group", "3")
            .with("rgba", "0.9 0.7 0.1 0.3")
            .with("contype", "2")
            .with("conaffinity", "3"),
    );
}

fn pin(spec: &Spec, joint: &str, axis: DVec3, range: (f64, f64)) -> Result<El> {
    let &[damping, friction, armature] = spec.pins.get(joint).with_context(|| format!("pin `{joint}`"))?;
    Ok(limited(hinge_joint(joint, axis, Hinge(damping, armature, Some(friction))), range.0, range.1))
}

fn part_mass(spec: &Spec, body: &str) -> Result<f64> {
    spec.part_mass.get(body).copied().with_context(|| format!("the mass of `{body}`"))
}

/// The linkage bodies down the animation, then the coupler and its mount.
fn arm(f: &mut Forge, b: &mut Build, chassis: usize) -> Result<()> {
    let spec = b.spec;
    let mut parent = chassis;
    for i in 0..b.linkage.stages.len() {
        let (body, node, pivot, axis, sweep_rad) = {
            let s = &b.linkage.stages[i];
            (s.body, s.node, s.pivot, s.axis, s.sweep)
        };
        let world = Frame { rot: DQuat::IDENTITY, pos: pivot };
        let index = f.add_body(body, Some(parent), world);
        let span = sweep_rad * b.top;
        let (lo, hi) = (span.min(0.0), span.max(0.0));
        // The leader carries the end stop; a follower's range is its
        // leader's with a margin, so the equality holds it, not a limit.
        let range = if i == 0 { (lo, hi) } else { (lo - 0.05, hi + 0.05) };
        let joint = pin(spec, body, axis, range)?;
        f.bodies[index].items.push(joint);
        let pieces = sweep(f, node, world);
        f.dress(index, &pieces, "exc_brand");
        let (blo, bhi) = mass_box(&pieces);
        let mass = part_mass(spec, body)?;
        f.bodies[index].inertial = Some(Inertial::solid_box(mass, blo, bhi));
        b.carried.push((body.to_owned(), mass, pivot + (blo + bhi) / 2.0));
        parent = index;
    }

    let node = f.node(&spec.coupler)?;
    let world = Frame { rot: DQuat::IDENTITY, pos: b.linkage.pin };
    let index = f.add_body("coupler", Some(parent), world);
    let [lo, hi] = b.linkage.tilt_range;
    let joint = pin(spec, "coupler_tilt", b.linkage.tilt_axis, (lo, hi))?;
    f.bodies[index].items.push(joint);
    let pieces = sweep(f, node, world);
    f.dress(index, &pieces, "exc_brand");
    let (blo, bhi) = mass_box(&pieces);
    let mass = part_mass(spec, "coupler")?;
    f.bodies[index].inertial = Some(Inertial::solid_box(mass, blo, bhi));
    b.carried.push(("coupler".to_owned(), mass, world.pos + (blo + bhi) / 2.0));

    // FS snaps a tool's input node onto this one: position and frame.
    let mount = f.frame(f.node(&spec.attacher)?);
    let attach = f.loaded.vehicle.attachers.first().context("a loader has an attacher")?;
    let relative = world.relative(mount);
    let name = format!("mount_{}", type_slug(&attach.joint_type));
    f.frame_fix = Some(crate::catalog::mount_frame_fix(mount, b.edge));
    let joint_type = attach.joint_type.clone();
    let sub_types = attach.sub_types.clone();
    f.ports.push(crate::tool::Port { joint_type, sub_types, site: name.clone(), tips: false });
    f.bodies[index].items.push(
        site(&name, relative.pos, 5, 0.05)
            .with("quat", quat(relative.rot))
            .with("rgba", "0 0.5 1 0.5"),
    );
    Ok(())
}

fn ram_length(f: &Forge, b: &Build, ram: &RamSpec, lift: f64, tilt: f64) -> Result<f64> {
    let origin = b.linkage.carry(f.pos(f.node(&ram.barrel)?), &ram.base, lift, tilt);
    let eye = b.linkage.carry(f.pos(f.node(&ram.eye)?), &ram.eye_body, lift, tilt);
    Ok((eye - origin).length())
}

/// Strokes over the joints' whole range; the driven rams' bores from breakout
/// at relief; rod speeds from the pump; oil-column stiffness.
fn solve(f: &Forge, b: &mut Build) -> Result<()> {
    let spec = b.spec;
    let [lo_c, hi_c] = b.linkage.tilt_range;
    let mut solved = BTreeMap::new();
    for ram in &spec.ram {
        let rest = ram_length(f, b, ram, 0.0, 0.0)?;
        let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
        for i in 0..=12 {
            for j in 0..=12 {
                let lift = b.top * f64::from(i) / 12.0;
                let tilt = lo_c + (hi_c - lo_c) * f64::from(j) / 12.0;
                let length = ram_length(f, b, ram, lift, tilt)?;
                lo = lo.min(length);
                hi = hi.max(length);
            }
        }
        solved.insert(ram.name.clone(), Solved { stroke: (lo - rest, hi - rest), ..Solved::default() });
    }
    // Virtual work at rest, bucket flat on the ground: ram force x its rate =
    // edge force x the edge's rate.
    let h = 1e-4;
    let at = |q: f64, tilting: bool| if tilting { (0.0, q) } else { (q, 0.0) };
    for ram in spec.ram.iter().filter(|r| r.breakout.is_some()) {
        let tilting = ram.name == "tilt";
        let ((l0, t0), (l1, t1)) = (at(h, tilting), at(-h, tilting));
        let rate = (ram_length(f, b, ram, l0, t0)? - ram_length(f, b, ram, l1, t1)?) / (2.0 * h);
        let (plus, minus) = (b.linkage.carry(b.edge, "coupler", l0, t0), b.linkage.carry(b.edge, "coupler", l1, t1));
        // Lifting lengthens the lift ram; curling back works whichever face
        // moves the tilt ram that way.
        let (ratio, extends) = if tilting {
            ((plus - minus).length() / (2.0 * h) / rate.abs(), rate < 0.0)
        } else {
            (((plus.z - minus.z) / (2.0 * h) / rate).abs(), rate > 0.0)
        };
        let count = f64::from(ram.count.context("a driven ram's count")?);
        let face = if extends { 1.0 } else { RETRACT };
        let force = ram.breakout.context("a driven ram's breakout")?;
        let area = force * ratio / (spec.relief * face * count);
        let limit = ram.bore_limit.context("a driven ram's bore limit")?;
        let s = solved.get_mut(&ram.name).context("solved above")?;
        s.bore = (2.0 * (area / PI).sqrt()).min(limit);
        s.count = count;
        // The pump fills one function's heads at full flow.
        s.speed = (spec.pump / (s.head() * count) * 1e4).round() / 1e4;
        s.stiffness = b.oil.column(s.head(), (s.stroke.1 - s.stroke.0) / 2.0) * count;
    }
    b.solved = solved;
    Ok(())
}

fn couple_lift(f: &mut Forge, b: &Build) {
    let lead = &b.linkage.stages[0];
    for stage in &b.linkage.stages[1..] {
        let ratio = (stage.sweep / lead.sweep * 1e6).round() / 1e6;
        let mut eq = joint_eq(&format!("{}_follows_{}", stage.body, lead.body), stage.body, Some(lead.body), [0.0, ratio, 0.0, 0.0, 0.0], true);
        eq.set("solref", "0.004 1");
        eq.set("solimp", "0.95 0.99 0.001");
        f.equality.push(eq);
    }
}

fn rams(f: &mut Forge, b: &mut Build, chassis: usize) -> Result<()> {
    let spec = b.spec;
    for r in &spec.ram {
        let barrel = f.node(&r.barrel)?;
        let origin = f.pos(barrel);
        let eye = f.pos(f.node(&r.eye)?);
        // Half at each end, each riding its own body.
        b.carried.push((r.base.clone(), r.mass / 2.0, origin));
        b.carried.push((r.eye_body.clone(), r.mass / 2.0, eye));
        let base = if r.base == "chassis_tilt" { chassis } else { f.body(&r.base).context("a ram's base")? };
        let rod = r.rod.as_deref().map(|n| f.node(n)).transpose()?;
        let s = *b.solved.get(&r.name).context("a solved ram")?;
        let driven = r.breakout.map(|_| (s.armature(spec.relief), s.force(spec.relief)));
        ram::place(
            f,
            &Cylinder {
                name: &r.name,
                barrel,
                rod,
                origin,
                eye,
                base,
                eye_body: &r.eye_body,
                ball: false,
                mass: r.mass,
                stroke: Some(s.stroke),
                fit: FIT,
                driven,
                keep: None,
            },
        )?;
    }
    Ok(())
}

fn servos(f: &mut Forge, b: &Build) {
    for r in b.spec.ram.iter().filter(|r| r.breakout.is_some()) {
        let Some(s) = b.solved.get(&r.name) else { continue };
        let (pull, push) = s.force(b.spec.relief);
        ram::servo(
            f,
            &Servo {
                function: &r.name,
                ram: &r.name,
                speed: s.speed,
                retract: s.speed,
                stroke: s.stroke,
                stiffness: s.stiffness,
                force: (pull, if r.pulls_only { 0.0 } else { push }),
                areas: s.areas(),
                meter_kv: s.meter_kv(b.spec.relief),
                oil: &b.oil,
            },
        );
    }
}

/// `com_height` up, and fore and aft where the machine, arm at full reach
/// with the bucket on, just tips onto its front line under the published
/// load. On wheels, no further back than leaves the front axle its share.
fn balance(f: &Forge, b: &Build, chassis_mass: f64) -> Result<DVec3> {
    let spec = b.spec;
    let front = match (&spec.tracks, &spec.wheels) {
        (Some(t), _) => t.left.first().context("rollers")?,
        (_, Some(w)) => &w.left[0],
        _ => bail!("a loader has tracks or wheels"),
    };
    let tip_x = f.pos(f.named(front)?).x;
    let (mut reach, mut lift) = (f64::NEG_INFINITY, 0.0);
    for k in 0..=40 {
        let q = b.top * f64::from(k) / 40.0;
        let x = b.linkage.carry(b.bucket_cg, "coupler", q, 0.0).x;
        if x >= reach {
            (reach, lift) = (x, q);
        }
    }
    let held: f64 = b
        .carried
        .iter()
        .map(|(body, m, at)| m * (tip_x - b.linkage.carry(*at, body, lift, 0.0).x))
        .sum::<f64>()
        + b.fixed.iter().map(|(m, at)| m * (tip_x - at.x)).sum::<f64>();
    let tipping = (spec.tipping_load + spec.tool_mass) * (reach - tip_x);
    let mut x = tip_x - (tipping - held) / chassis_mass;
    if let Some(w) = &spec.wheels {
        let total = chassis_mass
            + b.carried.iter().map(|c| c.1).sum::<f64>()
            + b.fixed.iter().map(|c| c.0).sum::<f64>()
            + spec.tool_mass;
        let rear_x = f.pos(f.named(&w.left[1])?).x;
        let rest: f64 = b
            .carried
            .iter()
            .map(|(body, m, at)| m * (b.linkage.carry(*at, body, 0.0, 0.0).x - rear_x))
            .sum::<f64>()
            + b.fixed.iter().map(|(m, at)| m * (at.x - rear_x)).sum::<f64>()
            + spec.tool_mass * (b.linkage.carry(b.bucket_cg, "coupler", 0.0, 0.0).x - rear_x);
        x = x.max(rear_x + (FRONT_AXLE_SHARE * total * (tip_x - rear_x) - rest) / chassis_mass);
    }
    Ok(DVec3::new(x, 0.0, spec.com_height))
}

fn shoe_pitch(f: &Forge, t: &Tracks) -> Result<f64> {
    Ok(track_outline(f, t, &t.left, &t.raised[0])?.1)
}

fn track_outline(f: &Forge, t: &Tracks, row: &[String], raised: &str) -> Result<(Vec<belt::Point>, f64)> {
    let front = f.pos(f.named(row.first().context("rollers")?)?);
    let rear = f.pos(f.named(row.last().context("rollers")?)?);
    let drive = f.pos(f.named(raised)?);
    let wheel = |p: DVec3, steel: f64| ((p.x, p.z), steel + TRACK_LINK / 2.0);
    // Teeth half into the belt.
    let wheels = [
        wheel(front, front.z - TRACK_LINK),
        wheel(drive, t.raised_radius - TRACK_LINK / 2.0),
        wheel(rear, rear.z - TRACK_LINK),
    ];
    Ok(belt::outline(&wheels, t.link_pitch))
}

/// Every roller the belt runs under is a ground contact at its axle's
/// height. Returns their mass.
fn tracks(f: &mut Forge, b: &mut Build, chassis: usize, t: &Tracks) -> Result<f64> {
    let spec = b.spec;
    let mut total = 0.0;
    let count = (t.left.len() + t.right.len()) as f64;
    let drag = TRACK_DRAG_FRACTION * spec.operating_mass * 9.81;
    let mut synced: Vec<(String, String, f64)> = Vec::new();
    for (k, (side, row)) in [("left", &t.left), ("right", &t.right)].into_iter().enumerate() {
        let driven_r = f.pos(f.named(row.last().context("rollers")?)?).z;
        for (i, name) in row.iter().enumerate() {
            let role = match i {
                0 => "idler".to_owned(),
                _ if i + 1 == row.len() => "sprocket".to_owned(),
                _ => format!("roller{i}"),
            };
            let id = f.named(name)?;
            let pos = f.pos(id);
            let body_name = format!("{side}_{role}");
            track_wheel(f, chassis, &body_name, pos, pos.z, false, 0.0);
            let body = f.body(&body_name).context("just added")?;
            if let Some(inertial) = &mut f.bodies[body].inertial {
                inertial.mass = t.roller_mass;
            }
            let ratio = pos.z / driven_r;
            for item in &mut f.bodies[body].items {
                if item.tag == "joint" {
                    item.set("frictionloss", format!("{:.4}", drag * driven_r / count * ratio));
                    let damping = TRACK_DAMPING_SHARE * drag * driven_r / (spec.top_speed / driven_r);
                    item.set("damping", format!("{:.4}", damping / count * ratio * ratio));
                    item.set("armature", format!("{:.4}", TRACK_ARMATURE / count * ratio * ratio));
                } else if item.attr("name").is_some_and(|n| n.ends_with("_tread")) {
                    item.set("user", format!("{}", t.shoe_width / 2.0));
                }
            }
            total += t.roller_mass;
            b.fixed.push((t.roller_mass, pos));
            let at = Frame { rot: DQuat::IDENTITY, pos };
            let pieces = sweep(f, id, at);
            f.dress(body, &pieces, "exc_brand");
            if role != "sprocket" {
                synced.push((side.to_owned(), format!("{body_name}_spin"), (ratio * 1e6).round() / 1e6));
            }
        }
        // The drive sprocket above the row: off the ground, turning with the
        // belt, which wraps it and the end rollers.
        let id = f.named(&t.raised[k])?;
        let pos = f.pos(id);
        let at = Frame { rot: DQuat::IDENTITY, pos };
        let drive = f.add_body(&format!("{side}_drive"), Some(chassis), at);
        f.bodies[drive].inertial =
            Some(Inertial { pos: DVec3::ZERO, mass: DRIVE_MASS, diagonal: DVec3::new(0.6, 1.0, 0.6) });
        f.bodies[drive].items.push(hinge_joint(&format!("{side}_drive_spin"), DVec3::Y, Hinge(1.0, 0.05, None)));
        let pieces = sweep(f, id, at);
        f.dress(drive, &pieces, "exc_brand");
        total += DRIVE_MASS;
        b.fixed.push((DRIVE_MASS, pos));
        synced.push((side.to_owned(), format!("{side}_drive_spin"), (t.raised_radius / driven_r * 1e6).round() / 1e6));

        // The mod's own belt, where it bakes one; else round the wheels.
        let ring = match crate::dozer::mod_track(f, side == "left") {
            Some(own) => own.ring,
            None => track_outline(f, t, row, &t.raised[k])?.0,
        };
        let y = f.pos(f.named(&row[0])?).y;
        let shoe_paint = crate::dozer::belt_paint(f)?;
        for (i, (x, z, heading)) in belt::links(&ring).into_iter().enumerate() {
            f.worldbody.push(
                El::new("body")
                    .with("name", format!("shoe_{side}_{i:02}"))
                    .with("mocap", "true")
                    .with("pos", format!("{x:.5} {y:.5} {z:.5}"))
                    .with("euler", format!("0 {:.5} 0", -heading))
                    .child_el(
                        El::new("geom")
                            .with("type", "mesh")
                            .with("mesh", "track_shoe")
                            .with("material", &shoe_paint)
                            .with("contype", "0")
                            .with("conaffinity", "0")
                            .with("group", "1"),
                    ),
            );
        }
    }
    for (side, joint, ratio) in synced {
        f.equality.push(joint_eq(
            &format!("{side}_track_sync_{joint}"),
            &format!("{side}_sprocket_spin"),
            Some(&joint),
            [0.0, ratio, 0.0, 0.0, 0.0],
            true,
        ));
    }
    Ok(total)
}

fn tyre_radius(f: &Forge, hub: &str) -> Result<f64> {
    f.loaded
        .vehicle
        .wheels
        .iter()
        .find(|w| w.repr == hub)
        .and_then(|w| w.radius)
        .with_context(|| format!("{}: no radius for `{hub}`", f.machine.name))
}

/// Each side's two hubs, chained: the rear driven, the front synced 1:1.
/// Returns their mass.
fn hubs(f: &mut Forge, b: &mut Build, chassis: usize, w: &Wheels) -> Result<f64> {
    let radius = tyre_radius(f, &w.left[0])?;
    for (side, row) in [("left", &w.left), ("right", &w.right)] {
        for (role, name) in ["idler", "sprocket"].into_iter().zip(row) {
            let id = f.named(name)?;
            let pos = f.pos(id);
            b.fixed.push((w.wheel_mass, pos));
            let hub = format!("{side}_{role}");
            let at = Frame { rot: DQuat::IDENTITY, pos };
            let body = f.add_body(&hub, Some(chassis), at);
            f.bodies[body].items.push(hinge_joint(&format!("{hub}_spin"), DVec3::Y, SKID_HUB));
            let pieces = sweep(f, id, at);
            let (lo, hi) = mass_box(&pieces);
            f.bodies[body].inertial = Some(Inertial::solid_box(w.wheel_mass, lo, hi));
            f.dress(body, &pieces, "exc_tracks");
            // As wide as the tyre is drawn, so the soil bears it on its tread.
            let drawn = crate::tyres::drawn_half_width(f, body, DVec3::Y, radius);
            let half = w.half_width.or(drawn.map(|d| d.0)).unwrap_or(TYRE_CONTACT_HALF_WIDTH);
            let middle = drawn.map_or(0.0, |d| d.1);
            f.note("loader", &hub, format!("contact ellipsoid r {radius:.3} m, half width {half:.3} m"), "the mod's `<physics radius>`; the drawn tyre's width beyond 0.7 r");
            f.bodies[body].items.push(
                El::new("geom")
                    .with("name", format!("{hub}_tread"))
                    .with("type", "ellipsoid")
                    .with("pos", format!("0 {middle:.5} 0"))
                    .with("size", format!("{radius:.5} {radius:.5} {half:.5}"))
                    .with("zaxis", "0 1 0")
                    .with("density", "0")
                    .with("rgba", "0.95 0.45 0.10 0.45")
                    .with("group", "4")
                    .with("condim", "3")
                    .with("friction", SKID_TYRE_FRICTION)
                    .with("user", format!("{half:.4}"))
                    .with("contype", "2")
                    .with("conaffinity", "3"),
            );
        }
        f.equality.push(joint_eq(
            &format!("{side}_track_sync_{side}_idler_spin"),
            &format!("{side}_sprocket_spin"),
            Some(&format!("{side}_idler_spin")),
            [0.0, 1.0, 0.0, 0.0, 0.0],
            true,
        ));
    }
    Ok(4.0 * w.wheel_mass)
}

/// One side's rate for the top speed at full lever, torque to pull the
/// machine's weight between them; on wheels, a brake on each hub.
fn drive(f: &mut Forge, spec: &Spec) -> Result<()> {
    let (radius, torque, brake) = match (&spec.tracks, &spec.wheels) {
        (Some(t), _) => {
            let r = f.pos(f.named(t.left.last().context("rollers")?)?).z;
            (r, (TRACTION * spec.operating_mass * 9.81 / 2.0 * r).round(), None)
        }
        (_, Some(w)) => {
            let r = tyre_radius(f, &w.left[0])?;
            let whole = (w.tractive_force * r / 100.0).round() * 100.0;
            (r, (whole / 2.0).round(), Some((BRAKE_SHARE * whole / 1000.0).round() * 1000.0))
        }
        _ => bail!("a loader has tracks or wheels"),
    };
    let w = (spec.top_speed / radius * 1e4).round() / 1e4;
    for side in ["left", "right"] {
        f.actuator.push(
            El::new("velocity")
                .with("name", format!("function.track_{side}"))
                .with("joint", format!("{side}_sprocket_spin"))
                .with("kv", TRACK_KV.to_string())
                .with("ctrlrange", format!("{} {w}", -w))
                .with("forcerange", format!("{} {torque}", -torque)),
        );
    }
    if let Some(hold) = brake {
        for hub in ["left_sprocket", "right_sprocket", "left_idler", "right_idler"] {
            f.actuator.push(
                El::new("damper")
                    .with("name", format!("brake.{hub}"))
                    .with("joint", format!("{hub}_spin"))
                    .with("kv", BRAKE_KV)
                    .with("ctrlrange", "0 1")
                    .with("forcerange", format!("{} {hold}", -hold)),
            );
        }
    }
    Ok(())
}
