//! The wheel loader class: a rear frame carrying the cab and engine, a front
//! frame articulated on it carrying the lift arms, a rear axle that rocks,
//! and a linkage that tilts the tool. The importer reads all of that off the
//! mod ([`adopt`]); these rules name what earth-sim binds, drive the rams with
//! oil, and add the drive, brakes and tyres no mod states.

use std::collections::BTreeMap;

use anyhow::{Context, Result, bail, ensure};
use glam::DVec3;
use i3d_to_mjcf::rig::{JointKind, JointRole, Rig};
use serde::Deserialize;

use crate::adopt::{self, Feel};
use crate::el::El;
use crate::excavator::{cab_levers, exhaust, levers, masts, site, type_slug};
use crate::forge::{Forge, Inertial, quat, v3};
use crate::loader::{Bucket, FIT, Solved, oil, reference_bucket};
use crate::ram::{self, Cylinder, Servo};
use crate::skins;

const FEEL: Feel = Feel {
    damping: 2000.0,
    armature: 20.0,
    min_mass: 20.0,
};
const HUB_DAMPING: f64 = 8.0;
const HUB_ARMATURE: f64 = 4.0;
const HUB_FRICTION: f64 = 200.0;
const TYRE_FRICTION: &str = "1 0.005 0.0001";
const TYRE_CONTACT_HALF_WIDTH: f64 = 0.035;
const BRAKE_KV: &str = "5e7";
const STEER_KP: f64 = 2.0e7;
const STEER_LAG: f64 = 0.08;

/// One driven ram's figures.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RamFigures {
    /// m.
    pub bore: f64,
    /// How many cylinders the drawn one stands for.
    pub count: u32,
    /// kg, all of them.
    pub mass: f64,
}

/// What a wheel loader's mod does not state: published figures.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Spec {
    /// Pa.
    pub relief: f64,
    /// m³/s at full flow: from `[published]`.
    #[serde(skip)]
    pub pump: f64,
    /// `lift`, `tilt`.
    pub rams: BTreeMap<String, RamFigures>,
    /// kg, each, tyre and rim.
    pub wheel_mass: f64,
    /// N·m the steering rams turn the front frame with.
    pub steer_torque: f64,
    /// rad the mod's stops on the tilt linkage are widened by either way.
    #[serde(default)]
    pub linkage_slack: f64,
    /// rad, the coupler's stop dumping: where the bucket is dumped as far as
    /// the maker's at full lift. None: the tilt ram's stroke stops it.
    #[serde(default)]
    pub dump_stop: Option<f64>,
    /// s the arm takes to come down from full lift, empty, let down on its
    /// own weight. None: the pump runs it down.
    #[serde(default)]
    pub lower_time: Option<f64>,
    pub bucket: Bucket,
}

/// The parts of the importer's rig this class names.
struct Found {
    front: usize,
    coupler: usize,
    rams: Vec<Ram>,
}

/// A driven ram as the mod draws it.
struct Ram {
    name: &'static str,
    barrel: String,
    rod: Option<String>,
    eye: String,
    eye_body: String,
    stroke: (f64, f64),
}

/// Build a wheel loader.
///
/// # Errors
/// The mod lacks a part a wheel loader has, or a file cannot be written.
pub fn build(f: &mut Forge) -> Result<()> {
    let spec = f
        .machine
        .wheel_loader
        .clone()
        .context("a wheel loader has a [wheel_loader] table")?;
    let mut rig = adopt::read(f)?;
    let found = shape(f, &mut rig)?;
    let (edge, _) = reference_bucket(f, &spec.bucket, &attacher(f)?.node)?;

    adopt::claim(f, &rig);
    for ram in &found.rams {
        for (node, part) in [(Some(&ram.barrel), "barrel"), (ram.rod.as_ref(), "rod")] {
            let Some(node) = node else { continue };
            let id = f.node(node)?;
            f.claimed.insert(id);
            f.owners.insert(id, format!("ram.{}.{part}", ram.name));
        }
    }
    for (node, _) in levers(f) {
        f.claimed.insert(node);
    }
    let hoses = skins::discover(f);
    let index = adopt::adopt(f, &rig, FEEL)?;

    let chassis = index[0];
    f.bodies[chassis]
        .items
        .insert(0, El::new("freejoint").with("name", "chassis_free"));
    if let Some(camera) = f.loaded.vehicle.inside_camera.clone() {
        let eye = f.bodies[chassis].world.local_point(f.pos(f.node(&camera)?));
        f.bodies[chassis].items.push(
            El::new("camera")
                .with("name", "cab")
                .with("pos", v3(eye))
                .with("xyaxes", "0 -1 0  0.208 0 0.978")
                .with("fovy", "70"),
        );
    }
    cab_levers(f, chassis);
    mount(f, index[found.coupler], edge)?;
    let oil = oil(spec.relief);
    for r in &found.rams {
        place_ram(f, &spec, &oil, r, index[found.front])?;
    }
    wheels(f, &spec)?;
    drive(f)?;
    steer(f, &spec, &rig)?;
    skins::emit(f, &hoses);
    exhaust(f);
    masts(f);
    weigh(f)
}

/// Weigh the frames so the machine with its bucket is the published
/// operating weight: the mod's component masses are a game's.
fn weigh(f: &mut Forge) -> Result<()> {
    let m = f.machine;
    let Some(published) = m.published.mass else { return Ok(()) };
    let bucket = m.tool_mass().unwrap_or(0.0);
    let total: f64 = f.bodies.iter().filter_map(|b| b.inertial.as_ref().map(|i| i.mass)).sum();
    let frames: Vec<usize> = ["chassis_tilt", "front_frame"].iter().filter_map(|n| f.body(n)).collect();
    let framed: f64 = frames.iter().filter_map(|&b| f.bodies[b].inertial.as_ref().map(|i| i.mass)).sum();
    let want = published - bucket - (total - framed);
    anyhow::ensure!(want > 0.2 * framed, "{}: its parts outweigh the published {published:.0} kg less its bucket", m.name);
    let k = want / framed;
    for b in frames {
        if let Some(i) = &mut f.bodies[b].inertial {
            i.mass *= k;
            i.diagonal *= k;
        }
    }
    f.note("wheel_loader", "chassis_tilt", format!("frames weighed ×{k:.3}: {framed:.0} → {want:.0} kg"), format!("[published] mass {published:.0} kg less its {bucket:.0} kg bucket (tools.toml)"));
    Ok(())
}

fn attacher<'a>(f: &Forge<'a>) -> Result<&'a i3d_to_mjcf::vehicle::Attacher> {
    f.loaded
        .vehicle
        .attachers
        .first()
        .context("a wheel loader has an attacher")
}

/// Name what earth-sim binds, take out FS's levelling stand-ins and the rams
/// the oil will drive, and turn each joint the way earth-sim reads it.
fn shape(f: &Forge, rig: &mut Rig) -> Result<Found> {
    let joint_of = |rig: &Rig, role: &dyn Fn(&JointRole) -> bool| -> Vec<(usize, usize)> {
        rig.bodies
            .iter()
            .enumerate()
            .flat_map(|(b, body)| {
                body.joints
                    .iter()
                    .enumerate()
                    .map(move |(j, joint)| (b, j, joint))
            })
            .filter(|(_, _, j)| role(&j.role))
            .map(|(b, j, _)| (b, j))
            .collect()
    };
    let root = rig.bodies[0].name.clone();
    rig.rename_body(&root, "chassis_tilt");

    // The frame the articulation turns: + yaws it left.
    let &[(front, j)] = joint_of(rig, &|r| *r == JointRole::Steer).as_slice() else {
        bail!("a wheel loader has one articulation");
    };
    let name = rig.bodies[front].name.clone();
    rig.rename_body(&name, "front_frame");
    let old = rig.bodies[front].joints[j].name.clone();
    adopt::rename_joint(rig, &old, "articulation")?;
    if rig.bodies[front].joints[j].axis.z < 0.0 {
        adopt::flip(rig, "articulation")?;
    }

    // The boom: the operator's joint that hangs from the front frame.
    let tools = joint_of(rig, &|r| matches!(r, JointRole::Tool { .. }));
    let &(boom, j) = tools
        .iter()
        .find(|&&(b, _)| rig.bodies[b].parent == Some(front))
        .context("a boom on the front frame")?;
    let name = rig.bodies[boom].name.clone();
    rig.rename_body(&name, "boom");
    let old = rig.bodies[boom].joints[j].name.clone();
    adopt::rename_joint(rig, &old, "boom")?;

    // FS holds the tool level against the boom with parts that turn back as
    // much as it turns; the linkage does that here.
    let levelling: Vec<usize> = (0..rig.bodies.len())
        .filter(|&b| b != boom && rig.is_under(b, boom))
        .filter(|&b| {
            rig.bodies[b].joints.iter().any(|j| {
                rig.couplings.iter().any(|c| {
                    c.follower == j.name
                        && c.leader == "boom"
                        && (c.poly[0].abs() - 1.0).abs() < 0.02
                        && c.poly[1..].iter().all(|k| k.abs() < 0.02)
                })
            })
        })
        .collect();
    for &gone in &levelling {
        let parent = rig.bodies[gone]
            .parent
            .context("a levelling part's parent")?;
        for b in 0..rig.bodies.len() {
            if rig.bodies[b].parent == Some(gone) {
                adopt::rehang(rig, b, parent);
            }
        }
    }

    // The coupler: the operator's joint further out on the boom.
    let &(coupler, j) = tools
        .iter()
        .find(|&&(b, _)| b != boom && rig.is_under(b, boom) && !levelling.contains(&b))
        .context("a coupler on the boom")?;
    let name = rig.bodies[coupler].name.clone();
    rig.rename_body(&name, "coupler");
    let old = rig.bodies[coupler].joints[j].name.clone();
    adopt::rename_joint(rig, &old, "coupler_tilt")?;
    // Its stops are the ram's now: FS's were against the levelled frame.
    rig.bodies[coupler].joints[j].range = None;
    // The linkage's between them are the mod's for its own animation, short
    // of where the tilt ram takes it: widened by the spec's slack, so the
    // ram's stroke is the stop and the links still keep to their branch.
    let slack = f.machine.wheel_loader.as_ref().map_or(0.0, |w| w.linkage_slack);
    for b in 0..rig.bodies.len() {
        if b != boom && b != coupler && rig.is_under(b, boom) && !levelling.contains(&b) {
            for joint in &mut rig.bodies[b].joints {
                if let (JointKind::Hinge, Some([lo, hi])) = (joint.kind, joint.range) {
                    joint.range = Some([lo - slack, hi + slack]);
                }
            }
        }
    }

    // + raises the boom; + dumps the tool, its edge going down.
    let at = |rig: &Rig, b: usize| rig.bodies[b].frame.pos;
    let (bj, cj) = (
        rig.bodies[boom].joints[0].clone(),
        rig.bodies[coupler].joints[j].clone(),
    );
    if bj.axis.cross(at(rig, coupler) - bj.pos).z < 0.0 {
        adopt::flip(rig, "boom")?;
    }
    let edge_dir = DVec3::X;
    if cj.axis.cross(edge_dir).z > 0.0 {
        adopt::flip(rig, "coupler_tilt")?;
    }
    if let Some(stop) = f.machine.wheel_loader.as_ref().and_then(|w| w.dump_stop) {
        rig.bodies[coupler].joints[j].range = Some([-std::f64::consts::PI, stop]);
    }

    // The driven rams: those on the front frame. The one that lifts the boom
    // is the lift; the other works the linkage.
    let mut rams = Vec::new();
    let mut gone = levelling;
    for part in f.loaded.vehicle.parts.iter().filter(|p| !p.rods.is_empty()) {
        let (Some(barrel), Some(eye)) = (f.node(&part.node).ok(), part.reference_point.as_deref())
        else {
            continue;
        };
        let Some(b) = rig.body_of(barrel) else {
            continue;
        };
        if rig.bodies[b].parent != Some(front) {
            continue;
        }
        let eye_body = adopt::body_of(rig, f, f.node(eye)?).context("a ram's eye body")?;
        let name = if eye_body == boom { "lift" } else { "tilt" };
        let rod = &part.rods[0].node;
        let rod_body = rig.body_of(f.node(rod)?).context("a ram's rod body")?;
        let [lo, hi] = rig.bodies[rod_body]
            .joints
            .iter()
            .find(|j| j.kind == JointKind::Slide)
            .and_then(|j| j.range)
            .context("a ram's stroke")?;
        rams.push(Ram {
            name,
            barrel: part.node.clone(),
            rod: Some(rod.clone()),
            eye: eye.to_owned(),
            eye_body: rig.bodies[eye_body].name.clone(),
            stroke: (lo, hi),
        });
        gone.extend([b, rod_body]);
    }
    ensure!(
        rams.iter().filter(|r| r.name == "lift").count() == 1
            && rams.iter().filter(|r| r.name == "tilt").count() == 1,
        "{}: a lift and a tilt ram on the front frame, found {:?}",
        f.machine.name,
        rams.iter().map(|r| r.name).collect::<Vec<_>>()
    );

    // The wheels: rear driven, front synced, each side.
    for w in &f.loaded.vehicle.wheels {
        let node = f.node(&w.repr)?;
        let b = rig
            .body_of(node)
            .with_context(|| format!("the wheel `{}`", w.repr))?;
        let side = if rig.bodies[b].frame.pos.y > 0.0 {
            "left"
        } else {
            "right"
        };
        let role = if rig.is_under(b, front) {
            "idler"
        } else {
            "sprocket"
        };
        let name = rig.bodies[b].name.clone();
        let hub = format!("{side}_{role}");
        ensure!(
            rig.body(&hub).is_none(),
            "{}: two wheels at {hub}",
            f.machine.name
        );
        rig.rename_body(&name, &hub);
    }
    if let Some(axle) = (0..rig.bodies.len()).find(|&b| {
        rig.bodies[b].parent == Some(0)
            && rig.bodies[b]
                .joints
                .iter()
                .any(|j| j.role == JointRole::Compliance)
    }) {
        let name = rig.bodies[axle].name.clone();
        rig.rename_body(&name, "rear_axle");
    }

    // Names first, then indices: a prune moves them.
    let keep = |rig: &Rig, b: usize| rig.bodies[b].name.clone();
    let (front, coupler) = (keep(rig, front), keep(rig, coupler));
    gone.sort_unstable();
    gone.dedup();
    adopt::prune(rig, &gone);
    let find = |n: &str| rig.body(n).with_context(|| format!("`{n}` after pruning"));
    Ok(Found {
        front: find(&front)?,
        coupler: find(&coupler)?,
        rams,
    })
}

/// The site a tool's input snaps to, on the coupler.
fn mount(f: &mut Forge, coupler: usize, edge: DVec3) -> Result<()> {
    let attach = attacher(f)?.clone();
    let mount = f.frame(f.node(&attach.node)?);
    let relative = f.bodies[coupler].world.relative(mount);
    let name = format!("mount_{}", type_slug(&attach.joint_type));
    f.frame_fix = Some(crate::catalog::mount_frame_fix(mount, edge));
    f.ports.push(crate::tool::Port {
        joint_type: attach.joint_type,
        sub_types: attach.sub_types,
        site: name.clone(),
        tips: false,
    });
    f.bodies[coupler].items.push(
        site(&name, relative.pos, 5, 0.05)
            .with("quat", quat(relative.rot))
            .with("rgba", "0 0.5 1 0.5"),
    );
    Ok(())
}

fn place_ram(f: &mut Forge, spec: &Spec, oil: &ram::Oil, r: &Ram, base: usize) -> Result<()> {
    let figures = spec
        .rams
        .get(r.name)
        .with_context(|| format!("[wheel_loader.rams.{}]", r.name))?;
    let mut s = Solved {
        stroke: r.stroke,
        bore: figures.bore,
        count: f64::from(figures.count),
        ..Solved::default()
    };
    s.speed = (spec.pump / (s.head() * s.count) * 1e4).round() / 1e4;
    s.stiffness = oil.column(s.head(), (s.stroke.1 - s.stroke.0) / 2.0) * s.count;
    let barrel = f.node(&r.barrel)?;
    let rod = r.rod.as_deref().map(|n| f.node(n)).transpose()?;
    let (origin, eye) = (f.pos(barrel), f.pos(f.node(&r.eye)?));
    ram::place(
        f,
        &Cylinder {
            name: r.name,
            barrel,
            rod,
            origin,
            eye,
            base,
            eye_body: &r.eye_body,
            ball: false,
            mass: figures.mass,
            stroke: Some(s.stroke),
            fit: FIT,
            driven: Some((s.armature(spec.relief), s.force(spec.relief))),
            keep: None,
        },
    )?;
    ram::servo(
        f,
        &Servo {
            function: r.name,
            ram: r.name,
            speed: s.speed,
            retract: s.speed,
            stroke: s.stroke,
            stiffness: s.stiffness,
            force: s.force(spec.relief),
            areas: s.areas(),
            meter_kv: s.meter_kv(spec.relief),
            oil,
        },
    );
    // The pump runs a rod in faster than out, through its smaller face. An
    // arm let down comes on its own weight, metered out of the head side, and
    // takes no oil: at the pump's rate it came down in 6.3 s, not the 3 a
    // loader takes.
    let mut areas = s.areas();
    let mut retract = (spec.pump / areas.1 * 1e4).round() / 1e4;
    if r.name == "lift"
        && let Some(t) = spec.lower_time
    {
        retract = ((s.stroke.1 - s.stroke.0) / t * 1e4).round() / 1e4;
        areas.1 = 0.0;
    }
    let (servo, meter) = (format!("function.{}", r.name), format!("ram.{}.meter", r.name));
    for a in &mut f.actuator {
        let name = a.attr("name").map(str::to_owned);
        if name.as_deref() == Some(servo.as_str()) {
            a.set("user", format!("{:.6e} {:.6e} {}", areas.0, areas.1, oil.back_pressure));
        }
        if [Some(servo.as_str()), Some(meter.as_str())].contains(&name.as_deref()) {
            a.set("ctrlrange", format!("{} {}", -retract, s.speed));
        }
    }
    Ok(())
}

const HUBS: [&str; 4] = [
    "left_sprocket",
    "right_sprocket",
    "left_idler",
    "right_idler",
];

fn tyre(f: &Forge, hub: &str) -> Result<(f64, f64)> {
    let node = f
        .owners
        .iter()
        .find(|(_, b)| *b == hub)
        .map(|(n, _)| *n)
        .context("a hub's node")?;
    let name = &f.loaded.scene.node(node).name;
    let wheel = f
        .loaded
        .vehicle
        .wheels
        .iter()
        .find(|w| f.node(&w.repr).ok() == Some(node))
        .with_context(|| format!("the wheel `{name}`"))?;
    let radius = wheel
        .radius
        .with_context(|| format!("{name}: no tyre radius"))?;
    let width = wheel
        .width
        .with_context(|| format!("{name}: no tyre width"))?;
    Ok((radius, width))
}

/// Each hub's mass, spin and tread. The mod draws only rims (its tyres are
/// the base game's, by size): the tyre rules make it one ([`crate::tyres`]).
fn wheels(f: &mut Forge, spec: &Spec) -> Result<()> {
    for hub in HUBS {
        let (radius, width) = tyre(f, hub)?;
        let b = f.body(hub).with_context(|| format!("the hub `{hub}`"))?;
        let spin = format!("{hub}_spin");
        let mut axis = DVec3::Y;
        for item in &mut f.bodies[b].items {
            if item.tag == "joint" && item.attr("name") == Some(spin.as_str()) {
                item.set("damping", HUB_DAMPING.to_string());
                item.set("armature", HUB_ARMATURE.to_string());
                item.set("frictionloss", HUB_FRICTION.to_string());
                if let Some(a) = item.attr("axis") {
                    let v: Vec<f64> = a
                        .split_whitespace()
                        .filter_map(|x| x.parse().ok())
                        .collect();
                    axis = DVec3::new(v[0], v[1], v[2]);
                }
            }
        }
        // The tyre sits on the rim: its middle across, wherever the hub's
        // origin is.
        let rim: Vec<DVec3> = f.bodies[b]
            .art
            .values()
            .flat_map(|m| m.positions.iter().map(|p| DVec3::from(p.map(f64::from))))
            .filter(|p| (*p - axis * p.dot(axis)).length() > radius * 0.3)
            .collect();
        let across: Vec<f64> = rim.iter().map(|p| p.dot(axis)).collect();
        let middle = if across.is_empty() {
            0.0
        } else {
            (across.iter().copied().fold(f64::INFINITY, f64::min)
                + across.iter().copied().fold(f64::NEG_INFINITY, f64::max))
                / 2.0
        };
        let rim_radius = rim
            .iter()
            .map(|p| (*p - axis * p.dot(axis)).length())
            .fold(0.0, f64::max)
            .min(radius * 0.8);
        let centre = axis * middle;
        let zaxis = v3(axis);
        f.bodies[b].inertial = Some(Inertial {
            pos: centre,
            mass: spec.wheel_mass,
            diagonal: {
                let spin = spec.wheel_mass * (radius * radius + rim_radius * rim_radius) / 2.0;
                let tip = spec.wheel_mass
                    * (3.0 * (radius * radius + rim_radius * rim_radius) + width * width)
                    / 12.0;
                let a = axis.abs();
                DVec3::splat(tip) + a * (spin - tip)
            },
        });
        f.bodies[b].items.push(
            El::new("geom")
                .with("name", format!("{hub}_tread"))
                .with("type", "ellipsoid")
                .with("pos", v3(centre))
                .with(
                    "size",
                    format!("{radius:.5} {radius:.5} {TYRE_CONTACT_HALF_WIDTH:.5}"),
                )
                .with("zaxis", zaxis)
                .with("density", "0")
                .with("rgba", "0.95 0.45 0.10 0.45")
                .with("group", "4")
                .with("condim", "3")
                .with("friction", TYRE_FRICTION)
                .with("user", format!("{:.4}", width / 2.0))
                .with("contype", "2")
                .with("conaffinity", "3"),
        );
    }
    Ok(())
}

/// The four hubs on one tendon at the top speed, the tractive force at the
/// tyres; a brake on each hub.
fn drive(f: &mut Forge) -> Result<()> {
    let mut tendon = El::new("fixed").with("name", "drive_forward");
    for hub in HUBS {
        tendon.children.push(
            El::new("joint")
                .with("joint", format!("{hub}_spin"))
                .with("coef", "0.25"),
        );
    }
    f.tendon.push(tendon);
    // Its force, speed and brakes' hold are the tyre rules' ([`crate::tyres`]).
    f.actuator.push(
        El::new("velocity")
            .with("name", "function.drive")
            .with("tendon", "drive_forward"),
    );
    for hub in HUBS {
        f.actuator.push(
            El::new("damper")
                .with("name", format!("brake.{hub}"))
                .with("joint", format!("{hub}_spin"))
                .with("kv", BRAKE_KV)
                .with("ctrlrange", "0 1"),
        );
    }
    Ok(())
}

/// The articulation as an oil column at the mod's rate, held within its stops.
fn steer(f: &mut Forge, spec: &Spec, rig: &Rig) -> Result<()> {
    let joint = rig
        .bodies
        .iter()
        .flat_map(|b| &b.joints)
        .find(|j| j.name == "articulation")
        .context("the articulation")?;
    let [lo, hi] = joint.range.context("the articulation's stops")?;
    let rate = if joint.speed > 0.0 { joint.speed } else { 0.5 };
    let torque = spec.steer_torque;
    f.actuator.push(
        El::new("intvelocity")
            .with("name", "function.steer")
            .with("joint", "articulation")
            .with("ctrlrange", format!("{:.4} {rate:.4}", -rate))
            .with("actrange", format!("{lo:.5} {hi:.5}"))
            .with("kp", STEER_KP.to_string())
            .with("kv", (STEER_KP * STEER_LAG).to_string())
            .with("forcerange", format!("{} {torque}", -torque)),
    );
    Ok(())
}
