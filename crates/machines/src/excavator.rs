//! The excavator class: a carrier on wheels or tracks, a slewing house, an arm
//! of hinges closed by rods, a four-bar to the bucket.

use std::collections::HashMap;
use std::f64::consts::PI;

use anyhow::{Context, Result};
use i3d_to_mjcf::i3d::NodeId;
use i3d_to_mjcf::math::{Frame, z_up};
use i3d_to_mjcf::vehicle::Motion;
use glam::{DMat3, DQuat, DVec3};

use crate::belt;
use crate::el::El;
use crate::forge::{Forge, Inertial, Placed, along, mass_box, quat, v3};
use crate::skins;
use crate::{Link, Machine, Ram, Track};

const MIN_BODY_MASS: f64 = 5.0;
/// Same attacher type within this distance on one body is one mount.
const MOUNT_MERGE: f64 = 0.02;
const HUB_MASS: f64 = 120.0;
/// A wheeled hub's half width as a share of its tyre's radius, where its own
/// pieces are narrower: a 0.56 m tyre 0.5 m wide.
const HUB_WIDTH_SHARE: f64 = 0.45;
const SOLREF: &str = "0.002 1";
const SOLIMP: &str = "0.95 0.99 0.001";
const STEER_SOLREF: &str = "0.005 1";

/// Main relief, Pa.
const RELIEF: f64 = 35.0e6;
/// A track's shoe and link, m: inside its wheels' `radius`, which FS states
/// to where the track meets the ground.
const TRACK_LINK: f64 = 0.07;
/// How far FS's load pose stands from the built one before it is written as
/// the machine's start, rad.
const START_APART: f64 = 1e-3;
/// A sprocket's top speed where its machine states no travel speed, rad/s.
const TRACK_SPROCKET_SPEED: f64 = 2.5;
/// A track's rolling resistance and most pull, as shares of the weight on it.
const TRACK_DRAG_FRACTION: f64 = 0.06;
const TRACK_TRACTION: f64 = 1.0;
const TRACK_TREAD_HALF_WIDTH: f64 = 0.05;
const TYRE_CONTACT_HALF_WIDTH: f64 = 0.035;
const TREAD_FRICTION: &str = "2 0.005 0.0001";
const TRACK_FRICTION: &str = "0.8 0.005 0.0001";
const STEER_MAX: f64 = 25.0 * PI / 180.0;
const STEER_JOINT_MAX: f64 = 40.0 * PI / 180.0;
const STEER_RATE: f64 = 40.0 * PI / 180.0;
const STEER_WHEEL_TURN: f64 = 725.0 * PI / 180.0;

/// Damping, armature and friction of a hinge.
#[derive(Clone, Copy)]
pub(crate) struct Hinge(pub f64, pub f64, pub Option<f64>);

pub(crate) const WHEEL: Hinge = Hinge(4000.0, 800.0, Some(12000.0));
const WHEEL_DRIVE: Hinge = Hinge(8.0, 4.0, Some(20000.0));
const STEER_WHEEL: Hinge = Hinge(2.0, 0.05, Some(2.0));
const STEER_CMD: Hinge = Hinge(8.0, 0.2, Some(1.0));
const STEER_AXLE: Hinge = Hinge(200.0, 8.0, Some(20.0));
const FRONT_AXLE: Hinge = Hinge(2000.0, 20.0, Some(500.0));

const fn arm_hinge(joint: &str) -> Hinge {
    match joint.as_bytes() {
        b"function.swing" => Hinge(5000.0, 150.0, Some(3000.0)),
        b"function.boom" => Hinge(4000.0, 600.0, None),
        b"function.knuckle" => Hinge(150_000.0, 600.0, None),
        b"function.stick" => Hinge(3000.0, 40.0, Some(15000.0)),
        b"function.curl" => Hinge(1500.0, 25.0, Some(8000.0)),
        b"link.coupler" => Hinge(150.0, 3.0, None),
        _ => Hinge(200.0, 4.0, None),
    }
}

/// A ram's plant: slide damping, friction, armature; rod speed and oil column.
struct RamPlant {
    damping: f64,
    friction: f64,
    armature: f64,
    speed: f64,
    kp: f64,
    bore: f64,
    rod: f64,
    count: f64,
    lag: Option<(u32, f64)>,
}

fn ram_plant(role: &str) -> Result<RamPlant> {
    let p = |damping, friction, armature, speed, kp, bore, rod, count, lag| RamPlant {
        damping, friction, armature, speed, kp, bore, rod, count, lag,
    };
    Ok(match role {
        // One slide stands for two barrels.
        "boom" => p(1.6e6, 30000.0, 60.0, 0.30, 1.2e7, 0.130, 0.090, 2.0, Some((80, 0.08))),
        "knuckle" => p(8.0e5, 15000.0, 30.0, 0.20, 1.2e7, 0.160, 0.110, 1.0, None),
        "stick" => p(1.8e5, 10000.0, 30.0, 0.30, 1.0e7, 0.140, 0.100, 1.0, Some((80, 0.08))),
        "curl" => p(1.15e5, 8000.0, 30.0, 0.32, 9.0e6, 0.125, 0.090, 1.0, Some((70, 0.07))),
        other => anyhow::bail!("no plant for a `{other}` ram"),
    })
}

/// `(retract, extend)` relief force of a ram, N.
fn relief(p: &RamPlant, scale: f64) -> (f64, f64) {
    let thousand = |f: f64| (f / 1000.0).round() * 1000.0;
    let bore = PI / 4.0 * p.bore * p.bore;
    let annulus = PI / 4.0 * (p.bore * p.bore - p.rod * p.rod);
    (
        thousand(-thousand(p.count * annulus * RELIEF) * scale),
        thousand(thousand(p.count * bore * RELIEF) * scale),
    )
}

pub(crate) fn hinge_joint(name: &str, axis: DVec3, h: Hinge) -> El {
    let mut j = El::new("joint")
        .with("name", name)
        .with("type", "hinge")
        .with("axis", v3(axis))
        .with("damping", h.0.to_string())
        .with("armature", h.1.to_string());
    if let Some(friction) = h.2 {
        j = j.with("frictionloss", friction.to_string());
    }
    j
}

pub(crate) fn limited(j: El, lo: f64, hi: f64) -> El {
    j.with("limited", "true").with("range", format!("{lo:.6} {hi:.6}"))
}

pub(crate) fn site(name: &str, pos: DVec3, group: u32, size: f64) -> El {
    El::new("site")
        .with("name", name)
        .with("pos", v3(pos))
        .with("group", group.to_string())
        .with("size", size.to_string())
}

/// `wheelLoader` to `wheel_loader`.
pub(crate) fn type_slug(joint_type: &str) -> String {
    let mut out = String::new();
    for c in joint_type.chars() {
        if c.is_uppercase() {
            out.push('_');
            out.extend(c.to_lowercase());
        } else {
            out.push(c);
        }
    }
    out.trim_start_matches('_').to_owned()
}

/// An FS tool's hinge: its axis in the node's frame, its stops about rest,
/// and where FS loads it (`startRot`) about rest.
fn tool_hinge(f: &Forge, node: &str) -> Option<(DVec3, Option<[f64; 2]>, Option<f64>)> {
    let v = &f.loaded.vehicle;
    let target = v.node(&f.loaded.scene, node)?;
    v.tools.iter().find_map(|tool| {
        if v.node(&f.loaded.scene, &tool.node) != Some(target) {
            return None;
        }
        let Some(Motion::Rotation { axis, min, max, start, .. }) = tool.motion else {
            return None;
        };
        let local = match axis {
            0 => DVec3::X,
            1 => DVec3::Y,
            _ => DVec3::Z,
        };
        // About the pose the arm is built in, the i3d's own: `startRot` is
        // where FS loads the tool, not where the i3d has it.
        let rest = f.loaded.scene.node(target).rotation[axis.min(2)].to_radians();
        let stops = min.zip(max).map(|(a, b)| {
            let (a, b) = (a - rest, b - rest);
            [a.min(b), a.max(b)]
        });
        Some((z_up(local), stops, start.map(|a| a - rest)))
    })
}

fn rotate_about(point: DVec3, origin: DVec3, axis: DVec3, angle: f64) -> DVec3 {
    origin + DQuat::from_axis_angle(axis.normalize(), angle) * (point - origin)
}

/// How far a rod travels about rest as its eye swings on a hinge, with 3 cm spare.
fn slide_travel(rest: f64, base: DVec3, eye: DVec3, origin: DVec3, axis: DVec3, range: [f64; 2]) -> (f64, f64) {
    let (mut lo, mut hi) = (rest, rest);
    for i in 0..=17 {
        let q = if i == 17 { 0.0 } else { range[0] + (range[1] - range[0]) * f64::from(i) / 16.0 };
        let length = (rotate_about(eye, origin, axis, q) - base).length();
        lo = lo.min(length);
        hi = hi.max(length);
    }
    (lo - rest - 0.03, hi - rest + 0.03)
}

/// The elbow of a two-bar chain, on the side nearer `prefer`.
fn two_bar(pin: DVec3, len1: f64, far: DVec3, len2: f64, axis: DVec3, prefer: DVec3) -> Option<DVec3> {
    let axis = axis.normalize();
    let d_vec = far - pin;
    let along_axis = d_vec.dot(axis);
    let perp = d_vec - axis * along_axis;
    let d = perp.length();
    if d < 1e-9 {
        return None;
    }
    let u = perp / d;
    let v = axis.cross(u);
    let cos = (len1 * len1 + d * d + along_axis * along_axis - len2 * len2) / (2.0 * len1 * d);
    if !(-1.000_000_1..=1.000_000_1).contains(&cos) {
        return None;
    }
    let t = cos.clamp(-1.0, 1.0).acos();
    let at = |s: f64| pin + (u * s.cos() + v * s.sin()) * len1;
    let (a, b) = (at(t), at(-t));
    Some(if (a - prefer).length() <= (b - prefer).length() { a } else { b })
}

/// Travel of a ram whose rod rides the four-bar's follower link.
struct FourBar {
    base: DVec3,
    eye: DVec3,
    pin1: DVec3,
    pin2: DVec3,
    pin_h: DVec3,
    driver: DVec3,
    axis: DVec3,
    range: [f64; 2],
}

impl FourBar {
    fn travel(&self, rest: f64) -> Option<(f64, f64)> {
        let axis = self.axis.normalize();
        let len1 = (self.pin2 - self.pin1).length();
        let len2 = (self.pin_h - self.pin2).length();
        if len1 < 1e-6 || len2 < 1e-6 {
            return None;
        }
        let v0 = self.pin2 - self.pin1;
        let flat = v0 - axis * v0.dot(axis);
        if flat.length() < 1e-6 {
            return None;
        }
        let e1 = flat.normalize();
        let e2 = axis.cross(e1);
        let angle = |p: DVec3| {
            let rel = p - self.pin1;
            rel.dot(e2).atan2(rel.dot(e1))
        };
        let sweep = |end: f64| {
            let mut prefer = self.pin2;
            let mut out = Vec::new();
            for i in 1..=24 {
                let q = end * f64::from(i) / 24.0;
                let h = rotate_about(self.pin_h, self.driver, axis, q);
                let Some(pin2) = two_bar(self.pin1, len1, h, len2, axis, prefer) else { break };
                prefer = pin2;
                let turn = angle(pin2) - angle(self.pin2);
                out.push((rotate_about(self.eye, self.pin1, axis, turn) - self.base).length());
            }
            out
        };
        let mut lengths = vec![rest];
        lengths.extend(sweep(self.range[0]));
        lengths.extend(sweep(self.range[1]));
        let lo = lengths.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = lengths.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        Some((lo - rest - 0.03, hi - rest + 0.03))
    }
}

/// Quartic coefficients of the inner and outer kingpin against a centre angle.
fn ackermann(wheelbase: f64, track: f64) -> ([f64; 5], [f64; 5]) {
    let n = 400;
    let (mut xs, mut inner, mut outer) = (Vec::new(), Vec::new(), Vec::new());
    for i in 0..n {
        let delta = STEER_MAX * (2.0 * f64::from(i) / f64::from(n - 1) - 1.0);
        let k = delta.tan() / wheelbase;
        xs.push(delta);
        if k.abs() < 1e-6 {
            inner.push(delta);
            outer.push(delta);
        } else {
            let radius = 1.0 / k;
            inner.push((wheelbase / (radius - track / 2.0)).atan());
            outer.push((wheelbase / (radius + track / 2.0)).atan());
        }
    }
    (fit_quartic(&xs, &inner), fit_quartic(&xs, &outer))
}

pub(crate) fn fit_quartic(xs: &[f64], ys: &[f64]) -> [f64; 5] {
    let mut a = [[0.0; 6]; 5];
    for (&x, &y) in xs.iter().zip(ys) {
        let row = [1.0, x, x * x, x * x * x, x * x * x * x];
        for i in 0..5 {
            for j in 0..5 {
                a[i][j] += row[i] * row[j];
            }
            a[i][5] += row[i] * y;
        }
    }
    for i in 0..5 {
        let pivot = (i..5).max_by(|&p, &q| a[p][i].abs().total_cmp(&a[q][i].abs())).unwrap_or(i);
        if a[pivot][i].abs() < 1e-18 {
            return [0.0, 1.0, 0.0, 0.0, 0.0];
        }
        a.swap(i, pivot);
        let diag = a[i][i];
        a[i].iter_mut().for_each(|c| *c /= diag);
        let source = a[i];
        for (k, row) in a.iter_mut().enumerate() {
            if k != i {
                let factor = row[i];
                row.iter_mut().zip(source).for_each(|(c, s)| *c -= factor * s);
            }
        }
    }
    std::array::from_fn(|i| a[i][5])
}

fn poly(c: [f64; 5]) -> String {
    format!("{:.7} {:.7} {:.7} {:.7} {:.7}", c[0], c[1], c[2], c[3], c[4])
}

pub(crate) fn joint_eq(name: &str, joint1: &str, joint2: Option<&str>, c: [f64; 5], active: bool) -> El {
    let mut e = El::new("joint").with("name", name).with("joint1", joint1);
    if let Some(j) = joint2 {
        e = e.with("joint2", j);
    }
    e = e.with("polycoef", poly(c)).with("solref", STEER_SOLREF);
    if !active {
        e = e.with("active", "false");
    }
    e
}

/// A prepared arm link.
struct Prepared<'m> {
    link: &'m Link,
    origin: Frame,
    world: Frame,
    pieces: Vec<Placed>,
}

/// Build an excavator.
///
/// # Errors
/// The spec names a node the mod does not have, or a file cannot be written.
pub fn build(f: &mut Forge) -> Result<()> {
    let m: &Machine = f.machine;
    claim(f)?;
    let hoses = skins::discover(f);
    let chassis = f.add_body("chassis_tilt", None, Frame::IDENTITY);
    f.bodies[chassis].items.push(El::new("freejoint").with("name", "chassis_free"));

    let carrier_mass = m.carrier_mass.context("an excavator states its carrier mass")?;
    let upper = m.upper_mass.context("an excavator states its upper mass")?;
    let wheels = match &m.track {
        Some(track) => {
            tracks(f, chassis, track, carrier_mass)?;
            None
        }
        None => Some(wheeled(f, chassis, carrier_mass)?),
    };
    let prepared = arm(f, upper)?;
    rams(f)?;
    for (name, body) in &m.collision {
        let Some(b) = f.body(body) else { continue };
        let Ok(node) = f.named(name) else { continue };
        let anchor = f.bodies[b].world;
        f.claimed.remove(&node);
        let pieces = f.collect(node, anchor, true);
        f.claimed.insert(node);
        f.add_collision(b, &pieces)?;
    }
    contract_sites(f, &prepared)?;
    exhaust(f);
    closures(f)?;
    actuators(f, wheels.as_ref())?;
    sensors(f);
    masts(f);
    skins::emit(f, &hoses);
    Ok(())
}

/// Every node that owns a body, so sweeps of art stop there.
fn claim(f: &mut Forge) -> Result<()> {
    let m = f.machine;
    for link in &m.link {
        let id = f.node(&link.mesh)?;
        f.claimed.insert(id);
        f.owners.entry(id).or_insert_with(|| link.body.clone());
    }
    for node in m.wheels.keys() {
        let id = f.node(node)?;
        f.claimed.insert(id);
    }
    if let Some(track) = &m.track {
        for node in track.left.iter().chain(&track.right) {
            let id = f.node(node)?;
            f.claimed.insert(id);
        }
        for link in &f.loaded.vehicle.crawler_nodes {
            if let Ok(id) = f.node(link) {
                f.claimed.insert(id);
            }
        }
        if let Ok(id) = f.node("crawler") {
            f.claimed.insert(id);
        }
        // A belt drawn pad by pad is laid as our shoes.
        let pads = crate::pads::belts(f);
        f.claimed.extend(pads);
    }
    for node in &m.carrier {
        let id = f.node(node)?;
        f.claimed.insert(id);
    }
    if let Some(axle) = &m.axle {
        let id = f.node(&axle.node)?;
        f.claimed.insert(id);
    }
    for ram in &m.ram {
        let Ok(base) = f.node(&ram.part) else { continue };
        f.claimed.insert(base);
        f.owners.insert(base, format!("ram.{}.barrel", ram.role));
        let rods: Vec<String> = f
            .loaded
            .vehicle
            .parts
            .iter()
            .find(|p| p.node == ram.part)
            .map(|p| p.rods.iter().map(|r| r.node.clone()).collect())
            .unwrap_or_default();
        for rod in rods {
            if let Ok(id) = f.node(&rod) {
                f.claimed.insert(id);
                f.owners.insert(id, format!("ram.{}.rod", ram.role));
            }
        }
    }
    for name in m.collision.keys() {
        if let Ok(id) = f.named(name) {
            f.claimed.insert(id);
        }
    }
    if let Some(wheel) = &m.steering_wheel
        && let Ok(id) = f.node(wheel) {
            f.claimed.insert(id);
        }
    for (node, _) in levers(f) {
        f.claimed.insert(node);
    }
    Ok(())
}

/// A cab lever's motions: input, axis, degrees at -1 and +1.
pub(crate) type Motions = Vec<(&'static str, usize, f64, f64)>;

pub(crate) fn levers(f: &Forge) -> Vec<(NodeId, Motions)> {
    let input = |key: &str| -> Option<&'static str> {
        Some(match key {
            "AXIS_CRANE_ARM" => "lx",
            "AXIS_CRANE_ARM2" => "ly",
            "AXIS_CRANE_ARM3" => "ry",
            "AXIS_CRANE_ARM4" => "rx",
            "AXIS_FRONTLOADER_ARM" => "ly",
            "AXIS_FRONTLOADER_TOOL" => "rx",
            "AXIS_FRONTLOADER_TOOL2" => "lx",
            "speedDir" => "travel",
            "combinedPedalLeft" => "track_left",
            "combinedPedalRight" => "track_right",
            _ => return None,
        })
    };
    let mut out: Vec<(NodeId, Motions)> = Vec::new();
    for dash in &f.loaded.vehicle.dashboards {
        let key = if dash.value == "movingTool" { dash.axis.as_deref().unwrap_or("") } else { &dash.value };
        let Some(what) = input(key) else { continue };
        if f.machine.steering_wheel.as_deref() == Some(dash.node.as_str()) {
            continue;
        }
        let Ok(node) = f.node(&dash.node) else { continue };
        let (axis, lo, hi) = match dash.rot_axis {
            Some(axis) => (axis, dash.min_rot[0], dash.max_rot[0]),
            None => {
                let get = |v: &[f64], k: usize| v.get(k).copied().unwrap_or(0.0);
                let axis = (0..3)
                    .max_by(|&a, &b| {
                        let span = |k| (get(&dash.max_rot, k) - get(&dash.min_rot, k)).abs();
                        span(a).total_cmp(&span(b))
                    })
                    .unwrap_or(0);
                (axis, get(&dash.min_rot, axis), get(&dash.max_rot, axis))
            }
        };
        if (lo - hi).abs() < f64::EPSILON {
            continue;
        }
        match out.iter_mut().find(|(n, _)| *n == node) {
            Some((_, motions)) => motions.push((what, axis, lo, hi)),
            None => out.push((node, vec![(what, axis, lo, hi)])),
        }
    }
    out
}

/// Art of `node`, swept though `node` is itself claimed.
pub(crate) fn sweep(f: &mut Forge, node: NodeId, anchor: Frame) -> Vec<Placed> {
    f.claimed.remove(&node);
    let pieces = f.collect(node, anchor, false);
    f.claimed.insert(node);
    pieces
}

/// The wheeled carrier's facts the actuators need.
struct Wheeled {
    drive_torque: f64,
    steer: bool,
    /// The oscillating axle's joint, if it has one.
    axle: Option<String>,
}

fn wheeled(f: &mut Forge, chassis: usize, carrier_mass: f64) -> Result<Wheeled> {
    let m = f.machine;
    let identity = Frame::IDENTITY;
    let mut pieces = Vec::new();
    for name in &m.carrier {
        let node = f.node(name)?;
        pieces.extend(sweep(f, node, identity));
    }
    let carried = (carrier_mass - HUB_MASS * m.wheels.len() as f64).max(MIN_BODY_MASS);
    let (lo, hi) = mass_box(&pieces);
    let inertial = match &m.axle {
        None => Inertial::solid_box(carried, lo, hi),
        Some(axle) => {
            // The welded carrier's box, axle in it, with the axle's own mass
            // taken out at the axle's centre.
            let node = f.node(&axle.node)?;
            let axle_pieces = sweep(f, node, identity);
            let mut all = pieces.clone();
            all.extend(axle_pieces.iter().copied());
            let (lo, hi) = mass_box(&all);
            let (alo, ahi) = mass_box(&axle_pieces);
            let rest = (carried - axle.mass).max(MIN_BODY_MASS);
            let mut i = Inertial::solid_box(rest, lo, hi);
            i.pos = (carried * (lo + hi) - axle.mass * (alo + ahi)) / (2.0 * rest);
            i
        }
    };
    f.bodies[chassis].inertial = Some(inertial);
    f.dress(chassis, &pieces, "exc_brand");

    let mut hubs: Vec<(String, NodeId, DVec3)> = Vec::new();
    for (node, body) in &m.wheels {
        let id = f.node(node)?;
        hubs.push((body.clone(), id, f.pos(id)));
    }
    let mean = |side: &str| {
        let set: Vec<DVec3> = hubs.iter().filter(|h| h.0.contains(side)).map(|h| h.2).collect();
        (!set.is_empty()).then(|| set.iter().copied().sum::<DVec3>() / set.len() as f64)
    };
    let (front, rear) = (mean("front"), mean("rear"));
    let mut steer = false;
    if let (Some(front), Some(rear)) = (front, rear) {
        let lefts: Vec<&(String, NodeId, DVec3)> = hubs.iter().filter(|h| h.0.contains("front")).collect();
        let wheelbase = (front.x - rear.x).abs();
        let track = if lefts.len() == 2 { (lefts[0].2.y - lefts[1].2.y).abs() } else { (2.0 * lefts[0].2.y).abs() };
        if wheelbase > 0.1 && track > 0.1 {
            steering(f, wheelbase, track);
            steer = true;
        }
        let dummy = f.add_body("steer_cmd", Some(chassis), Frame { rot: DQuat::IDENTITY, pos: front });
        let j = limited(hinge_joint("steer_cmd", DVec3::Z, STEER_CMD), -STEER_MAX, STEER_MAX);
        f.bodies[dummy].items.push(j);
        f.bodies[dummy].inertial = Some(Inertial { pos: DVec3::ZERO, mass: 0.01, diagonal: DVec3::splat(1e-5) });
    }

    // The oscillating axle carries the pair of wheels at its end of the
    // machine: the EWR170E's is its front, the R924's (its mod's third
    // component) its rear.
    let (mut front_parent, mut rear_parent) = (chassis, chassis);
    let mut axle_joint = None;
    if let Some(axle) = &m.axle {
        let node = f.node(&axle.node)?;
        let at = f.pos(node);
        let rear = matches!((front, rear), (Some(fr), Some(re)) if (at.x - re.x).abs() < (at.x - fr.x).abs());
        let end = if rear { "rear" } else { "front" };
        let world = Frame { rot: DQuat::IDENTITY, pos: at };
        let body = f.add_body(&format!("{end}_axle"), Some(chassis), world);
        let joint = format!("{end}_axle_oscillate");
        let j = limited(hinge_joint(&joint, DVec3::X, FRONT_AXLE), -axle.range, axle.range);
        axle_joint = Some(joint);
        f.bodies[body].items.push(j);
        let pieces = sweep(f, node, world);
        let (lo, hi) = mass_box(&pieces);
        f.bodies[body].inertial = Some(Inertial::solid_box(axle.mass, lo, hi));
        f.dress(body, &pieces, "exc_brand");
        if rear {
            rear_parent = body;
        } else {
            front_parent = body;
        }
    }

    let radius = f
        .loaded
        .vehicle
        .wheels
        .iter()
        .find_map(|w| w.radius)
        .or(m.tyre_radius)
        .or_else(|| {
            // The mod states none: the drawn tyre's, half its height.
            let points = f.points(hubs.first()?.1, &[]);
            let (lo, hi) = points.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| (a.min(p.z), b.max(p.z)));
            (hi > lo).then(|| ((hi - lo) / 2.0 * 1e3).round() / 1e3)
        })
        .context("a wheeled machine's mod states no tyre radius and draws no tyre: state `tyre_radius`")?;
    let radius_from = if f.loaded.vehicle.wheels.iter().any(|w| w.radius.is_some()) {
        "the mod's `<wheel><physics radius>`"
    } else if m.tyre_radius.is_some() {
        "the spec's `tyre_radius`"
    } else {
        "the drawn tyre, half its height (the mod states none)"
    };
    f.note("excavator", "wheels", format!("tyre radius {radius:.3} m"), radius_from);
    for (body_name, id, pos) in hubs {
        let (hub, steer_joint) = match body_name.as_str() {
            "wheel_rear_left" => ("left_sprocket", "left_steer_rear"),
            "wheel_rear_right" => ("right_sprocket", "right_steer_rear"),
            "wheel_front_left" => ("left_idler", "left_steer"),
            "wheel_front_right" => ("right_idler", "right_steer"),
            other => anyhow::bail!("{}: no hub for `{other}`", m.name),
        };
        let parent = if body_name.contains("front") { front_parent } else { rear_parent };
        let world = Frame { rot: DQuat::IDENTITY, pos };
        let body = f.add_body(&body_name, Some(parent), world);
        let turn = limited(hinge_joint(steer_joint, DVec3::Z, STEER_AXLE), -STEER_JOINT_MAX, STEER_JOINT_MAX);
        f.bodies[body].items.push(turn);
        f.bodies[body].items.push(hinge_joint(&format!("{hub}_spin"), DVec3::Y, WHEEL_DRIVE));
        let art_frame = Frame { rot: f.frame(id).rot, pos };
        let pieces = sweep(f, id, art_frame);
        let own: Vec<Placed> = pieces.iter().copied().filter(|p| f.is_own(p)).collect();
        let (lo, hi) = mass_box(&own);
        // A hub weighs as its tyre: a solid of the tyre's radius about its
        // spin axis, as wide as its own pieces or a share of its radius. Off
        // its own pieces alone (the mod's tyre is not the hub's) the
        // EWR170E's and the R924's hubs were 20 cm boxes, 0.8 kg m2 about
        // their spin for a tyre's 25: braked down 20 deg their wheels
        // chattered against the brakes and the machine slid on at 1 to 4 m/s.
        let half = (0.5 * (hi.y - lo.y)).max(HUB_WIDTH_SHARE * radius);
        f.bodies[body].inertial =
            Some(Inertial::solid_box(HUB_MASS, DVec3::new(-radius, -half, -radius), DVec3::new(radius, half, radius)));
        f.dress(body, &pieces, "exc_tracks");
        f.bodies[body].items.push(
            El::new("geom")
                .with("name", format!("{hub}_tread"))
                .with("type", "ellipsoid")
                .with("size", format!("{radius:.5} {radius:.5} {TYRE_CONTACT_HALF_WIDTH:.5}"))
                .with("zaxis", "0 1 0")
                .with("density", "0")
                .with("rgba", "0.95 0.45 0.10 0.45")
                .with("group", "4")
                .with("condim", "3")
                .with("friction", TREAD_FRICTION)
                .with("contype", "2")
                .with("conaffinity", "3"),
        );
    }
    if m.axle.is_some() {
        for wheel in ["wheel_front_left", "wheel_front_right"] {
            f.contact.push(El::new("exclude").with("body1", "chassis_tilt").with("body2", wheel));
        }
    }
    let force = m.tractive_force.context("a wheeled machine states its tractive force")?;
    let drive_torque = (force * radius / 100.0).round() * 100.0;
    let mut tendon = El::new("fixed").with("name", "drive_forward");
    for hub in DRIVE_HUBS {
        tendon.children.push(El::new("joint").with("joint", format!("{hub}_spin")).with("coef", "0.25"));
    }
    f.tendon.push(tendon);
    Ok(Wheeled { drive_torque, steer, axle: axle_joint })
}

const DRIVE_HUBS: [&str; 4] = ["left_sprocket", "right_sprocket", "left_idler", "right_idler"];

/// Ackermann from a dummy `steer_cmd`; 2WS or 4WS is which of these are active.
fn steering(f: &mut Forge, wheelbase: f64, track: f64) {
    let (left, right) = ackermann(wheelbase, track);
    let (left4, right4) = ackermann(wheelbase / 2.0, track);
    let negate = |c: [f64; 5]| c.map(|v| -v);
    let cmd = Some("steer_cmd");
    f.equality.extend([
        joint_eq("ackermann_left", "left_steer", cmd, left, true),
        joint_eq("ackermann_right", "right_steer", cmd, right, true),
        joint_eq("ackermann_left_4ws", "left_steer", cmd, left4, false),
        joint_eq("ackermann_right_4ws", "right_steer", cmd, right4, false),
        joint_eq("ackermann_left_rear", "left_steer_rear", cmd, negate(left4), false),
        joint_eq("ackermann_right_rear", "right_steer_rear", cmd, negate(right4), false),
        joint_eq("rear_steer_lock_left", "left_steer_rear", None, [0.0; 5], true),
        joint_eq("rear_steer_lock_right", "right_steer_rear", None, [0.0; 5], true),
    ]);
    if f.machine.steering_wheel.is_some() {
        f.equality.push(joint_eq(
            "steer_column",
            "steering_wheel_spin",
            cmd,
            [0.0, STEER_WHEEL_TURN / STEER_MAX, 0.0, 0.0, 0.0],
            true,
        ));
    }
}

fn tracks(f: &mut Forge, chassis: usize, track: &Track, carrier_mass: f64) -> Result<()> {
    let m = f.machine;
    let mut pieces = Vec::new();
    for name in &m.carrier {
        let node = f.node(name)?;
        pieces.extend(sweep(f, node, Frame::IDENTITY));
    }
    let (mut lo, mut hi) = mass_box(&pieces);
    if let Some(x) = m.carrier_com_x {
        let dx = x - (lo.x + hi.x) / 2.0;
        lo.x += dx;
        hi.x += dx;
    }
    let carried = (carrier_mass - HUB_MASS * 6.0).max(MIN_BODY_MASS);
    f.bodies[chassis].inertial = Some(Inertial::solid_box(carried, lo, hi));
    f.dress(chassis, &pieces, "exc_brand");

    let slew_x = m
        .link
        .first()
        .and_then(|l| l.tool.as_deref())
        .and_then(|t| f.node(t).ok())
        .map_or(0.0, |n| f.pos(n).x);
    for (side, nodes) in [("left", &track.left), ("right", &track.right)] {
        let side_body = f.add_body(side, Some(chassis), Frame::IDENTITY);
        f.bodies[side_body].inertial =
            Some(Inertial { pos: DVec3::ZERO, mass: 40.0, diagonal: DVec3::new(8.0, 4.0, 8.0) });
        let first = f.pos(f.node(&nodes[0])?);
        let last = f.pos(f.node(nodes.last().context("a track has wheels")?)?);
        let wrap = [(first.x, first.z), (last.x, last.z)];
        // The wheels under the shoes: the track's radius is to the ground.
        let wheel = track.radius - TRACK_LINK;
        track_wheel(f, side_body, &format!("{side}_idler"), first, wheel, true, TRACK_LINK);
        track_wheel(f, side_body, &format!("{side}_sprocket"), last, wheel, true, TRACK_LINK);
        let bogie = DVec3::new(slew_x, first.y, first.z);
        track_wheel(f, side_body, &format!("{side}_bogie"), bogie, wheel + track.bogie_proud, false, TRACK_LINK);
        // The idler and the bogie turn with the sprocket (the sync below), so
        // the track's losses are the sprocket's alone: three wheels' each
        // took the R924's whole engine at 2 km/h.
        for name in [format!("{side}_idler"), format!("{side}_bogie")] {
            if let Some(b) = f.body(&name) {
                for item in f.bodies[b].items.iter_mut().filter(|i| i.tag == "joint") {
                    item.set("damping", "0");
                    item.set("frictionloss", "0");
                }
            }
        }
        // The sprocket's top speed, rad/s: the belt at its stated speed.
        let sprocket_speed = track.top_speed.map_or(TRACK_SPROCKET_SPEED, |v| v / 3.6 / track.radius);
        let driven = format!("{side}_sprocket_spin");
        // The track's rolling resistance, all on its sprocket: a share of the
        // machine's weight on this side, as a dozer's and a loader's are, with
        // a little viscous drag that costs a twentieth of it at top speed. The
        // generic wheel's 12 kN m and 4000 N m s took 155 kW of the R924's
        // 150 kW engine at 5 km/h.
        let weight = (carrier_mass + m.upper_mass.unwrap_or(0.0)) * 9.81;
        let drag = (TRACK_DRAG_FRACTION * weight / 2.0 * track.radius).round();
        let damping = (0.05 * drag / sprocket_speed).round();
        let pull = (TRACK_TRACTION * weight / 2.0 * track.radius).round();
        if let Some(b) = f.body(&format!("{side}_sprocket")) {
            for item in f.bodies[b].items.iter_mut().filter(|i| i.tag == "joint") {
                item.set("frictionloss", drag.to_string());
                item.set("damping", damping.to_string());
            }
        }
        f.note("excavator", &format!("{side}_sprocket"), format!("drag {drag:.0} N m, damping {damping:.0} N m s, pull {pull:.0} N m"), format!("{TRACK_DRAG_FRACTION} and {TRACK_TRACTION} of the weight on its side at r {:.3} m", track.radius));
        for (joint, ratio) in [(format!("{side}_idler_spin"), 1.0), (format!("{side}_bogie_spin"), 1.0)] {
            f.equality.push(joint_eq(
                &format!("{side}_track_sync_{joint}"),
                &driven,
                Some(&joint),
                [0.0, ratio, 0.0, 0.0, 0.0],
                true,
            ));
        }
        f.actuator.push(
            El::new("velocity")
                .with("name", format!("function.track_{side}"))
                .with("joint", driven)
                .with("kv", "800000")
                .with("ctrlrange", format!("{0:.4} {1:.4}", -sprocket_speed, sprocket_speed))
                .with("forcerange", format!("{} {pull}", -pull)),
        );
        // The mod's own belt, where it bakes one; else round the wheels.
        let own = crate::dozer::mod_track(f, side == "left");
        let (verts, pitch) = match &own {
            Some(own) => (own.ring.clone(), own.pitch),
            None => wrap_belt(wrap, track.radius - TRACK_LINK / 2.0, track.link_pitch),
        };
        let shoe_paint = crate::dozer::belt_paint(f)?;
        for (i, (x, z, heading)) in belt::links(&verts).into_iter().enumerate() {
            let shoe = El::new("body")
                .with("name", format!("shoe_{side}_{i:02}"))
                .with("mocap", "true")
                .with("pos", format!("{x:.5} {:.5} {z:.5}", first.y))
                .with("euler", format!("0 {:.5} 0", -heading))
                .child_el(
                    El::new("geom")
                        .with("type", "mesh")
                        .with("mesh", "track_shoe")
                        .with("material", &shoe_paint)
                        .with("contype", "0")
                        .with("conaffinity", "0")
                        .with("group", "1"),
                );
            f.worldbody.push(shoe);
            if i == 0 && !f.assets.iter().any(|a| a.attr("name") == Some("track_shoe")) {
                f.assets.push(
                    El::new("mesh")
                        .with("name", "track_shoe")
                        .with("file", match &own {
                            Some(own) => crate::dozer::save_shoe(f, &own.shoe)?,
                            None => "track/shoe.msh".to_owned(),
                        })
                        .with("scale", format!("{pitch:.5} {} {}", track.shoe_width, own.as_ref().map_or(TRACK_LINK, |o| o.size[2]))),
                );
            }
        }
    }
    Ok(())
}

pub(crate) fn track_wheel(f: &mut Forge, parent: usize, name: &str, pos: DVec3, radius: f64, steel: bool, shoe: f64) {
    let r = radius + shoe;
    let steel_r = r * 0.81;
    let steel_hw = 0.12;
    let body = f.add_body(name, Some(parent), Frame { rot: DQuat::IDENTITY, pos });
    f.bodies[body].items.push(hinge_joint(&format!("{name}_spin"), DVec3::Y, WHEEL));
    let (lo, hi) = if steel {
        (DVec3::new(-steel_r, -steel_hw, -steel_r), DVec3::new(steel_r, steel_hw, steel_r))
    } else {
        (DVec3::new(-r, -TRACK_TREAD_HALF_WIDTH, -r), DVec3::new(r, TRACK_TREAD_HALF_WIDTH, r))
    };
    f.bodies[body].inertial = Some(Inertial::solid_box(HUB_MASS, lo, hi));
    if steel {
        f.bodies[body].items.push(
            El::new("geom")
                .with("name", format!("{name}_steel"))
                .with("type", "cylinder")
                .with("size", format!("{steel_r:.5} {steel_hw}"))
                .with("zaxis", "0 1 0")
                .with("density", "0")
                .with("rgba", "0.16 0.16 0.17 1")
                .with("group", "1")
                .with("contype", "0")
                .with("conaffinity", "0"),
        );
    }
    f.bodies[body].items.push(
        El::new("geom")
            .with("name", format!("{name}_tread"))
            .with("type", "capsule")
            .with("size", format!("{r:.5} {TRACK_TREAD_HALF_WIDTH}"))
            .with("zaxis", "0 1 0")
            .with("density", "0")
            .with("rgba", if steel { "0.95 0.45 0.10 0.45" } else { "0.15 0.85 0.35 0.50" })
            .with("group", "4")
            .with("condim", "3")
            .with("friction", TRACK_FRICTION)
            .with("contype", "2")
            .with("conaffinity", "3"),
    );
    for (mark, axis, color) in [("x", "1 0 0", "1 1 1 0.95"), ("z", "0 0 1", "1 0.85 0.15 0.95")] {
        f.bodies[body].items.push(
            El::new("geom")
                .with("name", format!("{name}_mark_{mark}"))
                .with("type", "cylinder")
                .with("size", format!("0.02 {r:.5}"))
                .with("zaxis", axis)
                .with("density", "0")
                .with("rgba", color)
                .with("group", "4")
                .with("contype", "0")
                .with("conaffinity", "0"),
        );
    }
}

/// A belt round a front and a rear roller: bottom run, front arc, top run,
/// rear arc.
fn wrap_belt(rollers: [(f64, f64); 2], r: f64, pitch: f64) -> (Vec<(f64, f64)>, f64) {
    let [(fx, fz), (rx, rz)] = rollers;
    let line = |a: (f64, f64), b: (f64, f64), out: &mut Vec<(f64, f64)>| {
        let span = (b.0 - a.0).hypot(b.1 - a.1);
        let n = ((span / pitch).round() as usize).max(1);
        for k in 0..n {
            let t = k as f64 / n as f64;
            out.push((a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1)));
        }
    };
    let arc = |c: (f64, f64), a0: f64, out: &mut Vec<(f64, f64)>| {
        let n = ((r * PI / pitch).round() as usize).max(1);
        for k in 0..n {
            let a = a0 + PI * k as f64 / n as f64;
            out.push((c.0 + r * a.cos(), c.1 + r * a.sin()));
        }
    };
    let mut out = Vec::new();
    line((rx, rz - r), (fx, fz - r), &mut out);
    arc((fx, fz), -PI / 2.0, &mut out);
    line((fx, fz + r), (rx, rz + r), &mut out);
    arc((rx, rz), PI / 2.0, &mut out);
    (out, pitch)
}

/// The arm, the house's balance and what rides the house.
fn arm<'m>(f: &mut Forge<'m>, upper: f64) -> Result<Vec<Prepared<'m>>> {
    let m: &'m Machine = f.machine;
    let chassis_world = Frame::IDENTITY;
    let mut worlds: HashMap<&str, Frame> = HashMap::from([("chassis_tilt", chassis_world)]);
    let mut prepared = Vec::with_capacity(m.link.len());
    let mut previous = "chassis_tilt";
    for link in &m.link {
        let mesh = f.node(&link.mesh)?;
        let anchor = link.tool.as_deref().map_or(Ok(mesh), |t| f.node(t))?;
        let mut origin = f.frame(anchor);
        if let Some(offset) = link.offset {
            origin.pos += DVec3::from_array(offset);
        }
        let parent = *worlds
            .get(link.parent.as_deref().unwrap_or(previous))
            .with_context(|| format!("{}: {} has no parent yet", m.name, link.body))?;
        let world = match link.aim.as_deref().and_then(|a| f.node(a).ok()) {
            Some(target) if (f.pos(target) - origin.pos).length() > 1e-9 => {
                let aim = parent.local_dir(f.pos(target) - origin.pos);
                Frame { rot: (parent.rot * along(aim, DVec3::Y)).normalize(), pos: origin.pos }
            }
            _ => origin,
        };
        let pieces = sweep(f, mesh, world);
        worlds.insert(&link.body, world);
        previous = &link.body;
        prepared.push(Prepared { link, origin, world, pieces });
    }

    let mass_pieces = |f: &Forge, p: &Prepared| -> Vec<Placed> {
        p.pieces
            .iter()
            .copied()
            .filter(|x| !p.link.inertia_skip.contains(&f.shape_label(&f.pieces[x.piece])))
            .collect()
    };
    let volumes: Vec<f64> = prepared
        .iter()
        .map(|p| {
            let (lo, hi) = mass_box(&mass_pieces(f, p));
            let d = (hi - lo).max(DVec3::ZERO);
            d.x * d.y * d.z
        })
        .collect();
    let total: f64 = {
        let sum: f64 = volumes.iter().sum();
        if sum > 0.0 { sum } else { 1.0 }
    };

    let mut house: Vec<(f64, DVec3)> = Vec::new();
    let mut design: Option<(f64, DVec3)> = None;
    let (mut slew, mut slew_world, mut slew_rear) = (None, Frame::IDENTITY, 0.0);
    let mut previous = "chassis_tilt";
    for (p, volume) in prepared.iter().zip(&volumes) {
        let link = p.link;
        let mut parent = f.body(link.parent.as_deref().unwrap_or(previous)).context("parent body")?;
        if link.body == "slew" {
            let ring = f.add_body("slew_ring", Some(parent), p.world);
            f.bodies[ring].inertial =
                Some(Inertial { pos: DVec3::ZERO, mass: 120.0, diagonal: DVec3::new(45.0, 45.0, 30.0) });
            f.bodies[ring].items.push(
                El::new("joint")
                    .with("name", "slew_wobble")
                    .with("type", "ball")
                    .with("limited", "true")
                    .with("range", "0 0.00524")
                    .with("stiffness", "4.8e7")
                    .with("damping", "2.3e6")
                    .with("frictionloss", "12000")
                    .with("armature", "350"),
            );
            parent = ring;
        }
        let body = f.add_body(&link.body, Some(parent), p.world);
        if let (Some(joint), Some(tool)) = (&link.joint, &link.tool) {
            let (axis, stops, start) =
                tool_hinge(f, tool).with_context(|| format!("{}: {tool} has no hinge", m.name))?;
            let h = hinge_joint(joint, axis, arm_hinge(joint));
            let range = link.range.or(stops);
            let h = match range {
                Some([lo, hi]) => limited(h, lo, hi),
                None => h.with("limited", "false"),
            };
            f.bodies[body].items.push(h);
            // Where FS loads the arm, when not as it is built: earth-sim
            // starts the machine there (`start.<joint>`).
            if let Some(start) = start.filter(|a| a.abs() > START_APART) {
                let start = range.map_or(start, |[lo, hi]| start.clamp(lo, hi));
                f.custom.push(
                    El::new("numeric").with("name", format!("start.{joint}")).with("data", format!("{start:.6}")),
                );
            }
        } else if let Some(joint) = &link.joint {
            f.bodies[body].items.push(hinge_joint(joint, DVec3::Y, arm_hinge(joint)));
        }
        let mass = link.mass.unwrap_or_else(|| (upper * volume / total).max(MIN_BODY_MASS));
        let (lo, hi) = mass_box(&mass_pieces(f, p));
        f.bodies[body].inertial = Some(Inertial::solid_box(mass, lo, hi));
        let centre = p.world.point((lo + hi) * 0.5);
        house.push((mass, centre));
        if link.body == "bucket" {
            design = m.design_tool_mass.map(|tool| (tool, centre));
        }
        if link.body == "slew" {
            slew = Some(body);
            slew_world = p.world;
            slew_rear = lo.x;
        }
        let fallback = link.material.clone().unwrap_or_else(|| {
            if link.body == "bucket" { "exc_bucket".to_owned() } else { "exc_brand".to_owned() }
        });
        f.dress(body, &p.pieces, &fallback);
        if let Some(imu) = &link.imu {
            f.bodies[body].items.push(site(imu, DVec3::ZERO, 0, 0.03));
        }
        if link.body == "slew" {
            let pin_a = prepared.get(1).context("an arm below the slew")?.world;
            slew_sites(f, body, p.origin, pin_a);
            steering_wheel(f, body)?;
            cab_levers(f, body);
            cab_camera(f, body, p.world);
        }
        previous = &link.body;
    }
    if let Some(slew) = slew {
        balance(f, slew, slew_world, slew_rear, &house);
        let mut all = house;
        all.extend(design);
        centre_house(f, slew, slew_world, &all);
    }
    Ok(prepared)
}

/// Carve a counterweight out of the house's mass, at the rear of its mesh.
fn balance(f: &mut Forge, slew: usize, world: Frame, rear: f64, house: &[(f64, DVec3)]) {
    let total: f64 = house.iter().map(|h| h.0).sum();
    if total <= 0.0 || rear >= 0.0 {
        return;
    }
    let Some(inertial) = f.bodies[slew].inertial else { return };
    let weight = match f.machine.counterweight {
        Some(given) => given.min(inertial.mass - MIN_BODY_MASS),
        None => {
            let d = house.iter().map(|(m, p)| m * (p.x - world.pos.x)).sum::<f64>() / total;
            if d <= 0.0 {
                return;
            }
            (-(total * d) / rear).min(inertial.mass * 0.5)
        }
    };
    if weight <= 0.0 {
        return;
    }
    if let Some(i) = &mut f.bodies[slew].inertial {
        i.mass -= weight;
    }
    let cw = f.add_body("counterweight", Some(slew), world.then(Frame { rot: DQuat::IDENTITY, pos: DVec3::X * rear }));
    f.bodies[cw].inertial =
        Some(Inertial::solid_box(weight, DVec3::new(-0.4, -0.45, -0.4), DVec3::new(0.4, 0.45, 0.4)));
}

/// Move the house's inertial so everything above the slew balances on its axis.
fn centre_house(f: &mut Forge, slew: usize, world: Frame, masses: &[(f64, DVec3)]) {
    let Some(inertial) = f.bodies[slew].inertial else { return };
    if inertial.mass <= 0.0 {
        return;
    }
    let rot = DMat3::from_quat(world.rot);
    let mut centre = rot * inertial.pos;
    let cw = f.body("counterweight");
    let cw_mass = cw.and_then(|c| f.bodies[c].inertial).map_or(0.0, |i| i.mass);
    let cw_at = cw.map_or(DVec3::ZERO, |c| rot * world.local_point(f.bodies[c].world.pos));
    for axis in 0..2 {
        let moment: f64 = masses.iter().map(|(m, p)| m * (p[axis] - world.pos[axis])).sum();
        let others = moment - (inertial.mass + cw_mass) * centre[axis] + cw_mass * cw_at[axis];
        centre[axis] = -others / inertial.mass;
    }
    if let Some(i) = &mut f.bodies[slew].inertial {
        i.pos = rot.transpose() * centre;
    }
}

fn slew_sites(f: &mut Forge, body: usize, anchor: Frame, pin_a: Frame) {
    let axes = "0 -1 0  1 0 0";
    for (name, z) in [
        ("cor", 0.0),
        ("cor_grounded", -anchor.pos.z),
        ("cor_pin_a", anchor.local_point(pin_a.pos).z),
    ] {
        f.bodies[body].items.push(site(name, DVec3::Z * z, 0, 0.05).with("xyaxes", axes));
    }
    let m = f.machine;
    for (name, offset) in &m.gnss {
        let at = DVec3::from_array(*offset);
        let stem = name.trim_start_matches("gnss_");
        let items = &mut f.bodies[body].items;
        items.push(site(name, at, 0, 0.06));
        items.push(site(&format!("mast_{stem}"), at - DVec3::Z * 0.27, 0, 0.04));
        items.push(site(&format!("mast_{stem}_up"), at - DVec3::Z * 0.23, 0, 0.04));
        items.push(site(&format!("mast_{stem}_mt9xx"), at, 0, 0.035));
    }
}

fn steering_wheel(f: &mut Forge, slew: usize) -> Result<()> {
    let Some(name) = &f.machine.steering_wheel else { return Ok(()) };
    let Ok(node) = f.node(name) else { return Ok(()) };
    let world = f.frame(node);
    let pieces = sweep(f, node, world);
    if pieces.is_empty() {
        return Ok(());
    }
    let body = f.add_body("steering_wheel", Some(slew), world);
    f.bodies[body].items.push(hinge_joint("steering_wheel_spin", DVec3::Z, STEER_WHEEL));
    f.bodies[body].inertial = Some(Inertial {
        pos: DVec3::Z * 0.06,
        mass: 2.0,
        diagonal: DVec3::new(0.02, 0.02, 0.03),
    });
    f.dress(body, &pieces, "exc_brand");
    Ok(())
}

pub(crate) fn cab_levers(f: &mut Forge, slew: usize) {
    for (k, (node, motions)) in levers(f).into_iter().enumerate() {
        let world = f.frame(node);
        let pieces = sweep(f, node, world);
        if pieces.is_empty() {
            continue;
        }
        let name = format!("lever{k}");
        let body = f.add_body(&name, Some(slew), world);
        f.dress(body, &pieces, "exc_brand");
        let mut named: Vec<String> = Vec::new();
        for (what, axis, lo, hi) in motions {
            // Two of the mod's inputs on one of our levers' motions (the
            // LR636's arm and ripper on one stick) are one site.
            let site = format!("{name}:{what}:{lo}:{hi}");
            if named.contains(&site) {
                continue;
            }
            named.push(site);
            let z = match axis {
                0 => "0 1 0",
                1 => "0 0 1",
                _ => "1 0 0",
            };
            f.bodies[body].items.push(
                El::new("site")
                    .with("name", format!("{name}:{what}:{lo}:{hi}"))
                    .with("zaxis", z)
                    .with("group", "4")
                    .with("size", "0.01"),
            );
        }
    }
}

fn cab_camera(f: &mut Forge, slew: usize, world: Frame) {
    let eye = f.machine.cab_camera.map(DVec3::from_array).or_else(|| {
        let node = f.loaded.vehicle.inside_camera.as_deref()?;
        Some(world.local_point(f.pos(f.node(node).ok()?)))
    });
    let Some(eye) = eye else { return };
    for (name, axes) in [
        ("cab", "0 -1 0  0.208 0 0.978"),
        ("cab_left", "0.70711 -0.70711 0  0.14711 0.14711 0.978"),
    ] {
        f.bodies[slew].items.push(
            El::new("camera")
                .with("name", name)
                .with("pos", v3(eye))
                .with("xyaxes", axes)
                .with("fovy", "65"),
        );
    }
}

/// Barrels and rods, pivoted at the base pin and aimed at the eye.
fn rams(f: &mut Forge) -> Result<()> {
    let m = f.machine;
    for ram in &m.ram {
        let Ok(base) = f.node(&ram.part) else { continue };
        let part = f.loaded.vehicle.parts.iter().find(|p| p.node == ram.part);
        let Some(part) = part else { continue };
        let Some(eye) = part.reference_point.as_deref().and_then(|r| f.node(r).ok()) else {
            continue;
        };
        let parent = f.body(&ram.base).with_context(|| format!("{}: no body {}", m.name, ram.base))?;
        let parent_world = f.bodies[parent].world;
        let (from, to) = (f.pos(base), f.pos(eye));
        let rest = (to - from).length();
        let aim = parent_world.local_dir(to - from);
        let world = Frame { rot: (parent_world.rot * along(aim, DVec3::Y)).normalize(), pos: from };
        let plant = ram_plant(&ram.role)?;
        let (lo, hi) = travel(f, ram, rest, from, to).unwrap_or(match ram.role.as_str() {
            "boom" | "stick" => (-0.40, 0.75),
            "knuckle" => (-0.25, 0.45),
            _ => (-0.13, 0.45),
        });

        let barrel = f.add_body(&format!("ram.{}.barrel", ram.role), Some(parent), world);
        f.bodies[barrel].inertial =
            Some(Inertial { pos: DVec3::X * rest * 0.27, mass: 1e-6, diagonal: DVec3::splat(1e-8) });
        let mut pivot = hinge_joint(&format!("ram.{}.pivot", ram.role), DVec3::Y, Hinge(2000.0, 20.0, None));
        if let Some([a, b]) = ram.pivot_range {
            pivot = limited(pivot, a, b);
        }
        f.bodies[barrel].items.push(pivot);
        let pieces = sweep(f, base, world);
        f.dress(barrel, &pieces, "exc_ram_barrel");

        let rod = f.add_body(&format!("ram.{}.rod", ram.role), Some(barrel), world);
        let (retract, extend) = relief(&plant, m.relief_scale.unwrap_or(1.0));
        f.bodies[rod].items.push(
            limited(
                El::new("joint")
                    .with("name", format!("ram.{}.slide", ram.role))
                    .with("type", "slide")
                    .with("axis", "1 0 0"),
                lo,
                hi,
            )
            .with("damping", "0")
            .with("armature", plant.armature.to_string())
            .with("frictionloss", plant.friction.to_string())
            .with("actuatorfrcrange", format!("{retract:.5} {extend:.5}")),
        );
        f.bodies[rod].inertial =
            Some(Inertial { pos: DVec3::X * rest * 0.65, mass: 1e-6, diagonal: DVec3::splat(1e-8) });
        for punch in &part.rods {
            if let Ok(id) = f.node(&punch.node) {
                let pieces = sweep(f, id, world);
                f.dress(rod, &pieces, "exc_ram_rod");
            }
        }
        f.equality.push(
            El::new("connect")
                .with("name", format!("ram.{}.eye", ram.role))
                .with("body1", format!("ram.{}.rod", ram.role))
                .with("body2", ram.rod.clone())
                .with("anchor", format!("{rest:.5} 0 0"))
                .with("solref", SOLREF)
                .with("solimp", SOLIMP),
        );
        let speed = plant.speed * m.ram_speed.get(&ram.role).copied().unwrap_or(1.0);
        let lag = |e: El| match plant.lag {
            Some((nsample, delay)) => {
                e.with("nsample", nsample.to_string()).with("delay", delay.to_string()).with("interp", "linear")
            }
            None => e,
        };
        f.actuator.push(lag(El::new("intvelocity")
            .with("name", format!("function.{}", if ram.role == "curl" { "curl" } else { &ram.role }))
            .with("joint", format!("ram.{}.slide", ram.role))
            .with("ctrlrange", format!("{:.5} {speed:.5}", -speed))
            .with("actrange", format!("{lo:.5} {hi:.5}"))
            .with("kp", plant.kp.to_string())
            .with("kv", "0")
            .with("forcerange", format!("{retract:.5} {extend:.5}"))));
        f.actuator.push(lag(El::new("velocity")
            .with("name", format!("ram.{}.meter", ram.role))
            .with("joint", format!("ram.{}.slide", ram.role))
            .with("kv", plant.damping.to_string())
            .with("ctrlrange", format!("{:.5} {speed:.5}", -speed))));
        // The pins it spans, on the bodies that carry them.
        let (base_frame, rod_body) = (parent_world, f.body(&ram.rod).context("rod body")?);
        f.bodies[parent].items.push(site(&format!("ram.{}.base", ram.role), base_frame.local_point(from), 3, 0.05));
        let rod_frame = f.bodies[rod_body].world;
        f.bodies[rod_body].items.push(site(&format!("ram.{}.tip", ram.role), rod_frame.local_point(to), 3, 0.05));
    }
    Ok(())
}

/// A ram's stroke: swept through the hinge its eye rides, or the four-bar.
fn travel(f: &Forge, ram: &Ram, rest: f64, base: DVec3, eye: DVec3) -> Option<(f64, f64)> {
    let m = f.machine;
    let hinge = |body: &str| -> Option<(DVec3, [f64; 2], Frame)> {
        let link = m.link.iter().find(|l| l.body == body)?;
        let tool = link.tool.as_deref()?;
        let (axis, stops, _) = tool_hinge(f, tool)?;
        let frame = f.bodies[f.body(body)?].world;
        Some((frame.rot * axis, link.range.or(stops)?, frame))
    };
    if let Some((axis, range, frame)) = hinge(&ram.rod) {
        return Some(slide_travel(rest, base, eye, frame.pos, axis, range));
    }
    if ram.rod != "dogbone" {
        return None;
    }
    let (axis, range, bucket) = hinge("bucket")?;
    let coupler = m.link.iter().find(|l| l.body == "coupler")?;
    let pin = f.node(coupler.aim.as_deref()?).ok()?;
    FourBar {
        base,
        eye,
        pin1: f.bodies[f.body("dogbone")?].world.pos,
        pin2: f.bodies[f.body("coupler")?].world.pos,
        pin_h: f.pos(pin),
        driver: bucket.pos,
        axis,
        range,
    }
    .travel(rest)
}

/// The deepest arm link a node hangs under.
fn link_body_of(f: &Forge, node: NodeId) -> Option<String> {
    let scene = &f.loaded.scene;
    f.machine.link.iter().rev().find_map(|link| {
        [link.tool.as_deref(), Some(link.mesh.as_str())]
            .into_iter()
            .flatten()
            .filter_map(|n| f.node(n).ok())
            .any(|anchor| scene.is_under(node, anchor))
            .then(|| link.body.clone())
    })
}

/// The sites a simulator measures the arm by.
fn contract_sites(f: &mut Forge, prepared: &[Prepared]) -> Result<()> {
    let frame_axes = "0 -1 0  1 0 0";
    let hidden = 5;
    let face = |name: &str, y: f64| site(name, DVec3::Y * y, 4, 0.07);
    let pin = |name: &str| site(name, DVec3::ZERO, 3, 0.08).with("xyaxes", frame_axes);
    let two_piece = f.body("boom_lower").is_some();
    if let Some(foot) = f.body("boom_lower").or_else(|| f.body("boom")) {
        let items = &mut f.bodies[foot].items;
        items.push(face("pin_a_face", -0.15));
        items.push(pin("pin_a_frame"));
        items.push(site("ct1", DVec3::new(0.8, 0.0, 0.4), 5, 0.08));
    }
    if let Some(boom) = f.body("boom") {
        f.bodies[boom].items.push(site("ct2", DVec3::new(1.5, 0.0, 0.2), 5, 0.08));
        if two_piece {
            f.bodies[boom].items.push(face("pin_b1_face", -0.15));
            f.bodies[boom].items.push(pin("pin_b1_frame"));
        }
    }
    if let Some(stick) = f.body("stick") {
        let items = &mut f.bodies[stick].items;
        items.push(face("pin_b_face", -0.15));
        items.push(pin("pin_b_frame"));
        items.push(site("ct3", DVec3::new(0.4, 0.0, -0.4), 5, 0.08));
    }
    let Some(bucket) = f.body("bucket") else { return Ok(()) };
    let bucket_box = prepared
        .iter()
        .find(|p| p.link.body == "bucket")
        .map_or((DVec3::ZERO, DVec3::new(0.5, 0.4, 0.3)), |p| mass_box(&p.pieces));
    mounts(f, bucket, bucket_box, hidden)?;
    f.bodies[bucket].items.push(face("pin_g_face", -0.2));
    f.bodies[bucket].items.push(pin("pin_g_frame"));
    let bucket_world = f.bodies[bucket].world;
    let pin_h = f
        .machine
        .link
        .iter()
        .find(|l| l.body == "coupler")
        .and_then(|l| l.aim.as_deref())
        .and_then(|a| f.node(a).ok());
    let h = pin_h.map_or(DVec3::new(0.15, 0.0, 0.35), |n| bucket_world.local_point(f.pos(n)));
    f.bodies[bucket].items.push(site("pin_h_ctr", h, 0, 0.05));
    f.bodies[bucket].items.push(site("pin_h_face", DVec3::new(h.x, -0.15, h.z), 4, 0.07));
    f.bodies[bucket].items.push(site("pin_h_frame", h, 3, 0.08).with("xyaxes", frame_axes));
    if let Some(coupler) = f.body("coupler") {
        let world = f.bodies[coupler].world;
        let at = pin_h.map_or(DVec3::X * ((bucket_box.1 - bucket_box.0).length() * 0.5), |n| {
            world.local_point(f.pos(n))
        });
        f.bodies[coupler].items.push(site("coupler_h", at, 3, 0.05));
    }
    Ok(())
}

/// A `mount_<type>` site per FS attacher, and fallback tip sites on the bucket.
fn mounts(f: &mut Forge, bucket: usize, bucket_box: (DVec3, DVec3), group: u32) -> Result<()> {
    let m = f.machine;
    let mut placed: Vec<(String, String, usize, DVec3)> = Vec::new();
    for joint in f.loaded.vehicle.attachers.clone() {
        let Ok(node) = f.node(&joint.node) else { continue };
        let body_name = link_body_of(f, node).unwrap_or_else(|| f.owner_of(node));
        let Some(body) = f.body(&body_name) else { continue };
        let anchor = f.bodies[body].world;
        let mut world = f.frame(node);
        if body == bucket && m.centre_hitch == Some(true) {
            let link = m.link.iter().find(|l| l.body == "bucket").context("a bucket link")?;
            let host = f.frame(f.node(link.tool.as_deref().unwrap_or(&link.mesh))?);
            let local = host.local_point(world.pos);
            world.pos = host.point(DVec3::new(local.x, 0.0, local.z));
        }
        if let Some(twin) = placed
            .iter()
            .position(|(t, _, b, at)| *t == joint.joint_type && *b == body && (*at - world.pos).length() < MOUNT_MERGE)
        {
            let port = &mut f.ports[twin];
            port.sub_types.extend(joint.sub_types.iter().cloned());
            port.sub_types.sort();
            port.sub_types.dedup();
            continue;
        }
        let base = format!("mount_{}", type_slug(&joint.joint_type));
        let count = placed.iter().filter(|(_, s, _, _)| s.starts_with(&base)).count();
        let name = if count == 0 { base } else { format!("{base}_{}", count + 1) };
        let relative = anchor.relative(world);
        f.bodies[body].items.push(site(&name, relative.pos, group, 0.05).with("quat", quat(relative.rot)));
        if body == bucket {
            let (lo, hi) = bucket_box;
            let tip = DVec3::new(hi.x, 0.0, lo.z);
            if f.frame_fix.is_none() {
                f.frame_fix = Some(crate::catalog::mount_frame_fix(world, anchor.point(tip)));
            }
            let rear = DVec3::new((lo.x + hi.x) * 0.5, 0.0, hi.z);
            let half = lo.y.abs().max(hi.y.abs()).max(0.35);
            let (jl, jr) = (DVec3::new(tip.x, half, tip.z), DVec3::new(tip.x, -half, tip.z));
            let (pin, up) = (jr - jl, rear - tip);
            let items = &mut f.bodies[body].items;
            items.push(site(&format!("{name}_tool_tip_j"), tip, group, 0.05));
            items.push(
                site(&format!("{name}_attachment_j"), tip, group, 0.08)
                    .with("xyaxes", format!("{} {}", v3(pin), v3(up))),
            );
            items.push(site(&format!("{name}_tool_tip_z"), rear, group, 0.05));
            items.push(site(&format!("{name}_tool_tip_j_l"), jl, group, 0.05));
            items.push(site(&format!("{name}_tool_tip_j_r"), jr, group, 0.05));
        }
        f.ports.push(crate::tool::Port {
            joint_type: joint.joint_type.clone(),
            sub_types: joint.sub_types.clone(),
            site: name.clone(),
            tips: body == bucket,
        });
        placed.push((joint.joint_type.clone(), name, body, world.pos));
    }
    Ok(())
}

pub(crate) fn exhaust(f: &mut Forge) {
    let Some(name) = f.loaded.vehicle.exhaust.clone() else { return };
    let Ok(node) = f.node(&name) else { return };
    let body = link_body_of(f, node)
        .and_then(|b| f.body(&b))
        .or_else(|| f.body("chassis_tilt"));
    let Some(body) = body else { return };
    let at = f.bodies[body].world.local_point(f.pos(node));
    f.bodies[body].items.push(site("exhaust", at, 3, 0.05));
}

fn closures(f: &mut Forge) -> Result<()> {
    if f.body("coupler").is_some() && f.body("bucket").is_some() {
        f.equality.push(
            El::new("connect")
                .with("name", "link.four_bar")
                .with("site1", "coupler_h")
                .with("site2", "pin_h_ctr")
                .with("solref", SOLREF)
                .with("solimp", SOLIMP),
        );
    }
    f.equality.push(
        El::new("weld")
            .with("name", "slew_wobble_lock")
            .with("body1", "slew_ring")
            .with("body2", "chassis_tilt")
            .with("active", "false")
            .with("solref", SOLREF)
            .with("solimp", SOLIMP),
    );
    Ok(())
}

fn actuators(f: &mut Forge, wheels: Option<&Wheeled>) -> Result<()> {
    let m = f.machine;
    let torque = m.slew_torque.unwrap_or(100_000.0);
    let kv = 2.0e7;
    f.actuator.push(
        El::new("general")
            .with("name", "function.swing")
            .with("joint", "function.swing")
            .with("dyntype", "filterexact")
            .with("dynprm", "0.3")
            .with("gaintype", "fixed")
            .with("gainprm", kv.to_string())
            .with("biastype", "affine")
            .with("biasprm", format!("0 0 {}", -kv))
            .with("ctrlrange", "-1.15 1.15")
            .with("forcerange", format!("{} {torque}", -torque)),
    );
    f.actuator.push(
        El::new("damper")
            .with("name", "brake.swing")
            .with("joint", "function.swing")
            .with("kv", "5e7")
            .with("ctrlrange", "0 1")
            .with("forcerange", "-250000 250000"),
    );
    if let Some(axle) = wheels.as_ref().and_then(|w| w.axle.as_deref()) {
        f.actuator.push(
            El::new("damper")
                .with("name", "brake.axle")
                .with("joint", axle)
                .with("kv", "1e8")
                .with("ctrlrange", "0 1")
                .with("forcerange", "-400000 400000"),
        );
    }
    if let Some(w) = wheels {
        if w.steer {
            f.actuator.push(
                El::new("intvelocity")
                    .with("name", "function.steer")
                    .with("joint", "steer_cmd")
                    .with("ctrlrange", format!("{:.5} {STEER_RATE:.5}", -STEER_RATE))
                    .with("actrange", format!("{:.5} {STEER_MAX:.5}", -STEER_MAX))
                    .with("kp", "20000")
                    .with("kv", "0")
                    .with("forcerange", "-150000 150000"),
            );
        }
        f.actuator.push(
            El::new("velocity")
                .with("name", "function.drive")
                .with("tendon", "drive_forward")
                .with("kv", "800000")
                .with("ctrlrange", "-2.5 2.5")
                .with("forcerange", format!("{} {}", -w.drive_torque, w.drive_torque)),
        );
        let hold = (2.0 / 3.0 * w.drive_torque / 1000.0).round() * 1000.0;
        for hub in DRIVE_HUBS {
            f.actuator.push(
                El::new("damper")
                    .with("name", format!("brake.{hub}"))
                    .with("joint", format!("{hub}_spin"))
                    .with("kv", "5e7")
                    .with("ctrlrange", "0 1")
                    .with("forcerange", format!("{} {hold}", -hold)),
            );
        }
    }
    Ok(())
}

fn sensors(f: &mut Forge) {
    let m = f.machine;
    for imu in m.link.iter().filter_map(|l| l.imu.as_deref()) {
        imu_sensors(&mut f.sensor, imu);
    }
    for name in m.gnss.keys() {
        f.sensor.push(
            El::new("framepos")
                .with("name", format!("{name}_pos"))
                .with("objtype", "site")
                .with("objname", name.clone()),
        );
        f.sensor.push(
            El::new("framelinvel")
                .with("name", format!("{name}_vel"))
                .with("objtype", "site")
                .with("objname", name.clone()),
        );
    }
}

/// Where masts, the cab display and the spec's IMUs mount, and the spec's
/// measure-up points.
pub(crate) fn masts(f: &mut Forge) {
    let m = f.machine;
    let (group, size) = (5, 0.01);
    for mast in &m.mast {
        let Some(body) = f.body(&mast.body) else { continue };
        let (p, y) = (mast.pitch.to_radians() / 2.0, mast.yaw.to_radians() / 2.0);
        let mut s = site(&format!("mount.mast_{}", mast.slot), DVec3::from_array(mast.pos), group, size);
        if mast.pitch != 0.0 || mast.yaw != 0.0 {
            let (cp, sp, cy, sy) = (p.cos(), p.sin(), y.cos(), y.sin());
            s = s.with("quat", format!("{:.6} {:.6} {:.6} {:.6}", cp * cy, sp * sy, sp * cy, cp * sy));
        }
        f.bodies[body].items.push(s);
    }
    for (place, name) in [(&m.mast_cable, "mount.mast_cable"), (&m.display, "mount.display")] {
        let Some(place) = place else { continue };
        let Some(body) = f.body(&place.body) else { continue };
        let mut s = site(name, DVec3::from_array(place.pos), group, size);
        if let Some(q) = place.quat {
            s = s.with("quat", format!("{:.6} {:.6} {:.6} {:.6}", q[0], q[1], q[2], q[3]));
        }
        f.bodies[body].items.push(s);
    }
    imus(f);
    measures(f);
}

/// Each point of the spec's `[[measure]]` table: a site `measure.<name>`.
fn measures(f: &mut Forge) {
    let m = f.machine;
    for point in &m.measure {
        let Some(body) = f.body(&point.body) else {
            f.note("measure", &point.body, &point.name, "no such body: the point is left out");
            continue;
        };
        let site = site(&format!("measure.{}", point.name), DVec3::from_array(point.pos), 5, 0.01);
        f.bodies[body].items.push(site);
    }
}

/// Each inertial sensor of the spec's `[[imu]]` table: its site and its
/// accelerometer, gyro and orientation, named as an arm link's are.
fn imus(f: &mut Forge) {
    let m = f.machine;
    for imu in &m.imu {
        let Some(body) = f.body(&imu.body) else {
            f.note("imu", &imu.body, &imu.name, "no such body: the sensor is left out");
            continue;
        };
        let mut s = site(&imu.name, DVec3::from_array(imu.pos), 0, 0.03);
        if let Some(q) = imu.quat {
            s = s.with("quat", format!("{:.6} {:.6} {:.6} {:.6}", q[0], q[1], q[2], q[3]));
        }
        f.bodies[body].items.push(s);
        imu_sensors(&mut f.sensor, &imu.name);
    }
}

/// An IMU site's three sensors.
fn imu_sensors(sensor: &mut Vec<El>, imu: &str) {
    sensor.push(El::new("accelerometer").with("name", format!("{imu}_acc")).with("site", imu));
    sensor.push(El::new("gyro").with("name", format!("{imu}_gyro")).with("site", imu));
    sensor.push(El::new("framequat").with("name", format!("{imu}_quat")).with("objtype", "site").with("objname", imu));
}
