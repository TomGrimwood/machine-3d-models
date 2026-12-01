//! The motor grader class: a rear frame on two rocking tandems, a front frame
//! articulated on it, a front axle whose wheels lean and steer, and a blade
//! hung from a drawbar on a circle. Each function is an oil column on its own
//! joint; the rams are passive followers that show the linkage moving.
//!
//! Which node is which is read off the mod's components, tools and wheels.

use std::collections::{BTreeMap, HashMap};

use anyhow::{Context, Result, bail};
use i3d_to_mjcf::art;
use i3d_to_mjcf::i3d::NodeId;
use i3d_to_mjcf::math::{Frame, affine_z_up};
use i3d_to_mjcf::vehicle::{MovingTool, Motion};
use i3d_to_mjcf::{Loaded, Scene};
use glam::{DQuat, DVec3};
use serde::Deserialize;

use crate::Machine;
use crate::el::El;
use crate::excavator::{Hinge, exhaust, fit_quartic, hinge_joint, joint_eq, limited, masts, site, sweep};
use crate::forge::{Forge, Inertial, Placed, along, mass_box, v3};
use crate::ram::{self, Cylinder, Fit};

const FIT: Fit = Fit {
    barrel_bend: 0.03,
    rod_bend: 0.02,
    barrel_floor: 0.05,
    rod_floor: 0.03,
    pivot_damping: 200.0,
    pivot_armature: 2.0,
    idle_slide: (200.0, 2.0),
    eye_timeconst: 0.004,
};
const WHEEL: Hinge = Hinge(8.0, 4.0, Some(200.0));
const STEER_CMD: Hinge = Hinge(8.0, 0.2, Some(1.0));
const TREAD_HALF_WIDTH: f64 = 0.035;
const TREAD_FRICTION: &str = "2 0.005 0.0001";
const COLUMN_KP: f64 = 1e7;
const STEER_KP: f64 = 2e4;

/// What a grader's mod does not state: published figures and assumptions.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Spec {
    /// From `[published]`.
    #[serde(skip)]
    pub total_mass: f64,
    /// `front_frame`, `front_axle`, `drawbar`, `circle`, `pitch`, `blade`,
    /// `tandem`, `wheel`, `knuckle`.
    pub mass: BTreeMap<String, f64>,
    pub ram_mass: f64,
    pub bar_mass: f64,
    /// Radians each way.
    pub articulation: f64,
    pub oscillation: f64,
    pub lean: f64,
    pub steer: f64,
    pub bank: f64,
    /// Metres the edge rises above the ground and cuts below it.
    pub lift_above: f64,
    pub cut_below: f64,
    /// The circle's oil column's reach, radians: no stop.
    pub circle_turns: f64,
    /// The moldboard is built turned this far from where the mod parks it,
    /// and pitches `pitch` about that.
    pub rest_pitch: f64,
    pub pitch: [f64; 2],
    /// The edge's cutting angle back of upright, at rest pitch.
    pub rake: f64,
    pub shift: f64,
    /// Joint → full-lever rate.
    pub rate: BTreeMap<String, f64>,
    /// Joint → what its oil column holds against.
    pub force: BTreeMap<String, f64>,
    /// The blade's down pressure, N at the edge: what the lift's rams and
    /// the moldboard's own weight press it down with, the rams at relief.
    /// The lift's column pushes down no harder than that.
    pub blade_down: f64,
    /// An oil column's damping as its stiffness's time constant, s.
    pub column_lag: f64,
}

/// Each function's joint and the actuator working it.
const FUNCTIONS: [(&str, &str); 8] = [
    ("blade_lift", "function.blade_lift"),
    ("blade_tilt", "function.blade_tilt"),
    ("circle", "function.blade_angle"),
    ("blade_pitch", "function.blade_pitch"),
    ("blade_shift", "function.blade_shift"),
    ("articulation", "function.articulate"),
    ("lean_left", "function.lean"),
    ("steer_cmd", "function.steer"),
];

/// One side's front wheel: the lean arm, the steering knuckle, the wheel.
struct Front {
    lean: NodeId,
    steer: NodeId,
    wheel: NodeId,
}

/// One side's tandem and its two wheels, front first.
struct Tandem {
    base: NodeId,
    wheels: [NodeId; 2],
    limit: f64,
}

/// The mod's nodes, by what they do.
struct Rig {
    hull: NodeId,
    arm: NodeId,
    axle: NodeId,
    axle_pin: NodeId,
    drawbar: NodeId,
    circle: NodeId,
    pitch: NodeId,
    blade: NodeId,
    camera: NodeId,
    front: [Front; 2],
    tandems: [Tandem; 2],
}

fn innermost(scene: &Scene, tools: &[(NodeId, &MovingTool)], below: NodeId) -> Option<NodeId> {
    let depth = |mut n: NodeId| {
        let mut d = 0;
        while let Some(p) = scene.node(n).parent {
            n = p;
            d += 1;
        }
        d
    };
    tools
        .iter()
        .map(|t| t.0)
        .filter(|&t| t != below && scene.is_under(below, t))
        .max_by_key(|&t| depth(t))
}

impl Rig {
    fn read(f: &Forge) -> Result<Self> {
        let (v, scene) = (&f.loaded.vehicle, &f.loaded.scene);
        let tools: Vec<(NodeId, &MovingTool)> =
            v.tools.iter().filter_map(|t| f.node(&t.node).ok().map(|n| (n, t))).collect();
        let rotating: Vec<(NodeId, &MovingTool)> =
            tools.iter().copied().filter(|t| matches!(t.1.motion, Some(Motion::Rotation { .. }))).collect();
        let hull = *scene.roots.first().context("a scene root")?;

        // The joint that rolls about the machine's length carries the front
        // axle; the two that rock about the width carry the tandems.
        let axle_joint = v
            .joints
            .iter()
            .find(|j| j.rot_limit.z.abs() > 0.0)
            .context("the front axle's component joint")?;
        let axle = *scene.roots.get(axle_joint.b).context("the front axle's component")?;
        let axle_pin = f.node(&axle_joint.node)?;
        let arm = innermost(scene, &rotating, axle_pin).context("the articulation above the axle's pin")?;

        // The moldboard is the tool that slides; above it, its pitch, the
        // circle (the first that turns about the vertical) and the drawbar
        // (the last before the front frame).
        let blade = tools
            .iter()
            .find(|t| matches!(t.1.motion, Some(Motion::Translation { .. })))
            .context("the moldboard's slide")?
            .0;
        let pitch = innermost(scene, &rotating, blade).context("the moldboard's pitch")?;
        let mut above = Vec::new();
        let mut at = pitch;
        while let Some(next) = innermost(scene, &rotating, at) {
            if next == arm {
                break;
            }
            above.push(next);
            at = next;
        }
        let vertical = |n: NodeId| {
            rotating
                .iter()
                .any(|t| t.0 == n && matches!(t.1.motion, Some(Motion::Rotation { axis: 1, .. })))
        };
        let circle = above.iter().copied().find(|&n| vertical(n)).context("the circle")?;
        let drawbar = *above.last().context("the drawbar")?;

        let mut front: [Option<Front>; 2] = [None, None];
        let mut rear: [Vec<(NodeId, f64)>; 2] = [Vec::new(), Vec::new()];
        for wheel in &v.wheels {
            let repr = f.node(&wheel.repr)?;
            let side = usize::from(f.pos(repr).y < 0.0);
            match &wheel.drive {
                Some(drive) => {
                    let lean = innermost(scene, &rotating, repr).context("a front wheel's lean arm")?;
                    front[side] = Some(Front { lean, steer: repr, wheel: f.node(drive)? });
                }
                None => rear[side].push((repr, f.pos(repr).x)),
            }
        }
        let [Some(front_left), Some(front_right)] = front else { bail!("a grader has two steered wheels") };
        let tandem = |row: &mut Vec<(NodeId, f64)>| -> Result<Tandem> {
            row.sort_by(|a, b| b.1.total_cmp(&a.1));
            let &[(a, _), (b, _)] = &row[..] else { bail!("a tandem has two wheels") };
            let (base, joint) = v
                .joints
                .iter()
                .filter(|j| j.rot_limit.x.abs() > 0.0)
                .filter_map(|j| scene.roots.get(j.b).map(|&r| (r, j)))
                .find(|(r, _)| scene.is_under(a, *r))
                .context("a tandem's component joint")?;
            Ok(Tandem { base, wheels: [a, b], limit: joint.rot_limit.x.abs() })
        };
        let [mut left, mut right] = rear;
        let tandems = [tandem(&mut left)?, tandem(&mut right)?];
        let camera = f.node(v.inside_camera.as_deref().context("a cab camera")?)?;
        Ok(Self {
            hull,
            arm,
            axle,
            axle_pin,
            drawbar,
            circle,
            pitch,
            blade,
            camera,
            front: [front_left, front_right],
            tandems,
        })
    }

    /// Every node that owns a body, with the body's name.
    fn owned(&self) -> Vec<(NodeId, String)> {
        let mut out = vec![
            (self.hull, "chassis_tilt".to_owned()),
            (self.arm, "front_frame".to_owned()),
            (self.axle, "front_axle".to_owned()),
            (self.drawbar, "drawbar".to_owned()),
            (self.circle, "circle".to_owned()),
            (self.pitch, "pitch".to_owned()),
            (self.blade, "blade".to_owned()),
        ];
        for (side, front, tandem) in [("left", &self.front[0], &self.tandems[0]), ("right", &self.front[1], &self.tandems[1])]
        {
            out.push((front.lean, format!("lean_{side}")));
            out.push((front.steer, format!("{side}_knuckle")));
            out.push((front.wheel, format!("{side}_idler")));
            out.push((tandem.base, format!("{side}_tandem")));
            out.push((tandem.wheels[0], format!("{side}_roller1")));
            out.push((tandem.wheels[1], format!("{side}_sprocket")));
        }
        out
    }
}

/// How far to raise the mod so its tandem tyres stand on the ground: FS puts
/// its origin where its own suspension settles.
///
/// # Errors
/// The mod has no undriven wheel on its left.
pub fn standing(machine: &Machine, loaded: &Loaded) -> Result<[f64; 3]> {
    let (v, scene) = (&loaded.vehicle, &loaded.scene);
    let world: Vec<_> = scene.worlds().into_iter().map(affine_z_up).collect();
    let wheel = v
        .wheels
        .iter()
        .filter(|w| w.drive.is_none())
        .filter_map(|w| v.node(scene, &w.repr))
        .filter(|n| world[n.index()].translation.y > 0.0)
        .max_by(|a, b| world[a.index()].translation.x.total_cmp(&world[b.index()].translation.x))
        .with_context(|| format!("{}: no rear wheel", machine.name))?;
    let visible = scene.visibility();
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for piece in art::gather(scene, &loaded.shapes, &world) {
        if !piece.collision && visible[piece.node.index()] && scene.is_under(piece.node, wheel) {
            for p in &piece.positions {
                lo = lo.min(p.z);
                hi = hi.max(p.z);
            }
        }
    }
    anyhow::ensure!(lo < hi, "{}: the rear tyre draws nothing", machine.name);
    Ok([0.0, 0.0, (hi - lo) / 2.0 - world[wheel.index()].translation.z])
}

pub(crate) fn square(pos: DVec3) -> Frame {
    Frame { rot: DQuat::IDENTITY, pos }
}

fn tyre_radius(f: &Forge, wheel: NodeId) -> f64 {
    let points = f.points(wheel, &[]);
    let (lo, hi) = points.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| (a.min(p.z), b.max(p.z)));
    (hi - lo) / 2.0
}

/// A body square to the world at `at`, drawing `node`'s subtree.
pub(crate) fn drawn(f: &mut Forge, name: &str, parent: Option<usize>, at: DVec3, node: NodeId) -> (usize, Vec<Placed>) {
    let world = square(at);
    let body = f.add_body(name, parent, world);
    let pieces = sweep(f, node, world);
    f.dress(body, &pieces, "exc_brand");
    (body, pieces)
}

pub(crate) fn inertial(f: &mut Forge, body: usize, mass: f64, pieces: &[Placed], fallback: f64) {
    let (lo, hi) = if pieces.is_empty() { (DVec3::splat(-fallback), DVec3::splat(fallback)) } else { mass_box(pieces) };
    f.bodies[body].inertial = Some(Inertial::solid_box(mass, lo, hi));
}

pub(crate) fn hinge(f: &mut Forge, body: usize, name: &str, axis: DVec3, range: (f64, f64), damping: f64, armature: f64) {
    let joint = limited(hinge_joint(name, axis, Hinge(damping, armature, None)), range.0, range.1);
    f.bodies[body].items.push(joint);
}

fn mass(spec: &Spec, part: &str) -> Result<f64> {
    spec.mass.get(part).copied().with_context(|| format!("the mass of `{part}`"))
}

/// Build a grader.
///
/// # Errors
/// The mod is not rigged as a grader, or a file cannot be written.
pub fn build(f: &mut Forge) -> Result<()> {
    let m = f.machine;
    let spec = m.grader.as_ref().context("a grader has a [grader] table")?;
    let rig = Rig::read(f)?;
    for (node, name) in rig.owned() {
        f.claimed.insert(node);
        f.owners.insert(node, name);
    }
    // What each `<movingPart>` is follows from the bodies its two ends ride.
    let links = classify(f)?;
    for link in &links {
        f.claimed.insert(link.node);
        if let Some(rod) = link.rod {
            f.claimed.insert(rod);
        }
    }

    let (chassis, chassis_pieces) = drawn(f, "chassis_tilt", None, DVec3::ZERO, rig.hull);
    f.bodies[chassis].items.push(El::new("freejoint").with("name", "chassis_free"));
    let eye = f.pos(rig.camera);
    f.bodies[chassis].items.push(
        El::new("camera")
            .with("name", "cab")
            .with("pos", v3(eye))
            .with("xyaxes", "0 -1 0  0.208 0 0.978")
            .with("fovy", "65"),
    );
    let (front, pieces) = drawn(f, "front_frame", Some(chassis), f.pos(rig.arm), rig.arm);
    hinge(f, front, "articulation", DVec3::Z, (-spec.articulation, spec.articulation), 40_000.0, 400.0);
    inertial(f, front, mass(spec, "front_frame")?, &pieces, 0.4);

    let top = steer_limit(f, &rig, spec.steer);
    front_axle(f, &rig, spec, front, top)?;
    let lift = blade(f, &rig, spec, front)?;
    let tandems = tandem_bodies(f, &rig, spec, chassis)?;

    let parts: f64 = ["front_frame", "front_axle", "drawbar", "circle", "pitch", "blade"]
        .iter()
        .map(|p| mass(spec, p))
        .sum::<Result<f64>>()?;
    let rams = links.iter().filter(|l| l.rod.is_some()).count() as f64;
    let bars = links.len() as f64 - rams;
    let corners = 2.0 * (mass(spec, "knuckle")? + mass(spec, "wheel")?);
    let moving = tandems + parts + corners + spec.ram_mass * rams + spec.bar_mass * bars;
    inertial(f, chassis, spec.total_mass - moving, &chassis_pieces, 0.4);

    let pitch_at = f.pos(rig.pitch);
    for link in &links {
        linkage(f, spec, link, pitch_at)?;
    }
    exhaust(f);

    let mut tie = joint_eq("lean_tie", "lean_right", Some("lean_left"), [0.0, 1.0, 0.0, 0.0, 0.0], true);
    tie.set("solref", "0.005 1");
    f.equality.push(tie);
    for (side, coefs) in [("left", ackermann(f, &rig, spec.steer, 1.0)), ("right", ackermann(f, &rig, spec.steer, -1.0))] {
        let mut eq = joint_eq(&format!("ackermann_{side}"), &format!("{side}_steer"), Some("steer_cmd"), coefs, true);
        eq.set("solref", "0.005 1");
        f.equality.push(eq);
    }

    let mut tendon = El::new("fixed").with("name", "drive_forward");
    for side in ["left", "right"] {
        for part in ["roller1", "sprocket"] {
            tendon.children.push(El::new("joint").with("joint", format!("{side}_{part}_spin")).with("coef", "0.25"));
        }
    }
    f.tendon.push(tendon);
    actuators(f, spec, &lift, top)?;
    masts(f);
    Ok(())
}

/// A `<movingPart>` between two bodies: a ram if it has a rod, else a bar.
struct Link {
    name: String,
    node: NodeId,
    rod: Option<NodeId>,
    eye: NodeId,
    base: String,
    eye_body: String,
}

fn classify(f: &Forge) -> Result<Vec<Link>> {
    let v = &f.loaded.vehicle;
    let mut out = Vec::new();
    for part in &v.parts {
        let Some(reference) = &part.reference_point else { continue };
        let (Ok(node), Ok(eye)) = (f.node(&part.node), f.node(reference)) else { continue };
        let parent = f.loaded.scene.node(node).parent.context("a part has a parent")?;
        let (base, eye_body) = (f.owner_of(parent), f.owner_of(eye));
        if base == eye_body {
            continue;
        }
        let side = if f.pos(node).y >= 0.0 { "l" } else { "r" };
        let name = match (part.rods.is_empty(), base.as_str(), eye_body.as_str()) {
            (false, "front_frame", "drawbar") => format!("lift_{side}"),
            (false, "drawbar", "front_frame") => "drawbar_shift".to_owned(),
            (false, "circle", "pitch") => "pitch".to_owned(),
            (false, "front_frame", "chassis_tilt") => format!("steer_{side}"),
            (false, "front_axle", _) => "lean".to_owned(),
            (true, b, _) if b.ends_with("_knuckle") => "tie_rod".to_owned(),
            (true, b, _) if b.starts_with("lean_") => "lean_bar".to_owned(),
            _ => bail!("{}: no role for part `{}` ({base} to {eye_body})", f.machine.name, part.node),
        };
        let rod = part.rods.first().map(|r| f.node(&r.node)).transpose()?;
        out.push(Link { name, node, rod, eye, base, eye_body });
    }
    let rank = |n: &str| {
        ["lift_l", "lift_r", "drawbar_shift", "pitch", "steer_l", "steer_r", "lean", "tie_rod", "lean_bar"]
            .iter()
            .position(|x| *x == n)
    };
    out.sort_by_key(|l| rank(&l.name));
    Ok(out)
}

fn linkage(f: &mut Forge, spec: &Spec, link: &Link, pitch_at: DVec3) -> Result<()> {
    let base = f.body(&link.base).context("a part's body")?;
    let origin = f.pos(link.node);
    let mut eye = f.pos(link.eye);
    if link.rod.is_some() {
        if link.eye_body == "pitch" {
            // Its eye rides the moldboard, built pitched back.
            eye = pitch_at + DQuat::from_rotation_y(spec.rest_pitch) * (eye - pitch_at);
        }
        return ram::place(
            f,
            &Cylinder {
                name: &link.name,
                barrel: link.node,
                rod: link.rod,
                origin,
                eye,
                base,
                eye_body: &link.eye_body,
                ball: true,
                mass: spec.ram_mass,
                stroke: None,
                fit: FIT,
                driven: None,
                keep: None,
            },
        );
    }
    bar(f, spec, link, base, origin, eye);
    Ok(())
}

/// A bar that faces a point on another part: on a ball at its pivot, with a
/// light slide out to the point, which a `<connect>` holds.
fn bar(f: &mut Forge, spec: &Spec, link: &Link, parent: usize, origin: DVec3, eye: DVec3) {
    let name = &link.name;
    let length = (eye - origin).length();
    let world = Frame { rot: along(eye - origin, DVec3::Y), pos: origin };
    let body = f.add_body(name, Some(parent), world);
    let spin = spec.bar_mass * length * length / 12.0 + 0.02;
    f.bodies[body].inertial = Some(Inertial {
        pos: DVec3::X * 0.5 * length,
        mass: spec.bar_mass,
        diagonal: DVec3::new(0.02, spin, spin),
    });
    f.bodies[body].items.push(
        El::new("joint")
            .with("name", format!("{name}_pivot"))
            .with("type", "ball")
            .with("damping", "50")
            .with("armature", "0.5"),
    );
    let pieces = sweep(f, link.node, world);
    f.dress(body, &pieces, "exc_brand");
    let end = f.add_body(&format!("{name}_end"), Some(body), world);
    f.bodies[end].inertial = Some(Inertial { pos: DVec3::X * length, mass: 0.5, diagonal: DVec3::splat(0.001) });
    f.bodies[end].items.push(
        El::new("joint")
            .with("name", format!("{name}_slide"))
            .with("type", "slide")
            .with("axis", "1 0 0")
            .with("damping", "50")
            .with("armature", "0.5"),
    );
    f.equality.push(
        El::new("connect")
            .with("name", format!("{name}_eye"))
            .with("body1", format!("{name}_end"))
            .with("body2", link.eye_body.clone())
            .with("anchor", format!("{length:.5} 0 0"))
            .with("solref", "0.004 1")
            .with("solimp", "0.9 0.95 0.001"),
    );
}

fn wheel(f: &mut Forge, spec: &Spec, parent: usize, side: &str, part: &str, node: NodeId) -> Result<()> {
    let radius = tyre_radius(f, node);
    let name = format!("{side}_{part}");
    let (body, _) = drawn(f, &name, Some(parent), f.pos(node), node);
    f.bodies[body].items.push(hinge_joint(&format!("{name}_spin"), DVec3::Y, WHEEL));
    let half = DVec3::new(radius, 0.3, radius);
    f.bodies[body].inertial = Some(Inertial::solid_box(mass(spec, "wheel")?, -half, half));
    f.bodies[body].items.push(
        El::new("geom")
            .with("name", format!("{name}_tread"))
            .with("type", "ellipsoid")
            .with("size", format!("{radius:.5} {radius:.5} {TREAD_HALF_WIDTH}"))
            .with("zaxis", "0 1 0")
            .with("density", "0")
            .with("rgba", "0.95 0.45 0.10 0.45")
            .with("group", "4")
            .with("condim", "3")
            .with("friction", TREAD_FRICTION)
            .with("contype", "2")
            .with("conaffinity", "3"),
    );
    Ok(())
}

fn front_axle(f: &mut Forge, rig: &Rig, spec: &Spec, front: usize, top: f64) -> Result<()> {
    let pivot = f.pos(rig.axle_pin);
    let (axle, pieces) = drawn(f, "front_axle", Some(front), pivot, rig.axle);
    hinge(f, axle, "front_axle_oscillate", DVec3::X, (-spec.oscillation, spec.oscillation), 20_000.0, 200.0);
    inertial(f, axle, mass(spec, "front_axle")?, &pieces, 0.4);
    let cmd = f.add_body("steer_cmd", Some(axle), square(pivot));
    let joint = limited(hinge_joint("steer_cmd", DVec3::Z, STEER_CMD), -top, top);
    f.bodies[cmd].items.push(joint);
    f.bodies[cmd].inertial = Some(Inertial { pos: DVec3::ZERO, mass: 0.01, diagonal: DVec3::splat(1e-5) });
    let knuckle_mass = mass(spec, "knuckle")? / 2.0;
    for (side, corner) in ["left", "right"].into_iter().zip(&rig.front) {
        let (lean, pieces) = drawn(f, &format!("lean_{side}"), Some(axle), f.pos(corner.lean), corner.lean);
        hinge(f, lean, &format!("lean_{side}"), DVec3::X, (-spec.lean, spec.lean), 2_000.0, 20.0);
        inertial(f, lean, knuckle_mass, &pieces, 0.2);
        let (knuckle, pieces) = drawn(f, &format!("{side}_knuckle"), Some(lean), f.pos(corner.steer), corner.steer);
        hinge(f, knuckle, &format!("{side}_steer"), DVec3::Z, (-spec.steer, spec.steer), 200.0, 8.0);
        inertial(f, knuckle, knuckle_mass, &pieces, 0.2);
        wheel(f, spec, knuckle, side, "idler", corner.wheel)?;
    }
    Ok(())
}

fn tandem_bodies(f: &mut Forge, rig: &Rig, spec: &Spec, chassis: usize) -> Result<f64> {
    let mut total = 0.0;
    for (side, t) in ["left", "right"].into_iter().zip(&rig.tandems) {
        let (body, pieces) = drawn(f, &format!("{side}_tandem"), Some(chassis), f.pos(t.base), t.base);
        hinge(f, body, &format!("{side}_tandem"), DVec3::Y, (-t.limit, t.limit), 5_000.0, 50.0);
        inertial(f, body, mass(spec, "tandem")?, &pieces, 0.4);
        wheel(f, spec, body, side, "roller1", t.wheels[0])?;
        wheel(f, spec, body, side, "sprocket", t.wheels[1])?;
        total += mass(spec, "tandem")? + 2.0 * mass(spec, "wheel")?;
    }
    Ok(total)
}

/// The lift: its stops, and how hard its column pushes the blade down, N m.
struct Lift {
    stops: (f64, f64),
    down: f64,
}

/// The drawbar, circle, pitch and moldboard, and their lift.
fn blade(f: &mut Forge, rig: &Rig, spec: &Spec, front: usize) -> Result<Lift> {
    let ball = f.pos(rig.drawbar);
    let (drawbar, pieces) = drawn(f, "drawbar", Some(front), ball, rig.drawbar);
    let points = f.points(rig.blade, &[]);
    let strip: Vec<DVec3> = points.iter().copied().filter(|p| p.y.abs() < 0.3).collect();
    let z0 = strip.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let front_at = |z: f64| {
        strip
            .iter()
            .filter(|p| (p.z - z).abs() < 0.025)
            .map(|p| p.x)
            .fold(f64::NEG_INFINITY, f64::max)
    };
    let edge_x = front_at(z0 + 0.01);
    let half = points.iter().filter(|p| p.z < z0 + 0.05).map(|p| p.y.abs()).fold(0.0, f64::max);
    let pitch_at = f.pos(rig.pitch);
    let turned = |p: DVec3, a: f64| pitch_at + DQuat::from_rotation_y(a) * (p - pitch_at);
    let edge = DVec3::new(edge_x, 0.0, z0);
    let at_rest = turned(edge, spec.rest_pitch);
    let reach = (at_rest.x - ball.x).hypot(at_rest.z - ball.z);
    let stop = |height: f64| ((height - ball.z) / reach).asin() - ((at_rest.z - ball.z) / reach).asin();
    let lift = (stop(-spec.cut_below), stop(spec.lift_above));
    hinge(f, drawbar, "blade_lift", DVec3::Y, lift, 20_000.0, 300.0);
    hinge(f, drawbar, "blade_tilt", DVec3::X, (-spec.bank, spec.bank), 20_000.0, 300.0);
    inertial(f, drawbar, mass(spec, "drawbar")?, &pieces, 0.4);

    let (circle, pieces) = drawn(f, "circle", Some(drawbar), f.pos(rig.circle), rig.circle);
    // The circle goes round: a ring gear on a hydraulic motor.
    f.bodies[circle].items.push(hinge_joint("circle", DVec3::Z, Hinge(10_000.0, 200.0, None)).with("limited", "false"));
    inertial(f, circle, mass(spec, "circle")?, &pieces, 0.4);

    // Built as the mod has it, turned back to the rest pitch about its pin.
    let (pitch, pieces) = drawn(f, "pitch", Some(circle), pitch_at, rig.pitch);
    f.bodies[pitch].turn = Some(DQuat::from_rotation_y(spec.rest_pitch));
    hinge(f, pitch, "blade_pitch", DVec3::Y, (spec.pitch[0], spec.pitch[1]), 5_000.0, 50.0);
    inertial(f, pitch, mass(spec, "pitch")?, &pieces, 0.3);

    let blade_at = f.pos(rig.blade);
    let (body, pieces) = drawn(f, "blade", Some(pitch), blade_at, rig.blade);
    let slide = limited(
        El::new("joint").with("name", "blade_shift").with("type", "slide").with("axis", "0 1 0"),
        -spec.shift,
        spec.shift,
    )
    .with("damping", "5000")
    .with("armature", "50");
    f.bodies[body].items.push(slide);
    inertial(f, body, mass(spec, "blade")?, &pieces, 0.4);
    crate::plates::place(f, body);

    // Sites on the measured edge, in the blade's frame as the mod has it:
    // `edge_back` up the rake line as the moldboard stands at rest.
    let local = |p: DVec3| p - blade_at;
    let back = at_rest + DVec3::new(-0.3 * spec.rake.sin(), 0.0, 0.3 * spec.rake.cos());
    let back = turned(DVec3::new(back.x, 0.0, back.z), -spec.rest_pitch);
    let mark = |name: &str, p: DVec3| site(name, local(p), 2, 0.05).with("rgba", "0 0.8 0 0.4");
    let items = &mut f.bodies[body].items;
    items.push(mark("edge_c", edge).with("euler", format!("0 {:.6} 0", -spec.rake - spec.rest_pitch)));
    items.push(mark("edge_l", DVec3::new(edge_x, half - 0.05, z0)));
    items.push(mark("edge_r", DVec3::new(edge_x, -(half - 0.05), z0)));
    items.push(mark("edge_back", back));

    // The lift's column presses the edge down at `blade_down` with the
    // weight of what hangs on the drawbar's ball, as it stands at rest: the
    // drawbar and circle as built, the pitch and moldboard turned to rest.
    let com = |body: usize, origin: DVec3| f.bodies[body].inertial.as_ref().map_or(origin, |i| origin + i.pos);
    let hung = [
        (drawbar, com(drawbar, ball)),
        (circle, com(circle, f.pos(rig.circle))),
        (pitch, turned(com(pitch, pitch_at), spec.rest_pitch)),
        (body, turned(com(body, blade_at), spec.rest_pitch)),
    ];
    let weight: f64 = hung
        .iter()
        .map(|&(b, at)| f.bodies[b].inertial.as_ref().map_or(0.0, |i| i.mass) * GRAVITY * (ball.x - at.x))
        .sum();
    let down = spec.blade_down * (ball.x - at_rest.x) - weight;
    anyhow::ensure!(down > 0.0, "the moldboard's weight alone presses harder than `blade_down`");
    Ok(Lift { stops: lift, down })
}

/// Standard gravity, m/s2.
const GRAVITY: f64 = 9.81;

/// Wheelbase (front kingpins to the tandem pivots) and half the kingpin track.
fn steer_geometry(f: &Forge, rig: &Rig) -> (f64, f64) {
    let kingpin = f.pos(rig.front[0].steer);
    (kingpin.x - f.pos(rig.tandems[0].base).x, kingpin.y.abs())
}

/// `steer_cmd`'s stop: the bicycle angle at which the inside wheel reaches
/// its lock.
pub(crate) fn steer_stop(base: f64, half: f64, lock: f64) -> f64 {
    let t = lock.tan();
    (base * t / (base + half * t)).atan()
}

/// A front wheel's steer as a quartic in `steer_cmd`, turning about a point
/// on the driven axles' line.
pub(crate) fn ackermann_fit(base: f64, half: f64, top: f64, sign: f64) -> [f64; 5] {
    let xs: Vec<f64> = (0..=200).map(|i| -top + 2.0 * top * f64::from(i) / 200.0).collect();
    let ys: Vec<f64> = xs
        .iter()
        .map(|d| {
            let t = d.tan();
            (base * t / (base - sign * half * t)).atan()
        })
        .collect();
    fit_quartic(&xs, &ys)
}

fn steer_limit(f: &Forge, rig: &Rig, lock: f64) -> f64 {
    let (base, half) = steer_geometry(f, rig);
    steer_stop(base, half, lock)
}

fn ackermann(f: &Forge, rig: &Rig, lock: f64, sign: f64) -> [f64; 5] {
    let (base, half) = steer_geometry(f, rig);
    ackermann_fit(base, half, steer_limit(f, rig, lock), sign)
}

fn actuators(f: &mut Forge, spec: &Spec, lift: &Lift, top: f64) -> Result<()> {
    let limits: HashMap<&str, (f64, f64)> = HashMap::from([
        ("blade_lift", lift.stops),
        ("blade_tilt", (-spec.bank, spec.bank)),
        ("circle", (-spec.circle_turns, spec.circle_turns)),
        ("blade_pitch", (spec.pitch[0], spec.pitch[1])),
        ("blade_shift", (-spec.shift, spec.shift)),
        ("articulation", (-spec.articulation, spec.articulation)),
        ("lean_left", (-spec.lean, spec.lean)),
        ("steer_cmd", (-top, top)),
    ]);
    for (joint, name) in FUNCTIONS {
        let (lo, hi) = limits[joint];
        let kp = if joint == "steer_cmd" { STEER_KP } else { COLUMN_KP };
        let rate = *spec.rate.get(joint).with_context(|| format!("the rate of `{joint}`"))?;
        let force = *spec.force.get(joint).with_context(|| format!("the force of `{joint}`"))?;
        // Raising, the lift's rams hold what their relief gives; pressing
        // the blade down, only its down pressure.
        let back = if joint == "blade_lift" { lift.down.min(force) } else { force };
        f.actuator.push(
            El::new("intvelocity")
                .with("name", name)
                .with("joint", joint)
                .with("ctrlrange", format!("{} {rate}", -rate))
                .with("actrange", format!("{lo:.5} {hi:.5}"))
                .with("kp", kp.to_string())
                .with("kv", (kp * spec.column_lag).to_string())
                .with("forcerange", format!("{:.0} {force}", -back)),
        );
    }
    f.actuator.push(
        El::new("velocity")
            .with("name", "function.drive")
            .with("tendon", "drive_forward"),
    );
    for side in ["left", "right"] {
        for part in ["idler", "roller1", "sprocket"] {
            f.actuator.push(
                El::new("damper")
                    .with("name", format!("brake.{side}_{part}"))
                    .with("joint", format!("{side}_{part}_spin"))
                    .with("kv", "5e7")
                    .with("ctrlrange", "0 1"),
            );
        }
    }
    Ok(())
}
