//! The tipper truck class: a frame on a sprung, rolling, steered front axle
//! and a sprung bogie of two driven twin axles on walking beams, with a body
//! that tips on one oil column and a tailgate that swings out with it.
//!
//! Which node is which is read off the mod's components, wheels, tip side,
//! fill volume, steering and telescopic `<movingPart>`.

use std::collections::BTreeMap;

use anyhow::{Context, Result, bail};
use i3d_to_mjcf::Loaded;
use i3d_to_mjcf::i3d::NodeId;
use i3d_to_mjcf::math::{Frame, affine_z_up, z_up};
use glam::DVec3;
use serde::Deserialize;

use crate::Machine;
use crate::el::El;
use crate::excavator::{Hinge, cab_levers, exhaust, hinge_joint, joint_eq, levers, limited, masts, sweep};
use crate::forge::{Forge, Inertial, Placed, along, v3};
use crate::grader::{ackermann_fit, drawn, hinge, inertial, square, steer_stop};

const G: f64 = 9.81;
const WHEEL: Hinge = Hinge(8.0, 4.0, Some(200.0));
const STEER_CMD: Hinge = Hinge(8.0, 0.2, Some(1.0));
const TREAD_HALF_WIDTH: f64 = 0.035;
const TREAD_FRICTION: &str = "2 0.005 0.0001";
/// Turns of the steering wheel for a radian of road wheel.
const COLUMN_RATIO: f64 = 18.0;

/// What a truck's mod does not state.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Spec {
    /// From `[published]`.
    #[serde(skip)]
    pub total_mass: f64,
    /// `bogie`, `beam`, `front_axle`, `body`, `door`, `wheel`, `knuckle`.
    pub mass: BTreeMap<String, f64>,
    pub ram_mass: f64,
    pub front_spring: f64,
    pub front_damping: f64,
    pub front_travel: f64,
    pub front_roll: f64,
    pub rear_spring: f64,
    pub rear_damping: f64,
    pub rear_travel: f64,
    /// Radians each way.
    pub walk: f64,
    /// Where the frame and cab's own mass sits: x, z.
    pub chassis_com: [f64; 2],
    /// Half the thickness of the body's floor and boards.
    pub board: f64,
    pub tip_time: f64,
    pub tip_force: f64,
    /// Degrees the tailgate opens off the body at full tip, where it differs
    /// from the mod's door animation.
    #[serde(default)]
    pub gate_angle: Option<f64>,
    pub steer_rate: f64,
    /// The drawn nodes the cab's collision box is laid out from.
    pub cab: String,
    pub roof: String,
}

/// The mod's nodes, by what they do.
struct Rig {
    frame: NodeId,
    axle: NodeId,
    axle_pin: NodeId,
    roll: f64,
    lock: f64,
    centre: NodeId,
    /// Per side: the steering knuckle and the wheel.
    front: [(NodeId, NodeId); 2],
    /// Per side: the two driven wheels, foremost first.
    rear: [[NodeId; 2]; 2],
    radius: f64,
    tip: NodeId,
    door: NodeId,
    fill: NodeId,
    barrel: NodeId,
    stages: Vec<NodeId>,
    eye: NodeId,
    column: NodeId,
    camera: NodeId,
}

/// The hinge an `<animation>` turns `node` on: its world axis, signed so +
/// plays it forward, and the angle it sweeps.
pub(crate) fn clip_hinge(f: &Forge, name: &str, node: NodeId) -> Result<(DVec3, f64)> {
    let v = &f.loaded.vehicle;
    let clip = v.animations.get(name).with_context(|| format!("animation `{name}`"))?;
    for part in &clip.parts {
        if f.node(&part.node).ok() != Some(node) {
            continue;
        }
        let (Some(a), Some(b)) = (part.start_rot, part.end_rot) else { continue };
        let delta = (b - a).to_array();
        let moved: Vec<usize> = (0..3).filter(|&i| delta[i].abs() > 1e-6).collect();
        let [i] = moved[..] else { continue };
        let parent = f.loaded.scene.node(node).parent.map_or(Frame::IDENTITY, |p| f.frame(p));
        let axis = parent.rot * z_up([DVec3::X, DVec3::Y, DVec3::Z][i]);
        let sweep = delta[i].to_radians();
        return Ok(if sweep < 0.0 { (-axis, -sweep) } else { (axis, sweep) });
    }
    bail!("`{name}` does not turn its first part about one axis")
}

pub(crate) fn first_part(f: &Forge, name: &str) -> Result<NodeId> {
    let clip = f.loaded.vehicle.animations.get(name).with_context(|| format!("animation `{name}`"))?;
    f.node(&clip.parts.first().context("an animation with parts")?.node)
}

impl Rig {
    fn read(f: &Forge) -> Result<Self> {
        let (v, scene) = (&f.loaded.vehicle, &f.loaded.scene);
        let frame = *scene.roots.first().context("a scene root")?;
        let joint = v.joints.iter().find(|j| j.rot_limit.z.abs() > 0.0).context("the front axle's joint")?;
        let axle = *scene.roots.get(joint.b).context("the front axle's component")?;

        let mut front: [Option<(NodeId, NodeId)>; 2] = [None, None];
        let mut rear: [Vec<(NodeId, f64)>; 2] = [Vec::new(), Vec::new()];
        let mut radius = None;
        for wheel in &v.wheels {
            let repr = f.node(&wheel.repr)?;
            let side = usize::from(f.pos(repr).y < 0.0);
            match &wheel.drive {
                Some(drive) => {
                    let knuckle = scene.node(repr).parent.context("a steered wheel's knuckle")?;
                    front[side] = Some((knuckle, f.node(drive)?));
                }
                None => {
                    radius = radius.or(wheel.radius);
                    rear[side].push((repr, f.pos(repr).x));
                }
            }
        }
        let [Some(front_left), Some(front_right)] = front else { bail!("a truck has two steered wheels") };
        let pair = |row: &mut Vec<(NodeId, f64)>| -> Result<[NodeId; 2]> {
            row.sort_by(|a, b| b.1.total_cmp(&a.1));
            let &[(a, _), (b, _)] = &row[..] else { bail!("two driven axles") };
            Ok([a, b])
        };
        let [mut left, mut right] = rear;
        let rear = [pair(&mut left)?, pair(&mut right)?];

        let tip = first_part(f, v.tip_animation.as_deref().context("a tip side")?)?;
        let door = first_part(f, v.door_animation.as_deref().context("a tip side's door")?)?;

        // The telescopic ram: the part with rods, off the frame, on the body.
        let ram = v
            .parts
            .iter()
            .filter(|p| !p.rods.is_empty())
            .filter_map(|p| {
                let barrel = f.node(&p.node).ok()?;
                let eye = f.node(p.reference_point.as_deref()?).ok()?;
                (scene.is_under(eye, tip) && !scene.is_under(barrel, tip)).then_some((p, barrel, eye))
            })
            .max_by_key(|(p, ..)| p.rods.len())
            .context("the tipping ram")?;
        let mut stages = vec![f.node(&ram.0.rods[0].node)?];
        let stem = |n: NodeId| scene.node(n).name.trim_end_matches(|c: char| c.is_ascii_digit()).to_owned();
        while let Some(&next) = scene
            .node(*stages.last().context("a stage")?)
            .children
            .iter()
            .find(|&&c| stem(c) == stem(stages[0]))
        {
            stages.push(next);
        }
        let wheel = scene.node(f.node(v.steering_wheel.as_deref().context("a steering wheel")?)?);
        Ok(Self {
            frame,
            axle,
            axle_pin: f.node(&joint.node)?,
            roll: joint.rot_limit.z.abs(),
            lock: v.steer_max.context("a steering lock")?,
            centre: f.node(v.steer_center.as_deref().context("a steering centre")?)?,
            front: [front_left, front_right],
            rear,
            radius: radius.context("a tyre radius")?,
            tip,
            door,
            fill: f.node(v.fill_volume.as_deref().context("a fill volume")?)?,
            barrel: ram.1,
            stages,
            eye: ram.2,
            column: wheel.parent.context("the steering column")?,
            camera: f.node(v.inside_camera.as_deref().context("a cab camera")?)?,
        })
    }
}

/// How far to move the mod so its rear tyres stand on the ground.
///
/// # Errors
/// The mod has no undriven wheel with a radius.
pub fn standing(machine: &Machine, loaded: &Loaded) -> Result<[f64; 3]> {
    let (v, scene) = (&loaded.vehicle, &loaded.scene);
    let world: Vec<_> = scene.worlds().into_iter().map(affine_z_up).collect();
    let (wheel, radius) = v
        .wheels
        .iter()
        .filter(|w| w.drive.is_none())
        .filter_map(|w| Some((v.node(scene, &w.repr)?, w.radius?)))
        .filter(|(n, _)| world[n.index()].translation.y > 0.0)
        .max_by(|a, b| world[a.0.index()].translation.x.total_cmp(&world[b.0.index()].translation.x))
        .with_context(|| format!("{}: no rear wheel", machine.name))?;
    Ok([0.0, 0.0, radius - world[wheel.index()].translation.z])
}

fn mass(spec: &Spec, part: &str) -> Result<f64> {
    spec.mass.get(part).copied().with_context(|| format!("the mass of `{part}`"))
}

/// A box that only other machines meet (`conaffinity` 1), or the ground too (3).
pub(crate) fn steel(name: &str, pos: DVec3, half: DVec3, friction: &str, conaffinity: &str) -> El {
    El::new("geom")
        .with("name", name)
        .with("type", "box")
        .with("pos", v3(pos))
        .with("size", v3(half))
        .with("group", "3")
        .with("rgba", "0.9 0.7 0.1 0.3")
        .with("contype", "2")
        .with("conaffinity", conaffinity)
        .with("density", "0")
        .with("condim", "3")
        .with("friction", friction)
}

/// Build a truck.
///
/// # Errors
/// The mod is not rigged as a tipper, or a file cannot be written.
pub fn build(f: &mut Forge) -> Result<()> {
    let m = f.machine;
    let spec = m.truck.as_ref().context("a truck has a [truck] table")?;
    let rig = Rig::read(f)?;
    claim(f, &rig);

    let (chassis, _) = drawn(f, "chassis_tilt", None, DVec3::ZERO, rig.frame);
    f.bodies[chassis].items.push(El::new("freejoint").with("name", "chassis_free"));
    let eye = f.pos(rig.camera);
    f.bodies[chassis].items.push(
        El::new("camera")
            .with("name", "cab")
            .with("pos", v3(eye))
            .with("xyaxes", "0 -1 0  0.208 0 0.978")
            .with("fovy", "65"),
    );
    steering_wheel(f, &rig, chassis);
    cab_levers(f, chassis);

    let moving = ["front_axle", "body", "door", "bogie"].iter().map(|p| mass(spec, p)).sum::<Result<f64>>()?
        + 6.0 * mass(spec, "wheel")?
        + 2.0 * mass(spec, "knuckle")?
        + 2.0 * mass(spec, "beam")?
        + spec.ram_mass
        + 1.0;
    let (front_load, rear_load) = sprung_loads(f, &rig, spec, moving)?;
    let top = {
        let (base, half) = steer_geometry(f, &rig);
        steer_stop(base, half, rig.lock)
    };
    front_axle(f, &rig, spec, chassis, front_load, top)?;
    rear_bogie(f, &rig, spec, chassis, rear_load)?;
    let tip_sweep = tipper(f, &rig, spec, chassis)?;

    // The frame's, the engine's and the cab's mass sit low: the drawn box
    // would put it 2.3 m up, on a truck that would roll in a turn.
    let [cx, cz] = spec.chassis_com;
    let (lo, hi) = (DVec3::new(cx - 3.0, -0.9, cz - 0.7), DVec3::new(cx + 3.0, 0.9, cz + 0.7));
    f.bodies[chassis].inertial = Some(Inertial::solid_box(spec.total_mass - moving, lo, hi));
    hulls(f, &rig, spec, chassis)?;
    tip_ram(f, "tip", rig.barrel, &rig.stages, rig.eye, spec.ram_mass, chassis, "body")?;

    let tie = |name: String, a: String, b: Option<&str>, c: [f64; 5]| {
        let mut eq = joint_eq(&name, &a, b, c, true);
        eq.set("solref", "0.005 1");
        eq
    };
    for side in ["left", "right"] {
        let lock = format!("{side}_roller1_spin");
        f.equality.push(tie(
            format!("{side}_interaxle_lock"),
            format!("{side}_sprocket_spin"),
            Some(&lock),
            [0.0, 1.0, 0.0, 0.0, 0.0],
        ));
    }
    let (base, half) = steer_geometry(f, &rig);
    for (side, sign) in [("left", 1.0), ("right", -1.0)] {
        let coefs = ackermann_fit(base, half, top, sign);
        f.equality.push(tie(format!("ackermann_{side}"), format!("{side}_steer"), Some("steer_cmd"), coefs));
    }
    f.equality.push(tie(
        "steer_column".to_owned(),
        "steering_wheel_spin".to_owned(),
        Some("steer_cmd"),
        [0.0, COLUMN_RATIO, 0.0, 0.0, 0.0],
    ));

    let mut drive = El::new("fixed").with("name", "drive_forward");
    for side in ["left", "right"] {
        for part in ["roller1", "sprocket"] {
            drive.children.push(El::new("joint").with("joint", format!("{side}_{part}_spin")).with("coef", "0.25"));
        }
    }
    f.tendon.push(drive);
    actuators(f, spec, tip_sweep, top);
    exhaust(f);
    masts(f);
    Ok(())
}

fn claim(f: &mut Forge, rig: &Rig) {
    let mut owned = vec![(rig.axle, "front_axle"), (rig.tip, "body"), (rig.door, "door")];
    owned.push((rig.barrel, "ram.tip.barrel"));
    for (node, body) in owned {
        f.claimed.insert(node);
        f.owners.insert(node, body.to_owned());
    }
    f.claimed.insert(rig.column);
    f.claimed.extend(rig.stages.iter().copied());
    for &(knuckle, wheel) in &rig.front {
        f.claimed.insert(knuckle);
        f.claimed.insert(wheel);
    }
    f.claimed.extend(rig.rear.iter().flatten().copied());
    for (node, _) in levers(f) {
        f.claimed.insert(node);
    }
    // FS's lesser levels of detail: `lod0` is the shape drawn up close.
    let lesser: Vec<NodeId> = f
        .loaded
        .scene
        .nodes
        .iter()
        .enumerate()
        .filter(|(_, n)| {
            let digit = n.name.strip_suffix(|c: char| ('1'..='9').contains(&c));
            digit.is_some_and(|rest| rest.ends_with("lod"))
        })
        .map(|(i, _)| NodeId(i as u32))
        .collect();
    f.claimed.extend(lesser);
}

fn steering_wheel(f: &mut Forge, rig: &Rig, chassis: usize) {
    let (body, _) = drawn(f, "steering_wheel", Some(chassis), f.pos(rig.column), rig.column);
    // The column leans back toward the driver: its axis is the node's own.
    let axis = f.frame(rig.column).rot * DVec3::Y;
    f.bodies[body].items.push(hinge_joint("steering_wheel_spin", axis, Hinge(2.0, 0.05, None)));
    f.bodies[body].inertial =
        Some(Inertial::solid_box(2.0, DVec3::new(-0.25, -0.25, -0.05), DVec3::new(0.25, 0.25, 0.05)));
}

/// Wheelbase (kingpins to the steering centre) and half the kingpin track.
fn steer_geometry(f: &Forge, rig: &Rig) -> (f64, f64) {
    let kingpin = f.pos(rig.front[0].0);
    (kingpin.x - f.pos(rig.centre).x, kingpin.y.abs())
}

/// What the empty truck's sprung mass puts on the front springs and the
/// bogie's, kg: shared between the two by their moments.
fn sprung_loads(f: &Forge, rig: &Rig, spec: &Spec, moving: f64) -> Result<(f64, f64)> {
    let x_front = f.pos(rig.axle_pin).x;
    let x_rear = rig.rear.iter().flatten().map(|&n| f.pos(n).x).sum::<f64>() / 4.0;
    let pivot = f.pos(rig.tip);
    let parts = [
        (spec.total_mass - moving, spec.chassis_com[0]),
        (mass(spec, "body")?, pivot.x + 2.3),
        (mass(spec, "door")?, pivot.x - 0.2),
        (spec.ram_mass, f.pos(rig.barrel).x),
    ];
    let front = parts.iter().map(|(m, x)| m * (x - x_rear)).sum::<f64>() / (x_front - x_rear);
    Ok((front, parts.iter().map(|p| p.0).sum::<f64>() - front))
}

/// A sprung slide, preloaded so at its zero it bears `load` kg.
pub(crate) fn spring(name: &str, stiffness: f64, damping: f64, travel: f64, armature: f64, load: f64) -> El {
    let reference = (-load * G / stiffness * 1e5).round() / 1e5;
    limited(El::new("joint").with("name", name).with("type", "slide").with("axis", "0 0 1"), -travel, travel)
        .with("stiffness", stiffness.to_string())
        .with("springref", reference.to_string())
        .with("damping", damping.to_string())
        .with("armature", armature.to_string())
}

fn wheel(f: &mut Forge, rig: &Rig, spec: &Spec, parent: usize, side: &str, part: &str, node: NodeId) -> Result<()> {
    let name = format!("{side}_{part}");
    let (body, _) = drawn(f, &name, Some(parent), f.pos(node), node);
    f.bodies[body].items.push(hinge_joint(&format!("{name}_spin"), DVec3::Y, WHEEL));
    let r = rig.radius;
    let half = DVec3::new(r, 0.3, r);
    f.bodies[body].inertial = Some(Inertial::solid_box(mass(spec, "wheel")?, -half, half));
    f.bodies[body].items.push(
        El::new("geom")
            .with("name", format!("{name}_tread"))
            .with("type", "ellipsoid")
            .with("size", format!("{r:.5} {r:.5} {TREAD_HALF_WIDTH}"))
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

fn front_axle(f: &mut Forge, rig: &Rig, spec: &Spec, chassis: usize, load: f64, top: f64) -> Result<()> {
    let pivot = f.pos(rig.axle_pin);
    let leaf = f.add_body("front_spring", Some(chassis), square(pivot));
    f.bodies[leaf].inertial = Some(Inertial { pos: DVec3::ZERO, mass: 1.0, diagonal: DVec3::splat(0.01) });
    let joint = spring("front_spring", spec.front_spring, spec.front_damping, spec.front_travel, 10.0, load);
    f.bodies[leaf].items.push(joint);

    let (axle, pieces) = drawn(f, "front_axle", Some(leaf), pivot, rig.axle);
    let roll = limited(hinge_joint("front_axle_oscillate", DVec3::X, Hinge(30_000.0, 200.0, None)), -rig.roll, rig.roll)
        .with("stiffness", spec.front_roll.to_string());
    f.bodies[axle].items.push(roll);
    inertial(f, axle, mass(spec, "front_axle")?, &pieces, 0.4);
    let cmd = f.add_body("steer_cmd", Some(axle), square(pivot));
    let joint = limited(hinge_joint("steer_cmd", DVec3::Z, STEER_CMD), -top, top);
    f.bodies[cmd].items.push(joint);
    f.bodies[cmd].inertial = Some(Inertial { pos: DVec3::ZERO, mass: 0.01, diagonal: DVec3::splat(1e-5) });
    for (side, &(knuckle, node)) in ["left", "right"].into_iter().zip(&rig.front) {
        let body = f.add_body(&format!("{side}_knuckle"), Some(axle), square(f.pos(knuckle)));
        hinge(f, body, &format!("{side}_steer"), DVec3::Z, (-rig.lock, rig.lock), 200.0, 8.0);
        f.bodies[body].inertial =
            Some(Inertial::solid_box(mass(spec, "knuckle")?, DVec3::splat(-0.2), DVec3::splat(0.2)));
        wheel(f, rig, spec, body, side, "idler", node)?;
    }
    Ok(())
}

/// A sprung slide under the frame between the two driven axles, and on it a
/// walking beam each side carrying both its hubs.
fn rear_bogie(f: &mut Forge, rig: &Rig, spec: &Spec, chassis: usize, load: f64) -> Result<()> {
    let points: Vec<DVec3> = rig.rear.iter().flatten().map(|&n| f.pos(n)).collect();
    let mean = points.iter().copied().sum::<DVec3>() / points.len() as f64;
    let centre = DVec3::new(mean.x, 0.0, mean.z);
    let bogie = f.add_body("rear_bogie", Some(chassis), square(centre));
    let half = DVec3::new(0.8, 0.5, 0.15);
    f.bodies[bogie].inertial = Some(Inertial::solid_box(mass(spec, "bogie")?, -half, half));
    let joint = spring("rear_spring", spec.rear_spring, spec.rear_damping, spec.rear_travel, 20.0, load);
    f.bodies[bogie].items.push(joint);
    for (side, row) in ["left", "right"].into_iter().zip(&rig.rear) {
        let y = row.iter().map(|&n| f.pos(n).y).sum::<f64>() / 2.0;
        let beam = f.add_body(&format!("{side}_beam"), Some(bogie), square(DVec3::new(centre.x, y, centre.z)));
        let half = DVec3::new(0.8, 0.1, 0.1);
        f.bodies[beam].inertial = Some(Inertial::solid_box(mass(spec, "beam")?, -half, half));
        hinge(f, beam, &format!("{side}_walk"), DVec3::Y, (-spec.walk, spec.walk), 20_000.0, 20.0);
        wheel(f, rig, spec, beam, side, "roller1", row[0])?;
        wheel(f, rig, spec, beam, side, "sprocket", row[1])?;
    }
    Ok(())
}

/// The body and its tailgate. Returns the body's sweep.
fn tipper(f: &mut Forge, rig: &Rig, spec: &Spec, chassis: usize) -> Result<f64> {
    let v = &f.loaded.vehicle;
    let (tip_clip, door_clip) = (
        v.tip_animation.clone().context("a tip side")?,
        v.door_animation.clone().context("a tip side's door")?,
    );
    let pivot = f.pos(rig.tip);
    let (body, _) = drawn(f, "body", Some(chassis), pivot, rig.tip);
    let (axis, tip_sweep) = clip_hinge(f, &tip_clip, rig.tip)?;
    hinge(f, body, "body_tip", axis, (0.0, tip_sweep), 50_000.0, 500.0);

    let door_at = f.pos(rig.door);
    let (door, pieces) = drawn(f, "door", Some(body), door_at, rig.door);
    let (axis, mod_door) = clip_hinge(f, &door_clip, rig.door)?;
    let door_sweep = spec.gate_angle.map_or(mod_door, f64::to_radians);
    hinge(f, door, "door", axis, (0.0, door_sweep), 300.0, 20.0);
    inertial(f, door, mass(spec, "door")?, &pieces, 0.3);
    // The mod's door animation opens the tailgate with the body's tip: a
    // servo, as a hauler's, fully open at the full tip.
    gate_servo(f, &pieces, door_at, mass(spec, "door")?, door_sweep, tip_sweep);

    // The load space: the fill volume's box, as a site at its middle.
    let (lo, hi) = f
        .pieces
        .iter()
        .filter(|p| p.node == rig.fill)
        .flat_map(|p| p.positions.iter())
        .fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, b), p| (a.min(*p), b.max(*p)));
    if lo.x > hi.x {
        bail!("{}: the fill volume draws nothing", f.machine.name);
    }
    let half = (hi - lo) / 2.0;
    let mid = (lo + hi) / 2.0 - pivot;
    f.bodies[body].items.push(
        El::new("site")
            .with("name", "bed")
            .with("type", "box")
            .with("pos", v3(mid))
            .with("size", v3(half))
            .with("group", "4")
            .with("rgba", "0.6 0.4 0.2 0.3"),
    );
    // The tub's inside as the soil meets it, fitted to its art.
    crate::tub::place(f, body, mid - half, mid + half);
    // The tub's steel is its floor and boards, round the load space.
    let b = spec.board;
    let tub_lo = DVec3::new(mid.x - half.x, -half.y, mid.z - half.z - b);
    let tub_hi = DVec3::new(mid.x + half.x, half.y, mid.z + half.z);
    f.bodies[body].inertial = Some(Inertial::solid_box(mass(spec, "body")?, tub_lo, tub_hi));

    // What another machine's bucket meets; never the ground a tipped body nears.
    let friction = "0.6 0.005 0.0001";
    // Each stands in from the fill volume by a share of the space
    // ([`BUFFER`]), so soil lying against it is inside the steel as drawn.
    let i = 2.0 * BUFFER * half;
    let boards = [
        ("body_floor", DVec3::new(mid.x, 0.0, mid.z - half.z - b + i.z), DVec3::new(half.x + 2.0 * b, half.y + 2.0 * b, b)),
        ("body_head", DVec3::new(mid.x + half.x + b - i.x, 0.0, mid.z), DVec3::new(b, half.y + 2.0 * b, half.z)),
        ("body_left", DVec3::new(mid.x, half.y + b - i.y, mid.z), DVec3::new(half.x, b, half.z)),
        ("body_right", DVec3::new(mid.x, -half.y - b + i.y, mid.z), DVec3::new(half.x, b, half.z)),
    ];
    for (name, pos, size) in boards {
        f.bodies[body].items.push(steel(name, pos, size, friction, "1"));
    }
    let local = door_at - pivot;
    let slab = DVec3::new(mid.x - half.x - b + i.x - local.x, 0.0, mid.z - local.z);
    let slab_size = DVec3::new(b, half.y + 2.0 * b, half.z);
    f.bodies[door].items.push(steel("door_slab", slab, slab_size, friction, "1"));

    // The load's mass, written by the soil as the body fills.
    let load = f.add_body("bed_load", Some(body), square(pivot + mid));
    f.bodies[load].inertial = Some(Inertial { pos: DVec3::ZERO, mass: 0.0, diagonal: DVec3::ZERO });
    Ok(tip_sweep)
}

/// How far in from the fill volume the tub's floor and boards stand, as a
/// share of the space that way: the volume is a square box and the steel
/// drawn round it is not (its bottom corners are cut off), so soil lying
/// against a board at the volume's own face showed through the steel.
pub(crate) const BUFFER: f64 = 0.02;

/// The frame and the cab as boxes that meet other machines only, and the
/// belly between the axles, which is what stands on the soil.
fn hulls(f: &mut Forge, rig: &Rig, spec: &Spec, chassis: usize) -> Result<()> {
    let friction = "0.8 0.005 0.0001";
    let hinge_at = f.pos(rig.tip);
    let cab = f.pos(f.named(&spec.cab)?);
    let roof = f.pos(f.named(&spec.roof)?);
    let top = hinge_at.z - 0.05;
    let r = rig.radius + 0.1;
    let rear = rig.rear.iter().flatten().map(|&n| f.pos(n).x).fold(f64::NEG_INFINITY, f64::max);
    let front = f.pos(rig.axle_pin).x;
    let boxes = [
        ("frame_hull", DVec3::new(hinge_at.x - 0.4, -0.5, top - 0.4), DVec3::new(cab.x + 1.2, 0.5, top), "1"),
        ("cab_hull", DVec3::new(cab.x - 1.1, -1.25, top), DVec3::new(cab.x + 1.2, 1.25, roof.z + 0.55), "1"),
        ("belly_hull", DVec3::new(rear + r, -0.5, top - 0.4), DVec3::new(front - r, 0.5, top - 0.3), "3"),
    ];
    for (name, lo, hi, conaffinity) in boxes {
        f.bodies[chassis].items.push(steel(name, (lo + hi) / 2.0, (hi - lo) / 2.0, friction, conaffinity));
    }
    Ok(())
}

/// A tailgate worked by its body's tip, as a hauler's is through its
/// linkage and a tipper's door animation turns it: a position servo on its
/// hinge (`gate`) whose target earth-sim's plant sets each step from the
/// body's tip, opening in step with it to `open` rad at `full_tip`
/// (`gate.full_tip`) and held open past it. Stiff enough that the load and
/// the heap cannot hold it: 0.1 rad off asks its whole torque, ten times the
/// gate's own weight at its art's reach from the hinge (the HM460's 377 kN
/// m), damped near critical for that mass at that reach.
pub(crate) fn gate_servo(f: &mut Forge, pieces: &[Placed], door_at: DVec3, door_mass: f64, open: f64, full_tip: f64) {
    let reach = (pieces.iter().fold(DVec3::ZERO, |a, p| a.max((p.lo - door_at).abs().max((p.hi - door_at).abs())))).length();
    let weight = door_mass * G * reach;
    let torque = (10.0 * weight).max(1e5).round();
    let kp = (torque / 0.1).round();
    let kv = (2.0 * (kp * door_mass * reach * reach).sqrt()).round();
    f.actuator.push(
        El::new("position")
            .with("name", "gate")
            .with("joint", "door")
            .with("kp", format!("{kp}"))
            .with("kv", format!("{kv}"))
            .with("ctrlrange", format!("0 {open:.5}"))
            .with("forcerange", format!("{} {torque}", -torque)),
    );
    f.custom.push(El::new("numeric").with("name", "gate.full_tip").with("data", format!("{full_tip:.5}")));
    f.note(
        "gate",
        "door",
        format!("a position servo, {torque} N m, kp {kp}, open {open:.3} rad at a tip of {full_tip:.3}"),
        "the mod's animation turns the tailgate with the body; earth-sim sets its target from the tip",
    );
}

/// A tipping ram `name`, a passive follower: a barrel on a ball on `base`,
/// each of its `stages` on its own slide sharing the stroke, the last pinned
/// to `body` at the node `eye`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn tip_ram(
    f: &mut Forge,
    name: &str,
    barrel_node: NodeId,
    stages: &[NodeId],
    eye_node: NodeId,
    ram_mass: f64,
    base: usize,
    body: &str,
) -> Result<()> {
    let origin = f.pos(barrel_node);
    let eye = f.pos(eye_node);
    let aim = eye - origin;
    let length = aim.length();
    // The stages slide along the cylinder's own axis (the barrel's axis
    // nearest the eye), not the line to the eye, which sits off it.
    let rot = f.frame(barrel_node).rot;
    let axis = [rot * DVec3::X, rot * DVec3::Y, rot * DVec3::Z]
        .into_iter()
        .max_by(|a, b| a.dot(aim).abs().total_cmp(&b.dot(aim).abs()))
        .context("an axis")?;
    let axis = if axis.dot(aim) < 0.0 { -axis } else { axis };
    let world = Frame { rot: along(axis, DVec3::Y), pos: origin };
    let barrel = f.add_body(&format!("ram.{name}.barrel"), Some(base), world);
    f.bodies[barrel].inertial =
        Some(Inertial { pos: DVec3::X * 0.3 * length, mass: 0.6 * ram_mass, diagonal: DVec3::new(0.2, 1.0, 1.0) });
    f.bodies[barrel].items.push(
        El::new("joint").with("name", format!("ram.{name}.pivot")).with("type", "ball").with("damping", "500").with("armature", "5"),
    );
    let pieces: Vec<Placed> = sweep(f, barrel_node, world);
    f.dress_as(barrel, &pieces, "exc_ram_barrel");
    let n = stages.len() as f64;
    let mut parent = barrel;
    for (k, &node) in stages.iter().enumerate() {
        let index = k + 1;
        let stage = f.add_body(&format!("ram_{name}_stage{index}"), Some(parent), world);
        f.bodies[stage].inertial = Some(Inertial {
            pos: DVec3::X * 0.5 * length,
            mass: 0.4 * ram_mass / n,
            diagonal: DVec3::new(0.02, 0.1, 0.1),
        });
        f.bodies[stage].items.push(
            El::new("joint")
                .with("name", format!("ram_{name}_slide{index}"))
                .with("type", "slide")
                .with("axis", "1 0 0")
                .with("damping", (500.0 / n).to_string())
                .with("armature", "1"),
        );
        let pieces = sweep(f, node, world);
        f.dress_as(stage, &pieces, "exc_ram_rod");
        if index > 1 {
            let mut eq = joint_eq(
                &format!("ram_{name}_stage{index}_shares"),
                &format!("ram_{name}_slide{index}"),
                Some(&format!("ram_{name}_slide1")),
                [0.0, 1.0, 0.0, 0.0, 0.0],
                true,
            );
            eq.set("solref", "0.004 1");
            f.equality.push(eq);
        }
        parent = stage;
    }
    f.equality.push(
        El::new("connect")
            .with("name", format!("ram.{name}.eye"))
            .with("body1", format!("ram_{name}_stage{}", stages.len()))
            .with("body2", body)
            .with("anchor", v3(world.local_point(eye)))
            .with("solref", "0.004 1")
            .with("solimp", "0.9 0.95 0.001"),
    );
    Ok(())
}

fn actuators(f: &mut Forge, spec: &Spec, tip_sweep: f64, top: f64) {
    let rate = tip_sweep / spec.tip_time;
    f.actuator.push(
        El::new("intvelocity")
            .with("name", "function.body_tip")
            .with("joint", "body_tip")
            .with("ctrlrange", format!("{:.5} {rate:.5}", -rate))
            .with("actrange", format!("0 {tip_sweep:.5}"))
            .with("kp", "2e7")
            .with("kv", "0")
            .with("forcerange", format!("{} {}", -0.1 * spec.tip_force, spec.tip_force)),
    );
    f.actuator.push(
        El::new("intvelocity")
            .with("name", "function.steer")
            .with("joint", "steer_cmd")
            .with("ctrlrange", format!("{} {}", -spec.steer_rate, spec.steer_rate))
            .with("actrange", format!("{:.5} {top:.5}", -top))
            .with("kp", "2e4")
            .with("kv", "0")
            .with("forcerange", "-150000 150000"),
    );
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
}
