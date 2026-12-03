//! The articulated hauler class: a front frame carrying the cab, the engine
//! and one axle, and a rear frame behind it on an articulation that steers
//! and oscillates, carrying the tipping body and two axles on arms.
//!
//! The importer reads the frames, the articulation, the oscillation and the
//! axles' arms off the mod's components and their joints ([`adopt`]); the body
//! tips as the mod's tip animation turns it and its tailgate swings with it,
//! as a tipper's does ([`crate::truck`]). These rules name what earth-sim
//! binds and add what no mod states: the axles' springs, the masses placed by
//! the maker's axle loads, the drive, brakes and tyres.

use anyhow::{Context, Result, bail, ensure};
use glam::DVec3;
use i3d_to_mjcf::i3d::NodeId;
use i3d_to_mjcf::rig::{JointRole, Rig};
use serde::Deserialize;

use crate::adopt::{self, Feel};
use crate::el::El;
use crate::excavator::{cab_levers, exhaust, levers, masts};
use crate::forge::{Forge, Inertial, v3};
use crate::grader::{drawn, hinge, inertial};
use crate::truck::{BUFFER, clip_hinge, first_part, steel, tip_ram};

const G: f64 = 9.81;
const FEEL: Feel = Feel {
    damping: 2000.0,
    armature: 20.0,
    min_mass: 20.0,
};
const BRAKE_KV: &str = "5e7";
const STEER_KP: f64 = 2.0e7;
const STEER_LAG: f64 = 0.08;
/// The six hubs, front axle first: earth-sim's names for a six-wheeler's.
const HUBS: [&str; 6] = [
    "left_idler",
    "right_idler",
    "left_roller1",
    "right_roller1",
    "left_sprocket",
    "right_sprocket",
];
const AXLES: [&str; 2] = ["centre_axle", "rear_axle"];

/// What a hauler's mod does not state.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Spec {
    /// From `[published]`, kg.
    #[serde(skip)]
    pub total_mass: f64,
    /// The empty machine's weight on its front, centre and rear axles, as
    /// shares: the frames' masses and centres are placed by them.
    pub axle_loads: [f64; 3],
    /// m up of the front and the rear frame's own mass.
    pub com_height: [f64; 2],
    /// kg each: a tyre and rim, an axle with its arm and final drives, the
    /// body, its tailgate, the rocker between the rear axles, a hoist ram.
    pub wheel_mass: f64,
    pub axle_mass: f64,
    pub body_mass: f64,
    pub door_mass: f64,
    pub rocker_mass: f64,
    pub ram_mass: f64,
    /// N/m at an axle, both its wheels, and N s/m: the rear axles share one
    /// spring, twice this, and walk against each other on the rocker.
    pub axle_spring: f64,
    pub axle_damping: f64,
    /// m an axle travels either way at its hubs.
    pub axle_travel: f64,
    /// N m the steering rams turn the rear frame with.
    pub steer_torque: f64,
    /// Degrees either way, where the maker's differs from the mod's stops.
    #[serde(default)]
    pub articulation: Option<f64>,
    /// Degrees the body tips, where the maker's differs from the mod's.
    #[serde(default)]
    pub tip_angle: Option<f64>,
    /// s the body takes to tip, at full lever.
    pub tip_time: f64,
    /// N m the hoist holds the body with.
    pub tip_force: f64,
    /// Half the thickness of the body's floor and boards, m.
    pub board: f64,
}

/// The mod's tipping body, by what it does.
struct Bed {
    tip: NodeId,
    clip: String,
    door: NodeId,
    /// Each hoist ram: barrel, rods, eye.
    rams: Vec<(NodeId, Vec<NodeId>, NodeId)>,
    fill: NodeId,
}

/// Build a hauler.
///
/// # Errors
/// The mod is not rigged as an articulated hauler, or a file cannot be written.
pub fn build(f: &mut Forge) -> Result<()> {
    let spec = f.machine.hauler.clone().context("a hauler has a [hauler] table")?;
    let mut rig = adopt::read(f)?;
    shape(f, &mut rig, &spec)?;
    let bed = read_bed(f)?;

    adopt::claim(f, &rig);
    for node in [bed.tip, bed.door] {
        f.claimed.insert(node);
    }
    for (barrel, rods, _) in &bed.rams {
        f.claimed.insert(*barrel);
        f.claimed.extend(rods.iter().copied());
    }
    for (node, _) in levers(f) {
        f.claimed.insert(node);
    }
    let index = adopt::adopt(f, &rig, FEEL)?;
    let chassis = index[0];
    f.bodies[chassis].items.insert(0, El::new("freejoint").with("name", "chassis_free"));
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

    let rear = f.body("rear_frame").context("the rear frame")?;
    let tip_sweep = tipper(f, &spec, &bed, rear)?;
    for (k, (barrel, rods, eye)) in bed.rams.iter().enumerate() {
        let name = if bed.rams.len() == 1 { "tip".to_owned() } else { format!("tip{}", k + 1) };
        tip_ram(f, &name, *barrel, rods, *eye, spec.ram_mass, rear, "body")?;
    }
    wheels(f, &spec)?;
    weigh(f, &spec)?;
    springs(f, &spec)?;
    drive(f);
    steer(f, &spec, &rig)?;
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
    exhaust(f);
    masts(f);
    Ok(())
}

/// Name what earth-sim binds: the frames, the articulation and the
/// oscillation, the axles and their joints, the hubs.
fn shape(f: &Forge, rig: &mut Rig, spec: &Spec) -> Result<()> {
    let root = rig.bodies[0].name.clone();
    rig.rename_body(&root, "chassis_tilt");
    let steered: Vec<usize> = (0..rig.bodies.len())
        .filter(|&b| rig.bodies[b].joints.iter().any(|j| j.role == JointRole::Steer))
        .collect();
    let &[rear] = steered.as_slice() else { bail!("a hauler has one articulation, found {}", steered.len()) };
    let name = rig.bodies[rear].name.clone();
    rig.rename_body(&name, "rear_frame");
    let joint = |rig: &Rig, pick: &dyn Fn(&i3d_to_mjcf::rig::Joint) -> bool| rig.bodies[rear].joints.iter().find(|j| pick(j)).map(|j| j.name.clone());
    let steer = joint(rig, &|j| j.role == JointRole::Steer).context("the articulation")?;
    adopt::rename_joint(rig, &steer, "articulation")?;
    // + yaws the rear frame right, so the machine turns left.
    if rig.bodies[rear].joints.iter().any(|j| j.name == "articulation" && j.axis.z > 0.0) {
        adopt::flip(rig, "articulation")?;
    }
    if let Some(deg) = spec.articulation {
        for j in rig.bodies[rear].joints.iter_mut().filter(|j| j.name == "articulation") {
            j.range = Some([-deg.to_radians(), deg.to_radians()]);
        }
    }
    // The frame's roll about the hitch: what keeps all six tyres down.
    let roll = joint(rig, &|j| j.role == JointRole::Compliance && j.axis.x.abs() > 0.9).context("the rear frame's oscillation")?;
    adopt::rename_joint(rig, &roll, "oscillation")?;

    // The axles: bodies on the rear frame that carry wheels, foremost first.
    let wheel_bodies: Vec<usize> = f
        .loaded
        .vehicle
        .wheels
        .iter()
        .map(|w| rig.body_of(f.node(&w.repr)?).with_context(|| format!("the wheel `{}`", w.repr)))
        .collect::<Result<_>>()?;
    let mut axles: Vec<usize> = wheel_bodies
        .iter()
        .filter_map(|&w| rig.bodies[w].parent)
        .filter(|&a| a != 0 && a != rear)
        .collect();
    axles.sort_unstable();
    axles.dedup();
    axles.sort_by(|&a, &b| rig.bodies[b].frame.pos.x.total_cmp(&rig.bodies[a].frame.pos.x));
    ensure!(axles.len() == 2, "{}: two axles under the rear frame, found {}", f.machine.name, axles.len());
    for (&b, axle) in axles.iter().zip(AXLES) {
        ensure!(rig.bodies[b].parent == Some(rear), "{}: `{}` does not hang from the rear frame", f.machine.name, rig.bodies[b].name);
        let old = rig.bodies[b].name.clone();
        rig.rename_body(&old, axle);
        let named: Vec<(String, DVec3)> = rig.bodies[b].joints.iter().map(|j| (j.name.clone(), j.axis)).collect();
        for (joint, axis) in named {
            if axis.y.abs() > 0.9 {
                adopt::rename_joint(rig, &joint, &format!("{axle}_pitch"))?;
            } else if axis.x.abs() > 0.9 {
                adopt::rename_joint(rig, &joint, &format!("{axle}_roll"))?;
            }
        }
    }
    // What hangs between the axles on the rear frame, rocking, is the
    // rocker their struts meet.
    if let Some(b) = (0..rig.bodies.len()).find(|&b| {
        rig.bodies[b].parent == Some(rear)
            && !axles.contains(&b)
            && rig.bodies[b].joints.iter().any(|j| j.role == JointRole::Compliance)
    }) {
        let old = rig.bodies[b].name.clone();
        rig.rename_body(&old, "rocker");
    }

    // The hubs: side by where they are, role by what carries them.
    for &b in &wheel_bodies {
        let side = if rig.bodies[b].frame.pos.y > 0.0 { "left" } else { "right" };
        let part = match rig.bodies[b].parent {
            Some(0) => "idler",
            Some(p) if p == axles[0] => "roller1",
            Some(p) if p == axles[1] => "sprocket",
            _ => bail!("{}: a wheel on neither the front frame nor an axle", f.machine.name),
        };
        let hub = format!("{side}_{part}");
        ensure!(rig.body(&hub).is_none(), "{}: two wheels at {hub}", f.machine.name);
        let old = rig.bodies[b].name.clone();
        rig.rename_body(&old, &hub);
        let spins: Vec<String> = rig.bodies[b].joints.iter().filter(|j| j.role == JointRole::Spin).map(|j| j.name.clone()).collect();
        for joint in spins {
            adopt::rename_joint(rig, &joint, &format!("{hub}_spin"))?;
        }
    }
    Ok(())
}

fn read_bed(f: &Forge) -> Result<Bed> {
    let (v, scene) = (&f.loaded.vehicle, &f.loaded.scene);
    let clip = v.tip_animation.clone().context("a tip side")?;
    let tip = first_part(f, &clip)?;
    // The tailgate: the tip side's door animation, or the part of the tip
    // animation that swings on the body.
    let door = match v.door_animation.as_deref() {
        Some(name) => first_part(f, name)?,
        None => {
            let animation = v.animations.get(&clip).context("the tip animation")?;
            animation
                .parts
                .iter()
                .filter(|p| p.start_rot.is_some() && p.end_rot.is_some())
                .filter_map(|p| f.node(&p.node).ok())
                .find(|&n| n != tip && scene.is_under(n, tip))
                .context("a tailgate swinging on the body")?
        }
    };
    let rams = v
        .parts
        .iter()
        .filter(|p| !p.rods.is_empty())
        .filter_map(|p| {
            let barrel = f.node(&p.node).ok()?;
            let eye = f.node(p.reference_point.as_deref()?).ok()?;
            let rods: Vec<NodeId> = p.rods.iter().filter_map(|r| f.node(&r.node).ok()).collect();
            (scene.is_under(eye, tip) && !scene.is_under(barrel, tip)).then_some((barrel, rods, eye))
        })
        .collect::<Vec<_>>();
    ensure!(!rams.is_empty(), "{}: no hoist ram from the frame to the body", f.machine.name);
    Ok(Bed { tip, clip, door, rams, fill: f.node(v.fill_volume.as_deref().context("a fill volume")?)? })
}

/// The body on the rear frame, its tailgate tied to its tip, the load space.
/// Returns the body's sweep.
fn tipper(f: &mut Forge, spec: &Spec, bed: &Bed, rear: usize) -> Result<f64> {
    let pivot = f.pos(bed.tip);
    let (body, _) = drawn(f, "body", Some(rear), pivot, bed.tip);
    let (axis, mod_sweep) = clip_hinge(f, &bed.clip, bed.tip)?;
    let tip_sweep = spec.tip_angle.map_or(mod_sweep, f64::to_radians);
    hinge(f, body, "body_tip", axis, (0.0, tip_sweep), 50_000.0, 500.0);

    let door_at = f.pos(bed.door);
    let (door, pieces) = drawn(f, "door", Some(body), door_at, bed.door);
    let door_clip = f.loaded.vehicle.door_animation.clone().unwrap_or_else(|| bed.clip.clone());
    let (door_axis, door_sweep) = clip_hinge(f, &door_clip, bed.door)?;
    hinge(f, door, "door", door_axis, (0.0, door_sweep), 300.0, 20.0);
    inertial(f, door, spec.door_mass, &pieces, 0.3);
    // The tailgate is worked by the body's tip through its linkage, as a
    // hauler's is (no ram, no lever): a position servo on its hinge whose
    // target earth-sim's plant sets each step from the body's tip, opening
    // in step with it as the mod's animation does (fully open at the mod's
    // full tip, `gate.full_tip`, held open past it). Left to hang, the heap
    // under the tail held the HM460's shut at 0.34 of its 1.4 rad and most
    // of the load in. Stiff enough that the load and the heap cannot hold
    // it: 0.1 rad off asks its whole torque, ten times the gate's own weight
    // at its art's reach from the hinge (the HM460's 377 kN m), damped near
    // critical for that mass at that reach.
    let reach = (pieces.iter().fold(DVec3::ZERO, |a, p| a.max((p.lo - door_at).abs().max((p.hi - door_at).abs())))).length();
    let weight = spec.door_mass * 9.81 * reach;
    let torque = (10.0 * weight).max(1e5).round();
    let kp = (torque / 0.1).round();
    let kv = (2.0 * (kp * spec.door_mass * reach * reach).sqrt()).round();
    f.actuator.push(
        El::new("position")
            .with("name", "gate")
            .with("joint", "door")
            .with("kp", format!("{kp}"))
            .with("kv", format!("{kv}"))
            .with("ctrlrange", format!("0 {door_sweep:.5}"))
            .with("forcerange", format!("{} {torque}", -torque)),
    );
    f.custom.push(El::new("numeric").with("name", "gate.full_tip").with("data", format!("{mod_sweep:.5}")));
    f.note(
        "gate",
        "door",
        format!("a position servo, {torque} N m, kp {kp}, open {door_sweep:.3} rad at a tip of {mod_sweep:.3}"),
        "the mod's tip animation turns the tailgate with the body; earth-sim sets its target from the tip",
    );

    // The load space: the fill volume's box, as a site at its middle.
    let (lo, hi) = f
        .pieces
        .iter()
        .filter(|p| p.node == bed.fill)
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
    let b = spec.board;
    let tub_lo = DVec3::new(mid.x - half.x, -half.y, mid.z - half.z - b);
    let tub_hi = DVec3::new(mid.x + half.x, half.y, mid.z + half.z);
    f.bodies[body].inertial = Some(Inertial::solid_box(spec.body_mass, tub_lo, tub_hi));
    let friction = "0.6 0.005 0.0001";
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
    // The tailgate's steel is a board across the load space's back end, as
    // high as the gate is drawn, as a truck's is: the art's own box is no
    // board. The HM460's gate swings on arms from the middle of the body,
    // and its box filled the back half of the space (the soil measured 3 of
    // its 27 m3). Under the gate the floor rises to the tail.
    let (gate_lo, gate_hi) = pieces.iter().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, c), p| (a.min(p.lo), c.max(p.hi)));
    ensure!(gate_lo.x <= gate_hi.x, "{}: the tailgate draws nothing", f.machine.name);
    let local = door_at - pivot;
    let floor = (mid.z - half.z - local.z).max(gate_lo.z);
    let top = gate_hi.z.max(mid.z + half.z - local.z);
    let slab = DVec3::new(mid.x - half.x - b + i.x - local.x, 0.0, f64::midpoint(floor, top));
    let slab_size = DVec3::new(b, half.y + 2.0 * b, (top - floor) / 2.0);
    f.bodies[door].items.push(steel("door_slab", slab, slab_size, friction, "1"));
    // The load's mass, written by the soil as the body fills.
    let load = f.add_body("bed_load", Some(body), crate::grader::square(pivot + mid));
    f.bodies[load].inertial = Some(Inertial { pos: DVec3::ZERO, mass: 0.0, diagonal: DVec3::ZERO });
    Ok(tip_sweep)
}

/// A hub's spin axis, in its body's frame.
fn spin_axis(f: &Forge, b: usize) -> DVec3 {
    f.bodies[b]
        .items
        .iter()
        .find(|e| e.tag == "joint" && e.attr("name").is_some_and(|n| n.ends_with("_spin")))
        .and_then(|j| j.attr("axis"))
        .map_or(DVec3::Y, |a| {
            let v: Vec<f64> = a.split_whitespace().filter_map(|x| x.parse().ok()).collect();
            DVec3::new(v[0], v[1], v[2])
        })
}

/// Each hub's mass and tread; the tyre rules set the rest ([`crate::tyres`]).
fn wheels(f: &mut Forge, spec: &Spec) -> Result<()> {
    let radius = f
        .loaded
        .vehicle
        .wheels
        .iter()
        .find_map(|w| w.radius)
        .context("a tyre radius")?;
    for hub in HUBS {
        let b = f.body(hub).with_context(|| format!("the hub `{hub}`"))?;
        let axis = spin_axis(f, b);
        let (spin, tip) = (spec.wheel_mass * radius * radius * 0.6, spec.wheel_mass * radius * radius * 0.35);
        let a = axis.abs();
        f.bodies[b].inertial = Some(Inertial {
            pos: DVec3::ZERO,
            mass: spec.wheel_mass,
            diagonal: DVec3::splat(tip) + a * (spin - tip),
        });
        f.bodies[b].items.push(
            El::new("geom")
                .with("name", format!("{hub}_tread"))
                .with("type", "ellipsoid")
                .with("size", format!("{radius:.5} {radius:.5} 0.035"))
                .with("zaxis", v3(axis))
                .with("density", "0")
                .with("rgba", "0.95 0.45 0.10 0.45")
                .with("group", "4")
                .with("condim", "3")
                .with("contype", "2")
                .with("conaffinity", "3"),
        );
    }
    Ok(())
}

/// A body's mass and centre of mass in the world.
fn com(f: &Forge, b: usize) -> (f64, DVec3) {
    f.bodies[b].inertial.as_ref().map_or((0.0, DVec3::ZERO), |i| (i.mass, f.bodies[b].world.point(i.pos)))
}

/// Whether body `b` hangs, at any depth, from `ancestor`.
fn under(f: &Forge, mut b: usize, ancestor: usize) -> bool {
    while let Some(p) = f.bodies[b].parent {
        if p == ancestor {
            return true;
        }
        b = p;
    }
    false
}

/// The axles', the rocker's and the frames' masses: every part but the
/// frames as the spec weighs it, the frames what is left of the published
/// mass, each placed so the empty machine stands on its axles as the maker
/// says it does.
fn weigh(f: &mut Forge, spec: &Spec) -> Result<()> {
    let name = f.machine.name.clone();
    let set = |f: &mut Forge, b: usize, mass: f64| {
        if let Some(i) = &mut f.bodies[b].inertial {
            let k = mass / i.mass.max(1e-9);
            i.mass = mass;
            i.diagonal *= k;
        }
    };
    for axle in AXLES {
        let b = f.body(axle).context("an axle")?;
        set(f, b, spec.axle_mass);
    }
    if let Some(b) = f.body("rocker") {
        set(f, b, spec.rocker_mass);
    }
    let front = f.body("chassis_tilt").context("the front frame")?;
    let rear = f.body("rear_frame").context("the rear frame")?;
    let x_of = |f: &Forge, n: &str| f.body(n).map(|b| f.bodies[b].world.pos.x).with_context(|| format!("the hub `{n}`"));
    let x_f = (x_of(f, "left_idler")? + x_of(f, "right_idler")?) / 2.0;
    let (x_c, x_r) = (x_of(f, "left_roller1")?, x_of(f, "left_sprocket")?);
    let x_p = f.bodies[rear].world.pos.x;
    let total = spec.total_mass;
    let [share_f, share_c, share_r] = spec.axle_loads;
    ensure!((share_f + share_c + share_r - 1.0).abs() < 0.01, "{name}: [hauler] axle_loads do not add to 1");

    // Every body but the two frames, as weighed: on the front frame's side
    // of the hitch, or the rear's.
    let parts: Vec<usize> = (0..f.bodies.len()).filter(|&b| b != front && b != rear).collect();
    let on_rear: Vec<(f64, DVec3)> = parts.iter().filter(|&&b| under(f, b, rear)).map(|&b| com(f, b)).collect();
    let on_front: Vec<(f64, DVec3)> = parts.iter().filter(|&&b| !under(f, b, rear)).map(|&b| com(f, b)).collect();
    let weighed = on_rear.iter().chain(&on_front).map(|o| o.0).sum::<f64>();
    let budget = total - weighed;
    ensure!(budget > 0.0, "{name}: its parts outweigh the published {total:.0} kg");

    // The front frame and what rides it, about the hitch: the front axle
    // carries its share. Its own mass sits where the mod's art puts it.
    let front_load = share_f * total;
    let carried = on_front.iter().map(|o| o.0 * (o.1.x - x_p)).sum::<f64>();
    let x_cf = com(f, front).1.x.max(x_p + 0.5);
    let m_front = (front_load * (x_f - x_p) - carried) / (x_cf - x_p);
    let m_rear = budget - m_front;
    ensure!(m_front > 0.0 && m_rear > 0.0, "{name}: no frame masses put {share_f:.3} of it on the front axle ({m_front:.0} and {m_rear:.0} kg)");

    // The rear frame and all on it, about the tandem's middle: what the
    // hitch takes off the front frame balances it.
    let x_t = (share_c * x_c + share_r * x_r) / (share_c + share_r);
    let hitch = front_load - m_front - on_front.iter().map(|o| o.0).sum::<f64>();
    let rest = on_rear.iter().map(|o| o.0 * (o.1.x - x_t)).sum::<f64>();
    let x_cr = x_t + (hitch * (x_p - x_t) - rest) / m_rear;

    for (b, mass, x, z) in [(front, m_front, x_cf, spec.com_height[0]), (rear, m_rear, x_cr, spec.com_height[1])] {
        let centre = f.bodies[b].world.local_point(DVec3::new(x, 0.0, z));
        let half = DVec3::new(1.5, 0.9, 0.6);
        f.bodies[b].inertial = Some(Inertial::solid_box(mass, centre - half, centre + half));
    }
    f.note("hauler", "chassis_tilt", format!("{m_front:.0} kg at x {x_cf:.2}, z {:.2}", spec.com_height[0]), format!("[published] {share_f:.3} of {total:.0} kg on the front axle"));
    f.note("hauler", "rear_frame", format!("{m_rear:.0} kg at x {x_cr:.2}, z {:.2}", spec.com_height[1]), format!("[published] {:.3} on the tandem", share_c + share_r));
    Ok(())
}

/// The rear axles as a walking pair: each pitches on its arm, one spring
/// carries what they bear together and they walk against each other freely,
/// one rising as the other falls, as far as the mod's rocker turns.
///
/// Two fixed tendons over the axles' pitch joints, each term an axle's
/// pitch times half its arm, so a tendon reads metres at the hubs:
/// `tandem_heave`, the pair's mean rise, sprung and damped, preloaded so at
/// rest it bears the empty machine's tandem load; `tandem_walk`, half their
/// difference, free within the rocker's reach times the sine of its stop.
/// Each axle rolls on the same springs, at its struts, as far as they travel.
fn springs(f: &mut Forge, spec: &Spec) -> Result<()> {
    let parse = |s: Option<&str>| -> DVec3 {
        let v: Vec<f64> = s
            .unwrap_or("0 0 0")
            .split_whitespace()
            .filter_map(|x| x.parse().ok())
            .collect();
        DVec3::new(v[0], v[1], v[2])
    };
    let total = spec.total_mass;
    let mut terms = Vec::new();
    let mut torque = 0.0;
    let mut weight = 0.0;
    for (k, axle) in AXLES.iter().enumerate() {
        let b = f.body(axle).context("an axle")?;
        let world = f.bodies[b].world;
        let joint = f.bodies[b]
            .items
            .iter()
            .position(|e| e.tag == "joint" && e.attr("name") == Some(&format!("{axle}_pitch")))
            .with_context(|| format!("`{axle}_pitch`"))?;
        let item = &f.bodies[b].items[joint];
        let pivot = world.point(parse(item.attr("pos")));
        let axis = world.rot * parse(item.attr("axis"));
        let centre = world.pos;
        let arm = (centre - pivot).with_z(0.0).length();
        ensure!(
            arm > 0.3,
            "{}: `{axle}` pitches about its own hubs, not on an arm",
            f.machine.name
        );
        // Which way the pitch lifts the hubs: + where a turn raises them.
        let lift = axis.cross(centre - pivot).z.signum() * arm;
        let load = (spec.axle_loads[k + 1] * total - spec.axle_mass - 2.0 * spec.wheel_mass) * G;
        torque += (centre - pivot).cross(DVec3::Z * load).dot(axis) / lift;
        weight += load;
        terms.push((axle, b, joint, lift));
    }
    // The rocker's stop and how far from its pivot its struts meet it.
    let rocker = f
        .body("rocker")
        .context("the rocker between the rear axles")?;
    let stop = f.bodies[rocker]
        .items
        .iter()
        .find(|e| e.tag == "joint")
        .and_then(|j| j.attr("range"))
        .and_then(|r| {
            r.split_whitespace()
                .filter_map(|x| x.parse::<f64>().ok())
                .map(f64::abs)
                .reduce(f64::max)
        })
        .context("the rocker's stop")?;
    let at = f.bodies[rocker].world.pos;
    let reach = (0..f.bodies.len())
        .filter(|&c| f.bodies[c].parent == Some(rocker))
        .map(|c| (f.bodies[c].world.pos - at).with_z(0.0).length())
        .fold(0.0, f64::max);
    ensure!(
        reach > 0.3,
        "{}: the rocker carries no struts",
        f.machine.name
    );
    let walk = reach * stop.sin();
    // The struts stand inboard of the hubs: an axle rolls on its springs
    // there.
    let strut = (0..f.bodies.len())
        .filter(|&c| f.bodies[c].parent == Some(rocker))
        .map(|c| (f.bodies[c].world.pos - at).y.abs())
        .fold(0.0, f64::max);
    ensure!(
        strut > 0.2,
        "{}: the rocker's struts stand on its centre line",
        f.machine.name
    );
    // The tendons carry the pair; the rocker and its struts follow the rear
    // axle, stopped nowhere, so they never prop it, and a light spring holds
    // the rocker where the mod draws it, the one way the loop could swing.
    let mut linkage = vec![rocker];
    let mut i = 0;
    while i < linkage.len() {
        let p = linkage[i];
        linkage.extend((0..f.bodies.len()).filter(|&c| f.bodies[c].parent == Some(p)));
        i += 1;
    }
    for &b in &linkage {
        for e in f.bodies[b].items.iter_mut().filter(|e| e.tag == "joint") {
            e.attrs.retain(|(k, _)| k != "range");
            e.set("limited", "false");
        }
    }
    if let Some(e) = f.bodies[rocker].items.iter_mut().find(|e| e.tag == "joint") {
        e.set(
            "stiffness",
            format!("{:.0}", spec.rocker_mass * G * reach * 50.0),
        );
        e.set("springref", "0");
    }

    // Both hubs a metre up is a metre on the heave tendon: its stiffness is
    // both axles' together.
    let stiffness = 2.0 * spec.axle_spring;
    // torque summed per metre at the hubs is the force the pair bears.
    let length = -torque / stiffness;
    let mut heave = El::new("fixed")
        .with("name", "tandem_heave")
        .with("stiffness", format!("{stiffness:.0}"))
        .with("springlength", format!("{length:.5}"))
        .with("damping", format!("{:.0}", 2.0 * spec.axle_damping))
        .with("limited", "true")
        .with(
            "range",
            format!("{:.5} {:.5}", -spec.axle_travel, spec.axle_travel),
        );
    let mut walker = El::new("fixed")
        .with("name", "tandem_walk")
        .with("limited", "true")
        .with("range", format!("{:.5} {:.5}", -walk, walk));
    for (i, &(axle, b, joint, lift)) in terms.iter().enumerate() {
        let sign = if i == 0 { 1.0 } else { -1.0 };
        heave.children.push(
            El::new("joint")
                .with("joint", format!("{axle}_pitch"))
                .with("coef", format!("{:.5}", lift / 2.0)),
        );
        walker.children.push(
            El::new("joint")
                .with("joint", format!("{axle}_pitch"))
                .with("coef", format!("{:.5}", sign * lift / 2.0)),
        );
        let reach = (spec.axle_travel + walk) / lift.abs();
        let item = &mut f.bodies[b].items[joint];
        item.attrs
            .retain(|(k, _)| !matches!(k.as_str(), "stiffness" | "springref" | "damping"));
        item.set("range", format!("{:.5} {:.5}", -reach, reach));
        // Its roll on the same spring, half at each side's strut, as far as
        // one strut travels.
        let roll = format!("{axle}_roll");
        let item = f.bodies[b]
            .items
            .iter_mut()
            .find(|e| e.tag == "joint" && e.attr("name") == Some(roll.as_str()))
            .with_context(|| format!("`{roll}`"))?;
        let swing = (spec.axle_travel / strut).atan();
        item.set(
            "stiffness",
            format!("{:.0}", spec.axle_spring * strut * strut),
        );
        item.set(
            "damping",
            format!("{:.0}", spec.axle_damping * strut * strut),
        );
        item.set("range", format!("{:.5} {:.5}", -swing, swing));
    }
    f.tendon.push(heave);
    f.tendon.push(walker);
    f.note(
        "hauler",
        "tandem",
        format!(
            "{:.0} kN/m over both axles, {:.0} kN at rest, {:.1} cm sag; walks {walk:.2} m each way (rocker {:.2} m at {:.1} deg)",
            stiffness / 1000.0,
            weight / 1000.0,
            weight / stiffness * 100.0,
            reach,
            stop.to_degrees()
        ),
        "[hauler] axle_spring, axle_damping, axle_travel; the mod's rocker; the published axle loads",
    );
    Ok(())
}

/// The six hubs on one tendon; a brake on each.
fn drive(f: &mut Forge) {
    let mut tendon = El::new("fixed").with("name", "drive_forward");
    for hub in HUBS {
        tendon.children.push(El::new("joint").with("joint", format!("{hub}_spin")).with("coef", format!("{:.6}", 1.0 / 6.0)));
    }
    f.tendon.push(tendon);
    f.actuator.push(El::new("velocity").with("name", "function.drive").with("tendon", "drive_forward"));
    for hub in HUBS {
        f.actuator.push(
            El::new("damper")
                .with("name", format!("brake.{hub}"))
                .with("joint", format!("{hub}_spin"))
                .with("kv", BRAKE_KV)
                .with("ctrlrange", "0 1"),
        );
    }
}

/// The articulation as an oil column at the mod's rate, held within its stops.
fn steer(f: &mut Forge, spec: &Spec, rig: &Rig) -> Result<()> {
    let joint = rig.bodies.iter().flat_map(|b| &b.joints).find(|j| j.name == "articulation").context("the articulation")?;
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
