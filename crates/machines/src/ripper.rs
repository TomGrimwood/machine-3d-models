//! A ripper the machine carries on tools of its own, not one hung on its
//! attacher from the catalog: the Cat D11's, whose frame lifts and pitches
//! on the tractor's `RipperArms` and `RipperAttach` and whose shank is an
//! item its store file bundles ([`crate::store`]).
//!
//! Its rotating `<movingTool>`s named for a ripper: the outermost lifts the
//! frame (`ripper_lift`), one nested under it pitches the shanks
//! (`ripper_tilt`), each a hinge on its own body worked at the hinge as the
//! tool rule's ripper is (`function.ripper_lift`, `function.ripper_tilt`:
//! `+` raises the tips). Its shanks are `ripper.shank_<n>` box sites on the
//! innermost body ([`crate::tool::shanks`]), the names earth-sim's soil and
//! rig bind a catalog ripper by. The mod's rams on it follow.

use anyhow::{Context, Result};
use glam::{DAffine3, DQuat, DVec3};
use i3d_to_mjcf::i3d::NodeId;
use i3d_to_mjcf::math::{Frame, z_up};
use i3d_to_mjcf::Loaded;
use i3d_to_mjcf::mechanism::{Dof, DofRole, Mechanism, Track};
use i3d_to_mjcf::vehicle::Motion;
use serde::Deserialize;

use crate::el::El;
use crate::pose;
use crate::excavator::{Hinge, hinge_joint, limited, sweep};
use crate::forge::{Forge, Inertial, Placed, mass_box};
use crate::ram::{self, Cylinder, Fit};
use crate::tool::RipperFigures;

/// What a machine's own ripper's mod does not state.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Spec {
    /// kg, frame, shanks and rams: out of the machine's operating weight.
    pub mass: f64,
    /// Degrees, over the stops of the mod's lift tool and in its sense, as
    /// `tools.toml`'s `lift_range` is over a catalog ripper's fold; the
    /// importer's rigged one (a crawler loader's) too. The build stands it
    /// at the end that raises the shanks ([`carry`]).
    pub lift_range: Option<[f64; 2]>,
    /// The maker's figures: the doctor sets the build against them
    /// (`ripper.reach`), and the hinges press and pry with them.
    #[serde(default)]
    pub published: RipperFigures,
    /// `"published"`: the mod's shank is drawn too short to reach the
    /// maker's penetration at the lift's low stop (the D11's 1.47 m for
    /// 1.61). A correction of the mod: the shank is pinned that much lower
    /// in its holder, as a real one's lower pocket sets it, its art and its
    /// tips moved down with it.
    #[serde(default)]
    pub pocket: Option<String>,
}

/// A ripper frame's pins: what holds it is its oil, not their drag.
const PIN: Hinge = Hinge(20_000.0, 50.0, Some(2000.0));
/// How far the frame gives against its oil at the hinge's limit, rad.
const GIVE: f64 = 0.01;
/// Shares of its mass: the lift's frame and arms, the shank and its
/// holder; the rest its rams'.
const LIFT_SHARE: f64 = 0.55;
const TILT_SHARE: f64 = 0.35;
const RAM_FIT: Fit = Fit {
    barrel_bend: 0.06,
    rod_bend: 0.04,
    barrel_floor: 0.2,
    rod_floor: 0.1,
    pivot_damping: 2000.0,
    pivot_armature: 10.0,
    idle_slide: (1500.0, 5.0),
    eye_timeconst: 0.008,
};

/// One of its tools: the node it turns, its hinge's world axis, its range
/// about the pose as drawn, rad, and its full-flow rate, rad/s.
#[derive(Clone, Copy)]
struct Tool {
    node: NodeId,
    axis: DVec3,
    range: [f64; 2],
    rate: f64,
}

fn tools(f: &Forge) -> Vec<Tool> {
    let scene = &f.loaded.scene;
    f.loaded
        .vehicle
        .tools
        .iter()
        .filter(|t| t.node.to_lowercase().contains("ripper"))
        .filter_map(|t| {
            let Some(Motion::Rotation { axis, min, max, speed, .. }) = t.motion else { return None };
            let node = f.node(&t.node).ok()?;
            let n = scene.node(node);
            let parent = n.parent.map_or(Frame::IDENTITY, |p| f.frame(p));
            let world = (parent.rot * z_up(n.euler_axis(axis))).normalize();
            let rest = n.rotation[axis].to_radians();
            let range = [min.unwrap_or(rest) - rest, max.unwrap_or(rest) - rest];
            Some(Tool { node, axis: world, range, rate: speed.abs().max(0.05) })
        })
        .collect()
}

/// Every machine starts with a rear tool raised to carry: its lift at the
/// stop that holds the shanks highest, so the hinge rests there and the
/// lift's oil (its `intvelocity`, whose setpoint starts at 0) holds it. Done
/// in the scene the build reads, before anything is rigged, by FS's own
/// kinematics ([`Mechanism`]): what the lift carries turns with it, a
/// component hung on its joint (the LR636's) included, and every ram re-aims
/// at its moved eye, so the rams' rest lengths and the stops are of the
/// carried pose. A ripper drawn down (the D11's frame, the LR636's shanks on
/// the ground) stood the machine on its shanks or ripped all the way through
/// a loading cycle.
///
/// The lift is the outermost `<movingTool>` named for a ripper; `stops` are
/// its range, degrees in the mod's sense (the spec's `lift_range`, else the
/// mod's stops). The scene's worlds as drawn, for [`Forge::set_drawn`], or
/// `None` when the mod has no such tool.
pub fn carry(loaded: &mut Loaded, stops: Option<[f64; 2]>) -> Option<Vec<DAffine3>> {
    let (v, scene) = (&loaded.vehicle, &loaded.scene);
    let found: Vec<(NodeId, [Option<f64>; 2], usize)> = v
        .tools
        .iter()
        .filter(|t| t.node.to_lowercase().contains("ripper"))
        .filter_map(|t| match t.motion {
            Some(Motion::Rotation { axis, min, max, .. }) => Some((v.node(scene, &t.node)?, [min, max], axis)),
            _ => None,
        })
        .collect();
    let &(lift, [min, max], axis) = found.iter().find(|(n, ..)| !found.iter().any(|(o, ..)| o != n && scene.is_under(*n, *o)))?;
    let rest = scene.node(lift).rotation[axis].to_radians();
    let [lo, hi] = stops.map(|s| s.map(f64::to_radians)).or_else(|| Some([min?, max?]))?;
    let mechanism = Mechanism::new(v, scene);
    let dof = mechanism.dofs.iter().position(|d| d.tracks.iter().any(|t| matches!(t, Track::Turn { node, .. } if *node == lift)))?;
    turn_to(loaded, &mechanism, dof, &[lo - rest, hi - rest])
}

/// [`carry`] for a catalog ripper (a subsoiler, [`crate::tool`]), its lift its
/// fold animation: each part turning about one axis, the outermost leading
/// and the parts nested in it at their share of its turn, as the tool rule
/// rigs them. `stops` are the leader's, degrees (`tools.toml`'s
/// `lift_range`, else its animation's ends): past the animation's ends, so
/// turned here, not played.
pub fn carry_fold(loaded: &mut Loaded, stops: Option<[f64; 2]>) -> Option<Vec<DAffine3>> {
    let (v, scene) = (&loaded.vehicle, &loaded.scene);
    if !v.subsoiler {
        return None;
    }
    let input = v.inputs.first().and_then(|j| v.node(scene, &j.node));
    let depth = |mut n: NodeId| {
        let mut d = 0;
        while let Some(p) = scene.node(n).parent {
            (d, n) = (d + 1, p);
        }
        d
    };
    for name in &v.folding {
        let Some(animation) = v.animations.get(name) else { continue };
        let mut turns: Vec<(NodeId, usize, f64, [f64; 2])> = animation
            .parts
            .iter()
            .filter_map(|part| {
                let node = v.node(scene, &part.node)?;
                if input.is_some_and(|i| scene.is_under(i, node)) {
                    return None;
                }
                let (a, b) = (part.start_rot?, part.end_rot?);
                let delta = (b - a).to_array();
                let moved: Vec<usize> = (0..3).filter(|&i| delta[i].abs() > 1e-6).collect();
                let [axis] = moved[..] else { return None };
                let time = (part.end_time - part.start_time).max(1e-3);
                Some((node, axis, delta[axis] / time, [a[axis], b[axis]]))
            })
            .collect();
        turns.sort_by_key(|t| depth(t.0));
        let Some(&(lead, axis, speed, ends)) = turns.first() else { continue };
        if speed.abs() < 1e-9 {
            continue;
        }
        let rest = scene.node(lead).rotation[axis];
        let [lo, hi] = stops.unwrap_or(ends);
        let tracks = turns.iter().map(|&(node, axis, s, _)| Track::Turn { node, axis: scene.node(node).euler_axis(axis), ratio: s / speed, pivot: None }).collect();
        let mut mechanism = Mechanism::new(v, scene);
        mechanism.dofs.push(Dof { name: "fold".to_owned(), role: DofRole::Compliance, range: None, speed: 0.0, stiffness: 0.0, damping: 0.0, origin: 0.0, tracks });
        let dof = mechanism.dofs.len() - 1;
        return turn_to(loaded, &mechanism, dof, &[(lo - rest).to_radians(), (hi - rest).to_radians()]);
    }
    None
}

/// Of `ends`, the value of `mechanism`'s input `dof` that holds what it moves
/// highest; the scene posed there ([`crate::pose::place`]). The scene's
/// worlds as they were.
fn turn_to(loaded: &mut Loaded, mechanism: &Mechanism, dof: usize, ends: &[f64]) -> Option<Vec<DAffine3>> {
    let scene = &loaded.scene;
    let rest = pose::solve(mechanism, dof, 0.0);
    let drawn = scene.worlds();
    // The lowest drawn point of what moves (the shanks' tips), FS's y up.
    let low = |value: f64| {
        let w = pose::solve(mechanism, dof, value);
        let y = (0..w.len())
            .filter(|&i| !w[i].abs_diff_eq(rest[i], 1e-6))
            .filter_map(|i| {
                let n = &scene.nodes[i];
                let shape = loaded.shapes.by_id.get(&n.shape?).filter(|_| n.visible && !n.non_renderable)?;
                let at = w[i] * rest[i].inverse() * drawn[i];
                shape.positions.iter().map(|p| at.transform_point3(DVec3::from(p.map(f64::from))).y).reduce(f64::min)
            })
            .fold(f64::INFINITY, f64::min);
        (w, y)
    };
    let (carried, _) = ends.iter().map(|&e| low(e)).filter(|(_, y)| y.is_finite()).max_by(|a, b| a.1.total_cmp(&b.1))?;
    Some(pose::place(loaded, &rest, &carried))
}

/// Build the machine's own ripper on `chassis`, if its mod has one; its
/// mass, kg, which the chassis's weight leaves out. Call it before the
/// chassis sweeps up what is left of the mod's art.
///
/// # Errors
/// It has a ripper and its spec states no `[ripper]`, or a node is missing.
pub fn build(f: &mut Forge, chassis: usize) -> Result<f64> {
    let all = tools(f);
    let scene = &f.loaded.scene;
    let Some(lift) = all.iter().copied().find(|t| !all.iter().any(|o| o.node != t.node && scene.is_under(t.node, o.node))) else {
        return Ok(0.0);
    };
    let tilt = all.iter().copied().find(|t| t.node != lift.node && scene.is_under(t.node, lift.node));
    let spec = f.machine.ripper.clone().with_context(|| format!("{}: its mod's ripper wants a `[ripper]` table: its mass and the maker's figures", f.machine.name))?;
    let mut lift = lift;
    if let Some([lo, hi]) = spec.lift_range {
        let n = f.loaded.scene.node(lift.node);
        let axis = f.loaded.vehicle.tools.iter().find_map(|t| match t.motion {
            Some(Motion::Rotation { axis, .. }) if f.node(&t.node).ok() == Some(lift.node) => Some(axis),
            _ => None,
        });
        let rest = axis.map_or(0.0, |a| n.rotation[a].to_radians());
        lift.range = [lo.to_radians() - rest, hi.to_radians() - rest];
        f.note("ripper", "ripper_lift", format!("{lo}..{hi} deg"), "the spec's [ripper] lift_range, over the mod's stops");
    }

    // Innermost first: each sweep claims its node, so the frame's leaves
    // the shank's.
    let lift_at = Frame { rot: DQuat::IDENTITY, pos: f.pos(lift.node) };
    let tilt_at = tilt.map(|t| Frame { rot: DQuat::IDENTITY, pos: f.pos(t.node) });
    let mut tilt_pieces = match (tilt, tilt_at) {
        (Some(t), Some(at)) => sweep(f, t.node, at),
        _ => Vec::new(),
    };
    let mut lift_pieces = sweep(f, lift.node, lift_at);
    let points = |f: &Forge, pieces: &[Placed]| -> Vec<DVec3> { pieces.iter().flat_map(|p| f.pieces[p.piece].positions.iter().copied()).collect() };
    let shank_points = if tilt.is_some() { points(f, &tilt_pieces) } else { points(f, &lift_pieces) };

    // `+` raises the tips: the lowest of the shank's points about each pin.
    let low = shank_points.iter().copied().min_by(|a, b| a.z.total_cmp(&b.z)).context("its ripper draws nothing")?;
    let signed = |t: Tool| {
        let rises = (DQuat::from_axis_angle(t.axis, 1e-3) * (low - f.pos(t.node))).z > (low - f.pos(t.node)).z;
        if rises { t } else { Tool { axis: -t.axis, range: [-t.range[1], -t.range[0]], ..t } }
    };
    let lift = signed(lift);
    let tilt = tilt.map(signed);
    let shank_points = pocket(f, &spec, lift, low, if tilt.is_some() { &mut tilt_pieces } else { &mut lift_pieces }, shank_points)?;

    let lift_body = f.add_body("ripper_lift_link", Some(chassis), lift_at);
    f.bodies[lift_body].items.push(limited(hinge_joint("ripper_lift", lift.axis, PIN), lift.range[0], lift.range[1]));
    f.dress(lift_body, &lift_pieces, "exc_brand");
    let (lo, hi) = mass_box(&lift_pieces);
    f.bodies[lift_body].inertial = Some(Inertial::solid_box(LIFT_SHARE * spec.mass, lo, hi));
    let mut shank_body = lift_body;
    if let (Some(t), Some(at)) = (tilt, tilt_at) {
        let body = f.add_body("ripper_tilt_link", Some(lift_body), at);
        f.bodies[body].items.push(limited(hinge_joint("ripper_tilt", t.axis, PIN), t.range[0], t.range[1]));
        f.dress(body, &tilt_pieces, "exc_brand");
        let (lo, hi) = mass_box(&tilt_pieces);
        f.bodies[body].inertial = Some(Inertial::solid_box(TILT_SHARE * spec.mass, lo, hi));
        shank_body = body;
    }
    let work = f.to_drawn(tilt.map_or(lift.node, |t| t.node));
    let tips = crate::tool::shanks(f, shank_body, &shank_points, f.pos(lift.node), work);
    rams(f, chassis, &spec)?;

    // At the hinges, as the tool rule works a catalog ripper's.
    let p = spec.published;
    let weight = spec.mass * 9.81;
    let lever = |f: &Forge, t: Tool| {
        let n = tips.len().max(1) as f64;
        let pin = f.pos(t.node);
        (tips.iter().map(|&q| (q - pin - t.axis * (q - pin).dot(t.axis)).length()).sum::<f64>() / n).max(0.3)
    };
    let press = |l: f64| p.penetration_force.map_or(10.0 * weight, |k| k * 1000.0) * l;
    let pry = |l: f64| p.pryout_force.map_or(10.0 * weight, |k| k * 1000.0) * l;
    for (name, t) in [("ripper_lift", Some(lift)), ("ripper_tilt", tilt)] {
        let Some(t) = t else { continue };
        let l = lever(f, t);
        let (down, up) = (press(l), pry(l));
        f.note("ripper", &format!("function.{name}"), format!("{:.0} kN m down, {:.0} up, {:.3} rad/s", down / 1e3, up / 1e3, t.rate), format!("its tips {l:.2} m from the pin; the [ripper] published forces, else 10 of its weight; the mod's rotSpeed"));
        f.actuator.push(
            El::new("intvelocity")
                .with("name", format!("function.{name}"))
                .with("joint", name)
                .with("ctrlrange", format!("{:.5} {:.5}", -t.rate, t.rate))
                .with("actrange", format!("{:.5} {:.5}", t.range[0], t.range[1]))
                .with("kp", format!("{:.4e}", down.max(up) / GIVE))
                .with("kv", "0")
                .with("forcerange", format!("{:.0} {:.0}", -down, up)),
        );
    }
    for (name, value) in [("ripper.penetration", p.penetration), ("ripper.clearance", p.clearance)] {
        if let Some(v) = value {
            f.custom.push(El::new("numeric").with("name", name).with("data", format!("{v:.4}")));
        }
    }
    let links: Vec<&str> = ["ripper_lift_link", "ripper_tilt_link"].into_iter().filter(|b| f.body(b).is_some()).collect();
    for body in links {
        f.contact.push(El::new("exclude").with("body1", "chassis_tilt").with("body2", body));
    }
    Ok(spec.mass)
}

/// The shank pinned lower in its holder where the spec corrects the mod
/// (`[ripper] pocket = "published"`): its art (`pieces`) and `points` moved
/// along its holder by what its tip (`low`, its lowest point carried),
/// turned to the lift's low stop, lacks of the published penetration. The points as they then stand.
fn pocket(f: &mut Forge, spec: &Spec, lift: Tool, low: DVec3, pieces: &mut [Placed], points: Vec<DVec3>) -> Result<Vec<DVec3>> {
    let name = f.machine.name.clone();
    match spec.pocket.as_deref() {
        None => return Ok(points),
        Some("published") => {}
        Some(other) => anyhow::bail!("{name}: `[ripper] pocket = \"{other}\"`: the one correction is \"published\""),
    }
    let want = spec.published.penetration.with_context(|| format!("{name}: `[ripper] pocket = \"published\"` wants its published penetration"))?;
    let pin = f.pos(lift.node);
    let turned = DQuat::from_axis_angle(lift.axis, lift.range[0]);
    let depth = -(pin + turned * (low - pin)).z;
    let drop = want - depth;
    anyhow::ensure!(drop > 0.0, "{name}: its shank reaches {depth:.3} m at the low stop, past the published {want:.3}: take `[ripper] pocket` out");
    // Along its holder: straight down at the low stop, where the
    // penetration is measured.
    let down = turned.inverse() * DVec3::new(0.0, 0.0, -drop);
    let mut moved: Vec<usize> = pieces.iter().map(|p| p.piece).collect();
    moved.sort_unstable();
    moved.dedup();
    for k in moved {
        for v in &mut f.pieces[k].positions {
            *v += down;
        }
    }
    for p in pieces.iter_mut() {
        (p.lo, p.hi) = (p.lo + down, p.hi + down);
    }
    f.note("ripper", "ripper.shank", format!("{drop:.3} m lower in its holder: {want:.3} m at the low stop, the mod's {depth:.3}"), "[ripper] pocket = \"published\": [ripper] published penetration");
    Ok(points.into_iter().map(|p| p + down).collect())
}

/// The mod's rams on the ripper, following its hinges: a barrel on the
/// chassis, its eye on the link its reference point rides.
fn rams(f: &mut Forge, chassis: usize, spec: &Spec) -> Result<()> {
    let all = tools(f);
    let scene = &f.loaded.scene;
    let lift = all.iter().find(|t| !all.iter().any(|o| o.node != t.node && scene.is_under(t.node, o.node))).map(|t| t.node);
    let tilt = lift.and_then(|l| all.iter().find(|t| t.node != l && scene.is_under(t.node, l)).map(|t| t.node));
    let body_of = |n: NodeId| {
        if tilt.is_some_and(|t| scene.is_under(n, t)) {
            Some("ripper_tilt_link")
        } else if lift.is_some_and(|l| scene.is_under(n, l)) {
            Some("ripper_lift_link")
        } else {
            None
        }
    };
    let mut found = Vec::new();
    for part in &f.loaded.vehicle.parts {
        let Some(eye) = &part.reference_point else { continue };
        let (Ok(barrel), Ok(eye_node)) = (f.node(&part.node), f.node(eye)) else { continue };
        let Some(eye_body) = body_of(eye_node) else { continue };
        if body_of(barrel).is_some() {
            continue;
        }
        let rod = part.rods.first().and_then(|r| f.node(&r.node).ok());
        found.push((barrel, rod, eye_node, eye_body, part.limited_axis.is_none()));
    }
    // Every barrel and rod claimed before any is swept, as the dozer rule
    // claims its rams': a rod drawn under its barrel's node was swept with
    // the barrel too, and the D11's ripper rams were drawn twice.
    for &(barrel, rod, ..) in &found {
        f.claimed.insert(barrel);
        f.claimed.extend(rod);
    }
    let mass = (1.0 - LIFT_SHARE - TILT_SHARE) * spec.mass / found.len().max(1) as f64;
    let mut count = [0; 2];
    for (barrel, rod, eye, eye_body, ball) in found {
        let k = usize::from(eye_body == "ripper_tilt_link");
        count[k] += 1;
        // Not named for the ripper: a simulator takes what is so named for
        // the tool itself.
        let name = format!("{}_{}", ["rear_lift", "rear_tilt"][k], count[k]);
        ram::place(
            f,
            &Cylinder {
                name: &name,
                barrel,
                rod,
                origin: f.pos(barrel),
                eye: f.pos(eye),
                base: chassis,
                eye_body,
                ball,
                mass,
                stroke: None,
                fit: RAM_FIT,
                driven: None,
                keep: None,
            },
        )?;
    }
    Ok(())
}
