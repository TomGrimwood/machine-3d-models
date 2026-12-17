//! The rules every machine on tyres is built by, in one place: the wheeled
//! excavators, the wheel loader, the grader, the truck and the hauler.
//!
//! Each class builds its wheels where its mod has them; this pass then sets
//! what they touch with and how they are driven, held and hung, from a few
//! figures of the machine: its tyres (radius and width, off the mod), its
//! mass (so the load on each wheel), its tractive force and the speed it
//! works at (`tractive_force` and its `[transmission]` in its spec).
//!
//! - **Drawn tyre**: the mod's, or a made one ([`crate::tread`]) where the
//!   mod brings none or the spec's `[tyre]` asks: the class's usual
//!   pattern, an L3 loader tread, a truck's ribs, or the traction chevrons
//!   of graders and wheeled excavators. Its tread reaches the radius the
//!   ellipsoid below has, on the mod's rim.
//! - **Tread**: an ellipsoid as wide as the tyre is drawn, round across like
//!   a tyre's crown, so a leaning wheel bears on its low shoulder and a
//!   wheel on an edge meets it over its face, not on a knife edge 7 cm wide.
//!   One friction for every tyre.
//! - **Hub**: the same damping and armature, and a drag in its drive line
//!   that is a small share of the torque the drive gives it ([`HUB_DRAG`]).
//!   The EWR170E's hubs had 20 kN m of drag each, more than its drive gave
//!   a hub: that held a wheel on ice from spinning, which is the
//!   differentials' job (earth-sim's `wheeled_kinematics::diff`).
//! - **Oscillating axle** (`front_axle_oscillate`, the R924's
//!   `rear_axle_oscillate`, the loader's `rear_axle_hinge`, a hauler's frame
//!   `oscillation`): free between its
//!   stops, with no spring, damped as the EWR170E's is per newton metre of its
//!   load's lever ([`AXLE_DAMPING_S`], [`AXLE_FRICTION`]), so all four tyres
//!   stay down on uneven ground. Every machine on tyres has one: on a rigid
//!   frame one tyre of four carried nothing over a 20 cm bump. A truck's
//!   front axle is sprung and is left as it is.
//! - **Drive**: one velocity servo on the hubs' tendon, its force the
//!   tractive force at the tyre's radius, its range the top gear's speed,
//!   one gain for all ([`DRIVE_KV`]). The gears, the power, how it slows with
//!   the lever let go and how fast its force builds go into the MJCF as
//!   `<custom>` numerics (`drive.*`, [`Transmission`]), which earth-sim's
//!   `wheeled_kinematics::transmission` drives by each step.
//! - **Brakes**: a damper on each hub holding two thirds of the drive's
//!   torque ([`BRAKE_SHARE`]).

use anyhow::{Context, Result};
use glam::DVec3;
use serde::Deserialize;

use crate::el::El;
use crate::forge::Forge;
use crate::tread::{self, Figures, Fit, Pattern};

/// A tyred machine's transmission: published figures, or assumed (the spec
/// says which).
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Transmission {
    /// km/h at full lever in each forward gear (or range), first up.
    pub forward: Vec<f64>,
    /// km/h in each reverse gear: the forward gears' if not stated.
    #[serde(default)]
    pub reverse: Vec<f64>,
    /// The gear it starts in, from 1: the one it works in.
    pub start: usize,
    /// kW its drive puts down at the tyres, from `[published]` `power`: the
    /// force falls as power over speed above the speed its tractive force is
    /// reached at.
    #[serde(skip)]
    pub power: f64,
    /// m/s² it slows at with the lever let go, its transmission holding it
    /// back (a hydrostat's braking, a powershift's engine braking).
    pub coast: f64,
    /// s its drive force takes to build from none to full on a lever slammed
    /// over.
    pub response: f64,
    /// km/h past which full stick asks less than full lock, so it turns no
    /// harder sideways than full lock does there (earth-sim's `Steering`,
    /// `steer.full_lock_speed`); not stated, full lock at every speed.
    #[serde(default)]
    pub full_lock_speed: Option<f64>,
}

fn numeric(name: &str, data: &[f64]) -> El {
    let data: Vec<String> = data.iter().map(|v| format!("{v:.4}")).collect();
    El::new("numeric").with("name", name).with("data", data.join(" "))
}

/// Every tyre's friction on what it meets.
const TREAD_FRICTION: &str = "1 0.005 0.0001";
const HUB_DAMPING: f64 = 8.0;
const HUB_ARMATURE: f64 = 4.0;
/// A hub's drive-line drag, as a share of the torque the drive gives it.
const HUB_DRAG: f64 = 0.02;
/// An oscillating axle's damping, N m s/rad, and its friction, N m, over its
/// load times its half track (N m): the EWR170E's 2000 and 500 over its 92 kN
/// at 0.95 m.
const AXLE_DAMPING_S: f64 = 0.023;
const AXLE_FRICTION: f64 = 0.0058;
/// The joints an axle oscillates on.
const OSCILLATING: [&str; 4] = ["front_axle_oscillate", "rear_axle_oscillate", "rear_axle_hinge", "oscillation"];
const DRIVE_KV: f64 = 800_000.0;
/// What a brake holds, as a share of the drive's whole torque.
const BRAKE_SHARE: f64 = 2.0 / 3.0;
const G: f64 = 9.81;
/// A tyre's tread is the drawn mesh beyond this share of its radius.
const TREAD_REACH: f64 = 0.7;

/// One tyre as found on the built machine.
struct Tyre {
    body: usize,
    radius: f64,
    /// Its spin axis and the y of its hub, in the machine's frame.
    axis: DVec3,
    y: f64,
}

/// Set every tyre, hub, oscillating axle, drive and brake of the machine
/// `f` has built by the rules above.
///
/// # Errors
/// The machine states no tractive force or work speed, or has no tyres.
pub fn apply(f: &mut Forge) -> Result<()> {
    let m = f.machine;
    let force = m.tractive_force.with_context(|| format!("{}: a tyred machine states its tractive_force", m.name))?;
    let gears = m.transmission.as_ref().with_context(|| format!("{}: a tyred machine states its [transmission]", m.name))?;
    let kmh = |v: &f64| v / 3.6;
    let forward: Vec<f64> = gears.forward.iter().map(kmh).collect();
    let reverse: Vec<f64> = if gears.reverse.is_empty() { forward.clone() } else { gears.reverse.iter().map(kmh).collect() };
    let speed = forward.iter().chain(&reverse).copied().fold(0.0, f64::max);
    anyhow::ensure!(
        (1..=forward.len()).contains(&gears.start) && speed > 0.0,
        "{}: its transmission's start gear is not one of its gears",
        m.name
    );
    let mut tyres = Vec::new();
    for (b, body) in f.bodies.iter().enumerate() {
        let Some(tread) = body.items.iter().find(|e| e.tag == "geom" && e.attr("name").is_some_and(|n| n.ends_with("_tread")))
        else {
            continue;
        };
        let radius: f64 = tread
            .attr("size")
            .and_then(|s| s.split_whitespace().next()?.parse().ok())
            .context("a tread's size")?;
        let axis = body
            .items
            .iter()
            .find(|e| e.tag == "joint" && e.attr("name").is_some_and(|n| n.ends_with("_spin")))
            .and_then(|j| j.attr("axis"))
            .map_or(DVec3::Y, |a| {
                let v: Vec<f64> = a.split_whitespace().filter_map(|x| x.parse().ok()).collect();
                DVec3::new(v[0], v[1], v[2])
            });
        tyres.push(Tyre { body: b, radius, axis, y: body.world.pos.y });
    }
    anyhow::ensure!(tyres.len() >= 3, "{}: fewer than three tyres", m.name);
    for t in &tyres {
        draw(f, t)?;
    }
    let mass: f64 = f.bodies.iter().filter_map(|b| b.inertial.as_ref().map(|i| i.mass)).sum();
    let wheel_load = mass * G / tyres.len() as f64;
    let half_track = tyres.iter().map(|t| t.y.abs()).sum::<f64>() / tyres.len() as f64;
    let radius = tyres.iter().map(|t| t.radius).fold(0.0, f64::max);
    let torque = (force * radius / 100.0).round() * 100.0;
    let driven = f
        .tendon
        .iter()
        .find(|t| t.attr("name") == Some("drive_forward"))
        .map_or(tyres.len(), |t| t.children.len());
    let drag = (HUB_DRAG * torque / driven as f64).round();
    let hold = (BRAKE_SHARE * torque / 1000.0).round() * 1000.0;

    for t in &tyres {
        let drawn = drawn_width(f, t);
        let (half, middle) = drawn.unwrap_or((0.15, 0.0));
        let part = f.bodies[t.body].name.clone();
        f.note("tyres", &part, format!("contact ellipsoid r {:.3} m, half width {half:.3} m", t.radius), if drawn.is_some() { "radius from the class rule's tread; width off the drawn tyre beyond 0.7 r" } else { "radius from the class rule's tread; no drawn tyre: half width 0.15 m" });
        let body = &mut f.bodies[t.body];
        for item in &mut body.items {
            let named = |suffix: &str| item.attr("name").is_some_and(|n| n.ends_with(suffix));
            if item.tag == "geom" && named("_tread") {
                item.set("size", format!("{:.5} {:.5} {half:.5}", t.radius, t.radius));
                item.set("friction", TREAD_FRICTION);
                item.set("user", format!("{half:.4}"));
                item.set("pos", crate::forge::v3(t.axis * middle));
            } else if item.tag == "joint" && named("_spin") {
                item.set("damping", HUB_DAMPING.to_string());
                item.set("armature", HUB_ARMATURE.to_string());
                item.set("frictionloss", drag.to_string());
            }
        }
    }
    // An axle carries two wheels' load, levered at its half track.
    let lever = 2.0 * wheel_load * half_track;
    // A truck's axles hang on springs of their own.
    let oscillates = m.class != "truck";
    let axle = |b: &crate::forge::Body| {
        b.items.iter().any(|e| e.tag == "joint" && e.attr("name").is_some_and(|n| OSCILLATING.contains(&n)))
    };
    anyhow::ensure!(
        !oscillates || f.bodies.iter().any(axle),
        "{}: a machine on tyres has an oscillating axle (its spec's [axle], where its mod hangs one)",
        m.name
    );
    for body in f.bodies.iter_mut().filter(|_| oscillates) {
        for item in &mut body.items {
            if item.tag == "joint" && item.attr("name").is_some_and(|n| OSCILLATING.contains(&n)) {
                item.attrs.retain(|(k, _)| k != "stiffness" && k != "springref");
                item.set("damping", (AXLE_DAMPING_S * lever).round().to_string());
                item.set("frictionloss", (AXLE_FRICTION * lever).round().to_string());
            }
        }
    }
    f.note("tyres", "drive", format!("{torque:.0} N m on the hubs' tendon, to {:.1} km/h", speed * 3.6), format!("[published] rimpull {:.0} kN at r {radius:.3} m; top gear of [transmission]", force / 1000.0));
    f.note("tyres", "brakes", format!("{hold:.0} N m a hub"), "2/3 of the drive's torque");
    f.note("tyres", "axle", format!("damping {:.0}, friction {:.0}", AXLE_DAMPING_S * lever, AXLE_FRICTION * lever), "the EWR170E's per newton metre of the axle's load lever");
    f.custom.extend([
        numeric("drive.forward", &forward),
        numeric("drive.reverse", &reverse),
        numeric("drive.start", &[gears.start as f64]),
        numeric("drive.power", &[gears.power * 1000.0]),
        numeric("drive.force", &[force]),
        numeric("drive.coast", &[gears.coast]),
        numeric("drive.response", &[gears.response]),
    ]);
    if let Some(v) = gears.full_lock_speed {
        f.custom.push(numeric("steer.full_lock_speed", &[v / 3.6]));
    }
    let w = (speed / radius * 1e4).round() / 1e4;
    for a in &mut f.actuator {
        match a.attr("name") {
            Some("function.drive") => {
                a.set("kv", DRIVE_KV.to_string());
                a.set("ctrlrange", format!("{} {w}", -w));
                a.set("forcerange", format!("{} {torque}", -torque));
            }
            Some(n) if n.starts_with("brake.") && a.attr("joint").is_some_and(|j| j.ends_with("_spin")) => {
                a.set("forcerange", format!("{} {hold}", -hold));
            }
            _ => {}
        }
    }
    Ok(())
}

/// The made tyre's pattern for a class that does not say.
fn usual(class: &str) -> Pattern {
    match class {
        "wheel_loader" => Pattern::L3,
        "truck" | "hauler" => Pattern::Rib,
        _ => Pattern::Chevron,
    }
}

/// The material a made tyre is drawn in.
const TYRE_MATERIAL: &str = "exc_tracks";
/// A made tyre's rim, where the spec does not say and the mod draws none,
/// as a share of its radius.
const RIM_SHARE: f64 = 0.55;

/// A made tyre on `t`'s wheel where the mod draws none or the spec asks for
/// one, in place of the mod's: what lies beyond the rim goes, and the rim
/// and hub inside it stay.
fn draw(f: &mut Forge, t: &Tyre) -> Result<()> {
    let m = f.machine;
    let drawn = drawn_width(f, t);
    if drawn.is_some() && m.tyre.is_none() {
        return Ok(());
    }
    let figures = m.tyre.unwrap_or_else(|| Figures::of(usual(&m.class)));
    let axis = t.axis.normalize();
    let body = &f.bodies[t.body];
    let width = match drawn {
        Some((half, _)) => 2.0 * half,
        None => body
            .items
            .iter()
            .find(|e| e.tag == "geom" && e.attr("name").is_some_and(|n| n.ends_with("_tread")))
            .and_then(|e| e.attr("user")?.parse::<f64>().ok())
            .map(|half| 2.0 * half)
            .with_context(|| format!("{}: a tyre with no width to make it to", m.name))?,
    };
    let radial = |p: DVec3| (p - axis * p.dot(axis)).length();
    let points = || body.art.values().flat_map(|mesh| mesh.positions.iter().map(|p| DVec3::from(p.map(f64::from))));
    // The rim: stated, or the mod's (all of its wheel, where it draws no
    // tyre), or a usual share of the tyre.
    let rim = match (figures.rim, drawn) {
        (Some(d), _) => d / 2.0,
        (None, None) => {
            let r = points().map(radial).filter(|r| *r < 0.8 * t.radius).fold(0.0, f64::max);
            if r > 0.2 * t.radius { r } else { RIM_SHARE * t.radius }
        }
        (None, Some(_)) => RIM_SHARE * t.radius,
    };
    // Across: the mod's tyre's middle, or its rim's.
    let middle = match drawn {
        Some((_, middle)) => middle,
        None => {
            let across: Vec<f64> = points().filter(|p| radial(*p) > 0.3 * t.radius).map(|p| p.dot(axis)).collect();
            if across.is_empty() {
                0.0
            } else {
                (across.iter().copied().fold(f64::INFINITY, f64::min) + across.iter().copied().fold(f64::NEG_INFINITY, f64::max)) / 2.0
            }
        }
    };
    let body = &mut f.bodies[t.body];
    if drawn.is_some() {
        // The mod's tyre: every face wholly beyond its rim.
        for mesh in body.art.values_mut() {
            let beyond = |i: u32| radial(DVec3::from(mesh.positions[i as usize].map(f64::from))) > rim * 1.02;
            let kept: Vec<[u32; 3]> = mesh.faces.iter().copied().filter(|f| !f.iter().all(|&i| beyond(i))).collect();
            mesh.faces = kept;
        }
    }
    let fit = Fit { radius: t.radius, width, rim, centre: axis * middle, axis };
    let made = tread::tyre(&fit, &figures.tread());
    body.art.entry(TYRE_MATERIAL.to_owned()).or_default().extend(&made.positions, &made.uvs, &made.faces);
    Ok(())
}

/// A tyre's half width and its middle's offset along its axle, off the mesh
/// drawn on its wheel's body beyond [`TREAD_REACH`] of its radius.
fn drawn_width(f: &Forge, t: &Tyre) -> Option<(f64, f64)> {
    drawn_half_width(f, t.body, t.axis, t.radius)
}

/// The half width and the middle's offset along `axis` of the tyre drawn on
/// body `body`, off its mesh beyond [`TREAD_REACH`] of `radius`.
#[must_use]
pub fn drawn_half_width(f: &Forge, body: usize, axis: DVec3, radius: f64) -> Option<(f64, f64)> {
    let t = Tyre { body, radius, axis, y: 0.0 };
    let axis = t.axis.normalize();
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    for mesh in f.bodies[t.body].art.values() {
        for p in &mesh.positions {
            let p = DVec3::from(p.map(f64::from));
            let along = p.dot(axis);
            if (p - axis * along).length() > TREAD_REACH * t.radius {
                lo = lo.min(along);
                hi = hi.max(along);
            }
        }
    }
    let half = (hi - lo) / 2.0;
    (half > 0.05 && half < t.radius).then_some((half, (hi + lo) / 2.0))
}
