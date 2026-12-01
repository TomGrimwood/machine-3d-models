//! The model told apart by rule, not by name: what rolls on the ground (a
//! wheel spins on a hinge and its round shape reaches the ground; three or
//! more in a line on a side are a track's rollers), what steers, rocks,
//! springs or articulates them, the rams, the tool, the belt's shoes. And the
//! tree, one line a body, that every finding points into.

use std::fmt::Write as _;

use glam::DVec3;

use super::model::{Geom, JointKind, Model, Shape};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Role {
    Chassis,
    Wheel,
    Roller,
    Steer,
    Axle,
    Articulation,
    Suspension,
    TrackFrame,
    Bogie,
    Ram,
    Tool,
    Mocap,
    Other,
}

impl Role {
    #[must_use]
    pub const fn word(self) -> &'static str {
        match self {
            Self::Chassis => "chassis",
            Self::Wheel => "wheel",
            Self::Roller => "roller",
            Self::Steer => "steer",
            Self::Axle => "axle",
            Self::Articulation => "articulation",
            Self::Suspension => "suspension",
            Self::TrackFrame => "track frame",
            Self::Bogie => "bogie",
            Self::Ram => "ram",
            Self::Tool => "tool",
            Self::Mocap => "mocap",
            Self::Other => "",
        }
    }
}

/// One thing that rolls on the ground.
#[derive(Clone, Debug)]
pub struct Wheel {
    pub body: usize,
    /// Its contact shape.
    pub geom: usize,
    /// The hinge it spins on, if any.
    pub spin: Option<usize>,
    pub radius: f64,
    /// Contact width, m.
    pub width: f64,
    /// World, at the pose built.
    pub centre: DVec3,
    pub axis: DVec3,
    /// World z of its lowest point.
    pub low: f64,
    /// +1 left, -1 right.
    pub side: f64,
}

#[derive(Clone, Debug)]
pub struct Gear {
    pub roles: Vec<Role>,
    pub wheels: Vec<Wheel>,
    /// The ground line: the lowest of the wheels' lowest points.
    pub ground: f64,
    pub tracked: bool,
    pub root: Option<usize>,
}

/// A round shape's spin axis (world) and radius, width: a sphere any way, a
/// cylinder or an ellipsoid round in its local x and y about its local z.
fn round(g: &Geom) -> Option<(DVec3, f64, f64)> {
    let s = |i: usize| g.size.get(i).copied().unwrap_or(0.0);
    let z = g.world.rot * DVec3::Z;
    match g.shape {
        Shape::Sphere => Some((DVec3::ZERO, s(0), g.user.first().map_or(s(0) * 2.0, |u| 2.0 * u))),
        Shape::Cylinder => Some((z, s(0), 2.0 * s(1))),
        Shape::Capsule => Some((z, s(0), g.user.first().map_or(2.0 * (s(0) + s(1)), |u| 2.0 * u))),
        Shape::Ellipsoid if (s(0) - s(1)).abs() < 1e-3 * s(0).max(1e-6) => Some((z, s(0), 2.0 * s(2))),
        _ => None,
    }
}

impl Gear {
    /// Tell `model`'s parts apart.
    #[must_use]
    pub fn of(model: &Model) -> Self {
        let root = model.root();
        let machine: Vec<usize> = model.machine();
        let mut candidates = Vec::new();
        for (gi, g) in model.geoms.iter().enumerate() {
            if !g.collides() || !machine.contains(&g.body) || Some(g.body) == root {
                continue;
            }
            let Some((axis, radius, width)) = round(g) else { continue };
            let spin = model
                .joints
                .iter()
                .position(|j| j.body == g.body && j.kind == JointKind::Hinge && j.axis.z.abs() < 0.3);
            let axis = spin.map_or(axis, |j| model.joints[j].axis);
            // Round about the axis it spins on, or a sphere.
            if g.shape != Shape::Sphere && axis.cross(g.world.rot * DVec3::Z).length() > 0.1 {
                continue;
            }
            if axis.z.abs() > 0.3 {
                continue;
            }
            let low = model.lowest(g).unwrap_or(g.world.pos.z - radius);
            candidates.push((gi, spin, radius, width, low, axis));
        }
        let ground = candidates.iter().map(|c| c.4).fold(f64::INFINITY, f64::min);
        let mid_y = root.map_or(0.0, |r| model.bodies[r].world.pos.y);
        let wheels: Vec<Wheel> = candidates
            .into_iter()
            // A round shape that reaches near the ground: within half its radius.
            .filter(|c| c.4 - ground < 0.5 * c.2)
            .map(|(gi, spin, radius, width, low, axis)| {
                let g = &model.geoms[gi];
                Wheel {
                    body: g.body,
                    geom: gi,
                    spin,
                    radius,
                    width,
                    centre: g.world.pos,
                    axis: axis.normalize_or(DVec3::Y),
                    low,
                    side: if g.world.pos.y >= mid_y { 1.0 } else { -1.0 },
                }
            })
            .collect();
        // A belt: a run of shoes set each frame round the wheels.
        let tracked = model.bodies.iter().filter(|b| b.mocap).count() > 20;
        let mut roles = vec![Role::Other; model.bodies.len()];
        for (b, body) in model.bodies.iter().enumerate() {
            if body.mocap {
                roles[b] = Role::Mocap;
            }
        }
        if let Some(r) = root {
            roles[r] = Role::Chassis;
        }
        for w in &wheels {
            roles[w.body] = if tracked { Role::Roller } else { Role::Wheel };
        }
        let holds_wheel = |b: usize| wheels.iter().filter(|w| model.is_under(w.body, b)).count();
        for (b, role) in roles.iter_mut().enumerate() {
            if *role != Role::Other {
                continue;
            }
            let joints: Vec<_> = model.joints_of(b).collect();
            let n = holds_wheel(b);
            let sides: Vec<f64> = wheels.iter().filter(|w| model.is_under(w.body, b)).map(|w| w.side).collect();
            let both = sides.contains(&1.0) && sides.contains(&-1.0);
            *role = match joints.first() {
                Some(j) if n > 0 && j.kind == JointKind::Hinge && j.axis.z.abs() > 0.9 && both => Role::Articulation,
                Some(j) if n > 0 && j.kind == JointKind::Hinge && j.axis.z.abs() > 0.9 => Role::Steer,
                Some(j) if n >= 2 && j.kind == JointKind::Hinge && j.axis.x.abs() > 0.9 => Role::Axle,
                Some(j) if n > 0 && j.kind == JointKind::Hinge && j.axis.y.abs() > 0.9 && tracked => Role::TrackFrame,
                Some(j) if n >= 2 && j.kind == JointKind::Hinge && j.axis.y.abs() > 0.9 => Role::Bogie,
                Some(j) if n > 0 && j.kind == JointKind::Slide && j.axis.z.abs() > 0.8 => Role::Suspension,
                Some(j) if j.kind == JointKind::Slide => Role::Ram,
                _ if n >= 2 && tracked && !both => Role::TrackFrame,
                _ if model.children(b).any(|c| model.joints_of(c).any(|j| j.kind == JointKind::Slide && j.name.starts_with("ram."))) => {
                    Role::Ram
                }
                Some(j) if j.name.starts_with("function.") || model.actuators.iter().any(|a| a.joint.as_deref() == Some(&j.name)) => {
                    Role::Tool
                }
                _ => Role::Other,
            };
        }
        // What hangs under a tool joint is the tool.
        for b in 0..model.bodies.len() {
            if roles[b] == Role::Other {
                let mut p = model.bodies[b].parent;
                while let Some(q) = p {
                    if roles[q] == Role::Tool {
                        roles[b] = Role::Tool;
                        break;
                    }
                    p = model.bodies[q].parent;
                }
            }
        }
        Self { roles, wheels, ground: if ground.is_finite() { ground } else { 0.0 }, tracked, root }
    }

    /// The wheels on side `s` (+1 left), foremost first.
    #[must_use]
    pub fn side(&self, s: f64) -> Vec<&Wheel> {
        let mut v: Vec<&Wheel> = self.wheels.iter().filter(|w| w.side == s).collect();
        v.sort_by(|a, b| b.centre.x.total_cmp(&a.centre.x));
        v
    }
}

/// An axis as a word where it lies along one.
#[must_use]
pub fn axis_word(a: DVec3) -> String {
    for (v, w) in [(DVec3::X, "x"), (DVec3::Y, "y"), (DVec3::Z, "z")] {
        if a.dot(v) > 0.999 {
            return w.into();
        }
        if a.dot(v) < -0.999 {
            return format!("-{w}");
        }
    }
    format!("({:.2} {:.2} {:.2})", a.x, a.y, a.z)
}

/// Where body `b`'s own drawn meshes reach in the world, each axis low..high:
/// a part's meshes that run far past what it is (a blade drawn from the push
/// arms to the ripper) show here.
fn drawn_extent(model: &Model, b: usize) -> String {
    let pts: Vec<DVec3> = model.geoms.iter().filter(|g| g.body == b && g.shape == Shape::Mesh && !g.collides()).flat_map(|g| model.points(g)).collect();
    if pts.is_empty() {
        return String::new();
    }
    let lo = pts.iter().copied().reduce(DVec3::min).unwrap_or_default();
    let hi = pts.iter().copied().reduce(DVec3::max).unwrap_or_default();
    format!("{:.2}..{:.2}, {:.2}..{:.2}, {:.2}..{:.2}", lo.x, hi.x, lo.y, hi.y, lo.z, hi.z)
}

/// The tree, one line a body: its joint to its parent, mass, role, and the
/// belt's shoes and other mocaps folded into one line.
#[must_use]
pub fn tree(model: &Model, gear: &Gear) -> String {
    let mut out = String::new();
    let _ = writeln!(out, "{:<44} {:<30} {:>9} {:<10} drawn x, y, z (world, m)", "body", "joint (type axis range)", "kg", "role");
    let mut stack: Vec<(usize, usize)> = model.bodies.iter().enumerate().filter(|(_, b)| b.parent.is_none() && !b.mocap).map(|(i, _)| (i, 0)).collect();
    stack.reverse();
    while let Some((b, depth)) = stack.pop() {
        let body = &model.bodies[b];
        let joints: Vec<String> = model
            .joints_of(b)
            .map(|j| {
                let range = j.range.map_or_else(String::new, |r| match j.kind {
                    JointKind::Hinge => format!(" {:.0}..{:.0}°", r[0].to_degrees(), r[1].to_degrees()),
                    _ => format!(" {:.2}..{:.2} m", r[0], r[1]),
                });
                match j.kind {
                    JointKind::Free => "free".into(),
                    JointKind::Ball => "ball".into(),
                    JointKind::Hinge => format!("hinge {}{range}", axis_word(j.axis)),
                    JointKind::Slide => format!("slide {}{range}", axis_word(j.axis)),
                }
            })
            .collect();
        let joint = if joints.is_empty() { "fixed".to_owned() } else { joints.join(", ") };
        let name = format!("{}{}", "  ".repeat(depth), body.name);
        let _ = writeln!(out, "{name:<44} {joint:<30} {:>9.1} {:<10} {}", body.mass, gear.roles[b].word(), drawn_extent(model, b));
        let mut kids: Vec<usize> = model.children(b).collect();
        kids.reverse();
        stack.extend(kids.into_iter().map(|c| (c, depth + 1)));
    }
    let mocaps = model.bodies.iter().filter(|b| b.mocap).count();
    if mocaps > 0 {
        let _ = writeln!(out, "+ {mocaps} mocap bodies (a belt's shoes, set each frame, not simulated)");
    }
    out
}
