//! A drawn tyre made from a few figures: a carcass turned about the axle,
//! its sidewall bulging from the rim to a rounded shoulder, and a tread of
//! lugs or ribs standing proud of it, as real geometry that catches the
//! light and throws shadow.
//!
//! It is drawn for every machine whose mod brings no tyre (FS's base game
//! has it, picked by size), and for any machine whose spec asks with a
//! `[tyre]` table ([`Figures`]): there the mod's tyre goes and its rim and
//! hub stay. The lugs' tops reach the tyre's radius, which is what the tyre
//! rules' tread ellipsoid meets the ground with ([`crate::tyres`]), so the
//! drawn tyre stands where the simulated one does; the carcass lies the
//! tread's depth inside it.

use std::f64::consts::{FRAC_PI_2, PI, TAU};

use glam::DVec3;
use serde::Deserialize;

use crate::mesh::Mesh;

/// Segments round the carcass and a rib, and across the carcass's section
/// at each shoulder and sidewall.
const ROUND: usize = 96;
const SHOULDER: usize = 8;
const SIDEWALL: usize = 6;
/// Segments along a lug, from the shoulder in.
const LUG_STEPS: usize = 8;
/// How far a lug or rib sinks into the carcass, so no gap shows at its
/// foot, m.
const ROOT: f64 = 0.01;
/// Where the sidewall meets the rim, as a share of the half width.
const BEAD: f64 = 0.85;

/// A tread's pattern.
#[derive(Clone, Copy, Debug, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Pattern {
    /// An earthmover's traction tread for a loader (TRA code L3): deep,
    /// widely spaced lugs from each shoulder, the sides half a pitch apart,
    /// overlapping in the middle.
    L3,
    /// A traction chevron, as graders and wheeled excavators wear: lugs from
    /// each shoulder meeting in a V at the middle.
    Chevron,
    /// A road tread: ribs round the tyre between grooves.
    Rib,
}

/// A spec's `[tyre]`: the pattern, and any figure that is not the pattern's
/// usual one. Asking for it draws the made tyre in place of the mod's.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Figures {
    pub tread: Pattern,
    /// Lugs round the tyre on each side; ribs across it.
    pub lugs: Option<usize>,
    /// The tread's depth over the carcass, m.
    pub depth: Option<f64>,
    /// A lug's width along the way the tyre rolls; a rib's across it, m.
    pub lug_width: Option<f64>,
    /// How far a lug leans from straight across, degrees.
    pub angle: Option<f64>,
    /// How far a lug reaches from its shoulder, as a share of the tread's
    /// width.
    pub reach: Option<f64>,
    /// The shoulder's rounding, as a share of the section's height.
    pub shoulder: Option<f64>,
    /// How far the sidewall bows out at its middle, m.
    pub bulge: Option<f64>,
    /// The rim's diameter, m: where the sidewall meets it. Not stated, the
    /// rim the mod draws.
    pub rim: Option<f64>,
}

impl Figures {
    /// A pattern's usual figures.
    #[must_use]
    pub const fn of(tread: Pattern) -> Self {
        Self {
            tread,
            lugs: None,
            depth: None,
            lug_width: None,
            angle: None,
            reach: None,
            shoulder: None,
            bulge: None,
            rim: None,
        }
    }

    /// The tread these figures make, the pattern's own where a figure is
    /// not stated. Assumed: about what tyres of each kind show (an L3
    /// 20.5R25: some 20 lugs a side, 4 cm deep).
    #[must_use]
    pub fn tread(&self) -> Tread {
        let (lugs, depth, width, angle, reach, stagger) = match self.tread {
            Pattern::L3 => (20, 0.04, 0.1, 25.0, 0.58, 0.5),
            Pattern::Chevron => (24, 0.03, 0.07, 30.0, 0.52, 0.0),
            Pattern::Rib => (5, 0.012, 0.05, 0.0, 0.0, 0.0),
        };
        Tread {
            pattern: self.tread,
            lugs: self.lugs.unwrap_or(lugs),
            depth: self.depth.unwrap_or(depth),
            width: self.lug_width.unwrap_or(width),
            lean: self.angle.unwrap_or(angle).to_radians(),
            reach: self.reach.unwrap_or(reach),
            stagger,
            shoulder: self.shoulder.unwrap_or(0.45),
            bulge: self.bulge.unwrap_or(0.03),
        }
    }
}

/// A tread, every figure stated ([`Figures::tread`]).
#[derive(Clone, Copy, Debug)]
pub struct Tread {
    pub pattern: Pattern,
    pub lugs: usize,
    pub depth: f64,
    pub width: f64,
    /// Radians: a lug's inner end trails its shoulder end.
    pub lean: f64,
    pub reach: f64,
    /// How far round one side's lugs sit from the other's, in pitches.
    pub stagger: f64,
    pub shoulder: f64,
    pub bulge: f64,
}

/// Where the tyre is: about `axis` through `centre`, `width` across, from
/// a rim of radius `rim` out to `radius` over its tread.
#[derive(Clone, Copy, Debug)]
pub struct Fit {
    pub radius: f64,
    pub width: f64,
    pub rim: f64,
    pub centre: DVec3,
    pub axis: DVec3,
}

/// The carcass's section: half its width at the shoulder's edge, the crown's
/// radius, the shoulder's rounding.
#[derive(Clone, Copy, Debug)]
struct Section {
    half: f64,
    edge: f64,
    crown: f64,
    shoulder: f64,
}

impl Section {
    fn new(fit: &Fit, tread: &Tread) -> Self {
        let half = fit.width / 2.0;
        let crown = fit.radius - tread.depth;
        let bulge = tread.bulge.min(0.25 * half);
        let edge = half - bulge;
        let shoulder = ((crown - fit.rim) * tread.shoulder).min(edge * 0.9);
        Self { half, edge, crown, shoulder }
    }

    /// The carcass's surface at `across`: how far out from the axle.
    fn surface(&self, across: f64) -> f64 {
        let into = across.abs() - (self.edge - self.shoulder);
        if into <= 0.0 {
            self.crown
        } else {
            let a = (into / self.shoulder).min(1.0).asin();
            self.crown - self.shoulder * (1.0 - a.cos())
        }
    }
}

/// The made tyre.
#[must_use]
pub fn tyre(fit: &Fit, tread: &Tread) -> Mesh {
    let section = Section::new(fit, tread);
    let mut mesh = carcass(fit, &section);
    let frame = Frame::new(fit);
    match tread.pattern {
        Pattern::L3 | Pattern::Chevron => lugs(&mut mesh, &frame, &section, tread),
        Pattern::Rib => ribs(&mut mesh, &frame, &section, tread),
    }
    mesh
}

/// The wheel's axes.
struct Frame {
    centre: DVec3,
    axis: DVec3,
    u: DVec3,
    v: DVec3,
}

impl Frame {
    fn new(fit: &Fit) -> Self {
        let (u, v) = fit.axis.any_orthonormal_pair();
        Self { centre: fit.centre, axis: fit.axis, u, v }
    }

    /// The point `across` the axle, at `angle` round it, `out` from it.
    fn at(&self, across: f64, angle: f64, out: f64) -> DVec3 {
        self.centre + self.axis * across + (self.u * angle.cos() + self.v * angle.sin()) * out
    }
}

/// Lugs from each shoulder in, leaning back.
fn lugs(mesh: &mut Mesh, frame: &Frame, section: &Section, tread: &Tread) {
    let pitch = TAU / tread.lugs.max(1) as f64;
    let span = 2.0 * section.edge * tread.reach;
    for side in [-1.0, 1.0] {
        for n in 0..tread.lugs {
            let start = pitch * (n as f64 + if side > 0.0 { tread.stagger } else { 0.0 });
            let stations: Vec<[DVec3; 4]> = (0..=LUG_STEPS)
                .map(|s| {
                    let t = s as f64 / LUG_STEPS as f64;
                    let across = side * (section.edge - span * t);
                    let r = section.surface(across);
                    let angle = start - tread.lean.tan() * span * t / r;
                    let spread = tread.width / 2.0 / r;
                    let (foot, top) = (r - ROOT, r + tread.depth);
                    [
                        frame.at(across, angle + spread, foot),
                        frame.at(across, angle + spread, top),
                        frame.at(across, angle - spread, top),
                        frame.at(across, angle - spread, foot),
                    ]
                })
                .collect();
            solid(mesh, &stations, true);
        }
    }
}

/// Ribs round the tyre, the grooves between them as wide as they are.
fn ribs(mesh: &mut Mesh, frame: &Frame, section: &Section, tread: &Tread) {
    let count = tread.lugs.max(1);
    let flat = section.edge - section.shoulder;
    for k in 0..count {
        let middle = if count == 1 {
            0.0
        } else {
            -flat + 2.0 * flat * k as f64 / (count - 1) as f64
        };
        let half = (tread.width / 2.0).min(flat / count as f64);
        let (inner, outer) = (middle - half, middle + half);
        let r = section.surface(middle.abs() + half);
        let stations: Vec<[DVec3; 4]> = (0..=ROUND)
            .map(|i| {
                let angle = TAU * i as f64 / ROUND as f64;
                let (foot, top) = (r - ROOT, section.crown + tread.depth);
                [
                    frame.at(outer, angle, foot),
                    frame.at(outer, angle, top),
                    frame.at(inner, angle, top),
                    frame.at(inner, angle, foot),
                ]
            })
            .collect();
        // A ring closes on itself: no ends.
        solid(mesh, &stations, false);
    }
}

/// A solid swept through `stations`, each four corners round its section;
/// with `ends`, its first and last sections closed. Every face has corners
/// of its own, so its edges shade hard; each is wound to face away from
/// the solid's middle line.
fn solid(mesh: &mut Mesh, stations: &[[DVec3; 4]], ends: bool) {
    let mid = |s: &[DVec3; 4]| s.iter().fold(DVec3::ZERO, |a, p| a + *p) / 4.0;
    let mut quad = |corners: [DVec3; 4], inside: DVec3| {
        let normal = (corners[1] - corners[0]).cross(corners[2] - corners[0]);
        let centre = corners.iter().fold(DVec3::ZERO, |a, p| a + *p) / 4.0;
        let corners = if normal.dot(centre - inside) >= 0.0 {
            corners
        } else {
            [corners[0], corners[3], corners[2], corners[1]]
        };
        let base = mesh.positions.len() as u32;
        for p in corners {
            mesh.positions.push(p.as_vec3().to_array());
            mesh.uvs.push([0.0, 0.0]);
        }
        mesh.faces.push([base, base + 1, base + 2]);
        mesh.faces.push([base, base + 2, base + 3]);
    };
    for pair in stations.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let inside = (mid(&a) + mid(&b)) / 2.0;
        for k in 0..4 {
            let l = (k + 1) % 4;
            quad([a[k], b[k], b[l], a[l]], inside);
        }
    }
    if ends && stations.len() > 1 {
        let (first, last) = (stations[0], stations[stations.len() - 1]);
        quad(first, mid(&stations[1]));
        quad(last, mid(&stations[stations.len() - 2]));
    }
}

/// The carcass: from the inner bead out round the shoulders to the outer
/// bead, the sidewalls bowing out between rim and shoulder.
fn carcass(fit: &Fit, s: &Section) -> Mesh {
    let frame = Frame::new(fit);
    let bead = (BEAD * s.half).min(s.edge);
    let wall_top = s.crown - s.shoulder;
    let bulge = s.half - s.edge;
    // The outer half's section, from the bead up: (across, out).
    let mut outer: Vec<(f64, f64)> = (0..=SIDEWALL)
        .map(|k| {
            let t = k as f64 / SIDEWALL as f64;
            let across = bead + (s.edge - bead) * t + bulge * (PI * t).sin();
            (across.min(s.half), fit.rim + (wall_top - fit.rim) * t)
        })
        .collect();
    for k in 1..=SHOULDER {
        let a = FRAC_PI_2 * k as f64 / SHOULDER as f64;
        outer.push((
            s.edge - s.shoulder * (1.0 - a.cos()),
            s.crown - s.shoulder * (1.0 - a.sin()),
        ));
    }
    // Inner bead to the crown's middle and out again.
    let mut section: Vec<(f64, f64)> = outer.iter().map(|&(a, r)| (-a, r)).collect();
    section.extend(outer.iter().rev().map(|&(a, r)| (a, r)));
    let ring = section.len();
    let mut positions = Vec::with_capacity(ring * (ROUND + 1));
    let mut uvs = Vec::with_capacity(positions.capacity());
    for i in 0..=ROUND {
        let t = TAU * i as f64 / ROUND as f64;
        for (k, &(a, r)) in section.iter().enumerate() {
            positions.push(frame.at(a, t, r).as_vec3().to_array());
            uvs.push([i as f32 / ROUND as f32, k as f32 / (ring - 1) as f32]);
        }
    }
    let mut faces = Vec::with_capacity(ROUND * (ring - 1) * 2);
    for i in 0..ROUND {
        for k in 0..ring - 1 {
            let a = (i * ring + k) as u32;
            let b = a + ring as u32;
            faces.push([a, b, a + 1]);
            faces.push([b, b + 1, a + 1]);
        }
    }
    Mesh { positions, uvs, faces }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn radial(p: [f32; 3]) -> f64 {
        f64::from(p[0]).hypot(f64::from(p[2]))
    }

    fn fit(axis: DVec3) -> Fit {
        Fit {
            radius: 0.74,
            width: 0.65,
            rim: 0.35,
            centre: DVec3::new(0.0, 0.1, 0.0),
            axis,
        }
    }

    /// Every pattern's tread reaches the tyre's radius, no further, and the
    /// tyre stays within its width.
    #[test]
    fn each_tread_reaches_the_radius_within_the_width() {
        for pattern in [Pattern::L3, Pattern::Chevron, Pattern::Rib] {
            let Mesh { positions: p, uvs, faces } = tyre(&fit(DVec3::Y), &Figures::of(pattern).tread());
            assert_eq!(p.len(), uvs.len());
            let far = p.iter().map(|q| radial(*q)).fold(0.0, f64::max);
            assert!((far - 0.74).abs() < 1e-3, "{pattern:?}: {far}");
            let wide = p.iter().map(|q| (f64::from(q[1]) - 0.1).abs()).fold(0.0, f64::max);
            assert!(wide <= 0.325 + 1e-3, "{pattern:?}: {wide}");
            assert!(faces.iter().flatten().all(|&i| (i as usize) < p.len()));
        }
    }

    /// Counter-clockwise from outside, as a renderer culls: each carcass
    /// face's normal points away from the wheel's middle, on either side.
    #[test]
    fn carcass_faces_face_out() {
        for axis in [DVec3::Y, DVec3::NEG_Y] {
            let fit = fit(axis);
            let Mesh { positions, faces, .. } = carcass(&fit, &Section::new(&fit, &Figures::of(Pattern::L3).tread()));
            let at = |i: u32| DVec3::from(positions[i as usize].map(f64::from));
            for [a, b, c] in faces {
                let normal = (at(b) - at(a)).cross(at(c) - at(a));
                let out = (at(a) + at(b) + at(c)) / 3.0 - fit.centre;
                assert!(normal.dot(out) > 0.0, "{axis}: face {a} {b} {c} faces in");
            }
        }
    }
}
