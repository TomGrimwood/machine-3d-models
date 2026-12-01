//! A digging tool's edge and heel, from its mesh alone.
//!
//! Points are in the tool's input frame, whose origin is the pin it hangs on.
//! The lateral axis is the one the geometry is most nearly symmetric about;
//! J is the point of the side profile farthest from the pin; the width is the
//! widest geometry near J; Z is the profile's extreme halfway between the pin
//! to J direction and the belly normal.

use glam::DVec3;
use serde::Deserialize;

/// Metres behind the edge still counted as the edge when measuring width.
const EDGE_BAND: f64 = 0.06;
/// A Z this near J, as a share of the reach, is the edge itself.
const HEEL_FALLBACK: f64 = 0.1;

/// A tool's cutting edge corners and heel, in its input frame.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Tip {
    pub jl: [f64; 3],
    pub jr: [f64; 3],
    pub z: [f64; 3],
}

impl Tip {
    #[must_use]
    pub fn left(&self) -> DVec3 {
        DVec3::from_array(self.jl)
    }

    #[must_use]
    pub fn right(&self) -> DVec3 {
        DVec3::from_array(self.jr)
    }

    #[must_use]
    pub fn heel(&self) -> DVec3 {
        DVec3::from_array(self.z)
    }

    /// The middle of the edge.
    #[must_use]
    pub fn j(&self) -> DVec3 {
        (self.left() + self.right()) / 2.0
    }

    #[must_use]
    pub fn width(&self) -> f64 {
        (self.right() - self.left()).length()
    }
}

fn lateral_axis(points: &[DVec3]) -> usize {
    let asymmetry = |i: usize| {
        let lo = points.iter().map(|p| p[i]).fold(f64::INFINITY, f64::min);
        let hi = points.iter().map(|p| p[i]).fold(f64::NEG_INFINITY, f64::max);
        if hi - lo < 1e-6 { f64::INFINITY } else { (lo + hi).abs() / (hi - lo) }
    };
    (0..3).min_by(|&a, &b| asymmetry(a).total_cmp(&asymmetry(b))).unwrap_or(0)
}

/// J and Z from mesh vertices, or `None` for too little geometry to judge.
#[must_use]
pub fn estimate(points: &[DVec3]) -> Option<Tip> {
    if points.len() < 16 {
        return None;
    }
    let lat = lateral_axis(points);
    let (u, v) = match lat {
        0 => (1, 2),
        1 => (0, 2),
        _ => (0, 1),
    };
    let profile: Vec<(f64, f64)> = points.iter().map(|p| (p[u], p[v])).collect();
    let &(ju, jv) = profile
        .iter()
        .max_by(|a, b| (a.0 * a.0 + a.1 * a.1).total_cmp(&(b.0 * b.0 + b.1 * b.1)))?;
    let reach = ju.hypot(jv);
    if reach < 1e-6 {
        return None;
    }
    let half = points
        .iter()
        .zip(&profile)
        .filter(|(_, q)| (q.0 - ju).hypot(q.1 - jv) <= EDGE_BAND)
        .map(|(p, _)| p[lat].abs())
        .fold(0.0, f64::max);
    let (du, dv) = (ju / reach, jv / reach);
    let offset = |q: &(f64, f64)| q.0 * dv - q.1 * du;
    let high = profile.iter().map(offset).fold(f64::NEG_INFINITY, f64::max);
    let low = profile.iter().map(offset).fold(f64::INFINITY, f64::min);
    let belly = if high > -low { 1.0 } else { -1.0 };
    let score = |q: &(f64, f64)| belly * offset(q) + q.0 * du + q.1 * dv;
    let mut heel = *profile.iter().max_by(|a, b| score(a).total_cmp(&score(b)))?;
    if (heel.0 - ju).hypot(heel.1 - jv) < HEEL_FALLBACK * reach {
        // A loader bucket's flat floor runs straight back from its edge, so
        // the 45 degree extreme is the edge itself; its heel is the belly's
        // farthest from the pin to J line.
        heel = *profile
            .iter()
            .max_by(|a, b| (belly * offset(a)).total_cmp(&(belly * offset(b))))?;
    }
    let point = |pu: f64, pv: f64, pl: f64| {
        let mut out = [0.0; 3];
        out[u] = pu;
        out[v] = pv;
        out[lat] = pl;
        out
    };
    Some(Tip { jl: point(ju, jv, -half), jr: point(ju, jv, half), z: point(heel.0, heel.1, 0.0) })
}
