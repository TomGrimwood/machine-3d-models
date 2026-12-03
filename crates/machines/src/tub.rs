//! A tipper's body as the soil meets it: the inside of its tub, fitted to the
//! triangles its meshes are written from, in its body's frame, written as box
//! sites on that body for earth-sim's soil (its `machine-interface.md`):
//! `soil.bed.floor.<n>` along the floor from the tail to the head, a plate
//! wherever its profile bends (an articulated hauler's floor rises to its
//! tail), `soil.bed.left.<n>` and `soil.bed.right.<n>` over each stretch of
//! floor leaning with the walls' taper, and `soil.bed.head` from the floor's
//! end up. Each plate's z axis points into the load and its +z face is the
//! inside's surface; each stays where the body's inside is drawn. The tail
//! is left open (a tailgate is its own board, `door_slab`).
//!
//! The inside is read by casting rays from inside the mod's fill volume
//! (the `bed` site's box) at the body's triangles: down for the floor's
//! profile along its length, out to either side for the walls, forward for
//! the head, each the median of several rays across it.

use glam::{DMat3, DQuat, DVec3};

use crate::el::El;
use crate::forge::{Forge, quat, v3};

/// A plate's site names: `soil.bed.floor.<n>`, `soil.bed.left`, ...
pub const SITE: &str = "soil.bed.";
/// The plates' sites' group: hidden, as the other sites earth-sim binds.
const GROUP: u32 = 5;
/// The plates' colour where their group is shown: apart from the paint.
const RGBA: &str = "0.1 0.55 1 0.8";
/// How far apart the floor's profile is read along the body, m.
const CELL: f64 = 0.1;
/// The points of the floor's profile kept: one fewer floor plates.
const FLOOR_POINTS: usize = 5;
/// A plate's half thickness behind the inside's surface, m.
const HALF_THICK: f64 = 0.05;
/// How far past the fill volume a wall or the floor is looked for, m.
const REACH: f64 = 0.5;
/// How far each plate reaches past its stretch at either end, m: no grain
/// finds a gap where two meet.
const OVERLAP: f64 = 0.05;

/// One plate, in the body's frame.
#[derive(Clone, Debug)]
pub struct Plate {
    pub name: String,
    pub center: DVec3,
    pub half: DVec3,
    /// Its axes; the third points into the load.
    pub axes: [DVec3; 3],
}

/// The nearest of `tris` a ray from `o` along `d` meets, as how far along.
fn hit(tris: &[[DVec3; 3]], o: DVec3, d: DVec3) -> Option<f64> {
    let mut best: Option<f64> = None;
    for [a, b, c] in tris {
        let (e1, e2) = (*b - *a, *c - *a);
        let p = d.cross(e2);
        let det = e1.dot(p);
        if det.abs() < 1e-12 {
            continue;
        }
        let s = o - *a;
        let u = s.dot(p) / det;
        if !(0.0..=1.0).contains(&u) {
            continue;
        }
        let q = s.cross(e1);
        let v = d.dot(q) / det;
        if v < 0.0 || u + v > 1.0 {
            continue;
        }
        let t = e2.dot(q) / det;
        if t > 1e-6 && best.is_none_or(|b| t < b) {
            best = Some(t);
        }
    }
    best
}

fn median(mut v: Vec<f64>) -> Option<f64> {
    v.sort_by(f64::total_cmp);
    v.get(v.len() / 2).copied()
}

/// `y = c + d z` through `pts` (`[z, y]`), least squares.
#[allow(clippy::cast_precision_loss, reason = "a few dozen points")]
fn line(pts: &[[f64; 2]]) -> Option<(f64, f64)> {
    let n = pts.len() as f64;
    if pts.len() < 3 {
        return None;
    }
    let (sz, sy) = pts.iter().fold((0.0, 0.0), |(a, b), p| (a + p[0], b + p[1]));
    let (mz, my) = (sz / n, sy / n);
    let (szz, szy) = pts.iter().fold((0.0, 0.0), |(a, b), p| {
        (a + (p[0] - mz) * (p[0] - mz), b + (p[0] - mz) * (p[1] - my))
    });
    let d = if szz > 1e-9 { szy / szz } else { 0.0 };
    Some((my - d * mz, d))
}

/// A plate whose inside face runs from `p0` to `p1` (its length) and
/// `across` either side of them, facing `into`.
fn plate(name: String, p0: DVec3, p1: DVec3, across: f64, into: DVec3) -> Plate {
    let a = (p1 - p0).normalize();
    // Its third axis into the load, square to its length.
    let n = (into - a * into.dot(a)).normalize();
    let b = n.cross(a);
    let mid = (p0 + p1) / 2.0 - n * HALF_THICK;
    Plate {
        name,
        center: mid,
        half: DVec3::new((p1 - p0).length() / 2.0 + OVERLAP, across + OVERLAP, HALF_THICK),
        axes: [a, b, n],
    }
}

/// The inside of a tub drawn by `tris`, in the frame they are in, its fill
/// volume `lo` to `hi`: none where its floor or walls cannot be read.
#[allow(clippy::cast_precision_loss, clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "cell counts")]
#[must_use]
pub fn fitted(tris: &[[DVec3; 3]], lo: DVec3, hi: DVec3) -> Option<Vec<Plate>> {
    let half = (hi - lo) / 2.0;
    let mid = (lo + hi) / 2.0;
    let top = hi.z;
    // The floor's profile along the body: from above, down, the first of
    // the body each ray meets, a few rays across its middle.
    let n = ((hi.x - lo.x) / CELL).floor().max(1.0) as usize;
    let mut profile = Vec::new();
    for i in 0..n {
        let x = (i as f64 + 0.5).mul_add(CELL, lo.x);
        let hits: Vec<f64> = [-0.5, -0.25, 0.0, 0.25, 0.5]
            .iter()
            .filter_map(|f| {
                let o = DVec3::new(x, f * half.y + mid.y, top);
                hit(tris, o, DVec3::NEG_Z).map(|t| top - t).filter(|z| *z > lo.z - REACH)
            })
            .collect();
        if hits.len() >= 3 {
            profile.push([x, median(hits)?]);
        }
    }
    if profile.len() < 2 {
        return None;
    }
    let floor_at = |x: f64| {
        profile
            .iter()
            .min_by(|a, b| (a[0] - x).abs().total_cmp(&(b[0] - x).abs()))
            .map_or(lo.z, |p| p[1])
    };
    let (tail, head_x) = (profile[0][0] - CELL / 2.0, profile[profile.len() - 1][0] + CELL / 2.0);
    // Each wall: out to its side from the middle, at heights over the floor
    // along the body; then the head, forward from the middle.
    let wall = |s: f64| -> Option<(f64, f64)> {
        let mut pts = Vec::new();
        for i in 1..8 {
            let x = (f64::from(i) / 8.0).mul_add(head_x - tail, tail);
            let f = floor_at(x);
            for j in 1..6 {
                let z = (f64::from(j) / 6.0).mul_add(top - f, f);
                let o = DVec3::new(x, mid.y, z);
                if let Some(t) = hit(tris, o, DVec3::new(0.0, s, 0.0)).filter(|t| *t < half.y + REACH) {
                    pts.push([z, mid.y + s * t]);
                }
            }
        }
        line(&pts)
    };
    let (left, right) = (wall(1.0)?, wall(-1.0)?);
    let head = {
        let mut pts = Vec::new();
        let from = f64::midpoint(tail, head_x);
        for f in [-0.5, -0.25, 0.0, 0.25, 0.5] {
            let lowest = floor_at(head_x - CELL);
            for j in 1..6 {
                let z = (f64::from(j) / 6.0).mul_add(top - lowest, lowest);
                let o = DVec3::new(from, f * half.y + mid.y, z);
                if let Some(t) = hit(tris, o, DVec3::X).filter(|t| from + t < hi.x + REACH) {
                    pts.push([z, from + t]);
                }
            }
        }
        line(&pts)?
    };
    let y_at = |(c, d): (f64, f64), z: f64| d.mul_add(z, c);
    let mut plates = Vec::new();
    // The floor, its profile reduced to a few straight stretches, each as
    // wide as the walls stand over it.
    let mut kept = simplified(&profile, FLOOR_POINTS);
    kept[0][0] = tail;
    let last = kept.len() - 1;
    kept[last][0] = y_at(head, kept[last][1]);
    // Where the head meets the floor and the top, and how wide it is
    // halfway: the head stops at the floor, and the walls at the head.
    let foot = kept[last][1];
    let head_mid = y_at(head, f64::midpoint(foot, top));
    let n = kept.len() - 1;
    for (k, w) in kept.windows(2).enumerate() {
        let (p0, p1) = (DVec3::new(w[0][0], 0.0, w[0][1]), DVec3::new(w[1][0], 0.0, w[1][1]));
        let z = f64::midpoint(w[0][1], w[1][1]);
        let (l, r) = (y_at(left, z), y_at(right, z));
        let (p0, p1) = (DVec3::new(p0.x, f64::midpoint(l, r), p0.z), DVec3::new(p1.x, f64::midpoint(l, r), p1.z));
        plates.push(plate(format!("floor.{k}"), p0, p1, (l - r) / 2.0, DVec3::Z));
        // The walls over this stretch, from its lower end to the top: none
        // reaches under the floor further than the stretch's own rise.
        let low = w[0][1].min(w[1][1]);
        let (x0, x1) = (w[0][0], if k + 1 == n { head_mid } else { w[1][0] });
        for (side, wall, into) in [("left", left, DVec3::NEG_Y), ("right", right, DVec3::Y)] {
            let x = f64::midpoint(x0, x1);
            let (p0, p1) = (DVec3::new(x, y_at(wall, low), low), DVec3::new(x, y_at(wall, top), top));
            plates.push(plate(format!("{side}.{k}"), p0, p1, (x1 - x0) / 2.0, into));
        }
    }
    let half_mid = |z: f64| (y_at(left, z) - y_at(right, z)) / 2.0;
    let y = f64::midpoint(y_at(left, top), y_at(right, top));
    let (p0, p1) = (DVec3::new(y_at(head, foot), y, foot), DVec3::new(y_at(head, top), y, top));
    plates.push(plate("head".to_owned(), p0, p1, half_mid(f64::midpoint(foot, top)), DVec3::NEG_X));
    Some(plates)
}

/// `keep` points of `line`, each new one the farthest from the line so far.
fn simplified(line: &[[f64; 2]], keep: usize) -> Vec<[f64; 2]> {
    let mut at = vec![0, line.len() - 1];
    while at.len() < keep.min(line.len()) {
        let (mut best, mut far) = (0, -1.0_f64);
        for w in at.windows(2) {
            let (a, b) = (line[w[0]], line[w[1]]);
            let (dx, dz) = (b[0] - a[0], b[1] - a[1]);
            let l = dx.hypot(dz).max(1e-9);
            for (k, p) in line.iter().enumerate().take(w[1]).skip(w[0] + 1) {
                let d = ((p[0] - a[0]) * dz - (p[1] - a[1]) * dx).abs() / l;
                if d > far {
                    (best, far) = (k, d);
                }
            }
        }
        at.push(best);
        at.sort_unstable();
    }
    at.iter().map(|&k| line[k]).collect()
}

/// Fit body `body`'s tub inside its fill volume `lo` to `hi` (its frame) and
/// write it as its `soil.bed.*` sites. Returns how many plates.
pub fn place(f: &mut Forge, body: usize, lo: DVec3, hi: DVec3) -> usize {
    let tris = crate::plates::triangles(f, body);
    let plates = fitted(&tris, lo, hi).unwrap_or_default();
    for p in &plates {
        let rot = DQuat::from_mat3(&DMat3::from_cols(p.axes[0], p.axes[1], p.axes[2])).normalize();
        f.bodies[body].items.push(
            El::new("site")
                .with("name", format!("{SITE}{}", p.name))
                .with("type", "box")
                .with("pos", v3(p.center))
                .with("quat", quat(rot))
                .with("size", v3(p.half))
                .with("group", GROUP.to_string())
                .with("rgba", RGBA),
        );
    }
    let name = f.bodies[body].name.clone();
    if plates.is_empty() {
        f.note("soil", &name, "no tub plates: its floor or walls read nothing inside its fill volume", "tub::place");
    } else {
        f.note(
            "soil",
            &name,
            format!("{} tub plates `{SITE}*`", plates.len()),
            "fitted to the inside its meshes draw, by rays from inside the fill volume: floor, walls, head",
        );
    }
    plates.len()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two triangles of a quad `a b c d`.
    fn quad(a: DVec3, b: DVec3, c: DVec3, d: DVec3) -> [[DVec3; 3]; 2] {
        [[a, b, c], [a, c, d]]
    }

    /// A tub 4 m long, its floor flat for 2 m and rising 0.5 m over the last
    /// 2 m to its tail, its walls leaning out 0.2 m over its 1 m height.
    #[test]
    fn sloped_tapered_tub() {
        let v = DVec3::new;
        let mut tris = Vec::new();
        tris.extend(quad(v(0.0, -1.0, 0.0), v(2.0, -1.0, 0.0), v(2.0, 1.0, 0.0), v(0.0, 1.0, 0.0)));
        tris.extend(quad(v(-2.0, -1.0, 0.5), v(0.0, -1.0, 0.0), v(0.0, 1.0, 0.0), v(-2.0, 1.0, 0.5)));
        tris.extend(quad(v(-2.0, 1.0, 0.0), v(2.0, 1.0, 0.0), v(2.0, 1.2, 1.0), v(-2.0, 1.2, 1.0)));
        tris.extend(quad(v(-2.0, -1.0, 0.0), v(2.0, -1.0, 0.0), v(2.0, -1.2, 1.0), v(-2.0, -1.2, 1.0)));
        tris.extend(quad(v(2.0, -1.5, 0.0), v(2.0, 1.5, 0.0), v(2.0, 1.5, 1.0), v(2.0, -1.5, 1.0)));
        let plates = fitted(&tris, v(-2.0, -1.2, 0.0), v(2.0, 1.2, 1.0)).expect("a tub");
        let get = |n: &str| plates.iter().find(|p| p.name == n).cloned().expect(n);
        // The walls lean out with the taper: their inside 1.0 at the floor.
        let l = get("left.0");
        assert!(l.axes[2].y < -0.95 && l.axes[2].z > 0.1, "{l:?}");
        // The head's inside face at x = 2.
        let h = get("head");
        assert!((h.center.x + h.axes[2].x * HALF_THICK - 2.0).abs() < 0.05, "{h:?}");
        // The floor's first stretch rises to the tail.
        let f0 = get("floor.0");
        assert!(f0.axes[0].z < -0.1, "{f0:?}");
    }
}
