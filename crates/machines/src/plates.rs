//! A blade's plates as the soil meets it: a few boxes along its moldboard's
//! face, fitted to the triangles its meshes are written from, in its body's
//! frame, written as `soil.plate.<n>` box sites on that body for earth-sim's
//! soil (its `machine-interface.md`).
//!
//! The face is read off a depth map ([`depth_map`]): the blade's triangles
//! seen from the front onto a grid of [`MAP_CELL`] cells across and up its
//! body's axes (x forward, y across, z up), each cell the frontmost of the
//! blade over it (its face) and the rearmost (its back). Its width is cut into
//! columns of about [`COLUMN`] (one, where the face is flat across), each
//! column's face up the blade into a few straight sections, each section a
//! plate turned to the face's slope across its column, as a semi-U blade's
//! wings are ([`fitted`]). Each column's lowest plate is its stretch of the
//! cutting edge.

use glam::{DMat3, DQuat, DVec3};

use crate::el::El;
use crate::forge::{Forge, quat, v3};

/// The depth map's cell, m.
pub const MAP_CELL: f64 = 0.05;
/// How many flat sections a column's face is reduced to.
const SECTIONS: usize = 4;
/// The least a plate reaches behind the face, half, m.
const HALF_THICK: f64 = 0.05;
/// The most a plate reaches behind the face, half, m: a bracket or a push
/// arm's mount behind the blade is not its back.
const MAX_HALF_THICK: f64 = 0.3;
/// How far each plate reaches past its stretch of the face at either end, m.
const OVERLAP: f64 = 0.003;
/// About how wide a column of plates is, m: a semi-U blade's wing is one.
const COLUMN: f64 = 0.9;
/// How far a column's face may stand from the whole width's for the blade to
/// be flat across, m: one column of full-width plates.
const FLAT_ACROSS: f64 = 0.03;
/// A row of a column counts where the blade covers this share of its cells.
const COVERED: f64 = 0.5;
/// The plates' sites' group: hidden, as the other sites earth-sim binds.
const GROUP: u32 = 5;
/// A plate's site name, `soil.plate.<n>`.
pub const SITE: &str = "soil.plate.";

/// One plate, in the blade body's frame.
#[derive(Clone, Copy, Debug)]
pub struct Plate {
    pub center: DVec3,
    /// Half its sides along its axes.
    pub half: DVec3,
    /// Its axes: out of the face, across, up the face from its lower end.
    pub axes: [DVec3; 3],
}

impl Plate {
    /// The face's forward at `(across, up)`, where the plate's face covers it.
    #[must_use]
    pub fn face_at(&self, across: f64, up: f64) -> Option<f64> {
        let [n, a, t] = self.axes;
        if n.x.abs() < 1e-6 {
            return None;
        }
        let face = self.center + n * self.half.x;
        // The point on the face's plane at (across, up).
        let x = face.x - (n.y * (across - face.y) + n.z * (up - face.z)) / n.x;
        let d = DVec3::new(x, across, up) - face;
        (d.dot(a).abs() <= self.half.y && d.dot(t).abs() <= self.half.z).then_some(x)
    }
}

/// How far forward a blade's face stands over a grid across its width and
/// up its height, in the blade body's frame.
#[derive(Clone, Debug)]
pub struct DepthMap {
    /// The grid's first cell's corner, `(across, up)`, m, and its cell, m.
    pub origin: [f64; 2],
    pub cell: f64,
    /// Cells across and up.
    pub size: [usize; 2],
    /// Each cell's face, forward m, row by row from the bottom; none where
    /// the blade is not.
    pub front: Vec<Option<f64>>,
    /// Each cell's back: the rearmost of the blade there.
    pub back: Vec<Option<f64>>,
}

impl DepthMap {
    /// The face at cell `(i, j)`, across and up.
    #[must_use]
    pub fn at(&self, i: usize, j: usize) -> Option<f64> {
        self.front[j * self.size[0] + i]
    }

    /// The middle of cell `(i, j)`, `(across, up)`, m.
    #[must_use]
    pub fn centre(&self, i: usize, j: usize) -> [f64; 2] {
        [self.origin[0] + (i as f64 + 0.5) * self.cell, self.origin[1] + (j as f64 + 0.5) * self.cell]
    }
}

/// The face of `tris` seen from the front and their back seen from behind,
/// `cell` m a side: each cell the frontmost and rearmost point of any
/// triangle over its middle. None for no triangles.
#[must_use]
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, clippy::cast_possible_wrap, reason = "cell counts")]
pub fn depth_map(tris: &[[DVec3; 3]], cell: f64) -> Option<DepthMap> {
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for v in tris.iter().flatten() {
        lo = [lo[0].min(v.y), lo[1].min(v.z)];
        hi = [hi[0].max(v.y), hi[1].max(v.z)];
    }
    if lo[0] >= hi[0] || lo[1] >= hi[1] {
        return None;
    }
    let size = [((hi[0] - lo[0]) / cell).ceil() as usize, ((hi[1] - lo[1]) / cell).ceil() as usize];
    let mut map = DepthMap { origin: lo, cell, size, front: vec![None; size[0] * size[1]], back: vec![None; size[0] * size[1]] };
    for &[a, b, c] in tris {
        // In the plane across and up: barycentric over the triangle's cells.
        let det = (b.z - c.z) * (a.y - c.y) + (c.y - b.y) * (a.z - c.z);
        if det.abs() < 1e-12 {
            continue;
        }
        let cells = |l: f64, h: f64, k: usize| {
            let first = ((l - lo[k]) / cell - 0.5).ceil().max(0.0) as usize;
            let last = (((h - lo[k]) / cell - 0.5).floor() as isize).min(size[k] as isize - 1);
            first..=usize::try_from(last).unwrap_or(0).max(first.saturating_sub(1))
        };
        for j in cells(a.z.min(b.z).min(c.z), a.z.max(b.z).max(c.z), 1) {
            for i in cells(a.y.min(b.y).min(c.y), a.y.max(b.y).max(c.y), 0) {
                let [y, z] = map.centre(i, j);
                let wa = ((b.z - c.z) * (y - c.y) + (c.y - b.y) * (z - c.z)) / det;
                let wb = ((c.z - a.z) * (y - c.y) + (a.y - c.y) * (z - c.z)) / det;
                let wc = 1.0 - wa - wb;
                if wa < -1e-9 || wb < -1e-9 || wc < -1e-9 {
                    continue;
                }
                let x = wa * a.x + wb * b.x + wc * c.x;
                let k = j * size[0] + i;
                if map.back[k].is_none_or(|v| x < v) {
                    map.back[k] = Some(x);
                }
                if map.front[k].is_none_or(|v| x > v) {
                    map.front[k] = Some(x);
                }
            }
        }
    }
    Some(map)
}

/// Plates fitted to the face `map`: its width in columns of about
/// [`COLUMN`] (one, if the face is flat across within [`FLAT_ACROSS`]), each
/// column's face up the blade the median of its cells at each height (a
/// recess behind both its neighbours filled as soil packs it) cut into
/// [`SECTIONS`] straight sections. Empty where no column has a face.
#[must_use]
#[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss, reason = "cell counts")]
pub fn fitted(map: &DepthMap) -> Vec<Plate> {
    let [w, h] = map.size;
    let covered = |i: usize| (0..h).any(|j| map.at(i, j).is_some());
    let (Some(first), Some(last)) = ((0..w).find(|&i| covered(i)), (0..w).rev().find(|&i| covered(i))) else {
        return Vec::new();
    };
    let fit = |n: usize| -> Vec<Column> {
        let span = (last + 1 - first) as f64 / n as f64;
        (0..n)
            .filter_map(|c| {
                let a = first + (c as f64 * span).round() as usize;
                let b = (first + ((c + 1) as f64 * span).round() as usize).min(last + 1);
                Column::read(map, a..b)
            })
            .collect()
    };
    let whole = fit(1);
    let width = (last + 1 - first) as f64 * map.cell;
    let many = fit(((width / COLUMN).round() as usize).max(1));
    let flat = whole
        .first()
        .is_some_and(|w| many.iter().all(|c| c.rows.iter().all(|r| w.at(r.up).is_none_or(|x| (x - r.x).abs() <= FLAT_ACROSS))));
    let columns = if flat { whole } else { many };
    columns.iter().flat_map(|c| c.plates(map.cell)).collect()
}

/// The triangles of body `body`'s art, in its frame.
#[must_use]
pub fn triangles(f: &Forge, body: usize) -> Vec<[DVec3; 3]> {
    let v = |p: [f32; 3]| DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]));
    f.bodies[body]
        .art
        .values()
        .flat_map(|m| m.faces.iter().map(|t| t.map(|i| v(m.positions[i as usize]))))
        .collect()
}

/// Fit body `body`'s plates to its art and write them as its
/// `soil.plate.<n>` sites. Returns how many; none where its art reads no face.
pub fn place(f: &mut Forge, body: usize) -> usize {
    let plates = depth_map(&triangles(f, body), MAP_CELL).map(|m| fitted(&m)).unwrap_or_default();
    for (n, p) in plates.iter().enumerate() {
        let rot = DQuat::from_mat3(&DMat3::from_cols(p.axes[0], p.axes[1], p.axes[2])).normalize();
        f.bodies[body].items.push(
            El::new("site")
                .with("name", format!("{SITE}{n}"))
                .with("type", "box")
                .with("pos", v3(p.center))
                .with("quat", quat(rot))
                .with("size", v3(p.half))
                .with("group", GROUP.to_string()),
        );
    }
    let name = f.bodies[body].name.clone();
    if plates.is_empty() {
        f.note("soil", &name, "no plates: its art reads no face from the front", "plates::place");
    } else {
        let columns = plates.len() / SECTIONS;
        f.note(
            "soil",
            &name,
            format!("{} plates `{SITE}<n>`, {columns} column(s) of {SECTIONS}", plates.len()),
            "fitted to the face its meshes draw: a depth map of 5 cm cells, columns of about 0.9 m",
        );
    }
    plates.len()
}

/// A strip of the face across the blade: its rows up it.
struct Column {
    /// Its middle and half width across, m.
    middle: f64,
    half: f64,
    rows: Vec<Row>,
}

/// One height of a column: how far forward its face stands at its middle,
/// how much further forward a metre across (to the blade's left) it is, and
/// how deep the blade is behind it there (its face to its back).
#[derive(Clone, Copy)]
struct Row {
    up: f64,
    x: f64,
    slope: f64,
    deep: f64,
}

fn median(mut v: Vec<f64>) -> Option<f64> {
    v.sort_by(f64::total_cmp);
    v.get(v.len() / 2).copied()
}

impl Column {
    /// The column over cells `across`, its rows where the blade covers
    /// [`COVERED`] of them.
    #[allow(clippy::cast_precision_loss, reason = "cell counts")]
    fn read(map: &DepthMap, across: std::ops::Range<usize>) -> Option<Self> {
        let n = across.len();
        if n == 0 {
            return None;
        }
        let ys: Vec<f64> = across.clone().map(|i| map.centre(i, 0)[0]).collect();
        let middle = f64::midpoint(ys[0], ys[n - 1]);
        let half = 0.5 * n as f64 * map.cell;
        let mut rows = Vec::new();
        for j in 0..map.size[1] {
            let cells: Vec<[f64; 2]> = across.clone().zip(&ys).filter_map(|(i, &y)| Some([y, map.at(i, j)?])).collect();
            if (cells.len() as f64) < COVERED * n as f64 {
                continue;
            }
            let med = median(cells.iter().map(|c| c[1]).collect()).unwrap_or_default();
            // The slope across, by least squares; the face at the middle, the
            // median less the slope's share there, so a stray cell does not
            // move it.
            let count = cells.len() as f64;
            let my = cells.iter().map(|c| c[0]).sum::<f64>() / count;
            let mx = cells.iter().map(|c| c[1]).sum::<f64>() / count;
            let (sxy, sxx) = cells.iter().fold((0.0, 0.0), |(a, b), c| (a + (c[0] - my) * (c[1] - mx), b + (c[0] - my) * (c[0] - my)));
            let slope = if sxx > 1e-6 { sxy / sxx } else { 0.0 };
            let deeps = across
                .clone()
                .filter_map(|i| {
                    let k = j * map.size[0] + i;
                    Some(map.front[k]? - map.back[k]?)
                })
                .collect();
            rows.push(Row { up: map.centre(0, j)[1], x: med + slope * (middle - my), slope, deep: median(deeps).unwrap_or(0.0) });
        }
        // A height set back behind both its neighbours is soil packed into a
        // recess: the face there is the nearer of theirs.
        for k in 1..rows.len().saturating_sub(1) {
            let near = rows[k - 1].x.min(rows[k + 1].x);
            if rows[k].x < near {
                rows[k].x = near;
            }
        }
        (!rows.is_empty()).then_some(Self { middle, half, rows })
    }

    /// The face's forward at height `up`, if a row is within a cell of it.
    fn at(&self, up: f64) -> Option<f64> {
        self.rows
            .iter()
            .min_by(|a, b| (a.up - up).abs().total_cmp(&(b.up - up).abs()))
            .filter(|r| (r.up - up).abs() <= 0.03)
            .map(|r| r.x)
    }

    /// Its plates, lowest first: its face's profile cut into straight
    /// sections, each turned to the slope across of the rows it spans.
    fn plates(&self, cell: f64) -> Vec<Plate> {
        // From the bottom of its lowest cell to the top of its highest: a
        // cutting edge square to the ground keeps its own short plate.
        let mut profile: Vec<[f64; 2]> = self.rows.iter().map(|r| [r.x, r.up]).collect();
        let (first, last) = (profile[0], profile[profile.len() - 1]);
        profile.insert(0, [first[0], first[1] - 0.5 * cell]);
        profile.push([last[0], last[1] + 0.5 * cell]);
        let cut = simplified(&profile, SECTIONS + 1);
        cut.windows(2)
            .filter_map(|w| {
                let (dx, dz) = (w[1][0] - w[0][0], w[1][1] - w[0][1]);
                let l = dx.hypot(dz);
                if l < 1e-9 {
                    return None;
                }
                let t = DVec3::new(dx / l, 0.0, dz / l);
                let spanned: Vec<&Row> = self.rows.iter().filter(|r| r.up >= w[0][1] - 1e-4 && r.up <= w[1][1] + 1e-4).collect();
                #[allow(clippy::cast_precision_loss, reason = "a few rows")]
                let slope = spanned.iter().map(|r| r.slope).sum::<f64>() / spanned.len().max(1) as f64;
                // As deep as the blade is behind the section, the median of
                // its rows: solid from its face to its back.
                let thick = (0.5 * median(spanned.iter().map(|r| r.deep).collect()).unwrap_or(0.0)).clamp(HALF_THICK, MAX_HALF_THICK);
                // Across the face: the column's way across, leaning forward by
                // the slope, square to the section's run up it.
                let a = DVec3::new(slope, 1.0, 0.0);
                let a = a - t * a.dot(t);
                let la = a.length();
                let a = a / la;
                // The face's normal, forward: across x up the face.
                let n = a.cross(t);
                let mid = DVec3::new(f64::midpoint(w[0][0], w[1][0]), self.middle, f64::midpoint(w[0][1], w[1][1]));
                Some(Plate {
                    center: mid - n * thick,
                    // Columns overlap by a thin plate's thickness, so no grain
                    // finds a gap between them where their slopes differ.
                    half: DVec3::new(thick, self.half * la + HALF_THICK, l / 2.0 + OVERLAP),
                    axes: [n, a, t],
                })
            })
            .collect()
    }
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

#[cfg(test)]
mod tests {
    use super::*;

    /// A flat face 2 m wide and 1 m high at x = 0.3, its back 0.2 m behind:
    /// one column of plates whose face lies on it.
    #[test]
    fn flat_face() {
        let quad = |x: f64| {
            let p = |y: f64, z: f64| DVec3::new(x, y, z);
            [[p(-1.0, 0.0), p(1.0, 0.0), p(1.0, 1.0)], [p(-1.0, 0.0), p(1.0, 1.0), p(-1.0, 1.0)]]
        };
        let tris: Vec<[DVec3; 3]> = quad(0.3).into_iter().chain(quad(0.1)).collect();
        let plates = fitted(&depth_map(&tris, MAP_CELL).unwrap());
        assert!(!plates.is_empty() && plates.len() <= SECTIONS);
        for p in &plates {
            assert!((p.axes[0] - DVec3::X).length() < 1e-6, "{:?}", p.axes);
            assert!((p.center.x + p.half.x - 0.3).abs() < 1e-6);
            assert!((p.half.x - 0.1).abs() < 1e-6, "half thick {}", p.half.x);
            assert!(p.face_at(0.0, p.center.z).is_some_and(|x| (x - 0.3).abs() < 1e-6));
        }
    }
}
