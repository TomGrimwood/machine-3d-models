//! A bucket's digging geometry, measured off its meshes: a section across the
//! middle of its edge gives the inside as a convex side profile, the opening,
//! and plates along the belly, in a frame whose x runs along the edge.
//!
//! A tool whose section does not read as a bucket is left out.

use std::collections::{BTreeSet, VecDeque};
use std::f64::consts::TAU;

use glam::{DMat3, DQuat, DVec2, DVec3};
use serde::{Deserialize, Serialize};

/// A loader bucket's heap faces, rise over run: ISO 7546 / SAE J742's 2:1.
const LOADER_HEAP_SLOPE: f64 = 0.5;
/// Section raster, m, and how many cells the walls are grown by.
const CELL: f64 = 0.01;
const WALL_GROW: usize = 2;
/// Shell plates stop this far short of the lip: the edge does the lip's work.
const PLATE_LIP_GAP: f64 = 0.15;
const PLATE_THICKNESS: f64 = 0.04;
/// Plates stand in this far from the inside walls.
const PLATE_SIDE_GAP: f64 = 0.03;
/// A hull edge is belly when its outward normal is this far against the opening's.
const BELLY_COS: f64 = -0.25;
/// The edge site must lie this close to the section's outline.
const LIP_TOL: f64 = 0.08;
/// Step out from the edge's middle, looking for a section through a tooth.
const CUT_STEP: f64 = 0.01;
/// Rays cast to find the inside, and how deep behind the opening they start.
const RAYS: usize = 720;
const EYE_DEPTH: f64 = 0.4;
/// The opening is at least this share of the shell's longest extent.
const MIN_OPENING: f64 = 0.5;
/// Past the lip's own plate before looking for the back wall.
const LIP_SKIP: f64 = 0.15;
/// Teeth stand this far proud of the shell plates.
const EDGE_CLEARANCE: f64 = 0.08;
/// Most vertices a cavity profile keeps, and the least area share each holds.
const PROFILE_POINTS: usize = 12;
const PROFILE_KEEP_AREA: f64 = 0.002;
/// How far a plate may stand off the shell's outline.
const PLATE_TOL: f64 = 0.03;

/// The inside of a bucket, in section.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Cavity {
    pub profile: Vec<[f64; 2]>,
    pub half_width: f64,
    pub rim: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub heap_slope: Option<f64>,
}

/// A plate along a bucket's outside.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Plate {
    pub a: [f64; 2],
    pub b: [f64; 2],
    pub half_width: f64,
    pub thickness: f64,
}

/// One bucket as the soil reads it.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Measured {
    pub body: String,
    pub quat: [f64; 4],
    pub cavity: Cavity,
    pub shell: Vec<Plate>,
    pub edge_clearance: f64,
    pub struck_m3: f64,
}

/// A bucket's edge and heel, in its body's frame.
#[derive(Clone, Copy, Debug)]
pub struct Sites {
    pub j: DVec3,
    pub jl: DVec3,
    pub jr: DVec3,
}

type Segment = [DVec2; 2];

fn round4(v: f64) -> f64 {
    (v * 1e4).round() / 1e4
}

fn pair(p: DVec2) -> [f64; 2] {
    [round4(p.x), round4(p.y)]
}

/// Columns x (along the edge), y, z: the body's own frame turned as little
/// as puts x along the edge.
fn dig_frame(jl: DVec3, jr: DVec3) -> DMat3 {
    let x = (jr - jl).normalize();
    // Y before Z before X among axes equally square to the edge, or a body
    // already along it would be turned for a rounding error.
    let axes = [DVec3::Y, DVec3::Z, DVec3::X];
    let least = axes.iter().map(|a| a.dot(x).abs()).fold(f64::INFINITY, f64::min);
    let reference = axes.into_iter().find(|a| a.dot(x).abs() < least + 1e-3).unwrap_or(DVec3::Y);
    let y = (reference - x * reference.dot(x)).normalize();
    DMat3::from_cols(x, y, x.cross(y))
}

/// Where the plane x = `x0` cuts the triangles, in (y, z).
fn section(tris: &[[DVec3; 3]], x0: f64) -> Vec<Segment> {
    let mut out = Vec::new();
    for t in tris {
        let s = [t[0].x - x0, t[1].x - x0, t[2].x - x0];
        for (a, b, c) in [(0, 1, 2), (1, 2, 0), (2, 0, 1)] {
            if s[a].signum() != s[b].signum() && s[a].signum() != s[c].signum() && s[a] != 0.0 {
                let p = t[a] + (t[b] - t[a]) * (s[a] / (s[a] - s[b]));
                let q = t[a] + (t[c] - t[a]) * (s[a] / (s[a] - s[c]));
                out.push([DVec2::new(p.y, p.z), DVec2::new(q.y, q.z)]);
                break;
            }
        }
    }
    out
}

fn cross(o: DVec2, a: DVec2, b: DVec2) -> f64 {
    (a - o).perp_dot(b - o)
}

/// Convex hull, counter-clockwise.
fn hull(points: &[DVec2]) -> Vec<DVec2> {
    let keyed: BTreeSet<(i64, i64)> =
        points.iter().map(|p| ((p.x * 1e6).round() as i64, (p.y * 1e6).round() as i64)).collect();
    let pts: Vec<DVec2> = keyed.into_iter().map(|(x, y)| DVec2::new(x as f64 / 1e6, y as f64 / 1e6)).collect();
    if pts.len() < 3 {
        return pts;
    }
    let chain = |it: &mut dyn Iterator<Item = DVec2>| {
        let mut out: Vec<DVec2> = Vec::new();
        for p in it {
            while out.len() >= 2 && cross(out[out.len() - 2], out[out.len() - 1], p) <= 0.0 {
                out.pop();
            }
            out.push(p);
        }
        out.pop();
        out
    };
    let mut lower = chain(&mut pts.iter().copied());
    lower.extend(chain(&mut pts.iter().rev().copied()));
    lower
}

fn area(poly: &[DVec2]) -> f64 {
    let n = poly.len();
    0.5 * (0..n).map(|i| poly[i].perp_dot(poly[(i + 1) % n])).sum::<f64>()
}

/// Drop the vertices that lose least area until at most `keep` are left and
/// every one left holds more than `PROFILE_KEEP_AREA` of the whole.
fn simplify(mut poly: Vec<DVec2>, keep: usize) -> Vec<DVec2> {
    let whole = area(&poly).abs();
    while poly.len() > 3 {
        let n = poly.len();
        let loss = |i: usize| area(&[poly[(i + n - 1) % n], poly[i], poly[(i + 1) % n]]).abs();
        let Some(k) = (0..n).min_by(|&a, &b| loss(a).total_cmp(&loss(b))) else { break };
        if n <= keep && loss(k) > PROFILE_KEEP_AREA * whole {
            break;
        }
        poly.remove(k);
    }
    poly
}

/// The section drawn on a `CELL` grid.
struct Raster {
    lo: DVec2,
    nx: usize,
    ny: usize,
    wall: Vec<bool>,
}

impl Raster {
    fn new(segs: &[Segment]) -> Self {
        let (mut lo, mut hi) = (DVec2::INFINITY, DVec2::NEG_INFINITY);
        for p in segs.iter().flatten() {
            lo = lo.min(*p);
            hi = hi.max(*p);
        }
        let lo = lo - DVec2::splat(5.0 * CELL);
        let size = ((hi + DVec2::splat(5.0 * CELL) - lo) / CELL).ceil();
        let (nx, ny) = (size.x as usize + 1, size.y as usize + 1);
        let mut raster = Self { lo, nx, ny, wall: vec![false; nx * ny] };
        for [p, q] in segs {
            let n = ((*q - *p).length() / (0.5 * CELL)).ceil() as usize + 1;
            for k in 0..n {
                let t = if n > 1 { k as f64 / (n - 1) as f64 } else { 0.0 };
                if let Some(at) = raster.index(*p + (*q - *p) * t) {
                    raster.wall[at] = true;
                }
            }
        }
        // Close the gaps between a mesh's pieces: an open seam would let the
        // inside leak round a wall.
        for _ in 0..WALL_GROW {
            let w = raster.wall.clone();
            for i in 0..nx {
                for j in 0..ny {
                    if w[i * ny + j] {
                        if i > 0 {
                            raster.wall[(i - 1) * ny + j] = true;
                        }
                        if i + 1 < nx {
                            raster.wall[(i + 1) * ny + j] = true;
                        }
                        if j > 0 {
                            raster.wall[i * ny + j - 1] = true;
                        }
                        if j + 1 < ny {
                            raster.wall[i * ny + j + 1] = true;
                        }
                    }
                }
            }
        }
        raster
    }

    fn index(&self, p: DVec2) -> Option<usize> {
        let c = ((p - self.lo) / CELL).round();
        (c.x >= 0.0 && c.y >= 0.0 && (c.x as usize) < self.nx && (c.y as usize) < self.ny)
            .then(|| c.x as usize * self.ny + c.y as usize)
    }

    fn centre(&self, at: usize) -> DVec2 {
        self.lo + DVec2::new((at / self.ny) as f64, (at % self.ny) as f64) * CELL
    }

    fn walled(&self, p: DVec2) -> bool {
        self.index(p).is_some_and(|at| self.wall[at])
    }

    /// Cells whose centres lie inside the convex `poly`.
    fn inside(&self, poly: &[DVec2]) -> Vec<bool> {
        (0..self.wall.len())
            .map(|at| {
                let p = self.centre(at);
                (0..poly.len()).all(|k| (poly[(k + 1) % poly.len()] - poly[k]).perp_dot(p - poly[k]) >= 0.0)
            })
            .collect()
    }

    /// Cells left of the line `a` to `b`.
    fn side_of(&self, a: DVec2, b: DVec2) -> Vec<bool> {
        (0..self.wall.len()).map(|at| (b - a).perp_dot(self.centre(at) - a) > 0.0).collect()
    }

    /// The `free` cells connected to `start`.
    fn flood(&self, free: &[bool], start: usize) -> Vec<usize> {
        if !free[start] {
            return Vec::new();
        }
        let mut seen = vec![false; free.len()];
        seen[start] = true;
        let (mut region, mut queue) = (Vec::new(), VecDeque::from([start]));
        while let Some(at) = queue.pop_front() {
            region.push(at);
            let (i, j) = (at / self.ny, at % self.ny);
            let mut visit = |n: usize| {
                if free[n] && !seen[n] {
                    seen[n] = true;
                    queue.push_back(n);
                }
            };
            if i + 1 < self.nx {
                visit(at + self.ny);
            }
            if i > 0 {
                visit(at - self.ny);
            }
            if j + 1 < self.ny {
                visit(at + 1);
            }
            if j > 0 {
                visit(at - 1);
            }
        }
        region
    }

    /// Centres of the wall cells joined to the one nearest `p`.
    fn piece_at(&self, p: DVec2) -> Vec<DVec2> {
        let start = (0..self.wall.len())
            .filter(|&at| self.wall[at])
            .min_by(|&a, &b| self.centre(a).distance(p).total_cmp(&self.centre(b).distance(p)));
        start.map_or_else(Vec::new, |s| self.flood(&self.wall, s).into_iter().map(|at| self.centre(at)).collect())
    }

    /// The `allowed` cells a straight line from `eye` reaches before it
    /// meets one that is not.
    fn seen_from(&self, eye: DVec2, allowed: &[bool]) -> Vec<usize> {
        let reach = CELL * (self.nx as f64).hypot(self.ny as f64);
        let mut seen = BTreeSet::new();
        for r in 0..RAYS {
            let a = TAU * r as f64 / RAYS as f64;
            let d = DVec2::new(a.cos(), a.sin());
            let mut t = 0.0;
            while t < reach {
                match self.index(eye + d * t) {
                    Some(at) if allowed[at] => {
                        seen.insert(at);
                    }
                    _ => break,
                }
                t += 0.5 * CELL;
            }
        }
        seen.into_iter().collect()
    }
}

/// The opening: from the lip along the open side of the outline to the first
/// wall, the back wall's top, as a bucket's struck capacity is taken.
fn strike_line(outer: &[DVec2], lip: DVec2, raster: &Raster) -> Option<(DVec2, DVec2)> {
    let n = outer.len();
    let k = (0..n).min_by(|&a, &b| outer[a].distance(lip).total_cmp(&outer[b].distance(lip)))?;
    if outer[k].distance(lip) > LIP_TOL {
        return None;
    }
    let centre = outer.iter().copied().sum::<DVec2>() / n as f64;
    let mut best: Option<(f64, DVec2, DVec2, f64)> = None;
    for step in [1_isize, -1] {
        let far = (1..n as isize)
            .map(|i| outer[(k as isize + step * i).rem_euclid(n as isize) as usize])
            .find(|p| p.distance(lip) > 0.3);
        let Some(far) = far else { continue };
        let e = far - lip;
        let length = e.length();
        let u = e / length;
        let mut inward = DVec2::new(-u.y, u.x);
        if inward.dot(centre - lip) < 0.0 {
            inward = -inward;
        }
        let open = (0..13)
            .filter(|&i| {
                let t = 0.2 + 0.6 * f64::from(i) / 12.0;
                !raster.walled(lip + e * t + inward * (3.0 * CELL))
            })
            .count();
        let share = open as f64 / 13.0;
        if best.is_none_or(|b| share > b.0) {
            best = Some((share, u, inward, length));
        }
    }
    let (share, u, inward, length) = best?;
    if share < 0.6 {
        return None;
    }
    let mut heel = lip + u * length;
    let mut t = LIP_SKIP;
    while t < length {
        if raster.walled(lip + u * t + inward * (3.0 * CELL)) {
            heel = lip + u * t;
            break;
        }
        t += CELL;
    }
    Some((lip, heel))
}

/// Half the gap between the side walls, along x through (y, z) = `at`.
fn inner_half_width(tris: &[[DVec3; 3]], at: DVec2, x0: f64) -> Option<f64> {
    let (mut left, mut right) = (f64::INFINITY, f64::INFINITY);
    for t in tris {
        let flat = |p: DVec3| DVec2::new(p.y, p.z);
        let (a, b, c) = (flat(t[0]), flat(t[1]), flat(t[2]));
        let (v0, v1, v2) = (b - a, c - a, at - a);
        let den = v0.perp_dot(v1);
        if den.abs() <= 1e-12 {
            continue;
        }
        let (u, w) = (v2.perp_dot(v1) / den, v0.perp_dot(v2) / den);
        if u < 0.0 || w < 0.0 || u + w > 1.0 {
            continue;
        }
        let x = t[0].x + u * (t[1].x - t[0].x) + w * (t[2].x - t[0].x) - x0;
        if x < 0.0 {
            left = left.min(-x);
        } else if x > 0.0 {
            right = right.min(x);
        }
    }
    (left.is_finite() && right.is_finite()).then(|| left.min(right))
}

/// Ramer-Douglas-Peucker on an open polyline.
fn simplify_open(line: &[DVec2], tol: f64) -> Vec<DVec2> {
    if line.len() < 3 {
        return line.to_vec();
    }
    let (a, b) = (line[0], line[line.len() - 1]);
    let e = b - a;
    let length = e.length().max(1e-9);
    let dist = |p: DVec2| e.perp_dot(p - a).abs() / length;
    let k = (0..line.len()).max_by(|&i, &j| dist(line[i]).total_cmp(&dist(line[j]))).unwrap_or(0);
    if dist(line[k]) <= tol || k == 0 || k == line.len() - 1 {
        return vec![a, b];
    }
    let mut out = simplify_open(&line[..=k], tol);
    out.pop();
    out.extend(simplify_open(&line[k..], tol));
    out
}

/// Plates along the outer hull's belly, from short of the lip to the point
/// deepest behind the opening; a loader's carry on round its heel and back.
fn belly_plates(outer: &[DVec2], rim: (DVec2, DVec2), lip: DVec2, to_back: bool) -> Vec<Segment> {
    let e = rim.1 - rim.0;
    let o = DVec2::new(e.y, -e.x) / e.length();
    let n = outer.len();
    let belly: Vec<usize> = (0..n)
        .filter(|&k| {
            let d = outer[(k + 1) % n] - outer[k];
            DVec2::new(d.y, -d.x).dot(o) / d.length().max(1e-9) < BELLY_COS
        })
        .collect();
    let Some(&first) = belly.iter().min_by(|&&a, &&b| {
        let near = |k: usize| outer[k].distance(lip) + outer[(k + 1) % n].distance(lip);
        near(a).total_cmp(&near(b))
    }) else {
        return Vec::new();
    };
    let deep = -o;
    let mut best: Option<(f64, Vec<DVec2>)> = None;
    for forward in [true, false] {
        let mut k = if forward { first } else { (first + 1) % n };
        let mut chain = vec![outer[k]];
        while chain.len() <= n {
            let edge = if forward { k } else { (k + n - 1) % n };
            if !belly.contains(&edge) {
                break;
            }
            k = if forward { (k + 1) % n } else { (k + n - 1) % n };
            chain.push(outer[k]);
        }
        let reach = chain.iter().map(|p| (*p - rim.0).dot(deep)).fold(f64::NEG_INFINITY, f64::max);
        if best.as_ref().is_none_or(|b| reach > b.0) {
            best = Some((reach, chain));
        }
    }
    let Some((_, mut chain)) = best else { return Vec::new() };
    if !to_back {
        let score = |p: &DVec2| (*p - rim.0).dot(deep);
        let at = (0..chain.len()).max_by(|&a, &b| score(&chain[a]).total_cmp(&score(&chain[b]))).unwrap_or(0);
        chain.truncate(at + 1);
    }
    // Trim the lip end.
    let (mut cut, mut run) = (0, 0.0);
    while cut + 1 < chain.len() {
        let seg = chain[cut].distance(chain[cut + 1]);
        if run + seg > PLATE_LIP_GAP {
            let t = (PLATE_LIP_GAP - run) / seg;
            let start = chain[cut] + (chain[cut + 1] - chain[cut]) * t;
            chain.drain(..=cut);
            chain.insert(0, start);
            break;
        }
        run += seg;
        cut += 1;
    }
    simplify_open(&chain, PLATE_TOL).windows(2).map(|w| [w[0], w[1]]).collect()
}

/// The section nearest the edge's middle whose shell reaches the edge site.
fn cut(tris: &[[DVec3; 3]], x0: f64, lip: DVec2, reach: f64) -> Option<(Raster, Vec<DVec2>, Vec<DVec2>)> {
    let mut first = None;
    let steps = (reach.abs() / CUT_STEP) as usize;
    for k in 0..=steps {
        let offset = k as f64 * CUT_STEP;
        let xs = if k == 0 { vec![x0] } else { vec![x0 + offset, x0 - offset] };
        for x in xs {
            let segs = section(tris, x);
            if segs.is_empty() {
                continue;
            }
            let raster = Raster::new(&segs);
            let shell = raster.piece_at(lip);
            let outer = hull(&shell);
            let reaches = outer.iter().any(|p| p.distance(lip) <= LIP_TOL);
            if reaches {
                return Some((raster, shell, outer));
            }
            if first.is_none() {
                first = Some((raster, shell, outer));
            }
        }
    }
    first
}

/// Measure a bucket from its body's triangles, or `None` if it does not read
/// as one.
#[must_use]
pub fn measure(body: &str, tris: &[[DVec3; 3]], sites: Sites, loader: bool) -> Option<Measured> {
    let frame = dig_frame(sites.jl, sites.jr);
    let to = frame.transpose();
    let tris: Vec<[DVec3; 3]> = tris.iter().map(|t| [to * t[0], to * t[1], to * t[2]]).collect();
    let (jl, jr, j) = (to * sites.jl, to * sites.jr, to * sites.j);
    let x0 = 0.5 * (jl.x + jr.x);
    let lip0 = DVec2::new(j.y, j.z);
    let (raster, shell, outer) = cut(&tris, x0, lip0, jr.x - x0)?;
    let (lip, heel) = strike_line(&outer, lip0, &raster)?;
    let (lo, hi) = shell.iter().fold((DVec2::INFINITY, DVec2::NEG_INFINITY), |(a, b), p| (a.min(*p), b.max(*p)));
    if lip.distance(heel) < MIN_OPENING * (hi - lo).max_element() {
        return None;
    }
    let centre = outer.iter().copied().sum::<DVec2>() / outer.len() as f64;
    let mut inward = raster.side_of(lip, heel);
    if !raster.index(centre).is_some_and(|at| inward[at]) {
        inward = raster.side_of(heel, lip);
    }
    let hull_in = raster.inside(&outer);
    let free: Vec<bool> = (0..raster.wall.len()).map(|at| hull_in[at] && !raster.wall[at] && inward[at]).collect();
    let mid = (lip + heel) * 0.5;
    let mut normal = DVec2::new(heel.y - lip.y, lip.x - heel.x) / lip.distance(heel);
    if !raster.index(mid + normal * (5.0 * CELL)).is_some_and(|at| inward[at]) {
        normal = -normal;
    }
    // Look from inside: part way from the opening's middle to the deepest
    // point of the shell behind it.
    let depth = shell.iter().map(|p| (*p - mid).dot(normal)).fold(f64::NEG_INFINITY, f64::max);
    let eye = mid + normal * (EYE_DEPTH * depth);
    let hollow = match raster.index(eye) {
        Some(at) if free[at] => raster.seen_from(eye, &free),
        _ => Vec::new(),
    };
    if hollow.len() < 50 {
        return None;
    }
    let mut cells: Vec<DVec2> = hollow.into_iter().map(|at| raster.centre(at)).collect();
    cells.extend([lip, heel]);
    let profile = simplify(hull(&cells), PROFILE_POINTS);
    let n = profile.len();
    let nearest = |q: DVec2| (0..n).min_by(|&a, &b| profile[a].distance(q).total_cmp(&profile[b].distance(q)));
    let (a, b) = (nearest(lip)?, nearest(heel)?);
    let rim = if (a + 1) % n == b { a } else { b };
    let ends = (rim, (rim + 1) % n);
    if !(ends == (a, b) || ends == (b, a)) {
        return None;
    }
    let inside = profile.iter().copied().sum::<DVec2>() / n as f64;
    let edge_half = 0.5 * jl.distance(jr);
    let half = inner_half_width(&tris, inside, x0).filter(|h| *h <= 1.2 * edge_half).unwrap_or(edge_half);
    let plates = belly_plates(&outer, (profile[rim], profile[(rim + 1) % n]), lip, loader);
    let q = DQuat::from_mat3(&frame).normalize();
    let quat = [q.w, q.x, q.y, q.z].map(|c| (c * 1e6).round() / 1e6);
    let plate_half = round4((half - PLATE_SIDE_GAP).max(0.1));
    Some(Measured {
        body: body.to_owned(),
        quat,
        cavity: Cavity {
            profile: profile.iter().map(|p| pair(*p)).collect(),
            half_width: round4(half),
            rim,
            heap_slope: loader.then_some(LOADER_HEAP_SLOPE),
        },
        shell: plates
            .into_iter()
            .map(|[a, b]| Plate { a: pair(a), b: pair(b), half_width: plate_half, thickness: PLATE_THICKNESS })
            .collect(),
        edge_clearance: EDGE_CLEARANCE,
        struck_m3: round4(area(&profile).abs() * 2.0 * half),
    })
}
