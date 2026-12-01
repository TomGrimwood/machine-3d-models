//! A track belt's centre line, in a side's XZ plane: the polygon its shoes
//! sit on, counter-clockwise from the rear of the bottom run.

use std::f64::consts::PI;

/// A point in the track's plane.
pub type Point = (f64, f64);
/// A wheel the belt passes: centre, and the belt's radius about it.
pub type Wheel = (Point, f64);

fn line(a: Point, b: Point, pitch: f64, out: &mut Vec<Point>) {
    let n = (((b.0 - a.0).hypot(b.1 - a.1) / pitch).round() as usize).max(1);
    for k in 0..n {
        let t = k as f64 / n as f64;
        out.push((a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1)));
    }
}

fn arc(c: Point, r: f64, a0: f64, a1: f64, pitch: f64, out: &mut Vec<Point>) {
    let span = (a1 - a0).rem_euclid(2.0 * PI);
    if span < 1e-6 {
        return;
    }
    let n = ((r * span / pitch).round() as usize).max(1);
    for k in 0..n {
        let a = a0 + span * k as f64 / n as f64;
        out.push((c.0 + r * a.cos(), c.1 + r * a.sin()));
    }
}

fn angle(c: Point, p: Point) -> f64 {
    (p.1 - c.1).atan2(p.0 - c.0)
}

/// The upper external tangent from one circle to another.
fn upper_tangent((c1, r1): Wheel, (c2, r2): Wheel) -> (Point, Point) {
    let d = (c2.0 - c1.0).hypot(c2.1 - c1.1);
    let (vx, vz) = ((c2.0 - c1.0) / d, (c2.1 - c1.1) / d);
    let c = (r1 - r2) / d;
    let h = (1.0 - c * c).sqrt();
    let plus = (vx * c - h * vz, vz * c + h * vx);
    let minus = (vx * c + h * vz, vz * c - h * vx);
    let n = if plus.1 >= minus.1 { plus } else { minus };
    ((c1.0 + r1 * n.0, c1.1 + r1 * n.1), (c2.0 + r2 * n.0, c2.1 + r2 * n.1))
}

/// Round a rear `sprocket` and front `idler`, over `carriers` on the return
/// run.
#[must_use]
pub fn over_carriers(sprocket: Wheel, idler: Wheel, mut carriers: Vec<Wheel>, pitch: f64) -> Vec<Point> {
    let ((sc, rs), (ic, ri)) = (sprocket, idler);
    let tangent = !carriers.is_empty();
    carriers.sort_by(|a, b| b.0.0.total_cmp(&a.0.0));
    let mut wheels = vec![idler];
    wheels.extend(carriers);
    wheels.push(sprocket);
    let (s_bot, i_bot) = ((sc.0, sc.1 - rs), (ic.0, ic.1 - ri));
    let mut out = Vec::new();
    line(s_bot, i_bot, pitch, &mut out);
    let mut enter = i_bot;
    for pair in wheels.windows(2) {
        let (a, b) = (pair[0], pair[1]);
        let (leave, next) = if tangent {
            upper_tangent(a, b)
        } else {
            ((a.0.0, a.0.1 + a.1), (b.0.0, b.0.1 + b.1))
        };
        arc(a.0, a.1, angle(a.0, enter), angle(a.0, leave), pitch, &mut out);
        line(leave, next, pitch, &mut out);
        enter = next;
    }
    arc(sc, rs, angle(sc, enter), angle(sc, s_bot), pitch, &mut out);
    out
}

/// Round the outline of a front-to-rear row of wheels, one of them standing
/// proud of the rest: their convex hull cut into equal links. Returns the
/// polygon and the pitch that fits it.
#[must_use]
pub fn outline(wheels: &[Wheel], pitch: f64) -> (Vec<Point>, f64) {
    const SAMPLES: usize = 360;
    let mut rim = Vec::with_capacity(wheels.len() * SAMPLES);
    for &(c, r) in wheels {
        for k in 0..SAMPLES {
            let a = 2.0 * PI * k as f64 / SAMPLES as f64;
            rim.push((c.0 + r * a.cos(), c.1 + r * a.sin()));
        }
    }
    cut(hull(rim), pitch)
}

/// Round a loop as given, its points in order either way: drawn out by
/// `out` along its outward normal (in, where negative), then cut into equal
/// links. Returns the links' ends, counter-clockwise from the rear of the
/// bottom run, and the pitch that fits.
#[must_use]
pub fn round_path(points: &[Point], out: f64, pitch: f64) -> (Vec<Point>, f64) {
    let n = points.len();
    let area: f64 = (0..n).map(|i| points[i].0 * points[(i + 1) % n].1 - points[(i + 1) % n].0 * points[i].1).sum();
    let ring: Vec<Point> = if area < 0.0 { points.iter().rev().copied().collect() } else { points.to_vec() };
    let unit = |v: Point| {
        let l = v.0.hypot(v.1).max(1e-12);
        (v.0 / l, v.1 / l)
    };
    let moved = (0..n)
        .map(|i| {
            let (a, b, c) = (ring[(i + n - 1) % n], ring[i], ring[(i + 1) % n]);
            let (e0, e1) = (unit((b.0 - a.0, b.1 - a.1)), unit((c.0 - b.0, c.1 - b.1)));
            // Counter-clockwise: outward is to an edge's right.
            let m = unit((e0.1 + e1.1, -e0.0 - e1.0));
            (b.0 + out * m.0, b.1 + out * m.1)
        })
        .collect();
    cut(moved, pitch)
}

/// A counter-clockwise ring cut into equal links from the rear of its bottom
/// run: the links' ends and the pitch that fits the ring.
fn cut(mut ring: Vec<Point>, pitch: f64) -> (Vec<Point>, f64) {
    let lowest = ring.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    let start = (0..ring.len())
        .min_by(|&i, &j| {
            let key = |k: usize| (ring[k].1 > lowest + 1e-4, ring[k].0);
            let (a, b) = (key(i), key(j));
            a.0.cmp(&b.0).then(a.1.total_cmp(&b.1))
        })
        .unwrap_or(0);
    ring.rotate_left(start);
    let n = ring.len();
    let edges: Vec<f64> = (0..n)
        .map(|i| {
            let (a, b) = (ring[i], ring[(i + 1) % n]);
            (b.0 - a.0).hypot(b.1 - a.1)
        })
        .collect();
    let total: f64 = edges.iter().sum();
    let count = ((total / pitch).round() as usize).max(3);
    let step = total / count as f64;
    let (mut edge, mut along) = (0, 0.0);
    let mut out = Vec::with_capacity(count);
    for k in 0..count {
        let target = k as f64 * step;
        while edge + 1 < n && along + edges[edge] < target {
            along += edges[edge];
            edge += 1;
        }
        let t = if edges[edge] > 0.0 { (target - along) / edges[edge] } else { 0.0 };
        let (a, b) = (ring[edge], ring[(edge + 1) % n]);
        out.push((a.0 + t * (b.0 - a.0), a.1 + t * (b.1 - a.1)));
    }
    (out, step)
}

/// Convex hull, counter-clockwise.
fn hull(mut points: Vec<Point>) -> Vec<Point> {
    points.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    points.dedup();
    let turn = |o: Point, a: Point, b: Point| (a.0 - o.0) * (b.1 - o.1) - (a.1 - o.1) * (b.0 - o.0);
    let chain = |points: &mut dyn Iterator<Item = Point>| {
        let mut out: Vec<Point> = Vec::new();
        for p in points {
            while out.len() >= 2 && turn(out[out.len() - 2], out[out.len() - 1], p) <= 0.0 {
                out.pop();
            }
            out.push(p);
        }
        out.pop();
        out
    };
    let mut lower = chain(&mut points.iter().copied());
    lower.extend(chain(&mut points.iter().rev().copied()));
    lower
}

/// `(x, z, heading)` of each link of a polygon.
#[must_use]
pub fn links(v: &[Point]) -> Vec<(f64, f64, f64)> {
    (0..v.len())
        .map(|i| {
            let (a, b) = (v[i], v[(i + 1) % v.len()]);
            ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0, (b.1 - a.1).atan2(b.0 - a.0))
        })
        .collect()
}
