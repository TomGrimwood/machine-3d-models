//! Parts every machine of a kind shares, made once.

use std::collections::HashMap;
use std::path::Path;

use anyhow::{Context, Result};
use i3d_to_mjcf::art;
use i3d_to_mjcf::i3d::{Scene, Shapes};
use i3d_to_mjcf::math::affine_z_up;
use glam::DVec3;

use crate::mesh::Mesh;

/// The mod whose belt the shoe is cut from.
const TRACK_ART: &str = "komatsu_d71/tracks/tracks.i3d";

/// One link of a straight belt strip in a unit box: X along the track, Y
/// across it, Z through it. Cut where no part sits, each part (a plate, a
/// rail, a bolt) going whole to the link its middle lies in; laid end to
/// end, the links make the strip again.
fn cut_link(points: &[DVec3], faces: &[[u32; 3]]) -> Option<Mesh> {
    cut_link_at(points, faces, pitch_of(points)?)
}

/// How far apart a straight belt strip's links repeat, m: FS draws a track
/// as a straight strip of its links along X and bends it round the wheels
/// as it runs, so the strip is the chain as its maker built it. The lag at
/// which the strip's vertices best fall on themselves, taken over ten
/// repeats for a part in a thousand. `None` where there is no strip to
/// measure.
#[must_use]
pub fn pitch_of(points: &[DVec3]) -> Option<f64> {
    const BIN: f64 = 0.002;
    let lo = points.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
    let hi = points.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
    if !(hi - lo > 3.0) {
        return None;
    }
    let n = ((hi - lo) / BIN) as usize + 1;
    let mut density = vec![0.0_f64; n];
    for p in points {
        density[(((p.x - lo) / BIN) as usize).min(n - 1)] += 1.0;
    }
    let mean = density.iter().sum::<f64>() / n as f64;
    for d in &mut density {
        *d -= mean;
    }
    let score = |lag: usize| (0..n - lag).map(|i| density[i] * density[i + lag]).sum::<f64>() / (n - lag) as f64;
    let lags: Vec<usize> = ((0.08 / BIN) as usize..=(0.5 / BIN) as usize).collect();
    let best = lags.iter().map(|&l| score(l)).fold(f64::NEG_INFINITY, f64::max);
    // The strongest repeat may be two or three links (a chain drawn with
    // alternating links): a link is the shortest lag that repeats well and
    // divides it.
    let strongest = *lags.iter().max_by(|&&a, &&b| score(a).total_cmp(&score(b)))?;
    let peak = |l: usize| l > lags[0] && l + 1 < n && score(l) > score(l - 1) && score(l) >= score(l + 1);
    let links = lags
        .iter()
        .filter(|&&l| peak(l) && score(l) >= 0.6 * best)
        .find_map(|&l| {
            let k = (strongest as f64 / l as f64).round();
            ((strongest as f64 / l as f64 - k).abs() < 0.025 * k).then_some(k)
        })
        .unwrap_or(1.0);
    let ten = (10 * strongest - 8..=10 * strongest + 8).filter(|&l| l < n).max_by(|&a, &b| score(a).total_cmp(&score(b)))?;
    Some(ten as f64 * BIN / 10.0 / links)
}

/// A mod's own shoe: one link of its belt strip in a unit box, with the
/// link's length, width and height, m.
#[must_use]
pub fn own_shoe(points: &[DVec3], faces: &[[u32; 3]]) -> Option<(Mesh, [f64; 3])> {
    let pitch = pitch_of(points)?;
    let span = |axis: fn(&DVec3) -> f64| {
        let (lo, hi) = points.iter().map(axis).fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| (lo.min(v), hi.max(v)));
        hi - lo
    };
    let shoe = cut_link_at(points, faces, pitch).filter(|m| !m.faces.is_empty())?;
    Some((shoe, [pitch, span(|p| p.y), span(|p| p.z)]))
}

fn cut_link_at(points: &[DVec3], faces: &[[u32; 3]], pitch: f64) -> Option<Mesh> {
    let lo = points.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
    let hi = points.iter().map(|p| p.x).fold(f64::NEG_INFINITY, f64::max);
    let centres = part_centres(points, faces, pitch);
    // The cut falls in the widest gap between the parts' centres along the
    // pitch, so no part sits on it.
    let mut along: Vec<f64> = centres.iter().map(|x| (x - lo).rem_euclid(pitch)).collect();
    along.sort_by(f64::total_cmp);
    let first = *along.first()?;
    let quiet = along
        .windows(2)
        .map(|w| (w[1] - w[0], (w[0] + w[1]) / 2.0))
        .chain(std::iter::once((first + pitch - along[along.len() - 1], (along[along.len() - 1] + first + pitch) / 2.0)))
        .max_by(|a, b| a.0.total_cmp(&b.0))?
        .1;
    let start = lo + quiet + pitch * ((hi - lo) / pitch / 2.0).round();
    let keep: Vec<[u32; 3]> = faces
        .iter()
        .zip(&centres)
        .filter(|&(_, x)| (start..start + pitch).contains(x))
        .map(|(f, _)| *f)
        .collect();
    let mut used: Vec<u32> = keep.iter().flatten().copied().collect();
    used.sort_unstable();
    used.dedup();
    let (mut a, mut b) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
    for &i in &used {
        a = a.min(points[i as usize]);
        b = b.max(points[i as usize]);
    }
    let middle = DVec3::new(start + pitch / 2.0, (a.y + b.y) / 2.0, (a.z + b.z) / 2.0);
    let size = DVec3::new(pitch, b.y - a.y, b.z - a.z);
    let positions: Vec<[f32; 3]> = used
        .iter()
        .map(|&i| ((points[i as usize] - middle) / size).as_vec3().to_array())
        .collect();
    // A texture up the link: across it along and over the shoe, up it from
    // the rail to the grouser's tip.
    let uvs = positions.iter().map(|&[x, y, z]| [0.5 * (x + 0.5) + 0.5 * (y + 0.5), 0.5 - z]).collect();
    let index = |v: u32| used.binary_search(&v).map(|n| n as u32).unwrap_or(0);
    let faces = keep.iter().map(|f| f.map(index)).collect();
    Some(Mesh { positions, uvs, faces })
}

/// Where along X each face's part lies: the middle of the piece of joined
/// triangles it belongs to (a plate, a rail, a bolt), so a part goes whole
/// to one link. A face cut by its own centre could part a plate's two
/// triangles across a link's ends, and where the strip's links are not all
/// triangulated alike (the D71's alternate) the halves that meet are not a
/// pair: a triangle of every plate is missing and its back shows through.
/// A piece over two links long (a belt drawn as one sheet) is cut face by
/// face.
fn part_centres(points: &[DVec3], faces: &[[u32; 3]], pitch: f64) -> Vec<f64> {
    let mut welded: HashMap<[i64; 3], usize> = HashMap::new();
    let vertex: Vec<usize> = points
        .iter()
        .map(|p| {
            let key = [p.x, p.y, p.z].map(|c| (c * 1e5).round() as i64);
            let next = welded.len();
            *welded.entry(key).or_insert(next)
        })
        .collect();
    let mut parent: Vec<usize> = (0..welded.len()).collect();
    fn root(parent: &mut [usize], mut v: usize) -> usize {
        while parent[v] != v {
            parent[v] = parent[parent[v]];
            v = parent[v];
        }
        v
    }
    for f in faces {
        let a = root(&mut parent, vertex[f[0] as usize]);
        for &i in &f[1..] {
            let b = root(&mut parent, vertex[i as usize]);
            parent[b] = a;
        }
    }
    let piece: Vec<usize> = faces.iter().map(|f| root(&mut parent, vertex[f[0] as usize])).collect();
    let mut span: HashMap<usize, (f64, f64)> = HashMap::new();
    for (f, &p) in faces.iter().zip(&piece) {
        let s = span.entry(p).or_insert((f64::INFINITY, f64::NEG_INFINITY));
        for &i in f {
            s.0 = s.0.min(points[i as usize].x);
            s.1 = s.1.max(points[i as usize].x);
        }
    }
    faces
        .iter()
        .zip(&piece)
        .map(|(f, p)| match span[p] {
            (a, b) if b - a <= 2.0 * pitch => (a + b) / 2.0,
            _ => f.iter().map(|&i| points[i as usize].x).sum::<f64>() / 3.0,
        })
        .collect()
}

/// A plain shoe in a unit box, for a build without the mod the shoe is cut
/// from: a plate with one grouser, a chain rail each side of its middle.
fn made_shoe() -> Mesh {
    let mut shoe = Mesh::default();
    for (lo, hi) in [
        ([-0.48, -0.5, -0.3], [0.48, 0.5, -0.16]),
        ([-0.42, -0.5, -0.5], [-0.3, 0.5, -0.3]),
        ([-0.6, 0.05, -0.16], [0.45, 0.1, 0.42]),
        ([-0.6, -0.1, -0.16], [0.45, -0.05, 0.42]),
    ] {
        for axis in 0..3 {
            let (u, v) = ((axis + 1) % 3, (axis + 2) % 3);
            for (side, at) in [(false, lo[axis]), (true, hi[axis])] {
                let corner = |a: f32, b: f32| {
                    let mut p = [0.0; 3];
                    (p[axis], p[u], p[v]) = (at, a, b);
                    p
                };
                let quad = [corner(lo[u], lo[v]), corner(hi[u], lo[v]), corner(hi[u], hi[v]), corner(lo[u], hi[v])];
                let uvs = quad.map(|[x, y, z]: [f32; 3]| [0.5 * (x + 0.5) + 0.5 * (y + 0.5), 0.5 - z]);
                let faces = if side { [[0, 1, 2], [0, 2, 3]] } else { [[0, 2, 1], [0, 3, 2]] };
                shoe.extend(&quad, &uvs, &faces);
            }
        }
    }
    shoe
}

/// Write `track/shoe.msh`, the one shoe every tracked machine wears whose
/// mod has none to cut: the D71's, or a plain one where that mod is not here.
///
/// # Errors
/// The mod's belt cannot be read, or the mesh cannot be written.
pub fn track_shoe(mods: &Path, out: &Path) -> Result<()> {
    let belt = mods.join(TRACK_ART);
    let shoe = if belt.exists() { cut_shoe(&belt)? } else { made_shoe() };
    for tree in ["downscaled", "full_detail"] {
        shoe.save(&out.join(tree).join("track/shoe.msh"))?;
    }
    Ok(())
}

/// The shoe cut from a mod's belt.
fn cut_shoe(belt: &Path) -> Result<Mesh> {
    let scene = Scene::load(belt)?;
    let file = scene.shapes_file.as_deref().context("the belt has no shapes")?;
    let shapes = Shapes::load(file)?;
    let world: Vec<_> = scene.worlds().into_iter().map(affine_z_up).collect();
    let (mut points, mut faces) = (Vec::new(), Vec::new());
    for piece in art::gather(&scene, &shapes, &world).iter().filter(|p| !p.collision) {
        let base = points.len() as u32;
        points.extend_from_slice(&piece.positions);
        faces.extend(piece.faces.iter().map(|f| f.map(|i| i + base)));
    }
    let shoe = cut_link(&points, &faces).context("the belt has no link to cut")?;
    anyhow::ensure!(!shoe.faces.is_empty(), "the belt's link is empty");
    Ok(shoe)
}
