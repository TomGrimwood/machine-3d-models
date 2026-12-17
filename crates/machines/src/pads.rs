//! A belt drawn as its links: a mod with no `<crawler>` (GIANTS' straight
//! strip bent along a baked path, [`crate::motion_path`]) places every pad
//! round the loop itself and steps them along it with its own script (the
//! ZX300). The loop and the shoe are then the pads': nothing of the belt is
//! guessed from the wheels.

use glam::DVec3;
use i3d_to_mjcf::i3d::{NodeId, NodeKind};

use crate::belt;
use crate::dozer::ModTrack;
use crate::forge::Forge;
use crate::mesh::Mesh;

/// Fewest copies of one shape side by side that are a belt: a small
/// excavator's has 35 to 40 links, a row of bolts or rollers a dozen.
const FEWEST: usize = 30;
/// How far the gaps between neighbours may stray from their mean in a belt.
const UNEVEN: f64 = 0.35;

/// The groups whose children are the pads of one belt: copies of one shape,
/// evenly apart, the last beside the first.
pub(crate) fn belts(f: &Forge) -> Vec<NodeId> {
    let scene = &f.loaded.scene;
    (0..scene.nodes.len())
        .map(|i| NodeId(i as u32))
        .filter(|&group| {
            let pads = &scene.node(group).children;
            let Some(&first) = pads.first() else { return false };
            let shape = scene.node(first).shape;
            if pads.len() < FEWEST || shape.is_none() || !pads.iter().all(|&p| scene.node(p).kind == NodeKind::Shape && scene.node(p).shape == shape) {
                return false;
            }
            let gaps: Vec<f64> = (0..pads.len()).map(|i| f.pos(pads[i]).distance(f.pos(pads[(i + 1) % pads.len()]))).collect();
            let mean = gaps.iter().sum::<f64>() / gaps.len() as f64;
            gaps.iter().all(|g| (g - mean).abs() < UNEVEN * mean)
        })
        .collect()
}

/// A side's track from its pads: the shoe the one lying flattest on the
/// ground, the ring through every pad's middle, stood on the ground by its
/// grousers.
pub(crate) fn track(f: &Forge, left: bool) -> Option<ModTrack> {
    let scene = &f.loaded.scene;
    let group = belts(f).into_iter().find(|&g| (f.pos(g).y > 0.0) == left)?;
    let pads = &scene.node(group).children;
    let n = pads.len();
    let at = |i: usize| f.pos(pads[i % n]);
    // Along the belt at a pad, from its neighbours.
    let along = |i: usize| (at(i + 1) - at(i + n - 1)).normalize();
    let lowest = (0..n).map(|i| at(i).z).fold(f64::INFINITY, f64::min);
    let flat = (0..n).filter(|&i| at(i).z < lowest + 0.02).max_by(|&a, &b| along(a).x.abs().total_cmp(&along(b).x.abs()))?;
    let (points, faces) = f.mesh_shown_or_not(pads[flat]);
    let (lo, hi) = points.iter().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(lo, hi), p| (lo.min(*p), hi.max(*p)));
    if !lo.is_finite() || (hi - lo).min_element() < 1e-3 {
        return None;
    }
    // The pad's middle up and across its box, along the belt its own origin
    // (links overlap, so their boxes do not meet at the pins).
    let origin = at(flat);
    let middle = DVec3::new(origin.x, (lo.y + hi.y) / 2.0, (lo.z + hi.z) / 2.0);
    let lift = middle.z - origin.z;
    let ring: Vec<belt::Point> = (0..n).map(|i| (at(i).x, at(i).z)).collect();
    let length: f64 = (0..n).map(|i| at(i).distance(at(i + 1))).sum();
    let bottom = lowest + lift - (hi.z - lo.z) / 2.0;
    // Out by what its middle stands off its origin, and by how far its
    // grousers miss the ground. Up is in, on the bottom run.
    let (ring, pitch) = belt::round_path(&ring, bottom - lift, length / n as f64);
    let size = DVec3::new(pitch, hi.y - lo.y, hi.z - lo.z);
    let positions: Vec<[f32; 3]> = points.iter().map(|&p| ((p - middle) / size).as_vec3().to_array()).collect();
    let uvs = positions.iter().map(|&[x, y, z]| [0.5 * (x + 0.5) + 0.5 * (y + 0.5), 0.5 - z]).collect();
    Some(ModTrack { shoe: Mesh { positions, uvs, faces }, size: size.to_array(), ring, pitch })
}
