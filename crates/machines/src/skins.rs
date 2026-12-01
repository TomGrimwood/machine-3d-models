//! Hoses as one MuJoCo skin: FS's armature-skinned shapes, simplified, and the
//! two-point hoses FS draws at runtime, swept as light tubes.

use std::collections::{BTreeMap, HashMap};
use std::f64::consts::PI;
use std::fmt::Write as _;

use i3d_to_mjcf::i3d::{NodeId, Skin as FsSkin};
use glam::DVec3;
use meshopt::{SimplifyOptions, VertexDataAdapter};

use crate::el::El;
use crate::forge::{Forge, quat};

/// Sides of a swept hose: six read as round at hose sizes.
const SIDES: usize = 6;
/// Ring spacing before thinning, metres.
const SLICE: f64 = 0.02;
const MAX_RING_SPAN: f64 = 1.0;
const RING_SHAPE_TOL: f64 = 0.25;
const RING_WEIGHT_TOL: f64 = 0.02;
const SKIN_BEND: f64 = PI / 2.0;
const SKIN_SAG: f64 = 0.01;
/// Coincident vertices of an unwelded hose, metres.
const WELD: f64 = 1e-4;
/// How far simplifying a skinned shape may move its surface, metres.
const MAX_SKIN_ERROR: f32 = 0.004;
const SKIN_KEEP: f64 = 0.2;

type Blend = BTreeMap<String, f64>;

/// One hose, in world space.
pub struct Hose {
    vertices: Vec<DVec3>,
    faces: Vec<[u32; 3]>,
    weights: Vec<Blend>,
}

/// Take every shape that bends across bodies, and every two-point hose, out
/// of the rigid art. Run once all bodies' nodes are claimed.
pub fn discover(f: &mut Forge) -> Vec<Hose> {
    let mut out = Vec::new();
    let scene = &f.loaded.scene;
    for raw in 0..scene.nodes.len() {
        let id = NodeId(raw as u32);
        let node = scene.node(id);
        if node.skin_bind.is_empty() || f.claimed.contains(&id) || !f.visible[raw] || hidden(f, id) {
            continue;
        }
        let Some(shape) = node.shape.and_then(|s| f.loaded.shapes.by_id.get(&s)) else {
            continue;
        };
        let Some(FsSkin::Armature { bones, weights }) = &shape.skin else {
            continue;
        };
        if shape.no_bind_pose {
            continue;
        }
        let owners: Vec<Option<String>> = node
            .skin_bind
            .iter()
            .map(|b| scene.by_node_id.get(b).map(|n| f.owner_of(*n)))
            .collect();
        let blends: Vec<Blend> = bones
            .iter()
            .zip(weights)
            .map(|(index, weight)| {
                let mut blend = Blend::new();
                for (bone, w) in index.iter().zip(weight) {
                    if let (true, Some(Some(owner))) = (*w > 0.0, owners.get(usize::from(*bone))) {
                        *blend.entry(owner.clone()).or_insert(0.0) += f64::from(*w);
                    }
                }
                let total: f64 = blend.values().sum();
                if total > 0.0 {
                    blend.values_mut().for_each(|v| *v /= total);
                }
                blend
            })
            .collect();
        let distinct: std::collections::BTreeSet<&String> = blends.iter().flat_map(Blend::keys).collect();
        if distinct.len() < 2 {
            continue;
        }
        let place = f.world[raw];
        let vertices: Vec<DVec3> = shape
            .positions
            .iter()
            .map(|p| {
                let local = DVec3::new(f64::from(p[0]), f64::from(p[1]), f64::from(p[2]));
                place.transform_point3(i3d_to_mjcf::math::z_up(local))
            })
            .collect();
        let faces: Vec<[u32; 3]> = shape.indices.as_chunks::<3>().0.to_vec();
        out.push(simplified(&vertices, &faces, &blends));
        f.skinned.insert(id);
        f.claimed.insert(id);
    }
    out.extend(two_point_hoses(f));
    out
}

fn hidden(f: &Forge, mut id: NodeId) -> bool {
    let scene = &f.loaded.scene;
    loop {
        let node = scene.node(id);
        if f.machine.hidden.contains(&node.name) {
            return true;
        }
        match node.parent {
            Some(p) => id = p,
            None => return false,
        }
    }
}

/// Weld what an exporter left apart, then collapse what does not change the
/// surface: a corrugated sleeve is thousands of vertices of nothing.
fn simplified(vertices: &[DVec3], faces: &[[u32; 3]], weights: &[Blend]) -> Hose {
    let mut welded: HashMap<[i64; 3], u32> = HashMap::new();
    let mut remap = Vec::with_capacity(vertices.len());
    let mut kept = Vec::new();
    for (i, v) in vertices.iter().enumerate() {
        let key = [(v.x / WELD).round() as i64, (v.y / WELD).round() as i64, (v.z / WELD).round() as i64];
        let at = *welded.entry(key).or_insert_with(|| {
            kept.push(i);
            kept.len() as u32 - 1
        });
        remap.push(at);
    }
    let indices: Vec<u32> = faces
        .iter()
        .map(|f| f.map(|i| remap[i as usize]))
        .filter(|f| f[0] != f[1] && f[1] != f[2] && f[0] != f[2])
        .flatten()
        .collect();
    let bytes: Vec<u8> = kept
        .iter()
        .flat_map(|&i| vertices[i].as_vec3().to_array())
        .flat_map(f32::to_le_bytes)
        .collect();
    let reduced = VertexDataAdapter::new(&bytes, 12, 0).map_or_else(
        |_| indices.clone(),
        |adapter| {
            let target = ((indices.len() as f64 * SKIN_KEEP) as usize / 3) * 3;
            meshopt::simplify(&indices, &adapter, target, MAX_SKIN_ERROR, SimplifyOptions::ErrorAbsolute, None)
        },
    );
    let mut used: HashMap<u32, u32> = HashMap::new();
    let mut hose = Hose { vertices: Vec::new(), faces: Vec::new(), weights: Vec::new() };
    for tri in reduced.as_chunks::<3>().0 {
        hose.faces.push(tri.map(|old| {
            *used.entry(old).or_insert_with(|| {
                let source = kept[old as usize];
                hose.vertices.push(vertices[source]);
                hose.weights.push(weights[source].clone());
                hose.vertices.len() as u32 - 1
            })
        }));
    }
    hose
}

/// `<localHose>`s: a curve FS would draw, weighted from one end's body to the
/// other's. Those to an attached implement are left out.
fn two_point_hoses(f: &Forge) -> Vec<Hose> {
    let mut live: Vec<(f64, f64, NodeId, NodeId)> = Vec::new();
    for hose in &f.loaded.vehicle.hoses {
        if hose.tool_only {
            continue;
        }
        let (Ok(start), Ok(end)) = (f.node(&hose.node), f.node(&hose.target)) else {
            continue;
        };
        if !f.visible[start.index()] || !f.visible[end.index()] || hidden(f, start) || hidden(f, end) {
            continue;
        }
        live.push((hose.length, hose.diameter, start, end));
    }
    // A bank between the same two parents is re-paired so no two cross.
    let scene = &f.loaded.scene;
    let mut banks: BTreeMap<(Option<NodeId>, Option<NodeId>), Vec<usize>> = BTreeMap::new();
    for (i, h) in live.iter().enumerate() {
        banks.entry((scene.node(h.2).parent, scene.node(h.3).parent)).or_default().push(i);
    }
    for members in banks.values() {
        let starts: Vec<DVec3> = members.iter().map(|&i| f.pos(live[i].2)).collect();
        let ends: Vec<DVec3> = members.iter().map(|&i| f.pos(live[i].3)).collect();
        let order = pair_rows(&starts, &ends);
        let targets: Vec<NodeId> = order.iter().map(|&j| live[members[j]].3).collect();
        for (&i, target) in members.iter().zip(targets) {
            live[i].3 = target;
        }
    }
    live.into_iter()
        .map(|(length, diameter, start, end)| {
            let (a, b) = (f.frame(start), f.frame(end));
            let line = route(a.pos, a.rot * DVec3::X, b.pos, b.rot * DVec3::X, length);
            let (from, to) = (f.owner_of(start), f.owner_of(end));
            tube(&line, diameter / 2.0, &from, &to)
        })
        .collect()
}

fn pair_rows(starts: &[DVec3], ends: &[DVec3]) -> Vec<usize> {
    let n = starts.len();
    let widest = |points: &[DVec3]| {
        let mut best = (0.0, DVec3::ZERO);
        for (i, a) in points.iter().enumerate() {
            for b in &points[i + 1..] {
                let span = (*b - *a).length();
                if span > best.0 {
                    best = (span, *b - *a);
                }
            }
        }
        (best.0 > 1e-6).then(|| best.1.normalize())
    };
    let Some(axis) = widest(starts).or_else(|| widest(ends)) else {
        return (0..n).collect();
    };
    let sorted = |points: &[DVec3]| {
        let mut order: Vec<usize> = (0..n).collect();
        order.sort_by(|&i, &j| points[i].dot(axis).total_cmp(&points[j].dot(axis)));
        order
    };
    let mut out = vec![0; n];
    for (s, e) in sorted(starts).into_iter().zip(sorted(ends)) {
        out[s] = e;
    }
    out
}

/// A cubic from `a` along `da` to `b` along `db`, at even spacing.
fn route(a: DVec3, da: DVec3, b: DVec3, db: DVec3, length: f64) -> Vec<DVec3> {
    let reach = length.max((b - a).length()) / 3.0;
    let (p1, p2) = (a + da.normalize_or_zero() * reach, b - db.normalize_or_zero() * reach);
    let dense: Vec<DVec3> = (0..=64)
        .map(|i| {
            let t = f64::from(i) / 64.0;
            let u = 1.0 - t;
            a * (u * u * u) + p1 * (3.0 * u * u * t) + p2 * (3.0 * u * t * t) + b * (t * t * t)
        })
        .collect();
    let mut along = vec![0.0];
    for pair in dense.windows(2) {
        along.push(along[along.len() - 1] + (pair[1] - pair[0]).length());
    }
    let total = along[along.len() - 1];
    let count = ((total / SLICE).round() as usize + 1).max(2);
    let mut segment = 0;
    (0..count)
        .map(|k| {
            let s = total * k as f64 / (count - 1) as f64;
            while segment < dense.len() - 2 && along[segment + 1] < s {
                segment += 1;
            }
            let span = along[segment + 1] - along[segment];
            let t = if span <= 0.0 { 0.0 } else { (s - along[segment]) / span };
            dense[segment].lerp(dense[segment + 1], t)
        })
        .collect()
}

/// Sweep `line`, weight it from `from` to `to`, keep only the rings it needs.
fn tube(line: &[DVec3], radius: f64, from: &str, to: &str) -> Hose {
    let n = line.len();
    let tangents: Vec<DVec3> = (0..n)
        .map(|i| (line[(i + 1).min(n - 1)] - line[i.saturating_sub(1)]).normalize_or_zero())
        .collect();
    let seed = if tangents[0].x.abs() < 0.9 { DVec3::X } else { DVec3::Y };
    let mut normal = (seed - tangents[0] * seed.dot(tangents[0])).normalize_or_zero();
    let mut rings: Vec<[DVec3; SIDES]> = Vec::with_capacity(n);
    for (centre, t) in line.iter().zip(&tangents) {
        normal = (normal - *t * normal.dot(*t)).normalize_or_zero();
        let binormal = t.cross(normal);
        rings.push(std::array::from_fn(|j| {
            let angle = 2.0 * PI * j as f64 / SIDES as f64;
            *centre + (normal * angle.cos() + binormal * angle.sin()) * radius
        }));
    }
    let share: Vec<f64> = (0..n)
        .map(|i| {
            let t = i as f64 / (n - 1).max(1) as f64;
            t * t * (3.0 - 2.0 * t)
        })
        .collect();
    let blend = |s: f64| -> Blend {
        if from == to {
            Blend::from([(from.to_owned(), 1.0)])
        } else {
            Blend::from([(from.to_owned(), 1.0 - s), (to.to_owned(), s)])
        }
    };

    let mut along = vec![0.0];
    for pair in line.windows(2) {
        along.push(along[along.len() - 1] + (pair[1] - pair[0]).length());
    }
    let reachable = |first: usize, last: usize| {
        let span = along[last] - along[first];
        if span > MAX_RING_SPAN {
            return false;
        }
        let change = if from == to { 0.0 } else { (share[last] - share[first]).abs() };
        if change * SKIN_BEND * span / 4.0 > SKIN_SAG {
            return false;
        }
        (first + 1..last).all(|i| {
            let t = if span <= 0.0 { 0.0 } else { (along[i] - along[first]) / span };
            let shape = (0..SIDES)
                .all(|j| (rings[i][j] - rings[first][j].lerp(rings[last][j], t)).length() <= RING_SHAPE_TOL * radius);
            let weight = from == to
                || (share[i] - (share[first] + (share[last] - share[first]) * t)).abs() <= RING_WEIGHT_TOL;
            shape && weight
        })
    };
    let mut kept = vec![0];
    while kept[kept.len() - 1] < n - 1 {
        let first = kept[kept.len() - 1];
        let mut last = first + 1;
        while last + 1 < n && reachable(first, last + 1) {
            last += 1;
        }
        kept.push(last);
    }

    let mut hose = Hose { vertices: Vec::new(), faces: Vec::new(), weights: Vec::new() };
    for &i in &kept {
        hose.vertices.extend_from_slice(&rings[i]);
        hose.weights.extend((0..SIDES).map(|_| blend(share[i])));
    }
    let sides = SIDES as u32;
    for r in 0..kept.len() as u32 - 1 {
        for j in 0..sides {
            let (a, b) = (r * sides + j, r * sides + (j + 1) % sides);
            let (c, d) = (a + sides, b + sides);
            hose.faces.push([a, b, c]);
            hose.faces.push([b, d, c]);
        }
    }
    hose
}

/// All the hoses as one `<skin>`: the renderer pays per skin, every frame.
pub fn emit(f: &mut Forge, hoses: &[Hose]) {
    let (mut vertices, mut faces) = (String::new(), String::new());
    let mut bones: BTreeMap<String, Vec<(usize, f64)>> = BTreeMap::new();
    let mut base = 0;
    for hose in hoses {
        if hose.vertices.is_empty() || !hose.weights.iter().flat_map(Blend::keys).all(|b| f.body(b).is_some()) {
            continue;
        }
        for v in &hose.vertices {
            let _ = write!(vertices, "{:.5} {:.5} {:.5} ", v.x, v.y, v.z);
        }
        for face in &hose.faces {
            let _ = write!(faces, "{} {} {} ", face[0] as usize + base, face[1] as usize + base, face[2] as usize + base);
        }
        for (i, blend) in hose.weights.iter().enumerate() {
            for (body, &w) in blend {
                if w > 1e-4 {
                    bones.entry(body.clone()).or_default().push((i + base, w));
                }
            }
        }
        base += hose.vertices.len();
    }
    if base == 0 {
        return;
    }
    let mut skin = El::new("skin")
        .with("name", "skin_hoses")
        .with("rgba", "0.08 0.075 0.075 1")
        .with("group", "5")
        .with("vertex", vertices.trim_end())
        .with("face", faces.trim_end());
    for (body, weights) in bones {
        let Some(index) = f.body(&body) else { continue };
        let frame = f.bodies[index].world;
        let ids: Vec<String> = weights.iter().map(|(v, _)| v.to_string()).collect();
        let values: Vec<String> = weights.iter().map(|(_, w)| format!("{w:.4}")).collect();
        skin.children.push(
            El::new("bone")
                .with("body", body)
                .with("bindpos", format!("{:.6} {:.6} {:.6}", frame.pos.x, frame.pos.y, frame.pos.z))
                .with("bindquat", quat(frame.rot))
                .with("vertid", ids.join(" "))
                .with("vertweight", values.join(" ")),
        );
    }
    f.deformable.push(skin);
}
