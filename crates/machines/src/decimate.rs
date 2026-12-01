//! The meshes a machine is drawn with (`full_detail/`), cut as far as each
//! mesh's own stop rules allow. `downscaled/`, which the physics compiles and
//! the soil measures, is not touched.
//!
//! Per mesh, in the size it is drawn (the largest scale any model gives it):
//! 1. corners welded where they share a position (and a UV, where a texture
//!    reads it), with a smooth normal each;
//! 2. meshopt's collapse to the lowest count allowed, under an absolute error
//!    bound: the area median of the loose pieces' own tolerances (the larger of
//!    [`Rules::surf_abs`] and [`Rules::surf_rel`] of the piece's size);
//! 3. where a stop rule fails there, the count bisected (log scale) between it
//!    and the whole mesh: the lowest count where every rule holds is kept.
//!
//! The stop rules, the cut against the source:
//! - surface: the sampled two-way distance within each piece's tolerance;
//! - area: each loose piece of any size keeps its area (lettering would fill
//!   its gaps or lose its strokes, which a distance cannot see);
//! - outline: seven silhouettes lose and gain little (thin parts), glass less;
//! - decal: a flat one-way sheet (lettering, a stripe) stays within half a
//!   millimetre of its own plane, or it sinks into the paint under it;
//! - pins: the surface round a joint's anchor or a ram's eye stays put;
//! - shading: few faces turned from the source's, fewer flipped;
//! - holes: no new boundary loops;
//! - screen: a piece with many holes (a grille, a mesh guard, a perforated
//!   lamp) keeps 95 % of the area its holes span: closed, it is a plate the
//!   surface rule cannot tell from the wires.
//!
//! A working tool (a blade, a bucket, its teeth) keeps half the tolerance and
//! a floor of its triangles; a mesh drawn many times (a track shoe) has a
//! budget of its own; a very small mesh is left whole. Each mesh is written
//! with smooth normals split at creases, which the drawing reads as they are;
//! a mesh left whole is not written again.
//!
//! A mesh with normals has been cut: the build writes every mesh without,
//! so a partial build cuts only what it wrote (and tries again those left
//! whole, which are written as they were). [`UNCUT_VAR`] keeps the whole
//! meshes, for comparing.

use std::collections::{BTreeMap, HashMap};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use glam::DVec3;
use meshopt::{SimplifyOptions, VertexDataAdapter};
use rayon::prelude::*;

use crate::doctor::model::{JointKind, Model};
use crate::mesh::Mesh;

/// Set (to anything) to keep `full_detail/` whole.
pub const UNCUT_VAR: &str = "MACHINES_UNCUT";
/// The per-mesh record of a cut, under `full_detail/`.
pub const RECORD: &str = "cut.tsv";

/// How far every tolerance is opened from the tightest cut that shows
/// nothing: the level the fleet was looked at and accepted at.
const LEVEL: f64 = 8.0;
/// A mesh drawn this many times in one model is a belt's shoe.
const BELT_COPIES: usize = 20;
/// A shoe's own level: a hundred of them are drawn side by side.
const BELT_LEVEL: f64 = 50.0;
/// A shoe's pieces under this may go whole (its bolt heads), metres.
const BELT_DROP: f64 = 0.05;
/// A shoe's larger pieces keep this share of their area.
const BELT_AREA: f64 = 0.30;
/// A working tool keeps this share of its triangles, and never fewer than
/// [`TOOL_MIN`] where it had more.
const TOOL_KEEP: f64 = 0.4;
const TOOL_MIN: usize = 1500;
/// A model under `fs/` is a tool, a working one unless its name says it
/// only carries one.
const NOT_WORKING_TOOLS: [&str; 3] = ["adapter", "rototilt", "tiltrotator"];
/// A body named with any of these, and what hangs from it, is a working tool.
const TOOL_BODY: [&str; 7] = ["blade", "bucket", "ripper", "shovel", "tooth", "teeth", "edge"];
/// A piece with this many holes or more, spanning [`SCREEN_OPEN`] of its own
/// area, is a screen: the area its holes span shrinks by no more than
/// [`SCREEN_SHUT`]. (A body's few cut-outs, often hidden behind other parts,
/// are not one.)
const SCREEN_LOOPS: usize = 8;
const SCREEN_OPEN: f64 = 0.1;
const SCREEN_SHUT: f64 = 0.05;
/// Faces meeting at more than this are drawn with a hard edge, degrees.
const CREASE_DEG: f64 = 35.0;
/// Bisection steps between the first candidate and the whole mesh.
const BISECT: usize = 6;
/// Positions this close are one, metres.
const WELD: f64 = 1e-6;

/// Every number the stop rules use.
#[derive(Clone, Copy, Debug)]
struct Rules {
    surf_abs: f64,
    surf_rel: f64,
    outline: f64,
    normal_deg: f64,
    normal_share: f64,
    flip_deg: f64,
    flip_share: f64,
    small: usize,
    pin_near: f64,
    area: f64,
    area_piece: f64,
    decal_tol: f64,
    decal_flat: f64,
    decal_size: f64,
    /// A belt's shoe: pieces under [`BELT_DROP`] carry no tolerance.
    belt: bool,
}

/// The tightest level's figures (`level` 1).
const BASE_SURF_ABS: f64 = 0.003;
const BASE_SURF_REL: f64 = 0.005;
const BASE_OUTLINE: f64 = 0.01;

impl Rules {
    /// Every tolerance opened `k` times; what the eye catches first (a flipped
    /// face, a decal's plane, glass, holes, pins) does not open.
    fn at(k: f64, belt: bool) -> Self {
        Self {
            surf_abs: BASE_SURF_ABS * k,
            surf_rel: BASE_SURF_REL * k,
            outline: BASE_OUTLINE * k,
            normal_deg: (25.0 * k).min(80.0),
            normal_share: 0.01 * k,
            flip_deg: 150.0,
            flip_share: 0.002,
            small: (200.0 / k).round() as usize,
            pin_near: 0.15,
            area: if belt { BELT_AREA } else { 0.03 * k },
            area_piece: 0.005,
            // Looser and lettering sinks: it only ever tightens.
            decal_tol: 0.0005,
            decal_flat: 0.9,
            decal_size: 0.6,
            belt,
        }
    }
}

/// What the models say of one mesh file, over every place it is drawn.
#[derive(Clone, Debug, Default)]
struct Use {
    /// The largest scale it is drawn at, per axis.
    scale: DVec3,
    tool: bool,
    glass: bool,
    textured: bool,
    /// The most copies of it one model draws.
    copies: usize,
    /// Every joint anchor and ram eye of its models, in its own frame.
    pins: Vec<DVec3>,
}

/// One mesh's cut, as recorded.
#[derive(Clone, Debug)]
pub struct Record {
    pub file: PathBuf,
    pub before: usize,
    pub after: usize,
    /// The rules failing just under the count kept, or why it stopped.
    pub stop: String,
    pub seconds: f64,
}

/// Cut every whole drawn mesh of the models at `models` (MJCF paths), with
/// what all of them say of each mesh. Writes [`RECORD`] beside them.
///
/// # Errors
/// A model or a mesh cannot be read, or a mesh cannot be written.
pub fn drawn_meshes(out: &Path, models: &[PathBuf]) -> Result<Vec<Record>> {
    let uses = inventory(out, models)?;
    let mut todo: Vec<(PathBuf, Use, usize)> = Vec::new();
    for (file, u) in uses {
        let Ok(bytes) = std::fs::metadata(&file).map(|m| m.len()) else { continue };
        if normals_in(&file)? == 0 {
            todo.push((file, u, usize::try_from(bytes).unwrap_or(usize::MAX)));
        }
    }
    // The largest first, so the last to finish is a small one.
    todo.sort_by_key(|t| std::cmp::Reverse(t.2));
    let mut records: Vec<Record> = todo
        .par_iter()
        .map(|(file, u, _)| -> Result<Record> {
            let began = std::time::Instant::now();
            let (mesh, _) = Mesh::load(file)?;
            let (cut, normals, stop) = cut(&mesh, u);
            // One left whole stays as written, its normals `MuJoCo`'s own as
            // they were: written, they would shade it otherwise.
            if cut.faces.len() < mesh.faces.len() {
                cut.save_with_normals(file, &normals)?;
            }
            Ok(Record {
                file: file.strip_prefix(lexical(&out.join("full_detail"))).unwrap_or(file).to_path_buf(),
                before: mesh.faces.len(),
                after: cut.faces.len(),
                stop,
                seconds: began.elapsed().as_secs_f64(),
            })
        })
        .collect::<Result<_>>()?;
    records.sort_by(|a, b| a.file.cmp(&b.file));
    let path = out.join("full_detail").join(RECORD);
    // Kept across partial builds: this build's rows over the last one's.
    let mut rows: BTreeMap<String, String> = std::fs::read_to_string(&path)
        .unwrap_or_default()
        .lines()
        .skip(1)
        .filter_map(|l| Some((l.split('\t').next()?.to_owned(), l.to_owned())))
        .collect();
    for r in &records {
        let file = r.file.display().to_string();
        rows.insert(file.clone(), format!("{file}\t{}\t{}\t{}\t{:.2}", r.before, r.after, r.stop, r.seconds));
    }
    let mut text = String::from("file\tbefore\tafter\tstop\tseconds\n");
    for row in rows.values() {
        let _ = writeln!(text, "{row}");
    }
    std::fs::write(&path, text).with_context(|| format!("write {}", path.display()))?;
    Ok(records)
}

/// Every model in `out`: each of `machines` (`<name>.xml`) and every file
/// the catalogue names (the tools), those that are there.
///
/// # Errors
/// The catalogue cannot be read.
pub fn models_in(out: &Path, machines: &[String]) -> Result<Vec<PathBuf>> {
    let catalog = out.join("fs/catalog.toml");
    let text = std::fs::read_to_string(&catalog).with_context(|| format!("read {}", catalog.display()))?;
    let named = text.lines().filter_map(|l| l.trim().strip_prefix("file = \"").and_then(|f| f.strip_suffix('"')));
    let mut files: Vec<PathBuf> = machines.iter().map(|m| out.join(format!("{m}.xml"))).chain(named.map(|f| out.join(f))).collect();
    files.sort();
    files.dedup();
    files.retain(|f| f.exists());
    Ok(files)
}

/// `path` with its `..` taken out, without asking the file system.
fn lexical(path: &Path) -> PathBuf {
    let mut out = PathBuf::new();
    for c in path.components() {
        if c == std::path::Component::ParentDir {
            out.pop();
        } else {
            out.push(c);
        }
    }
    out
}

/// How many normals a `.msh` carries (its second count).
fn normals_in(path: &Path) -> Result<usize> {
    use std::io::Read;
    let mut head = [0_u8; 8];
    std::fs::File::open(path)
        .and_then(|mut f| f.read_exact(&mut head))
        .with_context(|| format!("read {}", path.display()))?;
    Ok(usize::try_from(i32::from_le_bytes([head[4], head[5], head[6], head[7]])).unwrap_or(0))
}

/// Every drawn mesh file of `models` (its `full_detail` twin) and what they
/// say of it.
fn inventory(out: &Path, models: &[PathBuf]) -> Result<BTreeMap<PathBuf, Use>> {
    let mut files: BTreeMap<PathBuf, Use> = BTreeMap::new();
    for path in models {
        let model = Model::load(path)?;
        let text = std::fs::read_to_string(path).with_context(|| format!("read {}", path.display()))?;
        let doc = roxmltree::Document::parse(&text).with_context(|| format!("parse {}", path.display()))?;
        let textures: Vec<&str> =
            doc.descendants().filter(|n| n.has_tag_name("texture") && n.attribute("file").is_some()).filter_map(|n| n.attribute("name")).collect();
        let materials: HashMap<&str, (f64, bool)> = doc
            .descendants()
            .filter(|n| n.has_tag_name("material"))
            .filter_map(|n| {
                let alpha = n.attribute("rgba").and_then(|c| c.split_whitespace().nth(3)?.parse().ok()).unwrap_or(1.0);
                Some((n.attribute("name")?, (alpha, n.attribute("texture").is_some_and(|t| textures.contains(&t)))))
            })
            .collect();
        let rel = path.strip_prefix(out).unwrap_or(path).to_string_lossy().to_lowercase();
        let tool_model = rel.starts_with("fs/") && !NOT_WORKING_TOOLS.iter().any(|k| rel.contains(k));
        // Bodies come parents first.
        let mut tool = Vec::with_capacity(model.bodies.len());
        for b in &model.bodies {
            let name = b.name.to_lowercase();
            let up = b.parent.and_then(|p| tool.get(p).copied()).unwrap_or(false);
            tool.push(tool_model || up || TOOL_BODY.iter().any(|k| name.contains(k)));
        }
        let mut pins: Vec<DVec3> = model.joints.iter().filter(|j| j.kind != JointKind::Free).map(|j| j.anchor).collect();
        for e in model.equalities.iter().filter(|e| e.tag == "connect") {
            if let (Some(a), Some(anchor)) = (e.a.as_deref().and_then(|a| model.body(a)), e.anchor) {
                pins.push(model.bodies[a].world.point(anchor));
            }
        }
        let drawn: Vec<_> = model
            .geoms
            .iter()
            .filter(|g| g.group <= 2)
            .filter_map(|g| Some((g, model.meshes.get(g.mesh.as_ref()?)?)))
            .collect();
        for &(g, mesh) in &drawn {
            // One file is one key whichever model names it.
            let full: PathBuf =
                lexical(&mesh.file).iter().map(|c| if c == "downscaled" { std::ffi::OsStr::new("full_detail") } else { c }).collect();
            let copies = drawn.iter().filter(|(_, m)| m.file == mesh.file).count();
            let (alpha, textured) = g.material.as_deref().and_then(|m| materials.get(m)).copied().unwrap_or((1.0, false));
            let e = files.entry(full).or_default();
            e.scale = e.scale.max(mesh.scale);
            e.tool |= tool[g.body];
            e.glass |= g.material.as_deref().is_some_and(|m| m.to_lowercase().contains("glass")) || alpha < 0.6;
            e.textured |= textured;
            e.copies = e.copies.max(copies);
            let into = g.world.rot.inverse();
            e.pins.extend(pins.iter().map(|&p| into * (p - g.world.pos) / mesh.scale));
        }
    }
    Ok(files)
}

/// One mesh cut by its rules: the cut, its normals, and what stopped it.
fn cut(mesh: &Mesh, u: &Use) -> (Mesh, Vec<[f32; 3]>, String) {
    let belt = u.copies >= BELT_COPIES;
    let rules = Rules::at(if belt { BELT_LEVEL } else { LEVEL }, belt);
    let n = mesh.faces.len();
    let scale = if u.scale == DVec3::ZERO { DVec3::ONE } else { u.scale };
    let scaled: Vec<DVec3> = mesh.positions.iter().map(|p| DVec3::from_array(p.map(f64::from)) * scale).collect();
    // UVs split corners only where a texture reads them; elsewhere they ride
    // along on the welded vertex.
    let has_uv = !mesh.uvs.is_empty() && mesh.uvs.len() == mesh.positions.len();
    let uv = (has_uv && u.textured).then_some(mesh.uvs.as_slice());
    let all: Vec<u32> = (0..mesh.positions.len() as u32).collect();
    if n < rules.small {
        let (m, normals) = written(mesh, &scaled, uv, &all, &mesh.faces);
        return (m, normals, "small".into());
    }
    let weld = crease_split(&scaled, uv, &mesh.faces, -1.0);
    let positions: Vec<DVec3> = weld.src.iter().map(|&i| scaled[i as usize]).collect();
    let mut attributes: Vec<f32> = Vec::new();
    for (k, n) in weld.normals.iter().enumerate() {
        attributes.extend(n.to_array().map(|c| c as f32));
        if let Some(uv) = uv {
            attributes.extend(uv[weld.src[k] as usize]);
        }
    }
    let weights: &[f32] = if uv.is_some() { &[0.5, 0.5, 0.5, 1.0, 1.0] } else { &[0.5, 0.5, 0.5] };
    // A belt's shoe stands at every link: the rollers' pins fall near some copy.
    let pins: Vec<DVec3> = if belt { Vec::new() } else { u.pins.iter().map(|p| *p * scale).collect() };
    let source = Source::new(positions, weld.faces, &pins, rules, u.tool, u.glass);
    let floor = if u.tool { ((TOOL_KEEP * (n as f64)).ceil() as usize).max(n.min(TOOL_MIN)) } else { 4 };
    let simplifier = Simplifier::new(&source.p, &attributes, weights);
    let mut tried: HashMap<usize, (Vec<[u32; 3]>, Vec<&'static str>)> = HashMap::new();
    let mut attempt = |target: usize| -> (usize, Vec<&'static str>, Vec<[u32; 3]>) {
        let faces = simplifier.run(&source.f, target, source.tol);
        let k = faces.len();
        let entry = tried.entry(k).or_insert_with(|| {
            let fails = source.check(&faces);
            (faces, fails)
        });
        (k, entry.1.clone(), entry.0.clone())
    };
    let (n0, fails0, f0) = attempt(floor);
    let (best, stop) = if fails0.is_empty() {
        let stop = if u.tool && n0 as f64 <= floor as f64 * 1.02 { "tool floor" } else { "bound" };
        (f0, stop.to_owned())
    } else {
        let (mut lo, mut lo_fails) = (n0, fails0);
        let mut hi = source.f.len();
        let mut best = source.f.clone();
        for _ in 0..BISECT {
            if (hi as f64) / (lo.max(1) as f64) < 1.08 {
                break;
            }
            let mid = ((lo as f64) * (hi as f64)).sqrt().round() as usize;
            let (k, fails, faces) = attempt(mid);
            if k >= hi {
                lo = lo.max(mid);
                continue;
            }
            if fails.is_empty() {
                hi = k;
                best = faces;
            } else {
                lo = k;
                lo_fails = fails;
            }
        }
        (best, lo_fails.join("+"))
    };
    let (m, normals) = written(mesh, &scaled, uv, &weld.src, &best);
    (m, normals, stop)
}

/// The mesh to write: `faces` over the source vertices `src`, welded again
/// and split at creases, with smooth normals, in the file's own scale.
fn written(mesh: &Mesh, scaled: &[DVec3], uv: Option<&[[f32; 2]]>, src: &[u32], faces: &[[u32; 3]]) -> (Mesh, Vec<[f32; 3]>) {
    let positions: Vec<DVec3> = src.iter().map(|&i| scaled[i as usize]).collect();
    let uvs: Option<Vec<[f32; 2]>> = uv.map(|uv| src.iter().map(|&i| uv[i as usize]).collect());
    let split = crease_split(&positions, uvs.as_deref(), faces, CREASE_DEG.to_radians().cos());
    let vertex: Vec<usize> = split.src.iter().map(|&k| src[k as usize] as usize).collect();
    let has_uv = !mesh.uvs.is_empty() && mesh.uvs.len() == mesh.positions.len();
    let out = Mesh {
        positions: vertex.iter().map(|&v| mesh.positions[v]).collect(),
        uvs: if has_uv { vertex.iter().map(|&v| mesh.uvs[v]).collect() } else { Vec::new() },
        faces: split.faces,
    };
    let normals = split.normals.iter().map(|n| n.as_vec3().to_array()).collect();
    (out, normals)
}

/// meshopt's collapse over one welded mesh.
struct Simplifier {
    bytes: Vec<u8>,
    attributes: Vec<f32>,
    weights: Vec<f32>,
    locks: Vec<bool>,
}

impl Simplifier {
    fn new(positions: &[DVec3], attributes: &[f32], weights: &[f32]) -> Self {
        Self {
            bytes: positions.iter().flat_map(|p| p.as_vec3().to_array()).flat_map(f32::to_le_bytes).collect(),
            attributes: attributes.to_vec(),
            weights: weights.to_vec(),
            locks: vec![false; positions.len()],
        }
    }

    /// Down to `target` faces where no collapse errs more than `error`, metres.
    fn run(&self, faces: &[[u32; 3]], target: usize, error: f64) -> Vec<[u32; 3]> {
        let Ok(adapter) = VertexDataAdapter::new(&self.bytes, 12, 0) else { return faces.to_vec() };
        let indices: Vec<u32> = faces.iter().flatten().copied().collect();
        let kept = meshopt::simplify_with_attributes_and_locks(
            &indices,
            &adapter,
            &self.attributes,
            &self.weights,
            self.weights.len() * 4,
            &self.locks,
            target * 3,
            if error.is_finite() { error as f32 } else { f32::MAX },
            SimplifyOptions::ErrorAbsolute,
            None,
        );
        kept.as_chunks::<3>().0.to_vec()
    }
}

/// Corners welded and their smooth normals.
struct Split {
    /// Each new vertex's source vertex.
    src: Vec<u32>,
    normals: Vec<DVec3>,
    faces: Vec<[u32; 3]>,
}

/// Corners joined across every edge whose faces meet flatter than `min_cos`
/// (the cosine between their normals), then split again by UV where one is
/// given; each new vertex's normal is its corners' faces', area weighted.
fn crease_split(p: &[DVec3], uv: Option<&[[f32; 2]]>, faces: &[[u32; 3]], min_cos: f64) -> Split {
    let pid = weld_ids(p);
    let nf = faces.len();
    let (fnormal, farea) = face_normals(p, faces);
    let mut half: Vec<(u64, u32)> = Vec::with_capacity(nf * 3);
    let end = |h: u32| {
        let (f, k) = ((h / 3) as usize, (h % 3) as usize);
        (pid[faces[f][k] as usize], pid[faces[f][(k + 1) % 3] as usize])
    };
    for h in 0..(nf * 3) as u32 {
        let (a, b) = end(h);
        half.push(((u64::from(a.min(b)) << 32) | u64::from(a.max(b)), h));
    }
    half.sort_unstable();
    let mut sets = UnionFind::new(nf * 3);
    for pair in half.windows(2) {
        let ((k0, h0), (k1, h1)) = (pair[0], pair[1]);
        let (f0, f1) = ((h0 / 3) as usize, (h1 / 3) as usize);
        if k0 != k1 || f0 == f1 || fnormal[f0].dot(fnormal[f1]) <= min_cos {
            continue;
        }
        let next = |h: u32| h - h % 3 + (h % 3 + 1) % 3;
        if end(h0).0 == end(h1).0 {
            sets.union(h0 as usize, h1 as usize);
            sets.union(next(h0) as usize, next(h1) as usize);
        } else {
            sets.union(h0 as usize, next(h1) as usize);
            sets.union(next(h0) as usize, h1 as usize);
        }
    }
    let mut ids: HashMap<(usize, i64, i64), u32> = HashMap::new();
    let mut out = Split { src: Vec::new(), normals: Vec::new(), faces: Vec::with_capacity(nf) };
    let mut first_face = Vec::new();
    for (f, face) in faces.iter().enumerate() {
        let mut corners = [0_u32; 3];
        for k in 0..3 {
            let v = face[k];
            let t = uv.map_or((0, 0), |uv| {
                let t = uv[v as usize];
                ((f64::from(t[0]) / 1e-5).round() as i64, (f64::from(t[1]) / 1e-5).round() as i64)
            });
            let key = (sets.find(f * 3 + k), t.0, t.1);
            corners[k] = *ids.entry(key).or_insert_with(|| {
                out.src.push(v);
                out.normals.push(DVec3::ZERO);
                first_face.push(f);
                out.src.len() as u32 - 1
            });
            out.normals[corners[k] as usize] += fnormal[f] * farea[f];
        }
        out.faces.push(corners);
    }
    for (n, &f) in out.normals.iter_mut().zip(&first_face) {
        *n = if n.length_squared() < 1e-40 { fnormal[f] } else { n.normalize() };
    }
    out
}

/// Each position's id, those within [`WELD`] one.
fn weld_ids(p: &[DVec3]) -> Vec<u32> {
    let mut index: HashMap<[i64; 3], u32> = HashMap::with_capacity(p.len());
    p.iter()
        .map(|v| {
            let key = (*v / WELD).round().as_i64vec3().to_array();
            let next = index.len() as u32;
            *index.entry(key).or_insert(next)
        })
        .collect()
}

/// Each face's unit normal (zero for none) and area.
fn face_normals(p: &[DVec3], faces: &[[u32; 3]]) -> (Vec<DVec3>, Vec<f64>) {
    faces
        .iter()
        .map(|f| {
            let [a, b, c] = f.map(|i| p[i as usize]);
            let n = (b - a).cross(c - a);
            let len = n.length();
            (if len > 1e-30 { n / len } else { DVec3::ZERO }, len / 2.0)
        })
        .unzip()
}

struct UnionFind(Vec<u32>);

impl UnionFind {
    fn new(n: usize) -> Self {
        Self((0..n as u32).collect())
    }

    fn find(&mut self, mut i: usize) -> usize {
        while self.0[i] as usize != i {
            let up = self.0[self.0[i] as usize];
            self.0[i] = up;
            i = up as usize;
        }
        i
    }

    fn union(&mut self, a: usize, b: usize) {
        let (a, b) = (self.find(a), self.find(b));
        if a != b {
            self.0[a.max(b)] = a.min(b) as u32;
        }
    }
}

/// Each face's loose piece (faces joined through shared positions), each
/// piece's diagonal, and how many pieces.
fn pieces(p: &[DVec3], faces: &[[u32; 3]]) -> (Vec<u32>, Vec<f64>) {
    let pid = weld_ids(p);
    let mut sets = UnionFind::new(p.len());
    for f in faces {
        let [a, b, c] = f.map(|i| pid[i as usize] as usize);
        sets.union(a, b);
        sets.union(a, c);
    }
    let mut label: HashMap<usize, u32> = HashMap::new();
    let mut lo: Vec<DVec3> = Vec::new();
    let mut hi: Vec<DVec3> = Vec::new();
    let fl = faces
        .iter()
        .map(|f| {
            let root = sets.find(pid[f[0] as usize] as usize);
            let next = label.len() as u32;
            let l = *label.entry(root).or_insert(next);
            if l as usize == lo.len() {
                lo.push(DVec3::INFINITY);
                hi.push(DVec3::NEG_INFINITY);
            }
            for &i in f {
                lo[l as usize] = lo[l as usize].min(p[i as usize]);
                hi[l as usize] = hi[l as usize].max(p[i as usize]);
            }
            l
        })
        .collect();
    (fl, lo.iter().zip(&hi).map(|(l, h)| (*h - *l).length()).collect())
}

/// Boundary loops: open edges (used by one face) joined at their ends;
/// a vertex of each and the area it spans (half its edges' cross products:
/// a hole's, near nothing for a slit or a seam).
fn boundary_loops(p: &[DVec3], faces: &[[u32; 3]]) -> Vec<(u32, f64)> {
    let pid = weld_ids(p);
    // Each edge by its welded ends: how many faces use it, and the first
    // face's direction along it.
    let mut count: HashMap<(u32, u32), (u32, u32, u32)> = HashMap::new();
    for f in faces {
        let v = f.map(|i| pid[i as usize]);
        for k in 0..3 {
            let (a, b) = (v[k], v[(k + 1) % 3]);
            if a != b {
                count.entry((a.min(b), a.max(b))).or_insert((0, f[k], f[(k + 1) % 3])).0 += 1;
            }
        }
    }
    let open: Vec<((u32, u32), u32, u32)> =
        count.into_iter().filter(|(_, (c, _, _))| *c == 1).map(|(e, (_, from, to))| (e, from, to)).collect();
    let mut node: HashMap<u32, usize> = HashMap::new();
    let mut vertex = Vec::new();
    for &((a, b), from, _) in &open {
        for end in [a, b] {
            let next = node.len();
            node.entry(end).or_insert_with(|| {
                vertex.push(from);
                next
            });
        }
    }
    let mut sets = UnionFind::new(node.len());
    for &((a, b), _, _) in &open {
        sets.union(node[&a], node[&b]);
    }
    let mut spans = vec![DVec3::ZERO; node.len()];
    for &((a, _), from, to) in &open {
        let root = sets.find(node[&a]);
        spans[root] += p[from as usize].cross(p[to as usize]) * 0.5;
    }
    (0..node.len()).filter(|&i| sets.find(i) == i).map(|i| (vertex[i], spans[i].length())).collect()
}

/// Each piece's holes, and the area they span: its loops but the largest
/// (its outline).
fn hole_spans(open: &[(u32, f64)], vpiece: &[u32], pieces: usize) -> (Vec<usize>, Vec<f64>) {
    let (mut count, mut sum, mut largest) = (vec![0_usize; pieces], vec![0.0; pieces], vec![0.0_f64; pieces]);
    for &(v, span) in open {
        let c = vpiece[v as usize] as usize;
        count[c] += 1;
        sum[c] += span;
        largest[c] = largest[c].max(span);
    }
    (count.iter().map(|n| n.saturating_sub(1)).collect(), sum.iter().zip(&largest).map(|(s, l)| s - l).collect())
}

/// A small deterministic random stream (splitmix64).
struct Random(u64);

impl Random {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }

    /// Uniform in `[0, 1)`.
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1_u64 << 53) as f64
    }
}

/// `n` points spread over the faces by area, and the face each lies on.
fn surface_samples(p: &[DVec3], faces: &[[u32; 3]], n: usize, rng: &mut Random) -> Vec<(DVec3, usize)> {
    let (_, area) = face_normals(p, faces);
    let mut cumulative = Vec::with_capacity(area.len());
    let mut total = 0.0;
    for a in &area {
        total += a;
        cumulative.push(total);
    }
    if total <= 0.0 {
        return faces.iter().enumerate().map(|(i, f)| (p[f[0] as usize], i)).collect();
    }
    (0..n)
        .map(|_| {
            let at = rng.unit() * total;
            let f = cumulative.partition_point(|c| *c <= at).min(faces.len() - 1);
            let (r1, r2) = (rng.unit().sqrt(), rng.unit());
            let [a, b, c] = faces[f].map(|i| p[i as usize]);
            ((1.0 - r1) * a + r1 * (1.0 - r2) * b + r1 * r2 * c, f)
        })
        .collect()
}

/// The seven directions a mesh's outline is seen from.
const DIRECTIONS: [[f64; 3]; 7] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 1.0, 1.0], [1.0, -1.0, 1.0], [-1.0, 1.0, 1.0], [1.0, 1.0, -1.0]];
/// An outline's pixels across.
const RES: usize = 256;

/// A silhouette: one direction's plane, its scale, and the source's pixels.
struct View {
    u: DVec3,
    w: DVec3,
    origin: [f64; 2],
    scale: f64,
    image: Vec<bool>,
    grown: Vec<bool>,
}

/// Filled silhouette of `faces` in the plane (`u`, `w`), in pixels: large
/// triangles filled, small ones marked at their corners, edge middles and
/// middle (the compare allows a pixel's slack).
fn raster(p: &[DVec3], faces: &[[u32; 3]], view: (&DVec3, &DVec3, [f64; 2], f64)) -> Vec<bool> {
    let side = RES + 4;
    let mut image = vec![false; side * side];
    let (u, w, o, sc) = view;
    let at = |q: DVec3| [(q.dot(*u) - o[0]) * sc + 2.0, (q.dot(*w) - o[1]) * sc + 2.0];
    let pixel = |x: f64, y: f64| {
        let (i, j) = (x.round().clamp(0.0, (side - 1) as f64) as usize, y.round().clamp(0.0, (side - 1) as f64) as usize);
        j * side + i
    };
    for f in faces {
        let t = f.map(|i| at(p[i as usize]));
        let cross = (t[1][0] - t[0][0]) * (t[2][1] - t[0][1]) - (t[1][1] - t[0][1]) * (t[2][0] - t[0][0]);
        if cross.abs() / 2.0 > 3.0 {
            let (x0, x1) = (t.iter().map(|q| q[0]).fold(f64::INFINITY, f64::min), t.iter().map(|q| q[0]).fold(f64::NEG_INFINITY, f64::max));
            let (y0, y1) = (t.iter().map(|q| q[1]).fold(f64::INFINITY, f64::min), t.iter().map(|q| q[1]).fold(f64::NEG_INFINITY, f64::max));
            // Each edge as a line: signed distance in pixels inside it; a
            // pixel half out still counts, as a scanline fill counts it.
            let lines = [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])].map(|(a, b)| {
                let length = (b[0] - a[0]).hypot(b[1] - a[1]).max(1e-12) * cross.signum();
                let (nx, ny) = (-(b[1] - a[1]) / length, (b[0] - a[0]) / length);
                (nx, ny, 0.5 - nx * a[0] - ny * a[1])
            });
            for y in (y0.floor().max(0.0) as usize)..=(y1.ceil().min((side - 1) as f64) as usize) {
                for x in (x0.floor().max(0.0) as usize)..=(x1.ceil().min((side - 1) as f64) as usize) {
                    let (fx, fy) = (x as f64, y as f64);
                    if lines.iter().all(|(nx, ny, c)| nx * fx + ny * fy + c >= 0.0) {
                        image[y * side + x] = true;
                    }
                }
            }
        } else {
            let mid = |a: [f64; 2], b: [f64; 2]| [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
            let centre = [(t[0][0] + t[1][0] + t[2][0]) / 3.0, (t[0][1] + t[1][1] + t[2][1]) / 3.0];
            for q in [t[0], t[1], t[2], mid(t[0], t[1]), mid(t[1], t[2]), mid(t[2], t[0]), centre] {
                image[pixel(q[0], q[1])] = true;
            }
        }
    }
    image
}

/// Grown by a pixel to each side (not the corners).
fn dilated(image: &[bool]) -> Vec<bool> {
    let side = RES + 4;
    let mut out = image.to_vec();
    for j in 0..side {
        for i in 0..side {
            if image[j * side + i] {
                if i > 0 {
                    out[j * side + i - 1] = true;
                }
                if i + 1 < side {
                    out[j * side + i + 1] = true;
                }
                if j > 0 {
                    out[(j - 1) * side + i] = true;
                }
                if j + 1 < side {
                    out[(j + 1) * side + i] = true;
                }
            }
        }
    }
    out
}

/// What every candidate of one mesh is checked against, worked out once.
struct Source {
    p: Vec<DVec3>,
    f: Vec<[u32; 3]>,
    rules: Rules,
    glass: bool,
    /// Each face's piece, and each piece's area and whether it is large
    /// enough to keep its own.
    fl: Vec<u32>,
    parea: Vec<f64>,
    held: Vec<bool>,
    /// Each face's tolerance, metres (infinite: may go).
    ftol: Vec<f64>,
    /// Whether each face lies on a decal sheet, and its normal.
    decal: Vec<bool>,
    fnormal: Vec<DVec3>,
    /// meshopt's bound: the area median of the faces' tolerances.
    tol: f64,
    tree: Bvh,
    samples: Vec<DVec3>,
    sample_tol: Vec<f64>,
    views: Vec<View>,
    loops: usize,
    /// Each vertex's piece, and of each piece that is a screen the area its
    /// holes span.
    vpiece: Vec<u32>,
    screen: Vec<Option<f64>>,
    /// Pins near the mesh: where, their distance to it, and the tolerance.
    pins: Vec<(DVec3, f64, f64)>,
}

impl Source {
    fn new(p: Vec<DVec3>, f: Vec<[u32; 3]>, pins: &[DVec3], rules: Rules, tool: bool, glass: bool) -> Self {
        let (fl, pdiag) = pieces(&p, &f);
        let npieces = pdiag.len();
        let ftol: Vec<f64> = fl
            .iter()
            .map(|&l| {
                let d = pdiag[l as usize];
                if rules.belt && d < BELT_DROP {
                    return f64::INFINITY;
                }
                let t = rules.surf_abs.max(rules.surf_rel * d);
                if tool { t * 0.5 } else { t }
            })
            .collect();
        let (fnormal, farea) = face_normals(&p, &f);
        let total: f64 = farea.iter().sum();
        let mut parea = vec![0.0; npieces];
        let mut mean = vec![DVec3::ZERO; npieces];
        for (i, &l) in fl.iter().enumerate() {
            parea[l as usize] += farea[i];
            mean[l as usize] += fnormal[i] * farea[i];
        }
        let held: Vec<bool> = (0..npieces)
            .map(|c| parea[c] >= rules.area_piece * total && !(rules.belt && pdiag[c] < BELT_DROP))
            .collect();
        let flat: Vec<bool> =
            (0..npieces).map(|c| mean[c].length() / parea[c].max(1e-30) > rules.decal_flat && pdiag[c] <= rules.decal_size).collect();
        let decal: Vec<bool> = fl.iter().map(|&l| flat[l as usize]).collect();
        let mut order: Vec<usize> = (0..f.len()).collect();
        order.sort_by(|&a, &b| ftol[a].total_cmp(&ftol[b]));
        let mut cum = 0.0;
        let tol = order
            .iter()
            .find(|&&i| {
                cum += farea[i];
                cum >= total / 2.0
            })
            .or(order.last())
            .map_or(rules.surf_abs, |&i| ftol[i]);
        let tree = Bvh::new(&p, &f);
        let mut rng = Random(1);
        let mut vtol = vec![f64::INFINITY; p.len()];
        let mut used = vec![false; p.len()];
        for (face, t) in f.iter().zip(&ftol) {
            for &v in face {
                vtol[v as usize] = vtol[v as usize].min(*t);
                used[v as usize] = true;
            }
        }
        let mut pick: Vec<usize> = (0..p.len()).filter(|&v| used[v]).collect();
        if pick.len() > 30_000 {
            for i in 0..30_000 {
                let j = i + (rng.next() % (pick.len() - i) as u64) as usize;
                pick.swap(i, j);
            }
            pick.truncate(30_000);
        }
        let on_faces = surface_samples(&p, &f, 8000, &mut rng);
        let samples = pick.iter().map(|&v| p[v]).chain(on_faces.iter().map(|s| s.0)).collect();
        let sample_tol = pick.iter().map(|&v| vtol[v]).chain(on_faces.iter().map(|s| ftol[s.1])).collect();
        let views = DIRECTIONS
            .iter()
            .map(|d| {
                let d = DVec3::from_array(*d).normalize();
                let u = d.cross(if d.z.abs() < 0.9 { DVec3::Z } else { DVec3::X }).normalize();
                let w = d.cross(u);
                let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
                for q in &p {
                    let c = [q.dot(u), q.dot(w)];
                    for k in 0..2 {
                        lo[k] = lo[k].min(c[k]);
                        hi[k] = hi[k].max(c[k]);
                    }
                }
                let scale = (RES - 1) as f64 / (hi[0] - lo[0]).max(hi[1] - lo[1]).max(1e-6);
                let image = raster(&p, &f, (&u, &w, lo, scale));
                let grown = dilated(&image);
                View { u, w, origin: lo, scale, image, grown }
            })
            .collect();
        let open = boundary_loops(&p, &f);
        let loops = open.len();
        let mut vpiece = vec![u32::MAX; p.len()];
        for (face, &l) in f.iter().zip(&fl) {
            for &v in face {
                vpiece[v as usize] = l;
            }
        }
        let (holes, spans) = hole_spans(&open, &vpiece, npieces);
        let screen = (0..npieces).map(|c| (holes[c] >= SCREEN_LOOPS && spans[c] >= SCREEN_OPEN * parea[c]).then_some(spans[c])).collect();
        let pins = pins
            .iter()
            .filter_map(|&at| {
                let (d, face) = tree.nearest(at)?;
                (d < rules.pin_near).then(|| (at, d, BASE_SURF_ABS.max(BASE_SURF_REL * pdiag[fl[face] as usize])))
            })
            .collect();
        Self { p, f, rules, glass, fl, parea, held, ftol, decal, fnormal, tol, tree, samples, sample_tol, views, loops, vpiece, screen, pins }
    }

    /// The rules a candidate fails.
    fn check(&self, faces: &[[u32; 3]]) -> Vec<&'static str> {
        let (rules, p) = (&self.rules, &self.p);
        if faces.is_empty() {
            return vec!["surface"];
        }
        let mut fails = Vec::new();
        let mut rng = Random(2);
        let tree = Bvh::new(p, faces);
        let mut used: Vec<u32> = faces.iter().flatten().copied().collect();
        used.sort_unstable();
        used.dedup();
        let points: Vec<DVec3> =
            used.iter().take(20_000).map(|&v| p[v as usize]).chain(surface_samples(p, faces, 6000, &mut rng).into_iter().map(|s| s.0)).collect();
        // The cut to the source, the source to the cut (each as a share of
        // its tolerance), and how far off a decal's plane.
        let (surface_out, decal) = points
            .par_iter()
            .map(|q| {
                let Some((d, face)) = self.tree.nearest(*q) else { return (0.0, 0.0) };
                let off = if self.decal[face] { (*q - p[self.f[face][0] as usize]).dot(self.fnormal[face]).abs() } else { 0.0 };
                (d / self.ftol[face], off)
            })
            .reduce(|| (0.0, 0.0), |a, b| (a.0.max(b.0), a.1.max(b.1)));
        let surface_in = self
            .samples
            .par_iter()
            .zip(&self.sample_tol)
            .map(|(q, t)| tree.nearest(*q).map_or(0.0, |(d, _)| d / t))
            .reduce(|| 0.0, f64::max);
        let surface = surface_out.max(surface_in);
        if decal > rules.decal_tol {
            fails.push("decal");
        }
        if surface > 1.0 {
            fails.push("surface");
        }
        // Seven outlines: what is missing and what has grown.
        let limit = if self.glass { BASE_OUTLINE * 0.5 } else { rules.outline };
        let outline = self
            .views
            .par_iter()
            .map(|v| {
                let image = raster(p, faces, (&v.u, &v.w, v.origin, v.scale));
                let grown = dilated(&image);
                let count = |m: &[bool]| m.iter().filter(|b| **b).count().max(1) as f64;
                let missing = v.image.iter().zip(&grown).filter(|(a, b)| **a && !**b).count() as f64 / count(&v.image);
                let extra = image.iter().zip(&v.grown).filter(|(a, b)| **a && !**b).count() as f64 / count(&image);
                missing.max(extra)
            })
            .reduce(|| 0.0, f64::max);
        if outline > limit {
            fails.push("outline");
        }
        // Faces turned from the source's, and turned over; each piece's area.
        let (fnormal, farea) = face_normals(p, faces);
        let total = farea.iter().sum::<f64>().max(1e-30);
        let (cos_turn, cos_flip) = (rules.normal_deg.to_radians().cos(), rules.flip_deg.to_radians().cos());
        let seen: Vec<(usize, f64)> = faces
            .par_iter()
            .zip(&fnormal)
            .map(|(face, n)| {
                let centre = (p[face[0] as usize] + p[face[1] as usize] + p[face[2] as usize]) / 3.0;
                let Some((_, at)) = self.tree.nearest(centre) else { return (usize::MAX, 1.0) };
                let mut cos = n.dot(self.fnormal[at]);
                // A little off its front too, so a thin sheet's other side is
                // not taken for it (asked only where it can change the verdict).
                if cos < cos_turn
                    && self.tol.is_finite()
                    && let Some((_, front)) = self.tree.nearest(centre + *n * 0.25 * self.tol)
                {
                    cos = cos.max(n.dot(self.fnormal[front]));
                }
                (at, cos)
            })
            .collect();
        let (mut turned, mut flipped) = (0.0, 0.0);
        let mut area = vec![0.0; self.parea.len()];
        for (&(at, cos), a) in seen.iter().zip(&farea) {
            if at == usize::MAX {
                continue;
            }
            area[self.fl[at] as usize] += a;
            if cos < cos_turn {
                turned += a;
            }
            if cos < cos_flip {
                flipped += a;
            }
        }
        if turned / total > rules.normal_share || flipped / total > rules.flip_share {
            fails.push("shading");
        }
        let off = (0..area.len()).filter(|&c| self.held[c]).map(|c| (area[c] - self.parea[c]).abs() / self.parea[c]).fold(0.0, f64::max);
        if off > rules.area {
            fails.push("area");
        }
        let open = boundary_loops(p, faces);
        if open.len() > self.loops {
            fails.push("holes");
        }
        // A screen (a grille, a mesh guard, a perforated lamp) keeps its
        // holes open: closed, it is a plate the surface rule cannot tell from
        // the wires. The area its holes span says it; their count would not
        // (a seam closing is a hole lost that no one sees).
        if self.screen.iter().any(Option::is_some) {
            let (_, spans) = hole_spans(&open, &self.vpiece, self.screen.len());
            let closed = self.screen.iter().zip(&spans).any(|(was, now)| was.is_some_and(|was| *now < (1.0 - SCREEN_SHUT) * was));
            if closed {
                fails.push("screen");
            }
        }
        let moved = self.pins.iter().map(|&(at, d0, t)| tree.nearest(at).map_or(0.0, |(d, _)| (d - d0).abs() / (0.5 * t))).fold(0.0, f64::max);
        if moved > 1.0 {
            fails.push("pins");
        }
        fails
    }
}

/// Nearest-point queries over triangles: a box tree, split at the median of
/// the longest side, four triangles a leaf.
struct Bvh {
    nodes: Vec<Node>,
    /// Triangles in leaf order, with their face index.
    tris: Vec<([DVec3; 3], usize)>,
}

struct Node {
    lo: DVec3,
    hi: DVec3,
    /// A leaf's first triangle, else its first child (the second follows).
    first: u32,
    /// A leaf's triangles; zero for an inner node.
    count: u32,
}

const LEAF: usize = 4;

impl Bvh {
    fn new(p: &[DVec3], faces: &[[u32; 3]]) -> Self {
        let mut tris: Vec<([DVec3; 3], usize)> = faces.iter().enumerate().map(|(i, f)| (f.map(|v| p[v as usize]), i)).collect();
        let mut nodes = vec![Node { lo: DVec3::ZERO, hi: DVec3::ZERO, first: 0, count: 0 }];
        if !tris.is_empty() {
            let n = tris.len();
            Self::build(&mut nodes, &mut tris, 0, 0, n);
        }
        Self { nodes, tris }
    }

    fn build(nodes: &mut Vec<Node>, tris: &mut [([DVec3; 3], usize)], at: usize, start: usize, end: usize) {
        let (mut lo, mut hi) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
        let (mut clo, mut chi) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
        for (t, _) in &tris[start..end] {
            for v in t {
                lo = lo.min(*v);
                hi = hi.max(*v);
            }
            let c = (t[0] + t[1] + t[2]) / 3.0;
            clo = clo.min(c);
            chi = chi.max(c);
        }
        nodes[at].lo = lo;
        nodes[at].hi = hi;
        if end - start <= LEAF {
            nodes[at].first = start as u32;
            nodes[at].count = (end - start) as u32;
            return;
        }
        let extent = chi - clo;
        let axis = if extent.x >= extent.y && extent.x >= extent.z { 0 } else if extent.y >= extent.z { 1 } else { 2 };
        let mid = start + (end - start) / 2;
        tris[start..end].select_nth_unstable_by(mid - start, |a, b| {
            let ca = a.0[0][axis] + a.0[1][axis] + a.0[2][axis];
            let cb = b.0[0][axis] + b.0[1][axis] + b.0[2][axis];
            ca.total_cmp(&cb)
        });
        let left = nodes.len();
        nodes.push(Node { lo, hi, first: 0, count: 0 });
        nodes.push(Node { lo, hi, first: 0, count: 0 });
        nodes[at].first = left as u32;
        nodes[at].count = 0;
        Self::build(nodes, tris, left, start, mid);
        Self::build(nodes, tris, left + 1, mid, end);
    }

    /// The distance from `q` to the nearest triangle, and its face.
    fn nearest(&self, q: DVec3) -> Option<(f64, usize)> {
        if self.tris.is_empty() {
            return None;
        }
        let box_d2 = |n: &Node| {
            let d = (n.lo - q).max(q - n.hi).max(DVec3::ZERO);
            d.length_squared()
        };
        let mut best = (f64::INFINITY, 0);
        let mut stack = vec![0_u32];
        while let Some(i) = stack.pop() {
            let node = &self.nodes[i as usize];
            if box_d2(node) >= best.0 {
                continue;
            }
            if node.count > 0 {
                for (t, face) in &self.tris[node.first as usize..(node.first + node.count) as usize] {
                    let d2 = (closest_on_triangle(q, t) - q).length_squared();
                    if d2 < best.0 {
                        best = (d2, *face);
                    }
                }
            } else {
                let (a, b) = (node.first, node.first + 1);
                let (da, db) = (box_d2(&self.nodes[a as usize]), box_d2(&self.nodes[b as usize]));
                if da < db {
                    stack.push(b);
                    stack.push(a);
                } else {
                    stack.push(a);
                    stack.push(b);
                }
            }
        }
        Some((best.0.sqrt(), best.1))
    }
}

/// The point of triangle `t` nearest `p` (Ericson, Real-Time Collision
/// Detection, 5.1.5).
fn closest_on_triangle(p: DVec3, t: &[DVec3; 3]) -> DVec3 {
    let [a, b, c] = *t;
    let (ab, ac, ap) = (b - a, c - a, p - a);
    let (d1, d2) = (ab.dot(ap), ac.dot(ap));
    if d1 <= 0.0 && d2 <= 0.0 {
        return a;
    }
    let bp = p - b;
    let (d3, d4) = (ab.dot(bp), ac.dot(bp));
    if d3 >= 0.0 && d4 <= d3 {
        return b;
    }
    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        return a + ab * (d1 / (d1 - d3));
    }
    let cp = p - c;
    let (d5, d6) = (ab.dot(cp), ac.dot(cp));
    if d6 >= 0.0 && d5 <= d6 {
        return c;
    }
    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        return a + ac * (d2 / (d2 - d6));
    }
    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    }
    let denom = va + vb + vc;
    if denom.abs() < 1e-300 {
        return a;
    }
    let (v, w) = (vb / denom, vc / denom);
    a + ab * v + ac * w
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nearest_finds_the_closest_face() {
        let p: Vec<DVec3> = vec![DVec3::ZERO, DVec3::X, DVec3::Y, DVec3::new(0.0, 0.0, 2.0), DVec3::new(1.0, 0.0, 2.0), DVec3::new(0.0, 1.0, 2.0)];
        let tree = Bvh::new(&p, &[[0, 1, 2], [3, 4, 5]]);
        let (d, face) = tree.nearest(DVec3::new(0.2, 0.2, 1.5)).unwrap_or_default();
        assert_eq!(face, 1);
        assert!((d - 0.5).abs() < 1e-9);
    }

    #[test]
    fn a_cube_welds_whole_and_splits_at_its_edges() {
        // Six faces of two triangles, each face with its own corners.
        let mut mesh = Mesh::default();
        for axis in 0..3 {
            for side in [0.0_f32, 1.0] {
                let corner = |a: f32, b: f32| {
                    let mut v = [0.0; 3];
                    v[axis] = side;
                    v[(axis + 1) % 3] = a;
                    v[(axis + 2) % 3] = b;
                    v
                };
                let quad = [corner(0.0, 0.0), corner(1.0, 0.0), corner(1.0, 1.0), corner(0.0, 1.0)];
                let faces: &[[u32; 3]] = if side == 0.0 { &[[0, 2, 1], [0, 3, 2]] } else { &[[0, 1, 2], [0, 2, 3]] };
                mesh.extend(&quad, &[], faces);
            }
        }
        let p: Vec<DVec3> = mesh.positions.iter().map(|v| DVec3::from_array(v.map(f64::from))).collect();
        let welded = crease_split(&p, None, &mesh.faces, -1.0);
        assert_eq!(welded.src.len(), 8);
        let creased = crease_split(&p, None, &mesh.faces, CREASE_DEG.to_radians().cos());
        assert_eq!(creased.src.len(), 24);
        assert!(boundary_loops(&p, &mesh.faces).is_empty());
        // An open square: one loop, spanning its area.
        let square = [DVec3::ZERO, DVec3::X, DVec3::new(1.0, 1.0, 0.0), DVec3::Y];
        let open = boundary_loops(&square, &[[0, 1, 2], [0, 2, 3]]);
        assert_eq!(open.len(), 1);
        assert!((open[0].1 - 1.0).abs() < 1e-12);
        assert_eq!(pieces(&p, &mesh.faces).1.len(), 1);
    }
}
