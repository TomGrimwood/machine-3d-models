//! Triangles on their way to a `.msh`: merging, simplifying, cutting decals.

use std::collections::HashMap;
use std::path::Path;

use anyhow::{Context, Result};
use glam::Vec3;
use i3d_to_mjcf::texture::Image;
use meshopt::{SimplifyOptions, VertexDataAdapter};

/// Below this a mesh is a pin or a bracket, and left alone.
const MIN_FACES: usize = 2000;
/// A simplification must get this share of the way to its target to be worth it.
const MIN_ACHIEVED: f64 = 0.8;
/// Largest shape error a collapse may make, relative to the mesh's size.
const MAX_ERROR: f32 = 0.02;
/// A decal triangle is split until its texture edges are under this.
const CELL_TEXELS: f32 = 16.0;
const MAX_DEPTH: u32 = 9;
/// Two faces at a welded vertex facing more nearly apart than this (the
/// cosine between them) are the two sides of one sheet.
const BACK_TO_BACK: f32 = -0.9;
/// The least sheet of glass that is a pane, m²: less is a lamp's lens.
const PANE: f32 = 0.03;
/// A pane's other side is within this of it, m.
const PANE_THICK: f32 = 0.03;

/// Indexed triangles with optional texture coordinates.
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub positions: Vec<[f32; 3]>,
    /// Empty, or one per position.
    pub uvs: Vec<[f32; 2]>,
    pub faces: Vec<[u32; 3]>,
}

impl Mesh {
    /// Append another mesh's triangles.
    pub fn extend(&mut self, positions: &[[f32; 3]], uvs: &[[f32; 2]], faces: &[[u32; 3]]) {
        let base = self.positions.len() as u32;
        self.positions.extend_from_slice(positions);
        if !uvs.is_empty() {
            self.uvs.resize(base as usize, [0.0, 0.0]);
            self.uvs.extend_from_slice(uvs);
        } else if !self.uvs.is_empty() {
            self.uvs.resize(self.positions.len(), [0.0, 0.0]);
        }
        self.faces.extend(faces.iter().map(|f| f.map(|i| i + base)));
    }

    /// A cab's glass to be seen from its seat too: each pane drawn from one
    /// side only has its other side drawn. Most mods model both; one that
    /// does not (the ZX300) leaves its operator no windows.
    #[must_use]
    pub fn with_both_sides(mut self) -> Self {
        let at = |i: u32| Vec3::from_array(self.positions[i as usize]);
        let tris: Vec<[Vec3; 3]> = self.faces.iter().map(|f| f.map(at)).collect();
        let cross: Vec<Vec3> = tris.iter().map(|[a, b, c]| (*b - *a).cross(*c - *a)).collect();
        let sheet = sheets(&tris);
        let mut area: HashMap<usize, f32> = HashMap::new();
        for (s, n) in sheet.iter().zip(&cross) {
            *area.entry(*s).or_default() += 0.5 * n.length();
        }
        let backed = |k: usize| {
            let (n, middle) = (cross[k].normalize_or_zero(), tris[k].iter().sum::<Vec3>() / 3.0);
            tris.iter().zip(&cross).any(|([a, b, c], m)| {
                let back = m.normalize_or_zero();
                if back.dot(n) > -0.7 {
                    return false;
                }
                // Where the line through the face's middle, square to it,
                // meets the other's plane, and whether that is on it.
                let away = (*a - middle).dot(back) / n.dot(back);
                let p = middle + n * away;
                let inside = |u: Vec3, v: Vec3| (v - u).cross(p - u).dot(back) >= -1e-6;
                away.abs() < PANE_THICK && inside(*a, *b) && inside(*b, *c) && inside(*c, *a)
            })
        };
        let bare: Vec<usize> = (0..tris.len()).filter(|&k| area[&sheet[k]] > PANE && !backed(k)).collect();
        // A solid pane's rim has nothing behind it either: only a sheet
        // that is mostly bare is drawn from one side.
        let mut open: HashMap<usize, f32> = HashMap::new();
        for &k in &bare {
            *open.entry(sheet[k]).or_default() += 0.5 * cross[k].length();
        }
        let bare: Vec<[u32; 3]> =
            bare.into_iter().filter(|&k| open[&sheet[k]] > 0.5 * area[&sheet[k]]).map(|k| self.faces[k]).collect();
        let (positions, uvs) = (self.positions.clone(), self.uvs.clone());
        let mut used: HashMap<u32, u32> = HashMap::new();
        for [a, b, c] in bare {
            let face = [a, c, b].map(|i| {
                *used.entry(i).or_insert_with(|| {
                    self.positions.push(positions[i as usize]);
                    self.uvs.extend(uvs.get(i as usize));
                    self.positions.len() as u32 - 1
                })
            });
            self.faces.push(face);
        }
        self
    }

    /// No texture coordinates, coincident vertices (to 10 um) merged, and the
    /// faces that collapses dropped: a mesh split at every hard edge reads as
    /// all boundary to a simplifier.
    ///
    /// The two sides of a sheet drawn from both (a cab's glass: each face
    /// again, wound the other way) are kept apart: merged, `MuJoCo`'s vertex
    /// normals average the two to nothing and the sheet shades at random, a
    /// milky haze on glass.
    #[must_use]
    pub fn welded(&self) -> Self {
        let mut index: HashMap<[i64; 3], u32> = HashMap::new();
        let mut out = Self::default();
        let remap: Vec<u32> = self
            .positions
            .iter()
            .map(|p| {
                let key = p.map(|c| (f64::from(c) * 1e5).round() as i64);
                *index.entry(key).or_insert_with(|| {
                    out.positions.push(*p);
                    out.positions.len() as u32 - 1
                })
            })
            .collect();
        let faces: Vec<[u32; 3]> = self
            .faces
            .iter()
            .map(|f| f.map(|i| remap[i as usize]))
            .filter(|f| f[0] != f[1] && f[1] != f[2] && f[0] != f[2])
            .collect();
        // Each welded vertex's sides: the first face's normal on each, and
        // the vertex that side's faces use.
        let mut sides: Vec<Vec<([f32; 3], u32)>> = vec![Vec::new(); out.positions.len()];
        out.faces = faces
            .iter()
            .map(|f| {
                let n = normal(f.map(|i| out.positions[i as usize]));
                f.map(|i| {
                    let side = &mut sides[i as usize];
                    if let Some(&(_, v)) = side.iter().find(|(m, _)| dot(*m, n) > BACK_TO_BACK) {
                        return v;
                    }
                    let v = if side.is_empty() {
                        i
                    } else {
                        out.positions.push(out.positions[i as usize]);
                        out.positions.len() as u32 - 1
                    };
                    side.push((n, v));
                    v
                })
            })
            .collect();
        out
    }

    /// MuJoCo's binary mesh.
    ///
    /// # Errors
    /// The file cannot be written.
    pub fn save(&self, path: &Path) -> Result<()> {
        self.save_with_normals(path, &[])
    }

    /// MuJoCo's binary mesh with a normal for each position (or none, and
    /// `MuJoCo` makes its own).
    ///
    /// # Errors
    /// The file cannot be written.
    pub fn save_with_normals(&self, path: &Path, normals: &[[f32; 3]]) -> Result<()> {
        let mut bytes = Vec::with_capacity(16 + self.positions.len() * 32 + self.faces.len() * 12);
        for count in [self.positions.len(), normals.len(), self.uvs.len(), self.faces.len()] {
            bytes.extend_from_slice(&i32::try_from(count)?.to_le_bytes());
        }
        let floats = self.positions.iter().flatten().chain(normals.iter().flatten()).chain(self.uvs.iter().flatten());
        for value in floats {
            bytes.extend_from_slice(&value.to_le_bytes());
        }
        for index in self.faces.iter().flatten() {
            bytes.extend_from_slice(&index.to_le_bytes());
        }
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        // Replaced, never written through: the tree may be a linked copy.
        let _ = std::fs::remove_file(path);
        std::fs::write(path, bytes).with_context(|| format!("write {}", path.display()))
    }

    /// A `.msh` as [`Self::save`] writes it, and how many normals it carries.
    ///
    /// # Errors
    /// The file cannot be read, or is not a whole `.msh`.
    pub fn load(path: &Path) -> Result<(Self, usize)> {
        Self::load_with_normals(path).map(|(mesh, normals)| (mesh, normals.len()))
    }

    /// A `.msh` as [`Self::save_with_normals`] writes it, and its normals.
    ///
    /// # Errors
    /// The file cannot be read, or is not a whole `.msh`.
    pub fn load_with_normals(path: &Path) -> Result<(Self, Vec<[f32; 3]>)> {
        let bytes = std::fs::read(path).with_context(|| format!("read {}", path.display()))?;
        let word = |i: usize| -> Option<[u8; 4]> { bytes.get(i * 4..i * 4 + 4)?.try_into().ok() };
        let count = |i: usize| word(i).and_then(|w| usize::try_from(i32::from_le_bytes(w)).ok());
        let short = || anyhow::anyhow!("{} is not a whole .msh", path.display());
        let (nv, nn, nt, nf) = (count(0).ok_or_else(short)?, count(1).ok_or_else(short)?, count(2).ok_or_else(short)?, count(3).ok_or_else(short)?);
        if bytes.len() != 16 + (nv * 3 + nn * 3 + nt * 2 + nf * 3) * 4 {
            return Err(short());
        }
        let float = |i: usize| word(i).map_or(0.0, f32::from_le_bytes);
        let int = |i: usize| word(i).map_or(0, u32::from_le_bytes);
        let (p0, n0, t0, f0) = (4, 4 + nv * 3, 4 + nv * 3 + nn * 3, 4 + nv * 3 + nn * 3 + nt * 2);
        let mesh = Self {
            positions: (0..nv).map(|v| std::array::from_fn(|c| float(p0 + v * 3 + c))).collect(),
            uvs: (0..nt).map(|v| std::array::from_fn(|c| float(t0 + v * 2 + c))).collect(),
            faces: (0..nf).map(|f| std::array::from_fn(|c| int(f0 + f * 3 + c))).collect(),
        };
        Ok((mesh, (0..nn).map(|v| std::array::from_fn(|c| float(n0 + v * 3 + c))).collect()))
    }

    /// Fewer triangles at about `ratio`, seams and open edges held; `None`
    /// when it is too small, or the result is not worth the lost detail.
    #[must_use]
    pub fn simplified(&self, ratio: f64) -> Option<Self> {
        if self.faces.len() < MIN_FACES {
            return None;
        }
        let bytes: Vec<u8> = self.positions.iter().flatten().flat_map(|v| v.to_le_bytes()).collect();
        let adapter = VertexDataAdapter::new(&bytes, 12, 0).ok()?;
        let indices: Vec<u32> = self.faces.iter().flatten().copied().collect();
        let target = ((indices.len() as f64 * ratio) as usize / 3) * 3;
        let kept = meshopt::simplify(&indices, &adapter, target, MAX_ERROR, SimplifyOptions::LockBorder, None);
        let achieved = 1.0 - kept.len() as f64 / indices.len() as f64;
        if achieved < (1.0 - ratio) * MIN_ACHIEVED {
            return None;
        }
        let mut remap = HashMap::new();
        let mut out = Self::default();
        for tri in kept.as_chunks::<3>().0 {
            out.faces.push(tri.map(|old| {
                *remap.entry(old).or_insert_with(|| {
                    out.positions.push(self.positions[old as usize]);
                    if let Some(uv) = self.uvs.get(old as usize) {
                        out.uvs.push(*uv);
                    }
                    out.positions.len() as u32 - 1
                })
            }));
        }
        Some(out)
    }

    /// Only the parts over opaque texels: MuJoCo ignores a texture's alpha,
    /// so a decal's quad would otherwise show as a box.
    #[must_use]
    pub fn cut_to(&self, image: &Image) -> Self {
        if self.uvs.is_empty() {
            return self.clone();
        }
        let mut out = Self::default();
        let scale = [image.width as f32, image.height as f32];
        for face in &self.faces {
            let p = face.map(|i| self.positions[i as usize]);
            let t = face.map(|i| self.uvs[i as usize]);
            split(&p, &t, 0, scale, image, &mut out);
        }
        out
    }
}

fn mid<const N: usize>(a: [f32; N], b: [f32; N]) -> [f32; N] {
    std::array::from_fn(|i| (a[i] + b[i]) * 0.5)
}

/// A triangle's unit normal; zero for one with no area.
fn normal([a, b, c]: [[f32; 3]; 3]) -> [f32; 3] {
    let (u, v) = (
        [b[0] - a[0], b[1] - a[1], b[2] - a[2]],
        [c[0] - a[0], c[1] - a[1], c[2] - a[2]],
    );
    let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
    let length = dot(n, n).sqrt();
    if length > 0.0 { n.map(|c| c / length) } else { [0.0; 3] }
}

fn dot(a: [f32; 3], b: [f32; 3]) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn split(p: &[[f32; 3]; 3], t: &[[f32; 2]; 3], depth: u32, scale: [f32; 2], image: &Image, out: &mut Mesh) {
    let edge = |i: usize, j: usize| {
        let (du, dv) = ((t[i][0] - t[j][0]) * scale[0], (t[i][1] - t[j][1]) * scale[1]);
        du * du + dv * dv
    };
    let lengths = [edge(0, 1), edge(1, 2), edge(2, 0)];
    let (long, &size) = lengths
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.total_cmp(b.1))
        .unwrap_or((0, &0.0));
    if size <= CELL_TEXELS * CELL_TEXELS || depth >= MAX_DEPTH {
        let centre = [(t[0][0] + t[1][0] + t[2][0]) / 3.0, (t[0][1] + t[1][1] + t[2][1]) / 3.0];
        if image.opaque(centre[0], centre[1], 128) {
            out.extend(p, t, &[[0, 1, 2]]);
        }
        return;
    }
    // Halve the longest edge.
    let (a, b, c) = (long, (long + 1) % 3, (long + 2) % 3);
    let (pm, tm) = (mid(p[a], p[b]), mid(t[a], t[b]));
    split(&[p[a], pm, p[c]], &[t[a], tm, t[c]], depth + 1, scale, image, out);
    split(&[pm, p[b], p[c]], &[tm, t[b], t[c]], depth + 1, scale, image, out);
}

/// The sheet each triangle is of: those joined at their corners, to 10 um.
fn sheets(tris: &[[Vec3; 3]]) -> Vec<usize> {
    let mut corner: HashMap<[i64; 3], usize> = HashMap::new();
    let mut parent: Vec<usize> = (0..tris.len()).collect();
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    for (k, t) in tris.iter().enumerate() {
        for p in t {
            let key = p.to_array().map(|c| (f64::from(c) * 1e5).round() as i64);
            let other = *corner.entry(key).or_insert(k);
            let (a, b) = (root(&mut parent, k), root(&mut parent, other));
            parent[a] = b;
        }
    }
    (0..tris.len()).map(|k| root(&mut parent, k)).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_pane_drawn_from_outside_gets_its_inside_once() {
        let one = Mesh {
            positions: vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]],
            uvs: Vec::new(),
            faces: vec![[0, 1, 2], [0, 2, 3]],
        };
        let both = one.with_both_sides();
        assert_eq!((both.faces.len(), both.positions.len()), (4, 8));
        assert_eq!(both.with_both_sides().faces.len(), 4);
    }

    #[test]
    fn a_sheet_drawn_from_both_sides_keeps_them_apart() {
        // A square, then again wound the other way, each with its own corners.
        let corners = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 1.0, 0.0], [0.0, 1.0, 0.0]];
        let mesh = Mesh {
            positions: [corners, corners].concat(),
            uvs: Vec::new(),
            faces: vec![[0, 1, 2], [0, 2, 3], [4, 6, 5], [4, 7, 6]],
        };
        let welded = mesh.welded();
        assert_eq!(welded.positions.len(), 8);
        // Each side is one piece: its two faces share their diagonal.
        assert_eq!(welded.faces[0][0], welded.faces[1][0]);
        assert_eq!(welded.faces[2][0], welded.faces[3][0]);
        assert!(welded.faces[2].iter().all(|v| !welded.faces[0].contains(v)));
    }
}
