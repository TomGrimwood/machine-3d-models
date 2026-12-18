//! A model's picture, drawn as it is built: what a simulator shows of a
//! machine or a tool in a list (`icons/<name>.png`, `thumbs/<tool>.png`).
//!
//! No window and no GPU. The MJCF just written is read back ([`Model`]: every
//! body where it stands), and the meshes it is drawn with (`full_detail/`, as
//! the cut left them) are laid through a depth buffer in their materials'
//! colours and textures, lit by one sun, seen from the front corner, the
//! model alone on a clear ground and cut square to it.
//!
//! A machine stands as it is written, carrying its own mod's bucket where
//! it has one ([`Carried`]); a tool stands as a machine carries it
//! ([`Stand::Tool`]). The eye and the light are the constants below: a
//! change to them, as to any source here, makes a build's stamp stale, so
//! converted mods are drawn again.

use std::collections::HashMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use anyhow::{Context, Result, ensure};
use glam::{DMat3, DQuat, DVec2, DVec3};
use i3d_to_mjcf::texture::{self, Image};
use rayon::prelude::*;

use crate::doctor::model::{Geom, Model, Pose, Shape};
use crate::mesh::Mesh;

/// The picture's side, pixels.
pub const SIDE: usize = 384;
/// Samples along a pixel's side: its edges are their mean.
const FINE: usize = 3;
/// The clear rim round the model, of the side.
const MARGIN: f64 = 0.03;
/// The groups a model's drawn shapes are in: past them, what collides.
const DRAWN: i32 = 2;
/// Where it is seen from, degrees, as `MuJoCo`'s free camera counts them:
/// off the front's right corner, a little above.
const AZIMUTH: f64 = 145.0;
const ELEVATION: f64 = -16.0;
/// The lens: the eye stands this many of the model's radius away.
const AWAY: f64 = 4.5;
/// The light: what reaches a face turned from the sun, the sun's own, and
/// how much more the sky gives a face turned up than one turned down.
const AMBIENT: f64 = 0.52;
const SUN: f64 = 0.55;
const SKY: f64 = 0.1;
/// What any paint gives back whatever its colour: the sky's light off it
/// everywhere, and the sun's shine, with how tightly that gathers. Black
/// parts keep their shape by it.
const SHEEN: f64 = 0.09;
const SHINE: f64 = 0.16;
const GATHER: i32 = 6;
/// A corner's normal is its vertex's unless that leans further than this
/// (its cosine) from its face: a hard edge stays one.
const CREASE: f64 = 0.7;
/// What glass shows where nothing stands behind it: the sky in it.
const BEHIND_GLASS: [f32; 3] = [0.78, 0.84, 0.88];
/// The texel under which a textured face is not drawn.
const CUTOUT: u8 = 128;

/// A texture, and its mean colour for a mesh with no place on it.
struct Texture {
    image: Image,
    mean: [f32; 3],
}

impl Texture {
    fn read(path: &Path) -> Option<Self> {
        let image = texture::load(path, usize::MAX).ok().filter(|i| i.width > 0 && i.height > 0)?;
        let mut sum = [0.0f64; 3];
        for p in image.rgba.as_chunks::<4>().0 {
            for c in 0..3 {
                sum[c] += f64::from(p[c]);
            }
        }
        let n = (image.width * image.height) as f64 * 255.0;
        Some(Self { mean: sum.map(|s| (s / n) as f32), image })
    }

    /// The texel under `uv`, wrapping, its first row at v 0.
    fn at(&self, uv: DVec2) -> [u8; 4] {
        let (w, h) = (self.image.width, self.image.height);
        let x = (uv.x.rem_euclid(1.0) * w as f64) as usize % w;
        let y = (uv.y.rem_euclid(1.0) * h as f64) as usize % h;
        let i = (y * w + x) * 4;
        [self.image.rgba[i], self.image.rgba[i + 1], self.image.rgba[i + 2], self.image.rgba[i + 3]]
    }
}

/// How a shape is painted.
#[derive(Clone)]
struct Look {
    rgba: [f32; 4],
    texture: Option<Arc<Texture>>,
}

/// A triangle's corner on the picture: where, one over its distance, its
/// place on the texture, the light on its colour and the shine over it.
#[derive(Clone, Copy, Default)]
struct Corner {
    at: DVec2,
    near: f64,
    uv: DVec2,
    light: f64,
    shine: f64,
}

/// The eye.
struct View {
    eye: DVec3,
    right: DVec3,
    up: DVec3,
    ahead: DVec3,
}

impl View {
    /// Looking at `centre` from [`AWAY`] of `radius`.
    fn of(centre: DVec3, radius: f64) -> Self {
        let (az, el) = (AZIMUTH.to_radians(), ELEVATION.to_radians());
        let ahead = DVec3::new(el.cos() * az.cos(), el.cos() * az.sin(), el.sin());
        let right = ahead.cross(DVec3::Z).normalize();
        Self { eye: centre - ahead * radius * AWAY, right, up: right.cross(ahead), ahead }
    }

    /// A point as the eye has it: across, up, and how far.
    fn seen(&self, p: DVec3) -> DVec3 {
        let d = p - self.eye;
        DVec3::new(d.dot(self.right), d.dot(self.up), d.dot(self.ahead))
    }

    /// Where the sun stands: over the eye's left shoulder.
    fn sun(&self) -> DVec3 {
        (self.up * 0.8 - self.ahead * 0.5 - self.right * 0.35).normalize()
    }
}

/// The samples: colour (not yet weighed by cover), cover, and nearness.
struct Canvas {
    side: usize,
    colour: Vec<[f32; 4]>,
    near: Vec<f32>,
}

impl Canvas {
    fn new(side: usize) -> Self {
        Self { side, colour: vec![[0.0; 4]; side * side], near: vec![0.0; side * side] }
    }

    /// Lay one triangle: solid, or over what is there as glass.
    fn fill(&mut self, c: &[Corner; 3], look: &Look, glass: bool) {
        let [a, b, d] = c.map(|k| k.at);
        let area = (b - a).perp_dot(d - a);
        if area.abs() < 1e-9 {
            return;
        }
        let top = self.side as f64 - 1.0;
        let span = |lo: f64, hi: f64| (lo.floor().clamp(0.0, top) as usize, hi.ceil().clamp(0.0, top) as usize);
        let (x0, x1) = span(a.x.min(b.x).min(d.x), a.x.max(b.x).max(d.x));
        let (y0, y1) = span(a.y.min(b.y).min(d.y), a.y.max(b.y).max(d.y));
        // Each corner's weight at a sample: the share of the triangle across
        // from it, linear in the picture.
        let weights = |p: DVec2| [(d - b).perp_dot(p - b) / area, (a - d).perp_dot(p - d) / area, (b - a).perp_dot(p - a) / area];
        let step = [(b.y - d.y) / area, (d.y - a.y) / area, (a.y - b.y) / area];
        for y in y0..=y1 {
            let mut w = weights(DVec2::new(x0 as f64 + 0.5, y as f64 + 0.5));
            for x in x0..=x1 {
                let here = w;
                for k in 0..3 {
                    w[k] += step[k];
                }
                if here.iter().any(|v| *v < 0.0) {
                    continue;
                }
                let near = here[0] * c[0].near + here[1] * c[1].near + here[2] * c[2].near;
                let i = y * self.side + x;
                if near as f32 <= self.near[i] {
                    continue;
                }
                // Straight on the surface, not on the picture.
                let on = [0, 1, 2].map(|k| here[k] * c[k].near / near);
                let mut colour = [look.rgba[0], look.rgba[1], look.rgba[2]];
                if let Some(texture) = &look.texture {
                    let texel = texture.at(c[0].uv * on[0] + c[1].uv * on[1] + c[2].uv * on[2]);
                    if texel[3] < CUTOUT {
                        continue;
                    }
                    for k in 0..3 {
                        colour[k] *= f32::from(texel[k]) / 255.0;
                    }
                }
                let light = (c[0].light * on[0] + c[1].light * on[1] + c[2].light * on[2]) as f32;
                let shine = (c[0].shine * on[0] + c[1].shine * on[1] + c[2].shine * on[2]) as f32;
                let lit = colour.map(|v| (v * light + shine).min(1.0));
                let was = &mut self.colour[i];
                if glass {
                    let under = if was[3] > 0.0 { [was[0], was[1], was[2]] } else { BEHIND_GLASS };
                    let a = look.rgba[3];
                    *was = [lit[0] * a + under[0] * (1.0 - a), lit[1] * a + under[1] * (1.0 - a), lit[2] * a + under[2] * (1.0 - a), 1.0];
                } else {
                    *was = [lit[0], lit[1], lit[2], 1.0];
                    self.near[i] = near as f32;
                }
            }
        }
    }

    /// The picture: each pixel its samples' mean, clear where none was laid.
    fn picture(&self) -> Image {
        let side = self.side / FINE;
        let mut rgba = Vec::with_capacity(side * side * 4);
        for y in 0..side {
            for x in 0..side {
                let (mut sum, mut cover) = ([0.0f32; 3], 0.0f32);
                for j in 0..FINE {
                    let row = (y * FINE + j) * self.side + x * FINE;
                    for s in &self.colour[row..row + FINE] {
                        for k in 0..3 {
                            sum[k] += s[k] * s[3];
                        }
                        cover += s[3];
                    }
                }
                let byte = |v: f32| (v * 255.0).round().clamp(0.0, 255.0) as u8;
                let mean = sum.map(|s| if cover > 0.0 { byte(s / cover) } else { 0 });
                rgba.extend([mean[0], mean[1], mean[2], byte(cover / (FINE * FINE) as f32)]);
            }
        }
        Image { width: side, height: side, rgba }
    }
}

/// A drawn shape's triangles in the world, each with its corners' normals.
struct Placed {
    points: Vec<DVec3>,
    uvs: Vec<[f32; 2]>,
    faces: Vec<[u32; 3]>,
    /// A corner each: of face `f`, at `3 * f + k`.
    normals: Vec<DVec3>,
}

impl Placed {
    /// `mesh` where `geom` puts it, with the normals its file carries (one a
    /// position, as the cut writes them) or, with none, its own.
    fn of(geom: &Geom, (mesh, written): &(Mesh, Vec<[f32; 3]>), scale: DVec3) -> Self {
        let points: Vec<DVec3> = mesh.positions.iter().map(|p| geom.world.point(DVec3::from(p.map(f64::from)) * scale)).collect();
        // A face's normal, as long as twice its area, so a vertex's leans to
        // its larger faces.
        let flat: Vec<DVec3> = mesh
            .faces
            .iter()
            .map(|f| {
                let [a, b, c] = f.map(|i| points[i as usize]);
                (b - a).cross(c - a)
            })
            .collect();
        let mut smooth = vec![DVec3::ZERO; points.len()];
        for (f, n) in mesh.faces.iter().zip(&flat) {
            for i in f {
                smooth[*i as usize] += *n;
            }
        }
        if written.len() == points.len() {
            // Scaled unevenly, a normal turns the other way to its face.
            smooth = written.iter().map(|n| geom.world.rot * (DVec3::from(n.map(f64::from)) / scale)).collect();
        }
        let normals = mesh
            .faces
            .iter()
            .zip(&flat)
            .flat_map(|(f, n)| {
                let n = n.normalize_or_zero();
                f.map(|i| {
                    let s = smooth[i as usize].normalize_or_zero();
                    // A mirrored mesh's faces wind the other way.
                    let s = if s.dot(n) < 0.0 { -s } else { s };
                    if s.dot(n) > CREASE { s } else { n }
                })
            })
            .collect();
        let uvs = if mesh.uvs.len() == mesh.positions.len() { mesh.uvs.clone() } else { Vec::new() };
        Self { points, uvs, faces: mesh.faces.clone(), normals }
    }
}

/// The file a mesh is drawn from: the model names the one its physics
/// compiles, and the same file under `full_detail/` is what is shown.
fn shown(file: &Path) -> PathBuf {
    file.iter().map(|c| if c == "downscaled" { std::ffi::OsStr::new("full_detail") } else { c }).collect()
}

/// How a model is stood before the eye.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Stand {
    /// As it is written: a machine on its wheels or tracks, its front along
    /// +X.
    Machine,
    /// A tool, written in its input's frame: stood as a machine carries it,
    /// by the rotation of that frame onto the canonical attacher frame
    /// ([`crate::catalog::Catalog::pack_frame`]), and seen from the side
    /// that shows more of its inside (a bucket's mouth, not its back).
    Tool([f64; 4]),
}

/// The canonical attacher frame (X to the machine's right, Y down, Z ahead)
/// in the world a machine stands in (X ahead, Y to its left, Z up).
const CARRIED: DMat3 = DMat3::from_cols(DVec3::NEG_Y, DVec3::NEG_Z, DVec3::X);
/// How much further behind its middle a tool must show from its back for
/// that side to be the one drawn, in its radius.
const INSIDE: f64 = 0.05;

/// Move every shape: turned, then shifted.
fn carry(shapes: &mut [(Placed, Look)], by: Pose) {
    for (shape, _) in shapes {
        shape.points.iter_mut().for_each(|p| *p = by.point(*p));
        shape.normals.iter_mut().for_each(|n| *n = by.rot * *n);
    }
}

/// Turn every shape about the world's origin.
fn turn(shapes: &mut [(Placed, Look)], by: DQuat) {
    carry(shapes, Pose { pos: DVec3::ZERO, rot: by });
}

/// The box round every shape.
fn bounds(shapes: &[(Placed, Look)]) -> (DVec3, DVec3) {
    let points = shapes.iter().flat_map(|(shape, _)| &shape.points);
    points.fold((DVec3::MAX, DVec3::MIN), |(lo, hi), p| (lo.min(*p), hi.max(*p)))
}

/// Lay the shapes on a canvas, cut square to them; with it, how far behind
/// their middle what is seen lies on the whole, in their radius.
fn lay(shapes: &[(Placed, Look)]) -> (Canvas, f64) {
    let (lo, hi) = bounds(shapes);
    let radius = ((hi - lo) / 2.0).length().max(1e-6);
    let view = View::of((lo + hi) / 2.0, radius);
    // Cut square to it: what the eye has of it, middle on middle.
    let flat = |p: &DVec3| {
        let s = view.seen(*p);
        DVec2::new(s.x, s.y) / s.z
    };
    let seen = shapes.iter().flat_map(|(shape, _)| shape.points.iter().map(flat));
    let (lo, hi) = seen.fold((DVec2::MAX, DVec2::MIN), |(lo, hi), p| (lo.min(p), hi.max(p)));
    let side = SIDE * FINE;
    let scale = side as f64 * (1.0 - 2.0 * MARGIN) / (hi - lo).max_element().max(1e-9);
    let (middle, half) = ((lo + hi) / 2.0, side as f64 / 2.0);
    let sun = view.sun();
    let light = |n: DVec3| AMBIENT + SUN * n.dot(sun).max(0.0) + SKY * n.z;
    // The sky off any face, and the sun off one turned halfway between it
    // and the eye.
    let shine = |n: DVec3, p: DVec3| SHEEN * (1.0 + n.z) / 2.0 + SHINE * n.dot((sun + (view.eye - p).normalize()).normalize()).max(0.0).powi(GATHER);

    let mut canvas = Canvas::new(side);
    for glass in [false, true] {
        for (shape, look) in shapes.iter().filter(|(_, look)| (look.rgba[3] < 0.99) == glass) {
            for (f, face) in shape.faces.iter().enumerate() {
                let p = face.map(|i| shape.points[i as usize]);
                // Either side of a face is drawn, lit as the side seen.
                let turned = (p[1] - p[0]).cross(p[2] - p[0]).dot(view.eye - p[0]) < 0.0;
                let corners: [Corner; 3] = std::array::from_fn(|k| {
                    let seen = view.seen(p[k]);
                    let at = (DVec2::new(seen.x, seen.y) / seen.z - middle) * scale;
                    let n = shape.normals[3 * f + k];
                    let n = if turned { -n } else { n };
                    Corner {
                        at: DVec2::new(half + at.x, half - at.y),
                        near: 1.0 / seen.z,
                        uv: shape.uvs.get(face[k] as usize).map_or(DVec2::ZERO, |uv| DVec2::new(f64::from(uv[0]), f64::from(uv[1]))),
                        light: light(n),
                        shine: shine(n, p[k]),
                    }
                });
                canvas.fill(&corners, look, glass);
            }
        }
    }
    let solid = canvas.near.iter().filter(|n| **n > 0.0);
    let (far, count) = solid.fold((0.0, 0_usize), |(far, count), n| (far + 1.0 / f64::from(*n), count + 1));
    let behind = (far / count.max(1) as f64 - radius * AWAY) / radius;
    (canvas, behind)
}

/// What a model is drawn with, where it is written.
fn shapes(model: &Model) -> Vec<(Placed, Look)> {
    let drawn: Vec<&Geom> = model.geoms.iter().filter(|g| g.group <= DRAWN && g.shape == Shape::Mesh).collect();
    let mut meshes: HashMap<&str, (Mesh, Vec<[f32; 3]>)> = HashMap::new();
    let mut textures: HashMap<&PathBuf, Option<Arc<Texture>>> = HashMap::new();
    for g in &drawn {
        let Some((name, asset)) = g.mesh.as_deref().and_then(|m| Some((m, model.meshes.get(m)?))) else { continue };
        if !meshes.contains_key(name)
            && let Ok(mesh) = Mesh::load_with_normals(&shown(&asset.file)).or_else(|_| Mesh::load_with_normals(&asset.file))
        {
            meshes.insert(name, mesh);
        }
        if let Some(file) = g.material.as_ref().and_then(|m| model.materials.get(m)?.texture.as_ref()) {
            textures.entry(file).or_insert_with(|| Texture::read(file).map(Arc::new));
        }
    }
    let shape = |g: &&Geom| {
        let name = g.mesh.as_deref()?;
        let shape = Placed::of(g, meshes.get(name)?, model.meshes.get(name)?.scale);
        let material = g.material.as_ref().and_then(|m| model.materials.get(m));
        let texture = material.and_then(|m| textures.get(m.texture.as_ref()?)?.clone());
        let mut rgba = g.rgba.or_else(|| material.map(|m| m.rgba)).unwrap_or([0.5, 0.5, 0.5, 1.0]).map(|v| v as f32);
        // A texture the mesh has no place on: its mean.
        let texture = match texture {
            Some(t) if shape.uvs.is_empty() => {
                rgba.iter_mut().zip(t.mean).for_each(|(c, mean)| *c *= mean);
                None
            }
            other => other,
        };
        Some((shape, Look { rgba, texture }))
    };
    drawn.iter().filter_map(shape).collect()
}

/// Where machines' pictures go under the assets, and tools'.
const MACHINES: &str = "icons";
const TOOLS: &str = "thumbs";

/// A tool a machine is drawn carrying, as a simulator hangs it: the tool's
/// input site on the machine's mount site, each frame turned onto the
/// canonical attacher frame by its pack's rotation.
#[derive(Clone, Debug, PartialEq)]
pub struct Carried {
    /// The tool's model, under the assets, and its root body.
    pub model: String,
    pub root: String,
    pub mount: String,
    pub input: String,
    pub mount_frame: [f64; 4],
    pub input_frame: [f64; 4],
}

impl Carried {
    /// The tool's shapes where `machine` carries them; none if a site or
    /// the tool's model is not there.
    fn shapes(&self, out: &Path, machine: &Model) -> Option<Vec<(Placed, Look)>> {
        let tool = Model::load(&out.join(&self.model)).ok()?;
        let back = |p: Pose| Pose { rot: p.rot.inverse(), pos: -(p.rot.inverse() * p.pos) };
        let turn = |[w, x, y, z]: [f64; 4]| DQuat::from_xyzw(x, y, z, w).normalize();
        let from_root = back(tool.bodies[tool.body(&self.root)?].world);
        // The tool's root in the mount's frame: its input undone, between
        // the two frames' turns.
        let input = back(from_root.then(tool.site(&self.input)?.world));
        let fix = turn(self.mount_frame) * turn(self.input_frame).inverse();
        let hung = machine.site(&self.mount)?.world.then(Pose { pos: fix * input.pos, rot: fix * input.rot });
        let mut shapes = shapes(&tool);
        carry(&mut shapes, hung.then(from_root));
        Some(shapes)
    }
}

/// A picture to draw of what a build wrote, both paths under its assets.
#[derive(Clone, Debug, PartialEq)]
pub struct Picture {
    pub model: String,
    pub png: String,
    pub stand: Stand,
    pub carries: Option<Carried>,
}

impl Picture {
    /// A machine's, `icons/<name>.png`.
    #[must_use]
    pub fn machine(model: &str, name: &str, carries: Option<Carried>) -> Self {
        Self { model: model.to_owned(), png: format!("{MACHINES}/{name}.png"), stand: Stand::Machine, carries }
    }

    /// A tool's, `thumbs/<id>.png`.
    #[must_use]
    pub fn tool(model: &str, id: &str, stand: Stand) -> Self {
        Self { model: model.to_owned(), png: format!("{TOOLS}/{id}.png"), stand, carries: None }
    }

    /// The picture, of the model at the pose it is written in.
    ///
    /// # Errors
    /// The model cannot be read, or nothing of it is drawn.
    pub fn image(&self, out: &Path) -> Result<Image> {
        let xml = out.join(&self.model);
        let model = Model::load(&xml)?;
        let mut shapes = shapes(&model);
        shapes.extend(self.carries.iter().filter_map(|c| c.shapes(out, &model)).flatten());
        let (lo, hi) = bounds(&shapes);
        ensure!(lo.cmple(hi).all(), "{}: nothing of it is drawn", xml.display());
        let Stand::Tool([w, x, y, z]) = self.stand else { return Ok(lay(&shapes).0.picture()) };
        turn(&mut shapes, DQuat::from_mat3(&CARRIED) * DQuat::from_xyzw(x, y, z, w).normalize().inverse());
        let (front, behind) = lay(&shapes);
        turn(&mut shapes, DQuat::from_rotation_z(std::f64::consts::PI));
        let (back, more) = lay(&shapes);
        Ok(if more > behind + INSIDE { back } else { front }.picture())
    }

    /// Draw it into its PNG.
    ///
    /// # Errors
    /// What [`Self::image`] meets, or the file cannot be written.
    pub fn write(&self, out: &Path) -> Result<()> {
        let (image, png) = (self.image(out)?, out.join(&self.png));
        if let Some(dir) = png.parent() {
            std::fs::create_dir_all(dir).with_context(|| format!("create {}", dir.display()))?;
        }
        // Replaced, never written through: the tree may be a linked copy.
        let _ = std::fs::remove_file(&png);
        image.save(&png)
    }
}

/// Draw each of `pictures` under `out`; how many came out. One that cannot
/// be drawn is said and left out: its model is whole without it.
pub fn draw(out: &Path, pictures: &[Picture]) -> usize {
    let drawn = pictures.par_iter().filter(|p| p.write(out).inspect_err(|e| eprintln!("no picture {}: {e:#}", p.png)).is_ok());
    drawn.count()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A red block's model under `dir`, its mesh at `scale`.
    fn block(dir: &Path, name: &str, scale: &str) -> Picture {
        let corners: Vec<[f32; 3]> = (0..8).map(|k| [k & 1, k >> 1 & 1, k >> 2].map(|bit| if bit == 0 { -0.5 } else { 0.5 })).collect();
        let faces = [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]];
        Mesh { positions: corners, uvs: Vec::new(), faces: faces.to_vec() }.save(&dir.join("downscaled/block.msh")).expect("a mesh");
        let model = format!(
            r#"<mujoco><compiler angle="radian" meshdir="downscaled"/>
            <asset><material name="red" rgba="0.9 0.1 0.1 1"/><mesh name="block" file="block.msh" scale="{scale}"/></asset>
            <worldbody><body><geom type="mesh" mesh="block" material="red" group="1"/></body></worldbody></mujoco>"#
        );
        std::fs::write(dir.join(format!("{name}.xml")), model).expect("a model");
        Picture::machine(&format!("{name}.xml"), name, None)
    }

    #[test]
    fn a_model_is_pictured_alone_in_its_paint_under_its_name() {
        let dir = std::env::temp_dir().join(format!("machines-picture-{}", std::process::id()));
        let (picture, mirrored) = (block(&dir, "block", "1 1 1"), block(&dir, "mirrored", "-1 1 1"));
        assert_eq!(draw(&dir, std::slice::from_ref(&picture)), 1);
        let image = texture::load(&dir.join("icons/block.png"), usize::MAX).expect("its picture");
        assert_eq!((image.width, image.height), (SIDE, SIDE));
        let at = |x: usize, y: usize| <[u8; 4]>::try_from(&image.rgba[(y * SIDE + x) * 4..][..4]).expect("a pixel");
        assert_eq!(at(0, 0)[3], 0, "clear round it");
        let [r, g, b, a] = at(SIDE / 2, SIDE / 2);
        assert!(a == 255 && r > 120 && g < 80 && b < 80, "red in its middle, not {r} {g} {b} {a}");
        // Cut square to it: it reaches the rim on every side.
        let drawn: Vec<(usize, usize)> = (0..SIDE * SIDE).map(|i| (i % SIDE, i / SIDE)).filter(|&(x, y)| at(x, y)[3] > 127).collect();
        let reach = |pick: fn(&(usize, usize)) -> usize| (drawn.iter().map(pick).min().unwrap_or(SIDE), drawn.iter().map(pick).max().unwrap_or(0));
        let rim = SIDE / 20;
        assert!(reach(|p| p.0).0 < rim && reach(|p| p.0).1 > SIDE - rim || reach(|p| p.1).0 < rim && reach(|p| p.1).1 > SIDE - rim);
        // A mirrored part, wound the other way, is lit as the plain one.
        let (plain, mirrored) = (picture.image(&dir).expect("its picture").rgba, mirrored.image(&dir).expect("its picture").rgba);
        let apart = plain.iter().zip(&mirrored).map(|(a, b)| a.abs_diff(*b)).max();
        assert!(apart < Some(8), "{apart:?} apart");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_machine_carries_the_first_bucket_of_its_own_pack() {
        use crate::catalog::{Catalog, MachineRow};
        use crate::tool::{BucketRow, Port, ToolRow};
        let port = |site: &str| Port { joint_type: "wheelLoader".into(), sub_types: Vec::new(), site: site.into(), tips: false };
        let tool = |id: &str, pack: &str, bucket: bool| ToolRow {
            id: id.into(),
            pack: pack.into(),
            label: String::new(),
            file: format!("fs/{pack}/{id}.xml"),
            root: format!("{id}_root"),
            inputs: vec![port("input")],
            outputs: Vec::new(),
            joints: Vec::new(),
            bucket: bucket.then(|| BucketRow { source: String::new(), width: 1.0 }),
            blade: false,
            own: false,
        };
        let machine = |stem: &str, pack: &str, frame: [f64; 4]| MachineRow {
            stem: stem.into(),
            base: stem.into(),
            file: format!("{stem}.xml"),
            coupler: None,
            pack: pack.into(),
            frame,
            mounts: vec![port("mount")],
            own_tools: false,
        };
        let turned = [0.5, -0.5, 0.5, 0.5];
        let catalog = Catalog {
            machines: vec![machine("loader", "pack/loader", turned), machine("bare", "other", [1.0, 0.0, 0.0, 0.0])],
            tools: vec![tool("fork", "pack", false), tool("shovel", "pack", true), tool("spade", "elsewhere", true)],
        };
        let carried = catalog.own_bucket("loader").expect("its shovel");
        assert_eq!((carried.model.as_str(), carried.mount.as_str(), carried.input.as_str()), ("fs/pack/shovel.xml", "mount", "input"));
        assert_eq!((carried.mount_frame, carried.input_frame), (turned, turned));
        assert_eq!(catalog.own_bucket("bare"), None);
    }
}
