//! What every class of machine builds with: a tree of bodies in world frames,
//! the mod's art claimed node by node onto them, and the finished MJCF.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::path::Path;

use anyhow::{Context, Result, anyhow};
use i3d_to_mjcf::art::{self, Piece};
use i3d_to_mjcf::i3d::{NodeId, NodeKind};
use i3d_to_mjcf::math::{Frame, affine_z_up, z_up};
use i3d_to_mjcf::rig::slug;
use i3d_to_mjcf::Loaded;
use glam::{DAffine3, DQuat, DVec3};

use crate::Machine;
use crate::el::El;
use crate::mesh::Mesh;
use crate::paint::Paint;

/// Fraction of triangles a downscaled mesh keeps.
const DEFAULT_DETAIL: f64 = 0.25;
/// Thinnest a piece may be and still set a body's mass box, metres.
const THIN: f64 = 0.02;
const MAD_K: f64 = 4.0;
const MAD_FLOOR: f64 = 0.75;
/// A body with no art still has this much size.
const MIN_EXTENT: f64 = 0.2;

/// `{:.5}` of each component.
#[must_use]
pub fn v3(v: DVec3) -> String {
    format!("{:.5} {:.5} {:.5}", v.x, v.y, v.z)
}

/// MJCF's `w x y z`.
#[must_use]
pub fn quat(q: DQuat) -> String {
    format!("{:.6} {:.6} {:.6} {:.6}", q.w, q.x, q.y, q.z)
}

/// A rotation with local +X along `x`, and +Y as near `y_ref` as it can be.
#[must_use]
pub fn along(x: DVec3, y_ref: DVec3) -> DQuat {
    let x = x.try_normalize().unwrap_or(DVec3::X);
    let reference = if x.dot(y_ref).abs() > 0.95 { DVec3::Z } else { y_ref };
    let z = x.cross(reference).normalize();
    let y = z.cross(x);
    DQuat::from_mat3(&glam::DMat3::from_cols(x, y, x.cross(y))).normalize()
}

/// Six decimals, or as it is for a value they would round to nothing.
fn small(value: f64) -> String {
    if value.abs() < 1e-3 { format!("{value:e}") } else { format!("{value:.6}") }
}

/// A body's mass properties, in its own frame.
#[derive(Clone, Copy, Debug)]
pub struct Inertial {
    pub pos: DVec3,
    pub mass: f64,
    pub diagonal: DVec3,
}

impl Inertial {
    /// A solid box of `mass` filling `lo..hi`.
    #[must_use]
    pub fn solid_box(mass: f64, lo: DVec3, hi: DVec3) -> Self {
        let s = (hi - lo).max(DVec3::splat(MIN_EXTENT));
        let k = mass / 12.0;
        Self {
            pos: (lo + hi) * 0.5,
            mass,
            diagonal: DVec3::new(k * (s.y * s.y + s.z * s.z), k * (s.x * s.x + s.z * s.z), k * (s.x * s.x + s.y * s.y)),
        }
    }

    fn el(&self) -> El {
        El::new("inertial")
            .with("pos", v3(self.pos))
            .with("mass", small(self.mass))
            .with(
                "diaginertia",
                format!("{} {} {}", small(self.diagonal.x), small(self.diagonal.y), small(self.diagonal.z)),
            )
    }
}

/// One body of the machine being built.
#[derive(Debug)]
pub struct Body {
    pub name: String,
    pub parent: Option<usize>,
    pub world: Frame,
    pub inertial: Option<Inertial>,
    /// Joints, sites, cameras and primitive geoms, in order.
    pub items: Vec<El>,
    /// Drawn art, by material.
    pub art: BTreeMap<String, Mesh>,
    /// A turn its MJCF frame carries that its art and children do not: they
    /// stay as the mod has them, and the whole is built turned.
    pub turn: Option<DQuat>,
}

/// A piece of art placed relative to the body collecting it.
#[derive(Clone, Copy, Debug)]
pub struct Placed {
    pub piece: usize,
    pub lo: DVec3,
    pub hi: DVec3,
    /// A lamp housing the importer stands in for: drawn, never weighed.
    pub fitting: bool,
}

/// What a build wrote.
#[derive(Clone, Debug)]
pub struct Built {
    pub name: String,
    pub bodies: usize,
    pub meshes: usize,
    pub full_triangles: usize,
    pub triangles: usize,
    /// Its row in the tool catalog, if tools hang on it.
    pub row: Option<crate::catalog::MachineRow>,
    /// Its row as a tool, for a machine that is one.
    pub tool_row: Option<crate::tool::ToolRow>,
}

/// A machine under construction.
pub struct Forge<'a> {
    pub machine: &'a Machine,
    pub loaded: &'a Loaded,
    /// The folder of unpacked mods, and FS's data folders.
    pub mods: &'a Path,
    pub data: Vec<std::path::PathBuf>,
    pub out: &'a Path,
    /// Every node's world placement, Z up.
    pub world: Vec<DAffine3>,
    pub frames: Vec<Frame>,
    /// Every node as the mod draws it, where the build posed the scene
    /// before building (a rear tool carried, [`crate::ripper::carry`]);
    /// empty where it did not.
    pub drawn: Vec<Frame>,
    pub visible: Vec<bool>,
    /// Nodes that own a body: a sweep of art stops at them.
    pub claimed: HashSet<NodeId>,
    /// Node → the body it rides, for what hangs off it.
    pub owners: HashMap<NodeId, String>,
    /// Shapes drawn as skins, not on one body.
    pub skinned: HashSet<NodeId>,
    pub pieces: Vec<Piece>,
    by_home: HashMap<NodeId, Vec<usize>>,
    pub bodies: Vec<Body>,
    index: HashMap<String, usize>,
    /// Top-level bodies that are not the machine: mocaps, belt shoes.
    pub worldbody: Vec<El>,
    pub equality: Vec<El>,
    pub tendon: Vec<El>,
    pub actuator: Vec<El>,
    pub contact: Vec<El>,
    pub sensor: Vec<El>,
    /// `<custom>` numerics: figures earth-sim reads by name.
    pub custom: Vec<El>,
    /// Extra `<asset>` entries, and a `<deformable>` when it has skins.
    pub assets: Vec<El>,
    pub deformable: Vec<El>,
    pub paint: Paint,
    /// What tools it offers to hang on, and how its pack's frames line up.
    pub ports: Vec<crate::tool::Port>,
    pub frame_fix: Option<[f64; 4]>,
    collision_count: usize,
    /// What each rule set and from what, for the doctor.
    pub notes: Vec<crate::doctor::provenance::Note>,
    /// What each rule sized an unstated value for, for the doctor to
    /// recompute.
    pub requirements: Vec<crate::doctor::provenance::Requirement>,
}

impl<'a> Forge<'a> {
    /// Ready to build `machine` from its assembled mod.
    ///
    /// # Errors
    /// A texture cannot be read or written.
    pub fn new(
        machine: &'a Machine,
        loaded: &'a Loaded,
        mods: &'a Path,
        data: &[std::path::PathBuf],
        out: &'a Path,
    ) -> Result<Self> {
        let shift = machine.origin_shift.map_or(DVec3::ZERO, DVec3::from_array);
        let world: Vec<DAffine3> = loaded
            .scene
            .worlds()
            .into_iter()
            .map(|a| {
                let mut a = affine_z_up(a);
                a.translation += shift;
                a
            })
            .collect();
        let frames = world.iter().copied().map(Frame::rigid).collect();
        let pieces = art::gather(&loaded.scene, &loaded.shapes, &world);
        let mut by_home: HashMap<NodeId, Vec<usize>> = HashMap::new();
        for (i, piece) in pieces.iter().enumerate() {
            by_home.entry(piece.home).or_default().push(i);
        }
        let paint = Paint::new(machine, loaded, data, out)?;
        Ok(Self {
            machine,
            loaded,
            mods,
            data: data.to_vec(),
            out,
            world,
            frames,
            drawn: Vec::new(),
            visible: loaded.scene.visibility(),
            claimed: HashSet::new(),
            owners: HashMap::new(),
            skinned: HashSet::new(),
            pieces,
            by_home,
            bodies: Vec::new(),
            index: HashMap::new(),
            worldbody: Vec::new(),
            equality: Vec::new(),
            tendon: Vec::new(),
            actuator: Vec::new(),
            contact: Vec::new(),
            sensor: Vec::new(),
            custom: Vec::new(),
            assets: Vec::new(),
            deformable: Vec::new(),
            paint,
            ports: Vec::new(),
            frame_fix: None,
            collision_count: 0,
            notes: Vec::new(),
            requirements: Vec::new(),
        })
    }

    /// Say what `rule` set on `part`, and from what.
    pub fn note(&mut self, rule: &str, part: &str, set: impl Into<String>, from: impl Into<String>) {
        self.notes.push(crate::doctor::provenance::Note { rule: rule.into(), part: part.into(), set: set.into(), from: from.into() });
    }

    /// Say what `rule` sized on `part` for ([`crate::doctor::provenance::Requirement`]).
    pub fn require(&mut self, r: crate::doctor::provenance::Requirement) {
        self.requirements.push(r);
    }

    /// An FS node: a mapping id, an index path or a unique name.
    ///
    /// # Errors
    /// No such node.
    pub fn node(&self, name: &str) -> Result<NodeId> {
        self.loaded
            .vehicle
            .node(&self.loaded.scene, name)
            .ok_or_else(|| anyhow!("{}: no node `{name}`", self.machine.name))
    }

    /// As [`Self::node`], preferring a shape's own unique name over a mapping
    /// (some mods alias two ids onto one path).
    ///
    /// # Errors
    /// No such node.
    pub fn named(&self, name: &str) -> Result<NodeId> {
        let scene = &self.loaded.scene;
        let mut hits = (0..scene.nodes.len()).filter(|&i| scene.nodes[i].name == name);
        match (hits.next(), hits.next()) {
            (Some(i), None) => Ok(NodeId(i as u32)),
            _ => self.node(name),
        }
    }

    #[must_use]
    pub fn frame(&self, id: NodeId) -> Frame {
        self.frames[id.index()]
    }

    /// The scene's worlds as the mod draws them (FS's, Y up), before the
    /// build posed it: [`Self::drawn`].
    pub fn set_drawn(&mut self, worlds: &[DAffine3]) {
        let shift = self.machine.origin_shift.map_or(DVec3::ZERO, DVec3::from_array);
        self.drawn = worlds
            .iter()
            .map(|&a| {
                let mut a = affine_z_up(a);
                a.translation += shift;
                Frame::rigid(a)
            })
            .collect();
    }

    /// The move, world, that takes what rides `id` from where the build
    /// posed it back to where the mod draws it.
    #[must_use]
    pub fn to_drawn(&self, id: NodeId) -> Frame {
        self.drawn.get(id.index()).map_or(Frame::IDENTITY, |d| d.then(self.frames[id.index()].inverse()))
    }

    #[must_use]
    pub fn pos(&self, id: NodeId) -> DVec3 {
        self.frames[id.index()].pos
    }

    /// The body a node rides: its nearest owned ancestor, else the chassis.
    #[must_use]
    pub fn owner_of(&self, mut node: NodeId) -> String {
        loop {
            if let Some(body) = self.owners.get(&node) {
                return body.clone();
            }
            match self.loaded.scene.node(node).parent {
                Some(p) => node = p,
                None => return "chassis_tilt".to_owned(),
            }
        }
    }

    /// Add a body.
    pub fn add_body(&mut self, name: &str, parent: Option<usize>, world: Frame) -> usize {
        let index = self.bodies.len();
        self.bodies.push(Body {
            name: name.to_owned(),
            parent,
            world,
            inertial: None,
            items: Vec::new(),
            art: BTreeMap::new(),
            turn: None,
        });
        self.index.insert(name.to_owned(), index);
        index
    }

    #[must_use]
    pub fn body(&self, name: &str) -> Option<usize> {
        self.index.get(name).copied()
    }

    /// The art of `root` and all below it that no other body has claimed,
    /// measured in `anchor`.
    #[must_use]
    pub fn collect(&self, root: NodeId, anchor: Frame, collision: bool) -> Vec<Placed> {
        if !collision && !self.visible[root.index()] {
            return Vec::new();
        }
        let mut out = Vec::new();
        self.visit(root, root, anchor, collision, &mut out);
        out
    }

    fn visit(&self, id: NodeId, root: NodeId, anchor: Frame, collision: bool, out: &mut Vec<Placed>) {
        let node = self.loaded.scene.node(id);
        if id != root && self.claimed.contains(&id) {
            return;
        }
        if self.machine.hidden.contains(&node.name) {
            return;
        }
        if id != root && !collision && !node.visible {
            return;
        }
        for &i in self.by_home.get(&id).into_iter().flatten() {
            let piece = &self.pieces[i];
            if piece.collision != collision || self.skinned.contains(&piece.node) {
                continue;
            }
            if !collision && !self.visible[piece.node.index()] {
                continue;
            }
            let (lo, hi) = self.bounds(piece, anchor);
            let fitting = i3d_to_mjcf::assembly::is_stand_in(&self.loaded.scene, piece.node);
            out.push(Placed { piece: i, lo, hi, fitting });
        }
        for &child in &node.children {
            self.visit(child, root, anchor, collision, out);
        }
    }

    /// A piece's box in its own node's axes, turned into `anchor`.
    fn bounds(&self, piece: &Piece, anchor: Frame) -> (DVec3, DVec3) {
        let own = self.frames[piece.home.index()];
        let (mut lo, mut hi) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
        for p in &piece.positions {
            let at = own.local_point(*p);
            lo = lo.min(at);
            hi = hi.max(at);
        }
        let turn = anchor.relative(own);
        let (mut a, mut b) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
        for k in 0..8 {
            let corner = DVec3::new(
                if k & 1 == 0 { lo.x } else { hi.x },
                if k & 2 == 0 { lo.y } else { hi.y },
                if k & 4 == 0 { lo.z } else { hi.z },
            );
            let at = turn.point(corner);
            a = a.min(at);
            b = b.max(at);
        }
        (a, b)
    }

    /// The colour most of the art at `root` and below is painted, shown or
    /// not, by area, where its material states one.
    #[must_use]
    pub fn most_paint(&self, root: NodeId) -> Option<[f64; 3]> {
        let (scene, shapes) = (&self.loaded.scene, &self.loaded.shapes);
        let mut areas: BTreeMap<(u32, u8), f64> = BTreeMap::new();
        let mut stack = vec![root];
        while let Some(id) = stack.pop() {
            let node = scene.node(id);
            stack.extend(node.children.iter().copied());
            let Some(shape) = node.shape.and_then(|s| shapes.by_id.get(&s)).filter(|_| node.kind == NodeKind::Shape && !node.non_renderable) else {
                continue;
            };
            let at = |i: u32| DVec3::from(shape.positions[i as usize].map(f64::from));
            for (slot, &(first, count)) in shape.subsets.iter().enumerate() {
                let Some(&material) = node.materials.get(slot).or_else(|| node.materials.first()) else {
                    continue;
                };
                let faces = shape.indices.get(first as usize..(first + count) as usize).unwrap_or_default();
                for t in faces.as_chunks::<3>().0 {
                    // A `colorMask` face names its colour in its first
                    // vertex's texture coordinate, as the importer reads it.
                    let color = match shape.uvs.as_ref().and_then(|u| u.get(t[0] as usize)) {
                        Some(&[u, v]) if v < 0.0 => (u.max(0.0) as u8).min(7),
                        _ => 8,
                    };
                    let area = (at(t[1]) - at(t[0])).cross(at(t[2]) - at(t[0])).length();
                    *areas.entry((material, color)).or_default() += area;
                }
            }
        }
        let ((material, color), _) = areas.into_iter().max_by(|a, b| a.1.total_cmp(&b.1))?;
        self.paint.stated(material, color)
    }

    /// The first shape at `root` or below, shown or not.
    #[must_use]
    pub fn first_shape(&self, root: NodeId) -> Option<NodeId> {
        let scene = &self.loaded.scene;
        let mut stack = vec![root];
        while let Some(id) = stack.pop() {
            if scene.node(id).kind == NodeKind::Shape {
                return Some(id);
            }
            stack.extend(scene.node(id).children.iter().rev().copied());
        }
        None
    }

    /// The mesh of every shape at `root` and below, shown or not: a mod's own
    /// belt is hidden for the links built in its place, and is still the
    /// chain as its maker drew it.
    #[must_use]
    pub fn mesh_shown_or_not(&self, root: NodeId) -> (Vec<DVec3>, Vec<[u32; 3]>) {
        let (scene, shapes) = (&self.loaded.scene, &self.loaded.shapes);
        let (mut points, mut faces) = (Vec::new(), Vec::new());
        let mut stack = vec![root];
        while let Some(id) = stack.pop() {
            let node = scene.node(id);
            if node.kind == NodeKind::Shape && !node.non_renderable {
                if let Some(shape) = node.shape.and_then(|s| shapes.by_id.get(&s)) {
                    let (place, base) = (self.world[id.index()], points.len() as u32);
                    points.extend(shape.positions.iter().map(|&[x, y, z]| place.transform_point3(z_up(DVec3::new(f64::from(x), f64::from(y), f64::from(z))))));
                    // A mirrored shape's triangles wound back, as the art's are.
                    let mirrored = place.matrix3.determinant() < 0.0;
                    faces.extend(shape.indices.as_chunks::<3>().0.iter().map(|t| {
                        let t = t.map(|i| i + base);
                        if mirrored { [t[0], t[2], t[1]] } else { t }
                    }));
                }
            }
            stack.extend(node.children.iter().copied());
        }
        (points, faces)
    }

    /// Every drawn vertex of `root` and below, but for subtrees named `skip`.
    #[must_use]
    pub fn points(&self, root: NodeId, skip: &[String]) -> Vec<DVec3> {
        let scene = &self.loaded.scene;
        let mut out = Vec::new();
        let mut stack = vec![root];
        while let Some(id) = stack.pop() {
            let node = scene.node(id);
            if skip.contains(&node.name) || self.machine.hidden.contains(&node.name) {
                continue;
            }
            for &i in self.by_home.get(&id).into_iter().flatten() {
                let piece = &self.pieces[i];
                if !piece.collision && self.visible[piece.node.index()] {
                    out.extend_from_slice(&piece.positions);
                }
            }
            stack.extend(node.children.iter().copied());
        }
        out
    }

    /// The faces of a shape's pieces whose centre's Y passes `keep`, drawn on
    /// `body`: one mesh shared by parts that move apart.
    pub fn dress_faces(&mut self, body: usize, node: NodeId, fallback: &str, keep: &dyn Fn(f64) -> bool) {
        let frame = self.bodies[body].world;
        let name = self.loaded.scene.node(node).name.clone();
        for i in 0..self.pieces.len() {
            if self.pieces[i].node != node || self.pieces[i].collision {
                continue;
            }
            let piece = &self.pieces[i];
            let faces: Vec<[u32; 3]> = piece
                .faces
                .iter()
                .copied()
                .filter(|f| keep(f.iter().map(|&v| piece.positions[v as usize].y).sum::<f64>() / 3.0))
                .collect();
            if faces.is_empty() {
                continue;
            }
            let positions: Vec<[f32; 3]> =
                piece.positions.iter().map(|v| frame.local_point(*v).as_vec3().to_array()).collect();
            let uvs = piece.uvs.clone();
            let id = piece.material;
            let slot = self.pieces[i].color_slot;
            let material = self.paint.material(id, slot, fallback, &name);
            self.bodies[body].art.entry(material).or_default().extend(&positions, &uvs, &faces);
        }
    }

    /// A shape's name as the inertia-skip lists give it.
    #[must_use]
    pub fn shape_label(&self, piece: &Piece) -> String {
        let scene = &self.loaded.scene;
        let shape = scene.node(piece.node).shape.and_then(|s| self.loaded.shapes.by_id.get(&s));
        let Some(shape) = shape else { return String::new() };
        if shape.subsets.len() > 1 {
            format!("{}_s{}", shape.name, piece.slot)
        } else {
            shape.name.clone()
        }
    }

    /// Whether a piece belongs to the machine's own file, not a grafted wheel.
    #[must_use]
    pub fn is_own(&self, placed: &Placed) -> bool {
        self.pieces[placed.piece].node.index() < self.loaded.scene.own_nodes
    }

    /// Draw of `placed` on `body` the faces whose centre, world, `keep`
    /// passes; all of them where there is no `keep`.
    pub fn dress_kept(&mut self, body: usize, placed: &[Placed], fallback: &str, keep: Option<&dyn Fn(DVec3) -> bool>) {
        let Some(keep) = keep else {
            self.dress(body, placed, fallback);
            return;
        };
        let frame = self.bodies[body].world;
        for p in placed {
            let piece = &self.pieces[p.piece];
            let faces: Vec<[u32; 3]> = piece
                .faces
                .iter()
                .copied()
                .filter(|t| keep(t.iter().map(|&v| piece.positions[v as usize]).sum::<DVec3>() / 3.0))
                .collect();
            if faces.is_empty() {
                continue;
            }
            // Only the vertices the kept faces use: the rest are the other
            // half's, and would stretch this mesh's bounds over it.
            let mut index: HashMap<u32, u32> = HashMap::new();
            let (mut positions, mut uvs) = (Vec::new(), Vec::new());
            let faces: Vec<[u32; 3]> = faces
                .iter()
                .map(|t| {
                    t.map(|v| {
                        *index.entry(v).or_insert_with(|| {
                            positions.push(frame.local_point(piece.positions[v as usize]).as_vec3().to_array());
                            if let Some(uv) = piece.uvs.get(v as usize) {
                                uvs.push(*uv);
                            }
                            (positions.len() - 1) as u32
                        })
                    })
                })
                .collect();
            let name = &self.loaded.scene.node(piece.node).name;
            let material = self.paint.material(piece.material, piece.color_slot, fallback, name);
            self.bodies[body].art.entry(material).or_default().extend(&positions, &uvs, &faces);
        }
    }

    /// Draw `placed` on `body`.
    pub fn dress(&mut self, body: usize, placed: &[Placed], fallback: &str) {
        let frame = self.bodies[body].world;
        for p in placed {
            let piece = &self.pieces[p.piece];
            let name = &self.loaded.scene.node(piece.node).name;
            let material = self.paint.material(piece.material, piece.color_slot, fallback, name);
            let positions: Vec<[f32; 3]> = piece
                .positions
                .iter()
                .map(|v| frame.local_point(*v).as_vec3().to_array())
                .collect();
            let uvs = piece.uvs.clone();
            let faces = piece.faces.clone();
            self.bodies[body].art.entry(material).or_default().extend(&positions, &uvs, &faces);
        }
    }

    /// Draw `placed` on `body` in one material, whatever the mod paints it.
    pub fn dress_as(&mut self, body: usize, placed: &[Placed], material: &str) {
        let frame = self.bodies[body].world;
        for p in placed {
            let piece = &self.pieces[p.piece];
            let positions: Vec<[f32; 3]> =
                piece.positions.iter().map(|v| frame.local_point(*v).as_vec3().to_array()).collect();
            let (uvs, faces) = (piece.uvs.clone(), piece.faces.clone());
            self.bodies[body].art.entry(material.to_owned()).or_default().extend(&positions, &uvs, &faces);
        }
    }

    /// An FS hull as a collision geom on `body`.
    ///
    /// # Errors
    /// The file cannot be written.
    pub fn add_collision(&mut self, body: usize, placed: &[Placed]) -> Result<()> {
        let frame = self.bodies[body].world;
        for p in placed {
            let piece = &self.pieces[p.piece];
            let mesh = Mesh {
                positions: piece.positions.iter().map(|v| frame.local_point(*v).as_vec3().to_array()).collect(),
                uvs: Vec::new(),
                faces: piece.faces.clone(),
            };
            if mesh.positions.len() < 4 || flat(&piece.positions) {
                continue;
            }
            let name = format!("col{}_{}", self.collision_count, slug(&self.loaded.scene.node(piece.node).name));
            self.collision_count += 1;
            let file = format!("{}/{name}.msh", self.machine.art);
            for tree in ["downscaled", "full_detail"] {
                mesh.save(&self.out.join(tree).join(&file))?;
            }
            self.assets.push(El::new("mesh").with("name", name.clone()).with("file", file).with("inertia", "shell"));
            self.bodies[body].items.push(
                El::new("geom")
                    .with("class", format!("{}_collision", self.machine.name))
                    .with("mesh", name)
                    .with("material", "exc_linkage_steel"),
            );
        }
        Ok(())
    }

    fn body_el(&self, index: usize, children: &HashMap<usize, Vec<usize>>) -> El {
        let body = &self.bodies[index];
        let parent = body.parent.map_or(Frame::IDENTITY, |p| self.bodies[p].world);
        // A tool's root is the frame it is attached by: its own origin.
        let relative = if body.parent.is_none() && self.machine.namespace.is_some() {
            Frame::IDENTITY
        } else {
            parent.relative(body.world)
        };
        let mut el = El::new("body").with("name", body.name.clone()).with("pos", v3(relative.pos));
        let rot = body.turn.map_or(relative.rot, |t| relative.rot * t);
        if rot.angle_between(DQuat::IDENTITY) > 1e-7 {
            el = el.with("quat", quat(rot));
        }
        // MuJoCo wants joints before what they carry reads well either way.
        let (joints, rest): (Vec<&El>, Vec<&El>) =
            body.items.iter().partition(|e| e.tag == "joint" || e.tag == "freejoint");
        el.children.extend(joints.into_iter().cloned());
        if let Some(inertial) = &body.inertial {
            el.children.push(inertial.el());
        }
        el.children.extend(rest.into_iter().cloned());
        for name in body.art.keys() {
            let mut geom = El::new("geom")
                .with("class", format!("{}_visual", self.machine.name))
                .with("mesh", mesh_name(&body.name, name))
                .with("material", name.clone());
            // A tool's pieces are found by its id once it hangs on a machine.
            if self.machine.namespace.is_some() {
                geom.set("name", mesh_name(&body.name, name));
            }
            el.children.push(geom);
        }
        for &child in children.get(&index).into_iter().flatten() {
            el.children.push(self.body_el(child, children));
        }
        el
    }

    /// Write the meshes and the MJCF.
    ///
    /// # Errors
    /// A file cannot be written.
    pub fn finish(mut self) -> Result<Built> {
        let m = self.machine;
        let detail = m.detail.unwrap_or(DEFAULT_DETAIL);
        let (mut full, mut small, mut count) = (0, 0, 0);
        let mut meshes = Vec::new();
        for i in 0..self.bodies.len() {
            let keys: Vec<String> = self.bodies[i].art.keys().cloned().collect();
            for material in keys {
                let whole = m.keep_whole.iter().any(|k| *k == format!("{}__{material}", self.bodies[i].name));
                let name = mesh_name(&self.bodies[i].name, &material);
                let cut = self.paint.cut_image(&material);
                let mesh = self.bodies[i].art.get_mut(&material).context("just listed")?;
                if let Some(image) = cut {
                    *mesh = mesh.cut_to(image);
                }
                if material.starts_with("fs_glass") {
                    *mesh = std::mem::take(mesh).with_both_sides();
                }
                if m.weld {
                    *mesh = mesh.welded();
                }
                if mesh.positions.len() < 4 || mesh.faces.is_empty() {
                    self.bodies[i].art.remove(&material);
                    continue;
                }
                let file = format!("{}/{name}.msh", m.art);
                mesh.save(&self.out.join("full_detail").join(&file))?;
                full += mesh.faces.len();
                let reduced = if whole { None } else { mesh.simplified(detail) };
                let drawn = reduced.as_ref().unwrap_or(mesh);
                drawn.save(&self.out.join("downscaled").join(&file))?;
                small += drawn.faces.len();
                count += 1;
                meshes.push(El::new("mesh").with("name", name).with("file", file).with("inertia", "shell"));
            }
        }

        let mut children: HashMap<usize, Vec<usize>> = HashMap::new();
        for (i, body) in self.bodies.iter().enumerate() {
            if let Some(p) = body.parent {
                children.entry(p).or_default().push(i);
            }
        }
        let mut root = El::new("mujoco").with("model", m.model.clone());
        let up = m.file.as_ref().map_or(0, |f| f.components().count().saturating_sub(1));
        let meshdir = format!("{}downscaled", "../".repeat(up));
        root.children.push(
            El::new("compiler")
                .with("angle", "radian")
                .with("meshdir", meshdir.clone())
                .with("texturedir", meshdir),
        );
        if m.namespace.is_none() {
            root.children.push(
                El::new("option")
                    .with("integrator", "implicitfast")
                    .with("timestep", "0.001")
                    .with("impratio", "50")
                    .with("cone", "elliptic"),
            );
            root.children.push(El::new("size").with("nuser_actuator", "3"));
        }
        let mut asset = El::new("asset");
        asset.children.append(&mut self.paint.declared());
        asset.children.append(&mut meshes);
        asset.children.append(&mut self.assets);
        root.children.push(asset);
        let class = |suffix: &str, contype: &str, conaffinity: &str, group: &str| {
            let mut c = El::new("default").with("class", format!("{}_{suffix}", m.name));
            c.children.push(
                El::new("geom")
                    .with("type", "mesh")
                    .with("contype", contype)
                    .with("conaffinity", conaffinity)
                    .with("group", group)
                    .with("density", "0"),
            );
            c
        };
        let mut default = El::new("default");
        default.children.push(class("visual", "0", "0", "1"));
        default.children.push(class("collision", "2", "1", "3"));
        root.children.push(default);
        let mut worldbody = El::new("worldbody");
        worldbody.children.push(self.body_el(0, &children));
        worldbody.children.append(&mut self.worldbody);
        root.children.push(worldbody);
        if !self.deformable.is_empty() {
            let mut d = El::new("deformable");
            d.children.append(&mut self.deformable);
            root.children.push(d);
        }
        for (tag, items) in [
            ("equality", &mut self.equality),
            ("tendon", &mut self.tendon),
            ("actuator", &mut self.actuator),
            ("contact", &mut self.contact),
            ("sensor", &mut self.sensor),
            ("custom", &mut self.custom),
        ] {
            if !items.is_empty() {
                let mut section = El::new(tag);
                section.children.append(items);
                root.children.push(section);
            }
        }
        if let Some(prefix) = &m.namespace {
            root.namespace(prefix, &crate::tool::plain);
        }
        let path = self.out.join(m.file.clone().unwrap_or_else(|| format!("{}.xml", m.name).into()));
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir).with_context(|| format!("create {}", dir.display()))?;
        }
        let mut text = String::new();
        root.write(&mut text, 0);
        let _ = std::fs::remove_file(&path);
        std::fs::write(&path, text).with_context(|| format!("write {}", path.display()))?;
        Ok(Built {
            name: m.name.clone(),
            bodies: self.bodies.len(),
            meshes: count,
            full_triangles: full,
            triangles: small,
            row: None,
            tool_row: None,
        })
    }
}

fn mesh_name(body: &str, material: &str) -> String {
    slug(&format!("{body}__{material}"))
}

fn median(mut values: Vec<f64>) -> f64 {
    values.sort_by(f64::total_cmp);
    let mid = values.len() / 2;
    if values.len() % 2 == 1 {
        values[mid]
    } else {
        (values[mid - 1] + values[mid]) / 2.0
    }
}

/// Whether points lie in one plane: a collision shape with no thickness (the
/// LR636's soil-smoke emitter) has no convex hull to collide by.
fn flat(points: &[DVec3]) -> bool {
    let Some(&a) = points.first() else { return true };
    let Some(&b) = points.iter().find(|p| (**p - a).length() > 1e-4) else { return true };
    let Some(normal) = points.iter().map(|p| (b - a).cross(*p - a)).find(|n| n.length() > 1e-8) else { return true };
    let n = normal.normalize();
    points.iter().all(|p| (*p - a).dot(n).abs() < 1e-4)
}

/// The box a body's mass fills: its pieces less paper-thin cutouts and those
/// far from the rest (a logo parented across the machine).
#[must_use]
pub fn mass_box(placed: &[Placed]) -> (DVec3, DVec3) {
    let weighed: Vec<&Placed> = placed.iter().filter(|p| !p.fitting).collect();
    if weighed.is_empty() {
        return (DVec3::ZERO, DVec3::ZERO);
    }
    let bulky: Vec<&Placed> = weighed.iter().copied().filter(|p| (p.hi - p.lo).min_element() >= THIN).collect();
    let cluster: Vec<&Placed> = if bulky.is_empty() { weighed } else { bulky };
    let kept: Vec<&Placed> = if cluster.len() < 4 {
        cluster
    } else {
        let centres: Vec<DVec3> = cluster.iter().map(|p| (p.lo + p.hi) * 0.5).collect();
        let mut band = [(0.0, 0.0); 3];
        for (axis, slot) in band.iter_mut().enumerate() {
            let values: Vec<f64> = centres.iter().map(|c| c[axis]).collect();
            let mid = median(values.clone());
            let mad = median(values.iter().map(|v| (v - mid).abs()).collect());
            let half = MAD_FLOOR.max(MAD_K * mad);
            *slot = (mid - half, mid + half);
        }
        let inside: Vec<&Placed> = cluster
            .iter()
            .zip(&centres)
            .filter(|(_, c)| (0..3).all(|a| band[a].0 <= c[a] && c[a] <= band[a].1))
            .map(|(p, _)| *p)
            .collect();
        if inside.is_empty() { cluster } else { inside }
    };
    kept.iter().fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(lo, hi), p| (lo.min(p.lo), hi.max(p.hi)))
}
