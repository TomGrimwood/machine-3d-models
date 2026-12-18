//! Any MJCF as a plain model: bodies with their world frames, joints, shapes,
//! actuators, couplings and `<custom>` numerics, at the pose it is written in.
//! Every check is a function over this; nothing here knows a machine.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result};
use glam::{DMat3, DQuat, DVec3};
use roxmltree::Node;

/// A rigid placement.
#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub pos: DVec3,
    pub rot: DQuat,
}

impl Pose {
    pub const IDENTITY: Self = Self { pos: DVec3::ZERO, rot: DQuat::IDENTITY };

    #[must_use]
    pub fn then(self, local: Self) -> Self {
        Self { pos: self.pos + self.rot * local.pos, rot: (self.rot * local.rot).normalize() }
    }

    #[must_use]
    pub fn point(self, p: DVec3) -> DVec3 {
        self.pos + self.rot * p
    }
}

#[derive(Clone, Debug)]
pub struct Body {
    pub name: String,
    pub parent: Option<usize>,
    pub world: Pose,
    pub mocap: bool,
    /// kg, from its `<inertial>` or its shapes' density.
    pub mass: f64,
    /// Its centre of mass, world.
    pub com: DVec3,
    /// Principal moments, kg m², and their axes' turn in the body.
    pub inertia: DVec3,
    pub iquat: DQuat,
    /// Whether the mass came from an `<inertial>`.
    pub stated: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind {
    Free,
    Ball,
    Hinge,
    Slide,
}

#[derive(Clone, Debug)]
pub struct Joint {
    pub name: String,
    pub body: usize,
    pub kind: JointKind,
    /// World.
    pub axis: DVec3,
    pub anchor: DVec3,
    pub range: Option<[f64; 2]>,
    pub damping: f64,
    pub armature: f64,
    pub frictionloss: f64,
    pub stiffness: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Shape {
    Plane,
    Sphere,
    Capsule,
    Ellipsoid,
    Cylinder,
    Box,
    Mesh,
    Other,
}

#[derive(Clone, Debug)]
pub struct Geom {
    pub name: Option<String>,
    pub body: usize,
    pub shape: Shape,
    pub size: Vec<f64>,
    pub world: Pose,
    pub mesh: Option<String>,
    pub material: Option<String>,
    /// Its own colour, where it states one.
    pub rgba: Option<[f64; 4]>,
    pub contype: u32,
    pub conaffinity: u32,
    pub group: i32,
    pub condim: i32,
    pub friction: [f64; 3],
    pub user: Vec<f64>,
    pub solref: Option<String>,
}

impl Geom {
    /// It can touch something.
    #[must_use]
    pub const fn collides(&self) -> bool {
        self.contype != 0 || self.conaffinity != 0
    }

    /// Its name, or `<body>#<index>` for an unnamed one, with its mesh's.
    #[must_use]
    pub fn label(&self, model: &Model, index: usize) -> String {
        self.name.clone().unwrap_or_else(|| {
            let mesh = self.mesh.as_ref().map_or_else(String::new, |m| format!(" ({m})"));
            format!("{}#{index}{mesh}", model.bodies[self.body].name)
        })
    }
}

#[derive(Clone, Debug)]
pub struct Actuator {
    pub name: String,
    pub tag: String,
    pub joint: Option<String>,
    pub tendon: Option<String>,
    pub site: Option<String>,
    pub ctrlrange: Option<[f64; 2]>,
    pub forcerange: Option<[f64; 2]>,
    pub gear: f64,
    pub kp: Option<f64>,
    pub kv: Option<f64>,
}

#[derive(Clone, Debug)]
pub struct Tendon {
    pub name: String,
    /// Joint and its coefficient.
    pub joints: Vec<(String, f64)>,
}

/// A named point and frame on a body: a mount, a tool's input, a shank.
#[derive(Clone, Debug)]
pub struct Site {
    pub name: String,
    pub body: usize,
    /// World, at the pose built.
    pub world: Pose,
    pub size: Vec<f64>,
}

#[derive(Clone, Debug)]
pub struct Equality {
    pub tag: String,
    pub name: Option<String>,
    pub a: Option<String>,
    pub b: Option<String>,
    pub polycoef: Vec<f64>,
    pub active: bool,
    /// A `connect`'s anchor, in `body1`'s frame.
    pub anchor: Option<DVec3>,
}

/// A material: its colour, and the picture laid over it.
#[derive(Clone, Debug)]
pub struct Material {
    pub rgba: [f64; 4],
    /// Its texture's file.
    pub texture: Option<PathBuf>,
}

/// A mesh asset, its vertices scaled, in its own frame.
#[derive(Clone, Debug, Default)]
pub struct MeshAsset {
    pub file: PathBuf,
    pub scale: DVec3,
    pub vertices: Vec<DVec3>,
    pub found: bool,
}

#[derive(Clone, Debug, Default)]
pub struct Model {
    pub path: PathBuf,
    pub name: String,
    pub timestep: f64,
    pub bodies: Vec<Body>,
    pub joints: Vec<Joint>,
    pub geoms: Vec<Geom>,
    pub actuators: Vec<Actuator>,
    pub tendons: Vec<Tendon>,
    pub equalities: Vec<Equality>,
    pub numerics: BTreeMap<String, Vec<f64>>,
    pub meshes: BTreeMap<String, MeshAsset>,
    pub materials: BTreeMap<String, Material>,
    /// Body pairs whose contacts are excluded.
    pub excludes: Vec<(String, String)>,
    pub sites: Vec<Site>,
}

fn floats(s: &str) -> Vec<f64> {
    s.split_whitespace().filter_map(|t| t.parse().ok()).collect()
}

fn rgba(s: &str) -> Option<[f64; 4]> {
    <[f64; 4]>::try_from(floats(s)).ok()
}

fn vec3(s: &str) -> DVec3 {
    let v = floats(s);
    DVec3::new(v.first().copied().unwrap_or(0.0), v.get(1).copied().unwrap_or(0.0), v.get(2).copied().unwrap_or(0.0))
}

/// Defaults per class and element, each class folded over its parents'.
type Defaults = BTreeMap<String, BTreeMap<String, BTreeMap<String, String>>>;

fn read_defaults(node: Node, inherited: &BTreeMap<String, BTreeMap<String, String>>, out: &mut Defaults) {
    let class = node.attribute("class").unwrap_or("main").to_owned();
    let mut mine = inherited.clone();
    for child in node.children().filter(Node::is_element) {
        if child.tag_name().name() == "default" {
            continue;
        }
        let entry = mine.entry(child.tag_name().name().to_owned()).or_default();
        for a in child.attributes() {
            entry.insert(a.name().to_owned(), a.value().to_owned());
        }
    }
    for child in node.children().filter(|c| c.has_tag_name("default")) {
        read_defaults(child, &mine, out);
    }
    out.insert(class, mine);
}

struct Reader<'d> {
    defaults: Defaults,
    degrees: bool,
    model: Model,
    _doc: std::marker::PhantomData<&'d ()>,
}

impl Reader<'_> {
    /// `attr` of `el`, else its class's default.
    fn attr(&self, el: Node, class: &str, attr: &str) -> Option<String> {
        el.attribute(attr).map(str::to_owned).or_else(|| {
            let class = el.attribute("class").unwrap_or(class);
            self.defaults.get(class).and_then(|d| d.get(el.tag_name().name())).and_then(|d| d.get(attr)).cloned()
        })
    }

    fn orientation(&self, el: Node) -> DQuat {
        if let Some(q) = el.attribute("quat") {
            let v = floats(q);
            if v.len() == 4 {
                return DQuat::from_xyzw(v[1], v[2], v[3], v[0]).normalize();
            }
        }
        if let Some(z) = el.attribute("zaxis") {
            let z = vec3(z).normalize_or_zero();
            if z != DVec3::ZERO {
                return DQuat::from_rotation_arc(DVec3::Z, z);
            }
        }
        if let Some(a) = el.attribute("axisangle") {
            let v = floats(a);
            if v.len() == 4 {
                let angle = if self.degrees { v[3].to_radians() } else { v[3] };
                return DQuat::from_axis_angle(DVec3::new(v[0], v[1], v[2]).normalize(), angle);
            }
        }
        if let Some(e) = el.attribute("euler") {
            let v = floats(e);
            if v.len() == 3 {
                let k = if self.degrees { std::f64::consts::PI / 180.0 } else { 1.0 };
                // MuJoCo's default sequence is `xyz`, rotating about the moving axes.
                return DQuat::from_euler(glam::EulerRot::XYZ, v[0] * k, v[1] * k, v[2] * k);
            }
        }
        if let Some(xy) = el.attribute("xyaxes") {
            let v = floats(xy);
            if v.len() == 6 {
                let x = DVec3::new(v[0], v[1], v[2]).normalize();
                let y = DVec3::new(v[3], v[4], v[5]);
                let y = (y - x * x.dot(y)).normalize();
                return DQuat::from_mat3(&DMat3::from_cols(x, y, x.cross(y)));
            }
        }
        DQuat::IDENTITY
    }

    fn pose(&self, el: Node) -> Pose {
        Pose { pos: el.attribute("pos").map_or(DVec3::ZERO, vec3), rot: self.orientation(el) }
    }

    fn body(&mut self, el: Node, parent: Option<usize>, at: Pose, class: &str) {
        let class = el.attribute("childclass").unwrap_or(class).to_owned();
        let world = at.then(self.pose(el));
        let index = self.model.bodies.len();
        let inertial = el.children().find(|c| c.has_tag_name("inertial"));
        let (mass, com, inertia, iquat, stated) = inertial.map_or((0.0, world.pos, DVec3::ZERO, DQuat::IDENTITY, false), |i| {
            let p = self.pose(i);
            let diag = i.attribute("diaginertia").map(vec3).or_else(|| {
                i.attribute("fullinertia").map(|f| {
                    let v = floats(f);
                    DVec3::new(v[0], v[1], v[2])
                })
            });
            (
                i.attribute("mass").and_then(|m| m.parse().ok()).unwrap_or(0.0),
                world.point(p.pos),
                diag.unwrap_or(DVec3::ZERO),
                p.rot,
                true,
            )
        });
        self.model.bodies.push(Body {
            name: el.attribute("name").map_or_else(|| format!("body{index}"), str::to_owned),
            parent,
            world,
            mocap: el.attribute("mocap") == Some("true"),
            mass,
            com,
            inertia,
            iquat,
            stated,
        });
        for child in el.children().filter(Node::is_element) {
            match child.tag_name().name() {
                "body" => self.body(child, Some(index), world, &class),
                "joint" | "freejoint" => self.joint(child, index, world, &class),
                "geom" => self.geom(child, index, world, &class),
                "site" => self.model.sites.push(Site {
                    name: child.attribute("name").unwrap_or("").to_owned(),
                    body: index,
                    world: world.then(self.pose(child)),
                    size: child.attribute("size").map(floats).unwrap_or_default(),
                }),
                _ => {}
            }
        }
    }

    fn joint(&mut self, el: Node, body: usize, at: Pose, class: &str) {
        let free = el.tag_name().name() == "freejoint";
        let kind = match (free, self.attr(el, class, "type").as_deref()) {
            (true, _) | (_, Some("free")) => JointKind::Free,
            (_, Some("ball")) => JointKind::Ball,
            (_, Some("slide")) => JointKind::Slide,
            _ => JointKind::Hinge,
        };
        let number = |a: &str| self.attr(el, class, a).and_then(|v| v.parse::<f64>().ok()).unwrap_or(0.0);
        let range = self.attr(el, class, "range").map(|r| floats(&r)).filter(|r| r.len() == 2);
        let limited = match self.attr(el, class, "limited").as_deref() {
            Some("true") => true,
            Some("false") => false,
            _ => range.is_some(),
        };
        let k = if self.degrees && kind == JointKind::Hinge { std::f64::consts::PI / 180.0 } else { 1.0 };
        let local_axis = self.attr(el, class, "axis").map_or(DVec3::Z, |a| vec3(&a));
        let joint = Joint {
            name: el.attribute("name").unwrap_or("").to_owned(),
            body,
            kind,
            axis: (at.rot * local_axis).normalize_or_zero(),
            anchor: at.point(el.attribute("pos").map_or(DVec3::ZERO, vec3)),
            range: range.filter(|_| limited).map(|r| [r[0] * k, r[1] * k]),
            damping: number("damping"),
            armature: number("armature"),
            frictionloss: number("frictionloss"),
            stiffness: number("stiffness"),
        };
        self.model.joints.push(joint);
    }

    fn geom(&mut self, el: Node, body: usize, at: Pose, class: &str) {
        let get = |a: &str| self.attr(el, class, a);
        let mesh = get("mesh");
        let shape = match get("type").as_deref() {
            Some("plane") => Shape::Plane,
            Some("sphere") | None if mesh.is_none() => Shape::Sphere,
            Some("capsule") => Shape::Capsule,
            Some("ellipsoid") => Shape::Ellipsoid,
            Some("cylinder") => Shape::Cylinder,
            Some("box") => Shape::Box,
            Some("mesh") | None => Shape::Mesh,
            _ => Shape::Other,
        };
        let int = |a: &str, d: i64| get(a).and_then(|v| v.parse::<i64>().ok()).unwrap_or(d);
        let friction = get("friction").map_or_else(|| vec![1.0, 0.005, 0.0001], |f| floats(&f));
        let mut world = at.then(self.pose(el));
        // A capsule or cylinder `fromto`: its middle and axis.
        let mut size = get("size").map(|s| floats(&s)).unwrap_or_default();
        if let Some(ft) = el.attribute("fromto") {
            let v = floats(ft);
            if v.len() == 6 {
                let (a, b) = (DVec3::new(v[0], v[1], v[2]), DVec3::new(v[3], v[4], v[5]));
                world = at.then(Pose { pos: (a + b) / 2.0, rot: DQuat::from_rotation_arc(DVec3::Z, (b - a).normalize_or(DVec3::Z)) });
                size = vec![size.first().copied().unwrap_or(0.0), (b - a).length() / 2.0];
            }
        }
        self.model.geoms.push(Geom {
            name: el.attribute("name").map(str::to_owned),
            body,
            shape,
            size,
            world,
            mesh,
            material: get("material"),
            rgba: get("rgba").and_then(|c| rgba(&c)),
            contype: u32::try_from(int("contype", 1)).unwrap_or(0),
            conaffinity: u32::try_from(int("conaffinity", 1)).unwrap_or(0),
            group: i32::try_from(int("group", 0)).unwrap_or(0),
            condim: i32::try_from(int("condim", 3)).unwrap_or(3),
            friction: [friction.first().copied().unwrap_or(1.0), friction.get(1).copied().unwrap_or(0.005), friction.get(2).copied().unwrap_or(0.0001)],
            user: get("user").map(|u| floats(&u)).unwrap_or_default(),
            solref: get("solref"),
        });
    }
}

/// MuJoCo's binary `.msh`: four counts, then positions (the rest skipped).
fn read_msh(path: &Path) -> Option<Vec<DVec3>> {
    let bytes = std::fs::read(path).ok()?;
    let int = |i: usize| -> Option<usize> { usize::try_from(i32::from_le_bytes(bytes.get(i * 4..i * 4 + 4)?.try_into().ok()?)).ok() };
    let n = int(0)?;
    let float = |i: usize| -> Option<f64> { Some(f64::from(f32::from_le_bytes(bytes.get(16 + i * 4..20 + i * 4)?.try_into().ok()?))) };
    (0..n).map(|v| Some(DVec3::new(float(v * 3)?, float(v * 3 + 1)?, float(v * 3 + 2)?))).collect()
}

/// A binary STL's vertices.
fn read_stl(path: &Path) -> Option<Vec<DVec3>> {
    let bytes = std::fs::read(path).ok()?;
    let n = u32::from_le_bytes(bytes.get(80..84)?.try_into().ok()?) as usize;
    let mut out = Vec::with_capacity(n * 3);
    for t in 0..n {
        for v in 0..3 {
            let at = 84 + t * 50 + 12 + v * 12;
            let f = |k: usize| -> Option<f64> { Some(f64::from(f32::from_le_bytes(bytes.get(at + k * 4..at + k * 4 + 4)?.try_into().ok()?))) };
            out.push(DVec3::new(f(0)?, f(1)?, f(2)?));
        }
    }
    Some(out)
}

impl Model {
    /// Read the MJCF at `path` and every mesh it names.
    ///
    /// # Errors
    /// The file cannot be read or parsed.
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path).with_context(|| format!("read {}", path.display()))?;
        let doc = roxmltree::Document::parse(&text).with_context(|| format!("parse {}", path.display()))?;
        let root = doc.root_element();
        let dir = path.parent().unwrap_or(Path::new("."));
        let compiler = root.children().find(|c| c.has_tag_name("compiler"));
        let meshdir = compiler.and_then(|c| c.attribute("meshdir")).unwrap_or("");
        let texturedir = compiler.and_then(|c| c.attribute("texturedir")).unwrap_or("");
        let mut reader = Reader {
            defaults: Defaults::new(),
            degrees: compiler.and_then(|c| c.attribute("angle")) != Some("radian"),
            model: Model {
                path: path.to_path_buf(),
                name: root.attribute("model").unwrap_or("").to_owned(),
                timestep: 0.002,
                ..Model::default()
            },
            _doc: std::marker::PhantomData,
        };
        for d in root.children().filter(|c| c.has_tag_name("default")) {
            read_defaults(d, &BTreeMap::new(), &mut reader.defaults);
        }
        if let Some(t) = root
            .children()
            .find(|c| c.has_tag_name("option"))
            .and_then(|o| o.attribute("timestep"))
            .and_then(|t| t.parse().ok())
        {
            reader.model.timestep = t;
        }
        let assets = || root.children().filter(|c| c.has_tag_name("asset")).flat_map(|a| a.children().filter(Node::is_element));
        let textures: BTreeMap<&str, PathBuf> = assets()
            .filter(|a| a.has_tag_name("texture"))
            .filter_map(|t| Some((t.attribute("name")?, dir.join(texturedir).join(t.attribute("file")?))))
            .collect();
        {
            for a in assets() {
                match a.tag_name().name() {
                    "mesh" => {
                        let Some(name) = a.attribute("name").or_else(|| a.attribute("file")) else { continue };
                        let file = dir.join(meshdir).join(a.attribute("file").unwrap_or(""));
                        let scale = a.attribute("scale").map_or(DVec3::ONE, vec3);
                        let read = match file.extension().and_then(|e| e.to_str()) {
                            Some("msh") => read_msh(&file),
                            Some("stl") => read_stl(&file),
                            _ => None,
                        };
                        let found = read.is_some() || file.exists();
                        let vertices = read.unwrap_or_default().into_iter().map(|v| v * scale).collect();
                        reader.model.meshes.insert(name.to_owned(), MeshAsset { file, scale, vertices, found });
                    }
                    "material" => {
                        let Some(name) = a.attribute("name") else { continue };
                        let material = Material {
                            rgba: a.attribute("rgba").and_then(rgba).unwrap_or([1.0; 4]),
                            texture: a.attribute("texture").and_then(|t| textures.get(t)).cloned(),
                        };
                        reader.model.materials.insert(name.to_owned(), material);
                    }
                    _ => {}
                }
            }
        }
        for wb in root.children().filter(|c| c.has_tag_name("worldbody")) {
            for child in wb.children().filter(Node::is_element) {
                match child.tag_name().name() {
                    "body" => reader.body(child, None, Pose::IDENTITY, "main"),
                    "geom"
                        // The world's own shapes hang on a body of their own.
                        if reader.model.bodies.first().is_none_or(|b| b.name != "world") => {
                            reader.model.bodies.insert(0, Body {
                                name: "world".into(),
                                parent: None,
                                world: Pose::IDENTITY,
                                mocap: false,
                                mass: 0.0,
                                com: DVec3::ZERO,
                                inertia: DVec3::ZERO,
                                iquat: DQuat::IDENTITY,
                                stated: true,
                            });
                        }
                    _ => {}
                }
            }
        }
        let mut model = reader.model;
        for t in root.children().filter(|c| c.has_tag_name("tendon")) {
            for fixed in t.children().filter(|c| c.has_tag_name("fixed")) {
                model.tendons.push(Tendon {
                    name: fixed.attribute("name").unwrap_or("").to_owned(),
                    joints: fixed
                        .children()
                        .filter(|c| c.has_tag_name("joint"))
                        .map(|j| (j.attribute("joint").unwrap_or("").to_owned(), j.attribute("coef").and_then(|c| c.parse().ok()).unwrap_or(1.0)))
                        .collect(),
                });
            }
        }
        for e in root.children().filter(|c| c.has_tag_name("equality")) {
            for q in e.children().filter(Node::is_element) {
                let pair = |a: &str, b: &str| (q.attribute(a).map(str::to_owned), q.attribute(b).map(str::to_owned));
                let (a, b) = match q.tag_name().name() {
                    "joint" => pair("joint1", "joint2"),
                    "tendon" => pair("tendon1", "tendon2"),
                    _ => {
                        let (a, b) = pair("body1", "body2");
                        if a.is_some() { (a, b) } else { pair("site1", "site2") }
                    }
                };
                model.equalities.push(Equality {
                    tag: q.tag_name().name().to_owned(),
                    name: q.attribute("name").map(str::to_owned),
                    a,
                    b,
                    polycoef: q.attribute("polycoef").map(floats).unwrap_or_else(|| vec![0.0, 1.0]),
                    active: q.attribute("active") != Some("false"),
                    anchor: q.attribute("anchor").map(vec3),
                });
            }
        }
        for a in root.children().filter(|c| c.has_tag_name("actuator")) {
            for act in a.children().filter(Node::is_element) {
                let pair = |name: &str| act.attribute(name).map(floats).filter(|v| v.len() == 2).map(|v| [v[0], v[1]]);
                let number = |name: &str| act.attribute(name).and_then(|v| floats(v).first().copied());
                model.actuators.push(Actuator {
                    name: act.attribute("name").unwrap_or("").to_owned(),
                    tag: act.tag_name().name().to_owned(),
                    joint: act.attribute("joint").map(str::to_owned),
                    tendon: act.attribute("tendon").map(str::to_owned),
                    site: act.attribute("site").map(str::to_owned),
                    ctrlrange: pair("ctrlrange"),
                    forcerange: pair("forcerange"),
                    gear: number("gear").unwrap_or(1.0),
                    kp: number("kp"),
                    kv: number("kv"),
                });
            }
        }
        for c in root.children().filter(|c| c.has_tag_name("custom")) {
            for n in c.children().filter(|n| n.has_tag_name("numeric")) {
                model.numerics.insert(n.attribute("name").unwrap_or("").to_owned(), n.attribute("data").map(floats).unwrap_or_default());
            }
        }
        for c in root.children().filter(|c| c.has_tag_name("contact")) {
            for x in c.children().filter(|n| n.has_tag_name("exclude")) {
                model.excludes.push((x.attribute("body1").unwrap_or("").to_owned(), x.attribute("body2").unwrap_or("").to_owned()));
            }
        }
        Ok(model)
    }

    /// A geom's points in the world: a mesh's vertices, or a primitive's
    /// corners and extreme points.
    #[must_use]
    pub fn points(&self, g: &Geom) -> Vec<DVec3> {
        let s = |i: usize| g.size.get(i).copied().unwrap_or(0.0);
        let local: Vec<DVec3> = match g.shape {
            Shape::Mesh => g.mesh.as_ref().and_then(|m| self.meshes.get(m)).map(|m| m.vertices.clone()).unwrap_or_default(),
            Shape::Box => {
                let h = DVec3::new(s(0), s(1), s(2));
                (0..8).map(|k| h * DVec3::new(if k & 1 == 0 { -1.0 } else { 1.0 }, if k & 2 == 0 { -1.0 } else { 1.0 }, if k & 4 == 0 { -1.0 } else { 1.0 })).collect()
            }
            Shape::Sphere => round(DVec3::splat(s(0))),
            Shape::Ellipsoid => round(DVec3::new(s(0), s(1), s(2))),
            Shape::Cylinder => {
                let mut v = round(DVec3::new(s(0), s(0), 0.0));
                let n = v.len();
                for k in 0..n {
                    let p = v[k];
                    v[k] = p + DVec3::Z * s(1);
                    v.push(p - DVec3::Z * s(1));
                }
                v
            }
            Shape::Capsule => {
                let mut v = round(DVec3::splat(s(0)));
                let n = v.len();
                for k in 0..n {
                    let p = v[k];
                    v[k] = p + DVec3::Z * s(1);
                    v.push(p - DVec3::Z * s(1));
                }
                v
            }
            Shape::Plane | Shape::Other => Vec::new(),
        };
        local.into_iter().map(|p| g.world.point(p)).collect()
    }

    /// A geom's lowest point, world z.
    #[must_use]
    pub fn lowest(&self, g: &Geom) -> Option<f64> {
        let s = |i: usize| g.size.get(i).copied().unwrap_or(0.0);
        // Exact for the round shapes: the support point straight down.
        let down = g.world.rot.inverse() * DVec3::NEG_Z;
        let exact = match g.shape {
            Shape::Sphere => Some(s(0)),
            Shape::Ellipsoid => Some((DVec3::new(s(0), s(1), s(2)) * down).length()),
            Shape::Cylinder => Some(s(0) * (down.x * down.x + down.y * down.y).sqrt() + s(1) * down.z.abs()),
            Shape::Capsule => Some(s(0) + s(1) * down.z.abs()),
            _ => None,
        };
        exact.map(|reach| g.world.pos.z - reach).or_else(|| self.points(g).iter().map(|p| p.z).reduce(f64::min))
    }

    #[must_use]
    pub fn body(&self, name: &str) -> Option<usize> {
        self.bodies.iter().position(|b| b.name == name)
    }

    #[must_use]
    pub fn site(&self, name: &str) -> Option<&Site> {
        self.sites.iter().find(|s| s.name == name)
    }

    #[must_use]
    pub fn joint(&self, name: &str) -> Option<&Joint> {
        self.joints.iter().find(|j| j.name == name)
    }

    #[must_use]
    pub fn actuator(&self, name: &str) -> Option<&Actuator> {
        self.actuators.iter().find(|a| a.name == name)
    }

    #[must_use]
    pub fn numeric(&self, name: &str) -> Option<f64> {
        self.numerics.get(name).and_then(|v| v.first().copied())
    }

    /// The joints of body `b`.
    pub fn joints_of(&self, b: usize) -> impl Iterator<Item = &Joint> {
        self.joints.iter().filter(move |j| j.body == b)
    }

    /// Body `b`'s children.
    pub fn children(&self, b: usize) -> impl Iterator<Item = usize> + '_ {
        (0..self.bodies.len()).filter(move |&c| self.bodies[c].parent == Some(b))
    }

    /// Body `b` and everything under it.
    #[must_use]
    pub fn subtree(&self, b: usize) -> Vec<usize> {
        let mut out = vec![b];
        let mut k = 0;
        while k < out.len() {
            out.extend(self.children(out[k]));
            k += 1;
        }
        out
    }

    /// Whether `b` is `ancestor` or under it.
    #[must_use]
    pub fn is_under(&self, mut b: usize, ancestor: usize) -> bool {
        loop {
            if b == ancestor {
                return true;
            }
            match self.bodies[b].parent {
                Some(p) => b = p,
                None => return false,
            }
        }
    }

    /// The bodies that move with the free one: the machine, not its mocaps.
    #[must_use]
    pub fn machine(&self) -> Vec<usize> {
        let root = self.joints.iter().find(|j| j.kind == JointKind::Free).map_or(0, |j| j.body);
        self.subtree(root)
    }

    /// The free-floating root body.
    #[must_use]
    pub fn root(&self) -> Option<usize> {
        self.joints.iter().find(|j| j.kind == JointKind::Free).map(|j| j.body)
    }

    /// Mass and centre of mass of `bodies`.
    #[must_use]
    pub fn mass_of(&self, bodies: &[usize]) -> (f64, DVec3) {
        let m: f64 = bodies.iter().map(|&b| self.bodies[b].mass).sum();
        let c = bodies.iter().map(|&b| self.bodies[b].com * self.bodies[b].mass).sum::<DVec3>() / m.max(1e-12);
        (m, c)
    }
}

/// Points round an ellipsoid of half axes `r`: its six poles and the
/// diagonals between.
fn round(r: DVec3) -> Vec<DVec3> {
    let mut out = Vec::new();
    for k in 0..24 {
        let a = f64::from(k) * std::f64::consts::TAU / 24.0;
        out.push(DVec3::new(a.cos() * r.x, a.sin() * r.y, 0.0));
    }
    out.push(DVec3::Z * r.z);
    out.push(DVec3::NEG_Z * r.z);
    out
}
