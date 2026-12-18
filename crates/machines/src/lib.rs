//! Our machines: a short spec in `machines/<name>.toml` plus an FS mod, through
//! the rules of the machine's class, to the MJCF a simulator binds. What is true
//! of FS vehicles in general belongs in `i3d-to-mjcf`; what is true of a class
//! (`excavator`) belongs in its rules; only what the mod does not state, or
//! states wrongly, belongs in a spec.

pub mod adopt;
pub mod arm;
pub mod assets;
pub mod belt;
pub mod blade;
pub mod cab;
pub mod bundle;
pub mod catalog;
pub mod crawler_loader;
pub mod decimate;
pub mod dozer;
pub mod doctor;
pub mod el;
pub mod excavator;
pub mod forge;
pub mod grader;
pub mod hauler;
pub mod import;
pub mod inspect;
pub mod loader;
pub mod lock;
pub mod measure;
pub mod mesh;
pub mod motion_path;
pub mod pads;
pub mod packs;
pub mod paint;
pub mod picture;
pub mod published;
pub mod pose;
pub mod ripper;
pub mod scaffold;
pub mod shown;
pub mod parts;
pub mod plates;
pub mod ram;
pub mod skins;
pub mod specs;
pub mod store;
pub mod tips;
pub mod tool;
pub mod tread;
pub mod truck;
pub mod tub;
pub mod tyres;
pub mod wheel_loader;
pub mod wheels;

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};

use anyhow::{Context, Result, bail};
use i3d_to_mjcf::{Options, StartPose};
use serde::Deserialize;

use crate::forge::Forge;

/// What an arm link's mod does not state, or states wrongly.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LinkFigures {
    pub mass: Option<f64>,
    /// Radians, over a mod's wrong end stops.
    pub range: Option<[f64; 2]>,
    /// Metres, moving a wrong joint without moving the art.
    pub offset: Option<[f64; 3]>,
    /// Shapes left out of its inertia box, by name.
    #[serde(default)]
    pub inertia_skip: Vec<String>,
}

/// One arm link, as [`arm::rig`] reads it off the mod.
#[derive(Clone, Debug)]
pub struct Link {
    pub body: String,
    /// The FS node carrying its art.
    pub mesh: String,
    pub joint: Option<String>,
    /// The FS node whose `<movingTool>` gives its axis and stops.
    pub tool: Option<String>,
    /// The body it hangs from; by default the link before it.
    pub parent: Option<String>,
    pub material: Option<String>,
    pub imu: Option<String>,
    /// An FS node its +X points at.
    pub aim: Option<String>,
    /// Radians, over a mod's wrong end stops.
    pub range: Option<[f64; 2]>,
    /// Metres, moving a wrong joint without moving the art.
    pub offset: Option<[f64; 3]>,
    pub mass: Option<f64>,
    /// Shapes left out of its inertia box, by name.
    pub inertia_skip: Vec<String>,
}

/// One hydraulic ram, as [`arm::rig`] reads it off the mod.
#[derive(Clone, Debug)]
pub struct Ram {
    /// The FS `<movingPart>`: the barrel.
    pub part: String,
    pub role: String,
    /// The body the barrel pivots on.
    pub base: String,
    /// The body the rod's eye pins to.
    pub rod: String,
    pub pivot_range: Option<[f64; 2]>,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Axle {
    /// The node its art hangs from: the mod's rocking component joint's
    /// unless stated.
    #[serde(default)]
    pub node: String,
    pub mass: f64,
    /// Radians either way: the mod's component joint's `rotLimit` unless
    /// stated.
    #[serde(default)]
    pub range: f64,
}

#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Track {
    /// Road wheels, foremost first.
    pub left: Vec<String>,
    pub right: Vec<String>,
    /// The wheels' radius to the ground, shoes and all: the mod's crawler
    /// wheels' `<physics radius>` unless stated.
    #[serde(default)]
    pub radius: f64,
    /// The mod's crawler wheels' `<physics width>` unless stated.
    #[serde(default)]
    pub shoe_width: f64,
    pub link_pitch: f64,
    pub bogie_proud: f64,
    /// Top travel speed, km/h: from `[published]`.
    #[serde(skip)]
    pub top_speed: Option<f64>,
}

/// What the maker publishes and no mod states, in the units it is published
/// in. Each figure is stated once, here; the class rules read it from here.
/// Written into the MJCF's `<custom>` as `published.*`, `hydraulics.pump`
/// and `drive.*` ([`published::write`]), where earth-sim's rig and doctor read
/// it.
#[derive(Clone, Debug, Default, Deserialize)]
pub struct Published {
    /// kg, operating weight (the build is weighed to it).
    pub mass: Option<f64>,
    /// km/h, top travel speed forward (a tracked machine's; a tyred one's
    /// top gear is its `[transmission]`'s).
    pub top_speed: Option<f64>,
    /// m, turning radius to the outside tyre.
    pub turn_radius: Option<f64>,
    /// kW its drive may take (a tyred machine's at the tyres).
    pub power: Option<f64>,
    /// kN, the most it pulls at the tyres or tracks.
    pub rimpull: Option<f64>,
    /// l/min, the working hydraulics' pump.
    pub pump: Option<f64>,
    /// km/h, each track's belt speed counter-rotating at full steer, the
    /// machine standing: what its steering pumps (an excavator's travel
    /// motors in their low range) give. A crawler's tracks otherwise
    /// counter-rotate at its top speed and it spins ([`published::write`]).
    pub pivot_speed: Option<f64>,
    /// Figures its class's checks want ([`published::REQUIRED`]) that no
    /// maker's sheet gives: each is left unjudged, its estimate a warning,
    /// where a missing one fails the doctor.
    #[serde(default)]
    pub unpublished: Vec<String>,
    /// Figures the mod's art is drawn off the maker's by more than the
    /// doctor's tolerance, where nothing but the art stands on them, so no
    /// rule corrects them (a cab drawn tall: the hull is weighed under the
    /// published height all the same): figure → why. The doctor warns,
    /// the mod's beside the maker's, where it would fail.
    #[serde(default)]
    pub drawn_off: BTreeMap<String, String>,
    /// The spec sheet's figures the doctor's sheets measure the built
    /// machine against ([`published::FIGURES`]: lengths m, angles degrees,
    /// loads kg, volumes m³), each with its source in a comment.
    #[serde(flatten)]
    pub figures: BTreeMap<String, f64>,
}

/// A mast's place on a machine.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Mast {
    pub slot: String,
    pub body: String,
    pub pos: [f64; 3],
    #[serde(default)]
    pub yaw: f64,
    #[serde(default)]
    pub pitch: f64,
}

/// An inertial sensor's site on a named body: its axes are the body's
/// unless `quat` turns them.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Imu {
    pub name: String,
    pub body: String,
    pub pos: [f64; 3],
    pub quat: Option<[f64; 4]>,
}

/// A point a total station shoots in a measure-up, on a named body: the
/// site `measure.<name>`. Where a surveyor puts the prism's tip, not a part
/// of the machine.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Measure {
    pub name: String,
    pub body: String,
    pub pos: [f64; 3],
}

/// A point on a named body.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Place {
    pub body: String,
    pub pos: [f64; 3],
    pub quat: Option<[f64; 4]>,
}

#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Stems {
    #[serde(default)]
    pub stems: Vec<String>,
}

/// How a mod's materials become ours.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PaintSpec {
    /// Texture stem → material.
    #[serde(default)]
    pub textures: BTreeMap<String, String>,
    /// Colour role (`yellow`, `red`) → a material of `textures`.
    #[serde(default)]
    pub skins: BTreeMap<String, String>,
    /// FS material name or `#id` → colour.
    #[serde(default)]
    pub colors: BTreeMap<String, [f64; 4]>,
    /// FS material names or `#id`s that are the body's paint (`exc_brand`,
    /// `body_color`), where the mod states no colour configuration and paints
    /// in a colour the yellow test misses: the D4's `colorScale` 0.7 0.35 0 is
    /// the game's Cat yellow in linear light (the D7's `colorMat0` is 0.753
    /// 0.337 0.018), and taken raw it is burnt orange.
    #[serde(default)]
    pub body: Vec<String>,
    /// FS material names or `#id`s drawn in the track's dark (`exc_tracks`):
    /// a Cat's undercarriage (track frames, rollers, idlers, sprockets), which
    /// the mod paints in its body's colour.
    #[serde(default)]
    pub dark: Vec<String>,
    /// FS shapes, by name (a trailing `*` matches any end), whose body paint
    /// is drawn in the track's dark instead: [`Self::dark`] where the mod
    /// paints its undercarriage with the very material its body wears.
    #[serde(default)]
    pub dark_nodes: Vec<String>,
    /// Texture stem → colour its transparency is baked over.
    #[serde(default)]
    pub over: BTreeMap<String, [f64; 3]>,
    #[serde(default)]
    pub flip: Stems,
    #[serde(default)]
    pub cut: Stems,
}

/// One `machines/<name>.toml`.
#[derive(Clone, Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Machine {
    #[serde(skip)]
    pub name: String,
    pub class: String,
    pub model: String,
    /// The vehicle XML, under the folder of unpacked mods.
    pub source: PathBuf,
    /// The store file that bundles `source` with items of their own (a
    /// blade, a ripper, an arm and its bucket) and says where each attaches
    /// ([`store`]): built as one vehicle. Under the folder of unpacked mods.
    pub bundle: Option<PathBuf>,
    /// Its mesh folder, under `downscaled/` and `full_detail/`.
    pub art: String,
    /// The name its picture is filed under (`icons/<picture>.png`,
    /// [`picture`]): what the simulator calls the machine, where that is not
    /// the spec's name.
    pub picture: Option<String>,
    #[serde(default)]
    pub hidden: Vec<String>,
    /// The nodes that draw its mirrors' glass, where the mod neither lists
    /// them in its `<mirrors>` nor calls them mirrors.
    #[serde(default)]
    pub mirrors: Vec<String>,
    /// FS nodes welded to the chassis.
    #[serde(default)]
    pub carrier: Vec<String>,
    pub body_color: [f64; 4],
    pub carrier_mass: Option<f64>,
    pub upper_mass: Option<f64>,
    pub counterweight: Option<f64>,
    pub relief_scale: Option<f64>,
    pub slew_torque: Option<f64>,
    pub design_tool_mass: Option<f64>,
    pub carrier_com_x: Option<f64>,
    pub origin_shift: Option<[f64; 3]>,
    pub steering_wheel: Option<String>,
    pub cab_camera: Option<[f64; 3]>,
    pub centre_hitch: Option<bool>,
    pub mid_grey_is_body: Option<bool>,
    /// The maker's figures, in the units it publishes them in ([`Published`]).
    #[serde(default)]
    pub published: Published,
    /// N at the tyres: a tyred machine's drive ([`tyres`]), from
    /// `[published]` `rimpull`.
    #[serde(skip)]
    pub tractive_force: Option<f64>,
    /// A tyred machine's transmission ([`tyres`]).
    pub transmission: Option<tyres::Transmission>,
    /// Metres, where the mod's wheel files do not say.
    pub tyre_radius: Option<f64>,
    /// A made tyre in place of the mod's ([`tread`]); one is made anyway
    /// where the mod brings none.
    pub tyre: Option<tread::Figures>,
    /// Fraction of triangles the downscaled set keeps.
    pub detail: Option<f64>,
    #[serde(default)]
    pub configs: BTreeMap<String, usize>,
    /// Ram role → multiplier on its rod speed.
    #[serde(default)]
    pub ram_speed: BTreeMap<String, f64>,
    /// FS wheel node → body, read off the mod.
    #[serde(skip)]
    pub wheels: BTreeMap<String, String>,
    pub axle: Option<Axle>,
    pub track: Option<Track>,
    /// FS hull → body.
    #[serde(default)]
    pub collision: BTreeMap<String, String>,
    /// Antenna site → place on the house.
    #[serde(default)]
    pub gnss: BTreeMap<String, [f64; 3]>,
    #[serde(default)]
    pub paint: PaintSpec,
    /// Link body → its figures.
    #[serde(default)]
    pub arm: BTreeMap<String, LinkFigures>,
    /// Ram role → the swing its barrel may pivot through, over the mod's.
    #[serde(default)]
    pub ram_pivot: BTreeMap<String, [f64; 2]>,
    #[serde(skip)]
    pub link: Vec<Link>,
    #[serde(skip)]
    pub ram: Vec<Ram>,
    #[serde(default)]
    pub mast: Vec<Mast>,
    pub mast_cable: Option<Place>,
    pub display: Option<Place>,
    /// Inertial sensors on any body: an inertial unit's site (`imu_<where>`) or the
    /// control box's own IMU (`r2`), each with its `_acc`, `_gyro` and
    /// `_quat` sensors. An excavator's arm IMUs come from its links.
    #[serde(default)]
    pub imu: Vec<Imu>,
    /// The points a total station shoots in a measure-up (a dozer's bolt
    /// line, cutting edge, tips and track): sites `measure.<name>`.
    #[serde(default)]
    pub measure: Vec<Measure>,
    /// Weld vertices and drop texture coordinates before simplifying.
    #[serde(default)]
    pub weld: bool,
    /// Meshes never simplified, as `<body>__<material>`.
    #[serde(default)]
    pub keep_whole: Vec<String>,
    pub dozer: Option<dozer::Spec>,
    /// A ripper on the machine's own tools ([`ripper`]).
    pub ripper: Option<ripper::Spec>,
    pub loader: Option<loader::Spec>,
    pub grader: Option<grader::Spec>,
    pub wheel_loader: Option<wheel_loader::Spec>,
    pub crawler_loader: Option<crawler_loader::Spec>,
    pub truck: Option<truck::Spec>,
    pub hauler: Option<hauler::Spec>,
    pub blade: Option<blade::Spec>,
    /// Tools (by id or pack) of another machine's own that it takes too:
    /// the doctor fails another machine's tool offered at its mounts unless
    /// named here (`fit.pack`).
    #[serde(default)]
    pub takes: Vec<String>,
    /// Its label in the tool catalog, for a machine that is a tool.
    pub label: Option<String>,
    /// Nodes the chosen configuration shows that its `objectChange` cannot
    /// reach (it names them by a name the i3d does not carry).
    #[serde(default)]
    pub force_visible: Vec<String>,
    /// `<movingTool>`s held at rest: a one-piece boom's knuckle.
    #[serde(default)]
    pub fixed_tools: Vec<String>,
    /// The machine this is a coupler variant of.
    pub base: Option<String>,
    /// Its chain wears the paint its mod gives it, lightly chipped (a Cat's
    /// yellow); without, the palette's dark track, as every chain did.
    #[serde(default)]
    pub belt_painted: bool,
    /// Leave the FS colour-picker yellow its own, not folded onto the body.
    #[serde(skip)]
    pub keep_yellow: bool,
    /// Where its MJCF goes under the assets, if not `<name>.xml`.
    #[serde(skip)]
    pub file: Option<PathBuf>,
    /// Put before every name that is not the tool contract's.
    #[serde(skip)]
    pub namespace: Option<String>,
    /// The spec file it was read from.
    #[serde(skip)]
    pub spec_path: Option<PathBuf>,
}

impl Machine {
    /// Read one spec.
    ///
    /// # Errors
    /// Unreadable or malformed.
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path).with_context(|| format!("read {}", path.display()))?;
        let mut machine: Self = toml::from_str(&text).with_context(|| format!("parse {}", path.display()))?;
        machine.name = path
            .file_stem()
            .context("a spec has a name")?
            .to_string_lossy()
            .into_owned();
        machine.spec_path = Some(path.to_path_buf());
        machine.settle()?;
        Ok(machine)
    }

    /// The mass of the tool its build leaves to the tool it is given, kg: a
    /// loader's stated, a wheel loader's from `tools.toml` by its bucket.
    #[must_use]
    pub fn tool_mass(&self) -> Option<f64> {
        if let Some(l) = &self.loader {
            return Some(l.tool_mass);
        }
        let source = match (&self.wheel_loader, &self.crawler_loader) {
            (Some(w), _) => w.bucket.source.clone(),
            (_, Some(c)) => c.bucket.source.clone(),
            _ => return None,
        };
        let path = self.spec_path.as_ref()?.parent()?.join("../tools.toml");
        let tools: toml::Table = std::fs::read_to_string(path).ok()?.parse().ok()?;
        tools.get("tool")?.as_table()?.values().find(|t| t.get("source").and_then(|s| s.as_str()) == source.to_str())?.get("mass")?.as_float()
    }

    /// The i3ds the catalog builds its tools from (`tools.toml`), so a
    /// bundle leaves those items to it ([`store`]).
    fn catalog_i3ds(&self, mods: &Path, data: &[PathBuf]) -> Vec<PathBuf> {
        let Some(path) = self.spec_path.as_ref().and_then(|p| p.parent()).map(|d| d.join("../tools.toml")) else { return Vec::new() };
        let Some(tools) = std::fs::read_to_string(path).ok().and_then(|t| t.parse::<toml::Table>().ok()) else { return Vec::new() };
        let sources = tools.get("tool").and_then(|t| t.as_table()).into_iter().flat_map(|t| t.values()).filter_map(|t| t.get("source")?.as_str());
        sources
            .filter_map(|s| i3d_to_mjcf::Vehicle::load(&mods.join(s), &std::collections::HashMap::new(), data).ok())
            .map(|v| v.i3d)
            .collect()
    }

    /// Hand each class rule the published figures it works from.
    fn settle(&mut self) -> Result<()> {
        let p = self.published.clone();
        if let Some(k) = p.figures.keys().find(|k| !published::FIGURES.iter().any(|(id, _)| id == k)) {
            let known: Vec<&str> = published::FIGURES.iter().map(|f| f.0).collect();
            bail!("{}: `[published] {k}` is no figure the doctor measures; the known: {}", self.name, known.join(", "));
        }
        if let Some(k) = p.drawn_off.keys().find(|k| !p.figures.contains_key(*k)) {
            bail!("{}: `[published] drawn_off` names `{k}`, which [published] does not state", self.name);
        }
        let tracked_speed = p.top_speed.map(|v| v / 3.6);
        if self.dozer.is_some() {
            let (mass, speed, pump) = (p.mass(self)?, p.top_speed(self)?, p.pump(self)?);
            let d = self.dozer.as_mut().context("checked")?;
            (d.total_mass, d.top_speed, d.pump, d.rimpull) = (mass, speed, pump, p.rimpull.map(|v| v * 1000.0));
        }
        if self.loader.is_some() {
            let (mass, speed, pump) = (p.mass(self)?, p.top_speed(self)?, p.pump(self)?);
            let wheeled = self.loader.as_ref().is_some_and(|l| l.wheels.is_some());
            let pull = if wheeled { p.rimpull(self)? } else { 0.0 };
            let l = self.loader.as_mut().context("checked")?;
            (l.operating_mass, l.top_speed, l.pump) = (mass, speed, pump);
            if let Some(w) = &mut l.wheels {
                w.tractive_force = pull;
            }
        }
        if self.wheel_loader.is_some() {
            let pump = p.pump(self)?;
            self.wheel_loader.as_mut().context("checked")?.pump = pump;
        }
        if self.crawler_loader.is_some() {
            let (mass, speed, pump) = (p.mass(self)?, p.top_speed(self)?, p.pump(self)?);
            let c = self.crawler_loader.as_mut().context("checked")?;
            (c.total_mass, c.top_speed, c.pump, c.rimpull) = (mass, speed, pump, p.rimpull.map(|v| v * 1000.0));
        }
        if self.grader.is_some() {
            let mass = p.mass(self)?;
            self.grader.as_mut().context("checked")?.total_mass = mass;
        }
        if self.truck.is_some() {
            let mass = p.mass(self)?;
            self.truck.as_mut().context("checked")?.total_mass = mass;
        }
        if self.hauler.is_some() {
            let mass = p.mass(self)?;
            self.hauler.as_mut().context("checked")?.total_mass = mass;
        }
        if let Some(t) = &mut self.track {
            t.top_speed = tracked_speed.map(|v| v * 3.6);
        }
        if self.transmission.is_some() {
            let (pull, power) = (p.rimpull(self)?, p.need(self, "power")?);
            self.tractive_force = Some(pull);
            self.transmission.as_mut().context("checked")?.power = power;
        }
        Ok(())
    }

    /// Every machine in a folder, sorted by name.
    ///
    /// # Errors
    /// The folder or a spec cannot be read.
    pub fn load_all(root: &Path) -> Result<Vec<Self>> {
        let mut paths: Vec<PathBuf> = std::fs::read_dir(root)
            .with_context(|| format!("read {}", root.display()))?
            .filter_map(|e| e.ok().map(|e| e.path()))
            .filter(|p| p.extension().is_some_and(|e| e == "toml"))
            .collect();
        paths.sort();
        paths.iter().map(|p| Self::load(p)).collect()
    }

    /// `fittings/<name>.json`: the lamps, mirrors, cameras and monitors its
    /// mod states, placed in the vehicle as assembled (`i3d-to-mjcf`'s
    /// fittings export, before any node is forced visible), less the lamps
    /// on what the spec hides.
    fn write_fittings(&self, loaded: &mut i3d_to_mjcf::Loaded, out: &Path) -> Result<i3d_to_mjcf::fittings::Fittings> {
        let export = |loaded: &_| i3d_to_mjcf::fittings::of(loaded, StartPose::Authored).with_context(|| format!("{}: fittings", self.name));
        let mut fittings = export(loaded)?;
        let drawn: Vec<bool> = loaded.scene.nodes.iter().map(|n| n.visible).collect();
        for node in loaded.scene.nodes.iter_mut().filter(|n| self.hidden.contains(&n.name)) {
            node.visible = false;
        }
        fittings.lamps = export(loaded)?.lamps;
        loaded.scene.nodes.iter_mut().zip(drawn).for_each(|(n, v)| n.visible = v);
        for name in &self.mirrors {
            let id = loaded.vehicle.node(&loaded.scene, name).with_context(|| format!("{}: no mirror `{name}`", self.name))?;
            fittings.mirrors.extend(i3d_to_mjcf::fittings::glasses(loaded, id));
        }
        let json = fittings.to_json().with_context(|| format!("{}: fittings", self.name))?;
        let dir = out.join("fittings");
        std::fs::create_dir_all(&dir).with_context(|| format!("create {}", dir.display()))?;
        let path = dir.join(format!("{}.json", self.name));
        // Replaced, never written through: the tree may be a linked copy.
        let _ = std::fs::remove_file(&path);
        std::fs::write(&path, json + "\n").with_context(|| format!("write {}", path.display()))?;
        Ok(fittings)
    }

    /// Build this machine into the `assets/` tree at `out`.
    ///
    /// # Errors
    /// A source is missing or malformed, or the output cannot be written.
    pub fn build(&self, mods: &Path, data: &[PathBuf], out: &Path) -> Result<forge::Built> {
        let mut options = Options { pose: StartPose::Authored, data_dirs: data.to_vec(), ..Options::default() };
        options.configs.extend(self.configs.iter().map(|(k, v)| (k.clone(), *v)));
        let mut loaded = match &self.bundle {
            Some(bundle) => {
                let elements = store::Bundle::read(&mods.join(bundle))?.map(|b| b.elements).unwrap_or_default();
                anyhow::ensure!(
                    elements.first().is_some_and(|e| *e == mods.join(&self.source)),
                    "{}: its bundle `{}` does not start with its source `{}`",
                    self.name,
                    bundle.display(),
                    self.source.display()
                );
                store::assemble_item(&mods.join(bundle), &options, &self.catalog_i3ds(mods, data))
            }
            None => shown::assemble_loaded(&mods.join(&self.source), &options),
        }
        .with_context(|| format!("assemble {}", self.name))?;
        let fittings = self.write_fittings(&mut loaded, out)?;
        for name in &self.force_visible {
            let id = loaded
                .vehicle
                .node(&loaded.scene, name)
                .with_context(|| format!("{}: no node `{name}`", self.name))?;
            loaded.scene.nodes[id.index()].visible = true;
        }
        let mut rigged = self.clone();
        // A track's wheels and shoes as the mod's crawler wheels state them,
        // where the spec does not.
        let crawler = |pick: fn(&i3d_to_mjcf::vehicle::Wheel) -> Option<f64>, what: &str| {
            loaded
                .vehicle
                .wheels
                .iter()
                .filter(|w| w.physics.crawler.is_some() || w.physics.tire_type.as_deref() == Some("crawler"))
                .find_map(pick)
                .with_context(|| format!("{}: the mod's crawler wheels state no {what}: state it in the spec", self.name))
        };
        if let Some(t) = &mut rigged.track {
            if t.radius <= 0.0 {
                t.radius = crawler(|w| w.radius, "radius")?;
            }
            if t.shoe_width <= 0.0 {
                t.shoe_width = crawler(|w| w.width, "width")?;
            }
        }
        // A rocking axle as the mod hangs it: the component joint that lets
        // a component roll, its node and its travel.
        if let Some(a) = &mut rigged.axle
            && (a.node.is_empty() || a.range <= 0.0)
        {
            let joint = loaded
                .vehicle
                .joints
                .iter()
                .find(|j| j.rot_limit.max_element() > 1e-4)
                .with_context(|| format!("{}: [axle] states no node and the mod's component joints none that rolls", self.name))?;
            if a.node.is_empty() {
                a.node.clone_from(&joint.node);
            }
            if a.range <= 0.0 {
                a.range = joint.rot_limit.max_element();
            }
        }
        if let Some(d) = &mut rigged.dozer
            && d.shoe_width <= 0.0
        {
            d.shoe_width = crawler(|w| w.width, "width")?;
        }
        if self.class == "excavator" {
            (rigged.link, rigged.ram) = arm::rig(self, &loaded)?;
            if self.track.is_none() {
                rigged.wheels = arm::wheels(self, &loaded)?;
            }
        }
        match self.class.as_str() {
            "grader" => rigged.origin_shift = Some(grader::standing(self, &loaded)?),
            "truck" => rigged.origin_shift = Some(truck::standing(self, &loaded)?),
            "grader_blade" => {
                blade::fit_wheels(self, &mut loaded, data)?;
                rigged.file = Some(PathBuf::from(format!("{}.xml", self.art)));
                rigged.namespace = Some(format!("{}_", self.name));
            }
            _ => {}
        }
        let mut drawn = self.ripper.as_ref().and_then(|r| ripper::carry(&mut loaded, r.lift_range));
        if let Some((was, drop)) = crawler_loader::lay(self, &mut loaded, mods, data)? {
            // The first pose's are the worlds as drawn.
            drawn.get_or_insert(was);
            if let Some(c) = &mut rigged.crawler_loader {
                c.drop = drop;
            }
        }
        let mut forge = Forge::new(&rigged, &loaded, mods, data, out)?;
        if let Some(drawn) = &drawn {
            forge.set_drawn(drawn);
        }
        match self.class.as_str() {
            "excavator" => excavator::build(&mut forge)?,
            "dozer" => dozer::build(&mut forge)?,
            "loader" => loader::build(&mut forge)?,
            "grader" => grader::build(&mut forge)?,
            "wheel_loader" => wheel_loader::build(&mut forge)?,
            "crawler_loader" => crawler_loader::build(&mut forge)?,
            "truck" => truck::build(&mut forge)?,
            "hauler" => hauler::build(&mut forge)?,
            "grader_blade" => blade::build(&mut forge)?,
            other => bail!("{}: no rules for class `{other}`", self.name),
        }
        let tyred = match self.class.as_str() {
            "excavator" => self.track.is_none(),
            "grader" | "wheel_loader" | "truck" | "hauler" => true,
            _ => false,
        };
        if tyred {
            tyres::apply(&mut forge)?;
        }
        // The functions whose ram retracts for `+` lever: a dozer's lift, a
        // wheel loader's Z-bar tilt (`+` is up and dump on every machine).
        let reversed: &[&str] = match self.class.as_str() {
            "dozer" => &["lift"],
            // A Z-bar: the tilt ram on the frame turns a bellcrank, its rod out
            // rolling the tool back (the L90, the LR636).
            "wheel_loader" | "crawler_loader" => &["tilt"],
            _ => &[],
        };
        published::write(&mut forge, reversed);
        // A dozer with attachers offers them to its own pack's tools; a
        // wheel or crawler loader's coupler is its own bucket's (the L90 was
        // offered a 1.1 m excavator bucket, the excavators the L90's 2.7 m
        // shovel). A compact loader's plate is the universal skid-steer one:
        // it takes any tool made for it (the BBM grader blade on the 335P).
        let own_tools = matches!(self.class.as_str(), "dozer" | "wheel_loader" | "crawler_loader");
        let chained = matches!(self.class.as_str(), "excavator" | "loader" | "wheel_loader" | "crawler_loader") || (own_tools && !forge.ports.is_empty());
        let row = chained.then(|| catalog::MachineRow {
            stem: self.name.clone(),
            base: self.base.clone().unwrap_or_else(|| self.name.clone()),
            file: format!("{}.xml", self.name),
            coupler: {
                let chosen = self.configs.get("attacherJoint").copied().unwrap_or(1);
                loaded.vehicle.attacher_configs.get(chosen.saturating_sub(1)).cloned()
            },
            pack: if own_tools { catalog::mod_id(&self.source) } else { catalog::pack_id(&self.source) },
            frame: forge.frame_fix.unwrap_or([1.0, 0.0, 0.0, 0.0]),
            mounts: forge.ports.clone(),
            own_tools,
        });
        if tyred && let Some(force) = self.tractive_force {
            forge.require(doctor::provenance::Requirement {
                kind: "pull".into(),
                rule: "tyres".into(),
                part: "function.drive".into(),
                want: force,
                unit: "N".into(),
                why: format!("[published] rimpull {:.0} kN at the tyres, at stall", force / 1000.0),
                fix: "tyres.rs sets the hubs' torque from it over the largest driven tyre's radius".into(),
                ..Default::default()
            });
        }
        let gaps = cab::gaps(&forge, &fittings)?;
        let notes = std::mem::take(&mut forge.notes);
        let requirements = std::mem::take(&mut forge.requirements);
        let mut built = forge.finish()?;
        let stem = rigged.file.as_ref().and_then(|p| p.file_stem()).map_or_else(|| self.name.clone(), |s| s.to_string_lossy().into_owned());
        let facts = doctor::provenance::facts(&loaded);
        let text = std::fs::read_to_string(self.spec_path.as_deref().unwrap_or(Path::new(""))).unwrap_or_default();
        doctor::provenance::Provenance {
            machine: self.name.clone(),
            class: self.class.clone(),
            source: self.source.display().to_string(),
            spec: doctor::provenance::spec_lines(&text, &facts),
            facts,
            rules: notes,
            requirements,
            gaps,
            build: doctor::provenance::build_of(self.spec_path.as_deref().and_then(Path::parent).unwrap_or(Path::new("."))),
            doctor: None,
        }
        .write(out, &stem)?;
        built.row = row;
        if self.class == "grader_blade" {
            let label = self.label.clone().unwrap_or_else(|| self.name.clone());
            let file = format!("{}.xml", self.art);
            built.tool_row = Some(blade::row(&self.name, &catalog::pack_id(&self.source), &label, &file));
        }
        Ok(built)
    }
}
