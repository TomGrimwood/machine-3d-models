//! A mod's materials as the palette a simulator paints: textures staged, FS's
//! colours kept per material, the named materials liveries and finishes find.

use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};

use anyhow::Result;
use i3d_to_mjcf::Loaded;
use i3d_to_mjcf::i3d::Material as FsMaterial;
use i3d_to_mjcf::texture::{self, Image};
use i3d_to_mjcf::vehicle::resolve_file;

use crate::Machine;
use crate::el::El;

/// Longest side of a texture, pixels.
const MAX_TEXTURE: usize = 1024;

fn stem_of(file: &str) -> String {
    let normal = file.replace('\\', "/");
    Path::new(&normal)
        .file_stem()
        .map(|s| s.to_string_lossy().to_lowercase())
        .unwrap_or_default()
}

/// What a `colorMask` face that names FS's shared library is drawn in.
const LIBRARY_GREY: [f64; 3] = [0.12, 0.12, 0.12];

/// A linear FS colour channel as MJCF's rgba takes it.
pub(crate) fn srgb(c: f64) -> f64 {
    if c <= 0.003_130_8 { 12.92 * c } else { 1.055 * c.powf(1.0 / 2.4) - 0.055 }
}

fn rgba(c: [f64; 4]) -> String {
    format!("{:.4} {:.4} {:.4} {:.4}", c[0], c[1], c[2], c[3])
}

fn material(name: &str, color: &str, specular: f64, shininess: f64) -> El {
    El::new("material")
        .with("name", name)
        .with("rgba", color)
        .with("specular", specular.to_string())
        .with("shininess", shininess.to_string())
}

/// The machine's palette.
pub struct Paint {
    machine_body: [f64; 4],
    textures: BTreeMap<String, String>,
    skins: BTreeMap<String, String>,
    colors: BTreeMap<String, [f64; 4]>,
    body: Vec<String>,
    dark: Vec<String>,
    dark_nodes: Vec<String>,
    mid_grey_is_body: bool,
    keep_yellow: bool,
    fs: HashMap<u32, FsMaterial>,
    files: HashMap<u32, String>,
    /// Texture stems staged for this machine.
    staged: Vec<String>,
    declared: BTreeMap<String, El>,
    textures_declared: Vec<El>,
    cuts: HashMap<String, Image>,
    /// Where this machine's textures are written, and their folder's name.
    out: PathBuf,
    art: String,
}

/// `m` is in a spec's list of FS material names or `#id`s.
fn named(list: &[String], m: &FsMaterial) -> bool {
    list.iter().any(|n| *n == m.name || *n == format!("#{}", m.id))
}

impl Paint {
    /// Stage the textures and declare the palette.
    ///
    /// # Errors
    /// A texture cannot be read or written.
    pub fn new(m: &Machine, loaded: &Loaded, data: &[PathBuf], out: &Path) -> Result<Self> {
        let body = m.body_color;
        let brand = rgba(body);
        let translucent = rgba([body[0], body[1], body[2], 0.35]);
        let mut declared = BTreeMap::new();
        for (name, color, specular, shininess) in [
            ("exc_brand", brand.as_str(), 0.1, 0.1),
            ("exc_brand_translucent", translucent.as_str(), 0.1, 0.1),
            ("exc_bucket", "0.2 0.2 0.2 1", 0.2, 0.1),
            ("exc_tracks", "0.15 0.15 0.15 1", 0.1, 0.05),
            ("exc_linkage_steel", "0.38 0.39 0.42 1", 0.45, 0.4),
            ("exc_ram_barrel", "0.20 0.21 0.23 1", 0.1, 0.05),
            ("exc_ram_rod", "0.72 0.74 0.78 1", 0.35, 0.4),
            ("fs_charcoal", "0.08 0.075 0.075 1", 0.12, 0.08),
            ("fs_glass", "0.55 0.70 0.78 0.28", 0.45, 0.5),
        ] {
            declared.insert(name.to_owned(), material(name, color, specular, shininess));
        }

        let scene = &loaded.scene;
        let base = scene.path.parent().unwrap_or(Path::new("."));
        let mut textures_declared = Vec::new();
        let mut staged = Vec::new();
        let mut cuts = HashMap::new();
        for (stem, name) in &m.paint.textures {
            // A scene can name one stem at several paths, only some of them here.
            let mut named: Vec<&String> = scene.files.values().filter(|f| stem_of(f) == *stem).collect();
            named.sort();
            let source = named.into_iter().find_map(|f| {
                resolve_file(f, base, data).or_else(|| resolve_file(f, &loaded.vehicle.mod_root, data))
            });
            let Some(source) = source else { continue };
            let mut image = texture::load(&source, MAX_TEXTURE)?;
            if m.paint.flip.stems.contains(stem) {
                image.flip();
            }
            if m.paint.cut.stems.contains(stem) {
                cuts.insert(name.clone(), image.clone());
            }
            let over = m.paint.over.get(stem);
            if let Some(color) = over {
                image.over(*color);
            }
            let file = format!("{}/{stem}.png", m.art);
            let path = out.join("downscaled").join(&file);
            if let Some(dir) = path.parent() {
                std::fs::create_dir_all(dir)?;
            }
            let _ = std::fs::remove_file(&path);
            image.save(&path)?;
            textures_declared.push(El::new("texture").with("name", name.clone()).with("type", "2d").with("file", file));
            let shine = if over.is_some() { 0.1 } else { 0.2 };
            declared.insert(name.clone(), material(name, "1 1 1 1", shine, shine).with("texture", name.clone()));
            staged.push(stem.clone());
        }

        let mut paint = Self {
            machine_body: body,
            textures: m.paint.textures.clone(),
            skins: m.paint.skins.clone(),
            colors: m.paint.colors.clone(),
            body: m.paint.body.clone(),
            dark: m.paint.dark.clone(),
            dark_nodes: m.paint.dark_nodes.clone(),
            mid_grey_is_body: m.mid_grey_is_body.unwrap_or(false),
            keep_yellow: m.keep_yellow,
            fs: scene.materials.clone(),
            files: scene.files.clone(),
            staged,
            declared,
            textures_declared,
            cuts,
            out: out.to_owned(),
            art: m.art.clone(),
        };
        paint.declare_fs();
        Ok(paint)
    }

    fn is_glass(&self, m: &FsMaterial, node: &str) -> bool {
        let name = m.name.to_lowercase();
        name.contains("glass")
            || name.contains("window")
            || m.texture
                .and_then(|t| self.files.get(&t))
                .is_some_and(|f| stem_of(f).contains("window"))
            || node.to_lowercase().contains("glass")
    }

    /// The spec names it as the body's paint.
    fn is_body(&self, m: &FsMaterial) -> bool {
        named(&self.body, m)
    }

    /// The spec names it as the undercarriage's, drawn dark.
    fn is_dark(&self, m: &FsMaterial) -> bool {
        named(&self.dark, m)
    }

    fn color_override(&self, m: &FsMaterial) -> Option<[f64; 4]> {
        self.colors
            .get(&format!("#{}", m.id))
            .or_else(|| self.colors.get(&m.name))
            .copied()
    }

    /// A vehicle-shader colour that folds onto a named paint.
    fn paint_skin(&self, [r, g, b]: [f64; 3]) -> Option<String> {
        let skin = |role: &str| {
            self.skins
                .get(role)
                .filter(|name| self.textures.values().any(|v| v == *name))
                .cloned()
        };
        if !self.keep_yellow && r >= 0.85 && b <= 0.25 && g >= 0.15 {
            return Some(skin("yellow").unwrap_or_else(|| "exc_brand".to_owned()));
        }
        if r >= 0.85 && b <= 0.25
            && let Some(red) = skin("red") {
                return Some(red);
            }
        let chroma = r.max(g).max(b) - r.min(g).min(b);
        let high = r.max(g).max(b);
        if chroma < 0.08 && high < 0.35 {
            return Some("fs_charcoal".to_owned());
        }
        if chroma < 0.08 && high < 0.85 && self.mid_grey_is_body {
            return Some("exc_brand".to_owned());
        }
        None
    }

    /// One palette entry per FS material that keeps its own colour.
    fn declare_fs(&mut self) {
        let materials: Vec<FsMaterial> = self.fs.values().cloned().collect();
        for m in materials {
            if self.is_body(&m) || self.is_dark(&m) {
                continue;
            }
            if let Some(color) = self.color_override(&m) {
                let name = format!("fs_mc_{}", m.id);
                self.declared.insert(name.clone(), material(&name, &rgba(color), 0.15, 0.15));
                continue;
            }
            let textured = m
                .texture
                .and_then(|t| self.files.get(&t))
                .is_some_and(|f| self.textures.contains_key(&stem_of(f)));
            if textured {
                continue;
            }
            if let Some([r, g, b]) = m.color_scale {
                if self.is_glass(&m, "") {
                    let name = format!("fs_glass_{}", m.id);
                    self.declared.insert(name.clone(), material(&name, &rgba([r, g, b, 0.3]), 0.45, 0.5));
                } else if self.paint_skin([r, g, b]).is_none() {
                    let name = format!("fs_cs_{}", m.id);
                    self.declared.insert(name.clone(), material(&name, &rgba([r, g, b, 1.0]), 0.15, 0.15));
                }
            } else if let Some(color) = m.diffuse {
                let name = format!("fs_d_{}", m.id);
                self.declared.insert(name.clone(), material(&name, &rgba(color), 0.15, 0.15));
            }
        }
    }

    /// The palette entry for one i3d material slot of the shape `node`.
    pub fn material(&mut self, id: Option<u32>, color_slot: Option<u8>, fallback: &str, node: &str) -> String {
        let chosen = self.choose(id, color_slot, fallback, node);
        let dark = |d: &String| d.strip_suffix('*').map_or(d == node, |start| node.starts_with(start));
        if chosen == "exc_brand" && self.dark_nodes.iter().any(dark) {
            return "exc_tracks".to_owned();
        }
        chosen
    }

    fn choose(&mut self, id: Option<u32>, color_slot: Option<u8>, fallback: &str, node: &str) -> String {
        let Some(m) = id.and_then(|i| self.fs.get(&i)).cloned() else {
            return fallback.to_owned();
        };
        if self.is_glass(&m, node) {
            let Some([r, g, b]) = m.color_scale else {
                return "fs_glass".to_owned();
            };
            let name = format!("fs_glass_{}", m.id);
            self.declared
                .entry(name.clone())
                .or_insert_with(|| material(&name, &rgba([r, g, b, 0.3]), 0.45, 0.5));
            return name;
        }
        let blob = format!("{} {node}", m.name).to_lowercase();
        if blob.contains("rubber") || blob.contains("hose") {
            return "fs_charcoal".to_owned();
        }
        if self.is_dark(&m) {
            return "exc_tracks".to_owned();
        }
        if self.is_body(&m) {
            return "exc_brand".to_owned();
        }
        if self.color_override(&m).is_some() {
            return format!("fs_mc_{}", m.id);
        }
        if let Some(stem) = m.texture.and_then(|t| self.files.get(&t)).map(|f| stem_of(f))
            && self.staged.contains(&stem)
                && let Some(name) = self.textures.get(&stem) {
                    return name.clone();
                }
        if let (Some(k), Some(mask)) = (color_slot, m.color_mask) {
            let linear = mask.get(usize::from(k)).copied().unwrap_or(LIBRARY_GREY);
            let scale = if k == 8 { LIBRARY_GREY } else { linear.map(srgb) };
            if let Some(skin) = self.paint_skin(scale) {
                return skin;
            }
            let name = format!("fs_cm_{}_{k}", m.id);
            self.declared
                .entry(name.clone())
                .or_insert_with(|| material(&name, &rgba([scale[0], scale[1], scale[2], 1.0]), 0.15, 0.15));
            return name;
        }
        if let Some(scale) = m.color_scale {
            return self
                .paint_skin(scale)
                .unwrap_or_else(|| format!("fs_cs_{}", m.id));
        }
        if m.diffuse.is_some() {
            return format!("fs_d_{}", m.id);
        }
        fallback.to_owned()
    }

    /// The colour an i3d material slot states, as MJCF's rgba takes it: the
    /// shader's colours are in linear light.
    #[must_use]
    pub fn stated(&self, id: u32, color_slot: u8) -> Option<[f64; 3]> {
        let m = self.fs.get(&id)?;
        let linear = match m.color_mask {
            Some(mask) => *mask.get(usize::from(color_slot))?,
            None => m.color_scale?,
        };
        Some(linear.map(srgb))
    }

    /// A painted chain that has worked a little: `paint` lightly chipped to
    /// steel and rust, bare on the grousers' very tips (the user: "just
    /// yellow with chipped paint, very light"). A texture up a link's height (its `v`), so a shoe wears
    /// it whole; never the body's own clean paint.
    ///
    /// # Errors
    /// The texture cannot be written.
    pub fn worn_track(&mut self, paint: [f64; 3]) -> Result<String> {
        const SIZE: usize = 128;
        const DIRT: [f64; 3] = [0.22, 0.17, 0.12];
        const STEEL: [f64; 3] = [0.34, 0.32, 0.30];
        const RUST: [f64; 3] = [0.30, 0.16, 0.08];
        let name = "exc_track_worn";
        if self.declared.contains_key(name) {
            return Ok(name.to_owned());
        }
        // A fixed hash: the same texture every build.
        let noise = |x: usize, y: usize| {
            let mut h = (x as u32).wrapping_mul(0x9e37_79b1) ^ (y as u32).wrapping_mul(0x85eb_ca6b);
            h ^= h >> 15;
            h = h.wrapping_mul(0x2c1b_3c6d);
            h ^= h >> 12;
            f64::from(h & 0xffff) / 65535.0
        };
        let mix = |a: [f64; 3], b: [f64; 3], t: f64| [0, 1, 2].map(|k| a[k] + (b[k] - a[k]) * t.clamp(0.0, 1.0));
        let dull = mix(paint.map(|c| c * 0.92), DIRT, 0.08);
        let mut rgba = Vec::with_capacity(SIZE * SIZE * 4);
        for row in 0..SIZE {
            // The image's first row is the top of a link: its grouser's tip.
            let up = 1.0 - row as f64 / (SIZE - 1) as f64;
            for col in 0..SIZE {
                // Scrapes run along the link; chips are patches.
                let scrape = noise(col / 2, row / 9 + 400);
                let chip = noise(col / 3 + 90, row / 3);
                let grain = noise(col, row) - 0.5;
                let bare = ((up - 0.9) / 0.08 + (scrape - 0.5) * 0.5).clamp(0.0, 1.0);
                let mut c = mix(dull, STEEL, bare);
                if chip > 0.93 && bare < 0.6 {
                    c = mix(c, if scrape > 0.5 { STEEL } else { RUST }, 0.75);
                }
                c = c.map(|v| (v * (1.0 + 0.1 * grain)).clamp(0.0, 1.0));
                rgba.extend(c.map(|v| (v * 255.0).round() as u8));
                rgba.push(255);
            }
        }
        let image = Image { width: SIZE, height: SIZE, rgba };
        let file = format!("{}/track_worn.png", self.art);
        let path = self.out.join("downscaled").join(&file);
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir)?;
        }
        let _ = std::fs::remove_file(&path);
        image.save(&path)?;
        self.textures_declared.push(El::new("texture").with("name", name).with("type", "2d").with("file", file));
        self.declared.insert(
            name.to_owned(),
            material(name, "1 1 1 1", 0.3, 0.2).with("texture", name).with("metallic", "0.15").with("roughness", "0.75"),
        );
        Ok(name.to_owned())
    }

    /// The image a decal material is cut to.
    #[must_use]
    pub fn cut_image(&self, material: &str) -> Option<&'static Image> {
        // Leaked once per machine build: a build is a short-lived process.
        self.cuts
            .get(material)
            .map(|image| &*Box::leak(Box::new(image.clone())))
    }

    /// Textures and materials, for `<asset>`.
    pub fn declared(&mut self) -> Vec<El> {
        let mut out = std::mem::take(&mut self.textures_declared);
        out.extend(std::mem::take(&mut self.declared).into_values());
        let _ = self.machine_body;
        out
    }
}
