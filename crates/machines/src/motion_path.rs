//! A crawler's motion path: where the game runs a track.
//!
//! FS draws a track as a straight strip of links and bends it along a path
//! its maker baked into the mod: the belt's material carries a custom map
//! `trackArray` (`mTrackArray` in FS22; shader variation `motionPath...`), a small half-float
//! texture whose first layer is the path's points, in the belt shape's own
//! frame, FS axes (Y up, Z along the machine). The strip's length
//! (`scrollLength` in the crawler's file) is laid once round it. So the mod
//! says where its belt goes, round whatever wheels and sprockets it has, and
//! nothing here is guessed from them.

use std::path::Path;

use glam::DVec3;

/// A track's path as its mod bakes it.
pub struct MotionPath {
    /// The loop's points in order, in the belt shape's frame, FS axes.
    pub points: Vec<DVec3>,
    /// The strip's length that is laid once round the loop, m.
    pub scroll: f64,
}

impl MotionPath {
    /// Round the loop, m.
    #[must_use]
    pub fn length(&self) -> f64 {
        let n = self.points.len();
        (0..n).map(|i| self.points[i].distance(self.points[(i + 1) % n])).sum()
    }
}

/// An IEEE half as a float.
fn half(bits: u16) -> f64 {
    let (sign, exp, frac) = (bits >> 15, (bits >> 10) & 0x1f, f64::from(bits & 0x3ff));
    let value = match exp {
        0 => frac / 1024.0 * 2f64.powi(-14),
        31 => f64::INFINITY,
        e => (1.0 + frac / 1024.0) * 2f64.powi(i32::from(e) - 15),
    };
    if sign == 1 { -value } else { value }
}

/// The first layer of a DX10 `R16G16B16A16_FLOAT` texture: its texels' XYZ.
fn decode(bytes: &[u8]) -> Option<Vec<DVec3>> {
    const HEADER: usize = 148;
    const RGBA16F: u32 = 10;
    let word = |at: usize| Some(u32::from_le_bytes(bytes.get(at..at + 4)?.try_into().ok()?));
    if bytes.get(..4)? != b"DDS " || bytes.get(84..88)? != b"DX10" || word(128)? != RGBA16F {
        return None;
    }
    let count = (word(12)? * word(16)?) as usize;
    let texels = bytes.get(HEADER..HEADER + count * 8)?;
    let points = texels
        .as_chunks::<8>()
        .0
        .iter()
        .map(|t| {
            let h = |i: usize| half(u16::from_le_bytes([t[i], t[i + 1]]));
            DVec3::new(h(0), h(2), h(4))
        })
        .collect::<Vec<_>>();
    (points.len() >= 8 && points.iter().all(|p| p.is_finite())).then_some(points)
}

/// The motion path of the crawler file `crawler` (a `<crawler filename>`,
/// from the mod's root): its belt scene's track array map. `None` where
/// the mod bakes none.
#[must_use]
pub fn read(mod_root: &Path, crawler: &str) -> Option<MotionPath> {
    let text = std::fs::read_to_string(mod_root.join(crawler)).ok()?;
    let doc = roxmltree::Document::parse(text.trim_start_matches('\u{feff}')).ok()?;
    let scene_file = mod_root.join(doc.descendants().find(|n| n.has_tag_name("file"))?.attribute("name")?);
    let scroll = doc
        .descendants()
        .find(|n| n.has_tag_name("scrollerNode"))
        .and_then(|n| n.attribute("scrollLength"))
        .and_then(|s| s.trim().parse().ok())?;
    let text = std::fs::read_to_string(&scene_file).ok()?;
    let scene = roxmltree::Document::parse(text.trim_start_matches('\u{feff}')).ok()?;
    // `trackArray` in FS25's shader, `mTrackArray` in FS22's.
    let is_path = |n: &roxmltree::Node| n.has_tag_name("Custommap") && n.attribute("name").is_some_and(|name| name.to_lowercase().ends_with("trackarray"));
    let map = scene.descendants().find(is_path)?.attribute("fileId")?;
    let name = scene.descendants().find(|n| n.has_tag_name("File") && n.attribute("fileId") == Some(map))?.attribute("filename")?;
    let points = decode(&std::fs::read(scene_file.parent()?.join(name)).ok()?)?;
    Some(MotionPath { points, scroll })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn halves_decode() {
        assert_eq!(half(0x3c00), 1.0);
        assert_eq!(half(0xc000), -2.0);
        assert_eq!(half(0x0000), 0.0);
        assert!((half(0x3555) - 1.0 / 3.0).abs() < 1e-3);
    }
}
