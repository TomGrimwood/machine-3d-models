//! The static checks: each a function over the [`Model`], the [`Gear`] told
//! apart in it and, when there is one, the build's [`Provenance`]. A check
//! returns one [`Finding`] per thing it measured; [`CHECKS`] holds each
//! with what it measures and the past fault it would have caught.

use glam::DVec3;

use super::gear::{Gear, Role, Wheel};
use super::model::{JointKind, Model, Shape};
use super::provenance::Provenance;
use super::{Finding, Level};

pub struct Ctx<'a> {
    pub model: &'a Model,
    pub gear: &'a Gear,
    pub prov: Option<&'a Provenance>,
}

/// One check: its id (`topic.what`), what it measures and why, the past
/// faults it would have caught, and the function.
pub struct Check {
    pub id: &'static str,
    pub explain: &'static str,
    pub past: &'static str,
    pub run: fn(&Ctx) -> Vec<Finding>,
}

const G: f64 = 9.81;

impl Ctx<'_> {
    pub(super) fn name(&self, b: usize) -> &str {
        &self.model.bodies[b].name
    }

    /// The drawn tyre (or roller) round wheel `w`: its radius and width off
    /// the visual meshes on its body, and its middle's offset along the axle
    /// from the contact shape's.
    pub fn drawn(&self, w: &Wheel) -> Option<(f64, f64, f64)> {
        let m = self.model;
        let pts: Vec<DVec3> = m
            .geoms
            .iter()
            .filter(|g| g.body == w.body && !g.collides() && g.shape == Shape::Mesh)
            .flat_map(|g| m.points(g))
            .collect();
        let radial = |p: DVec3| {
            let d = p - w.centre;
            (d - w.axis * d.dot(w.axis)).length()
        };
        let r = pts.iter().map(|&p| radial(p)).fold(0.0, f64::max);
        if r <= 0.0 {
            return None;
        }
        let along: Vec<f64> = pts.iter().filter(|&&p| radial(p) > 0.7 * r).map(|&p| (p - w.centre).dot(w.axis)).collect();
        let lo = along.iter().copied().fold(f64::INFINITY, f64::min);
        let hi = along.iter().copied().fold(f64::NEG_INFINITY, f64::max);
        Some((r, hi - lo, (hi + lo) / 2.0))
    }

    pub(super) fn mass(&self) -> (f64, DVec3) {
        self.model.mass_of(&self.model.machine())
    }

    pub(super) fn published(&self, key: &str) -> Option<f64> {
        self.model.numeric(&format!("published.{key}"))
    }

    /// The radius the drive's speed is set at: the sprocket's on a track,
    /// else the largest driven tyre.
    pub(super) fn drive_radius(&self) -> Option<f64> {
        let named = |n: &str| self.gear.wheels.iter().find(|w| self.model.geoms[w.geom].name.as_deref() == Some(n));
        named("left_sprocket_tread").map(|w| w.radius).or_else(|| self.gear.wheels.iter().map(|w| w.radius).reduce(f64::max))
    }

    pub(super) fn spec_line(&self, key: &str) -> String {
        self.prov.map_or_else(|| "its spec".to_owned(), |p| format!("machines/{}.toml `{key}`", p.machine))
    }
}

pub(super) fn find(id: &'static str, part: impl Into<String>, measured: impl Into<String>, expected: impl Into<String>, level: Level, fix: impl Into<String>) -> Finding {
    Finding { check: id.into(), part: part.into(), measured: measured.into(), expected: expected.into(), level, fix: fix.into() }
}

pub(super) fn pass(id: &'static str, part: impl Into<String>, measured: impl Into<String>, expected: impl Into<String>) -> Finding {
    find(id, part, measured, expected, Level::Ok, "")
}

/// Within `tol` (a share) of `want`.
pub(super) fn near(v: f64, want: f64, tol: f64) -> bool {
    (v - want).abs() <= tol * want.abs().max(1e-9)
}

// --- wheels and tracks ----------------------------------------------------

fn wheels_found(c: &Ctx) -> Vec<Finding> {
    let n = c.gear.wheels.len();
    let id = "wheels.found";
    if n < 3 {
        return vec![find(id, "running gear", format!("{n} ground shapes"), ">= 3 round shapes on hinges reaching the ground", Level::Fail, "a wheel is a round collision shape (sphere, cylinder, or an ellipsoid round about its axle) on a body that spins on a horizontal hinge and reaches the ground: the rule that builds the wheels did not make one")];
    }
    let kind = if c.gear.tracked { "tracked" } else { "tyred" };
    vec![pass(id, "running gear", format!("{n} ground shapes, {kind}"), ">= 3")]
}

fn wheels_drawn(c: &Ctx) -> Vec<Finding> {
    let id = "wheels.drawn";
    let shoe = c.model.meshes.get("track_shoe").map_or(0.0, |m| m.scale.z);
    let mut out = Vec::new();
    for w in &c.gear.wheels {
        let name = c.model.geoms[w.geom].label(c.model, w.geom);
        let Some((r, width, offset)) = c.drawn(w) else {
            if c.gear.tracked {
                out.push(pass(id, &name, format!("r {:.3} m", w.radius), "a roller drawn with its track frame"));
            } else {
                out.push(find(id, &name, "nothing drawn on its body", "a drawn tyre", Level::Warn, "its art was not put on the wheel's body: the class rule's sweep of the mod's wheel node"));
            }
            continue;
        };
        // A sprocket's drawn teeth reach past the belt it drives.
        if c.gear.tracked && name.contains("sprocket") {
            out.push(pass(id, &name, format!("r {:.3} m", w.radius), format!("a sprocket: drawn {r:.3} m, its teeth in the belt")));
            continue;
        }
        // A roller stands on the belt: its contact reaches a shoe further.
        let want = if c.gear.tracked { r + shoe } else { r };
        let tol = if c.gear.tracked { 0.03 / want } else { 0.03 };
        let ok = near(w.radius, want, tol);
        let what = if c.gear.tracked { "drawn roller + shoe" } else { "drawn tyre" };
        let band = if c.gear.tracked { "±0.03 m".to_owned() } else { format!("±{:.0}%", tol * 100.0) };
        out.push(if ok {
            pass(id, &name, format!("r {:.3} m", w.radius), format!("{what} {want:.3} m {band}"))
        } else {
            let fix = if w.radius > want {
                "the contact is larger than the tyre drawn: it stands the machine high (a radius taken from the mesh's bounding box, or the mod's physics radius plus a shoe)"
            } else {
                "the contact is smaller than the tyre drawn: the tyre sinks into the ground"
            };
            find(id, &name, format!("r {:.3} m", w.radius), format!("{what} {want:.3} m ±{:.0}%", tol * 100.0), Level::Fail, format!("{fix}; the radius comes from the mod's `<wheel><physics radius>`, the tyre's `dimensions`, or the spec's `tyre_radius`/`[track] radius`"))
        });
        if !c.gear.tracked {
            let ok = near(w.width, width, 0.15);
            out.push(if ok {
                pass("wheels.width", &name, format!("w {:.3} m", w.width), format!("drawn {width:.3} m ±15%"))
            } else {
                find("wheels.width", &name, format!("w {:.3} m", w.width), format!("drawn {width:.3} m ±15%"), Level::Fail, "the contact's width is not the drawn tyre's: on soil it bears on the wrong area (tyres.rs sets it from the drawn mesh beyond 0.7 of the radius)")
            });
            let ok = offset.abs() < 0.03;
            out.push(if ok {
                pass("render.wheels", &name, format!("{:.3} m off", offset.abs()), "drawn tyre's middle on its contact's, < 0.03 m")
            } else {
                find("render.wheels", &name, format!("{:.3} m off along its axle", offset.abs()), "< 0.03 m", Level::Warn, "the tyre is drawn beside where it touches: the tread geom's `pos` along the axle (tyres.rs `drawn_width` middle)")
            });
        }
    }
    out
}

fn wheels_plane(c: &Ctx) -> Vec<Finding> {
    let id = "wheels.plane";
    let mut out = Vec::new();
    let ground = c.gear.ground;
    for w in &c.gear.wheels {
        let name = c.model.geoms[w.geom].label(c.model, w.geom);
        let gap = w.low - ground;
        out.push(if gap < 0.015 {
            pass(id, &name, format!("{:+.3} m", gap), "on the ground line, < 0.015 m")
        } else {
            find(id, &name, format!("{:+.3} m above the ground line", gap), "< 0.015 m", Level::Fail, "one wheel or roller off the ground line: the machine stands on the others and rocks; its body's place or its radius is wrong (the class rule's wheel placement, or a radius from the wrong source)")
        });
    }
    // Level: the ground line against the chassis' own frame.
    let lows: Vec<(f64, f64, f64)> = c.gear.wheels.iter().map(|w| (w.centre.x, w.centre.y, w.low)).collect();
    if lows.len() >= 3 {
        let (sx, sy) = lows.iter().fold((0.0, 0.0), |(a, b), p| (a + p.0, b + p.1));
        let n = lows.len() as f64;
        let (mx, my) = (sx / n, sy / n);
        let (mut pitch_num, mut pitch_den, mut roll_num, mut roll_den) = (0.0, 0.0, 0.0, 0.0);
        let mz = lows.iter().map(|p| p.2).sum::<f64>() / n;
        for (x, y, z) in &lows {
            pitch_num += (x - mx) * (z - mz);
            pitch_den += (x - mx) * (x - mx);
            roll_num += (y - my) * (z - mz);
            roll_den += (y - my) * (y - my);
        }
        let pitch = (pitch_num / pitch_den.max(1e-9)).atan().to_degrees();
        let roll = (roll_num / roll_den.max(1e-9)).atan().to_degrees();
        let ok = pitch.abs() < 0.5 && roll.abs() < 0.5;
        out.push(if ok {
            pass("wheels.level", "chassis", format!("pitch {pitch:+.2}° roll {roll:+.2}°"), "< 0.5°")
        } else {
            find("wheels.level", "chassis", format!("pitch {pitch:+.2}° roll {roll:+.2}°"), "< 0.5°", Level::Fail, "the wheels' lowest points slope against the chassis: it stands tilted (front and rear radii differ, or an axle sits off its place)")
        });
    }
    out
}

fn wheels_pairs(c: &Ctx) -> Vec<Finding> {
    let id = "wheels.pairs";
    let mut out = Vec::new();
    let (left, right) = (c.gear.side(1.0), c.gear.side(-1.0));
    if left.len() != right.len() {
        out.push(find(id, "sides", format!("{} left, {} right", left.len(), right.len()), "as many each side", Level::Fail, "a wheel or roller missing on one side"));
        return out;
    }
    for (l, r) in left.iter().zip(&right) {
        let (ln, rn) = (c.name(l.body), c.name(r.body));
        let mirror = (l.centre.x - r.centre.x).abs() < 0.02 && (l.centre.y + r.centre.y - 2.0 * c.model.bodies[c.gear.root.unwrap_or(0)].world.pos.y).abs() < 0.04;
        let same = (l.radius - r.radius).abs() < 0.005 && (l.width - r.width).abs() < 0.01;
        out.push(if mirror && same {
            pass(id, format!("{ln}/{rn}"), format!("r {:.3}/{:.3} m", l.radius, r.radius), "mirrored, same size")
        } else {
            find(id, format!("{ln}/{rn}"), format!("r {:.3}/{:.3} m, x {:.2}/{:.2}, y {:+.2}/{:+.2}", l.radius, r.radius, l.centre.x, r.centre.x, l.centre.y, r.centre.y), "mirrored, same size", Level::Fail, "left and right differ: it pulls to one side")
        });
    }
    // Driven wheels on one tendon turn as one: at different radii they fight.
    for t in &c.model.tendons {
        let radii: Vec<(String, f64, f64)> = t
            .joints
            .iter()
            .filter_map(|(j, coef)| {
                let joint = c.model.joint(j)?;
                let w = c.gear.wheels.iter().find(|w| w.body == joint.body)?;
                Some((c.name(w.body).to_owned(), w.radius, *coef))
            })
            .collect();
        if radii.len() < 2 {
            continue;
        }
        let lo = radii.iter().map(|r| r.1).fold(f64::INFINITY, f64::min);
        let hi = radii.iter().map(|r| r.1).fold(0.0, f64::max);
        out.push(if hi / lo < 1.02 {
            pass("drive.ratios", &t.name, format!("driven radii {lo:.3}..{hi:.3} m"), "within 2%")
        } else {
            find("drive.ratios", &t.name, format!("driven radii {lo:.3}..{hi:.3} m"), "within 2%, or ratios matched", Level::Fail, "driven tyres of different sizes on one shaft turn at one speed and so run at different ground speeds: they fight and scrub; give each axle its ratio")
        });
    }
    out
}

fn tracks_rollers(c: &Ctx) -> Vec<Finding> {
    if !c.gear.tracked {
        return Vec::new();
    }
    let id = "tracks.rollers";
    let mut out = Vec::new();
    for s in [1.0, -1.0] {
        let side = c.gear.side(s);
        let word = if s > 0.0 { "left" } else { "right" };
        let names: Vec<&str> = side.iter().map(|w| c.model.geoms[w.geom].name.as_deref().unwrap_or("?")).collect();
        let front_ok = names.first().is_some_and(|n| n.contains("idler"));
        let back_ok = names.last().is_some_and(|n| n.contains("sprocket"));
        let mut gaps = Vec::new();
        for pair in side.windows(2) {
            let gap = (pair[0].centre - pair[1].centre).length() - pair[0].radius.min(0.6) - pair[1].radius.min(0.6);
            gaps.push(gap);
        }
        let overlap = gaps.iter().copied().fold(f64::INFINITY, f64::min);
        let span = side.first().zip(side.last()).map_or(0.0, |(a, b)| a.centre.x - b.centre.x);
        let ok = front_ok && back_ok && span > 0.5;
        out.push(if ok {
            pass(id, word, format!("{} rollers over {span:.2} m, idler to sprocket", side.len()), "idler first, sprocket last")
        } else {
            find(id, word, format!("order {}", names.join(" ")), "idler first, sprocket last, foremost first", Level::Warn, "rollers out of order or misnamed: the belt is wrapped from the sprocket over them in this order")
        });
        // Contacts reach a shoe past the rollers, so they may overlap; two
        // rollers on one spot do not.
        if overlap < -1.5 * side.iter().map(|w| w.radius).fold(0.0, f64::max) {
            out.push(find("tracks.spacing", word, format!("rollers overlap by {:.2} m", -overlap), "apart", Level::Warn, "two rollers on one spot: one bears for both"));
        }
    }
    out
}

fn tracks_sync(c: &Ctx) -> Vec<Finding> {
    // A joint coupling `a = k b` between two wheels: equal ground speed wants
    // k = r_b / r_a.
    let mut out = Vec::new();
    for e in c.model.equalities.iter().filter(|e| e.tag == "joint") {
        let (Some(a), Some(b)) = (e.a.as_deref().and_then(|n| c.model.joint(n)), e.b.as_deref().and_then(|n| c.model.joint(n))) else { continue };
        let wa = c.gear.wheels.iter().find(|w| w.body == a.body);
        let wb = c.gear.wheels.iter().find(|w| w.body == b.body);
        let (Some(wa), Some(wb)) = (wa, wb) else { continue };
        let k = e.polycoef.get(1).copied().unwrap_or(1.0);
        let want = wb.radius / wa.radius;
        let part = e.name.clone().unwrap_or_else(|| format!("{}~{}", a.name, b.name));
        out.push(if near(k, want, 0.03) {
            pass("tracks.sync", part, format!("ratio {k:.3}"), format!("r ratio {want:.3}"))
        } else {
            find("tracks.sync", part, format!("ratio {k:.3}"), format!("{want:.3} (the two radii's)"), Level::Fail, "two wheels coupled at a ratio that is not their radii's turn the belt at two speeds: the treads scrub and the machine crawls (D71, 23 Nov: 40% of its speed)")
        });
    }
    out
}

fn tracks_shoes(c: &Ctx) -> Vec<Finding> {
    let Some(shoe) = c.model.meshes.get("track_shoe") else { return Vec::new() };
    let width = shoe.scale.y;
    let mut out = Vec::new();
    for w in c.gear.wheels.iter().filter(|_| c.gear.tracked) {
        let g = &c.model.geoms[w.geom];
        // `user[0]` is the half width the soil bears the shoe on.
        if let Some(half) = g.user.first() {
            let name = g.label(c.model, w.geom);
            if !near(2.0 * half, width, 0.05) {
                out.push(find("tracks.shoes", name, format!("soil width {:.3} m", 2.0 * half), format!("shoe {width:.3} m"), Level::Fail, "the soil bears this roller on a width that is not the shoe's drawn"));
            }
        }
    }
    if let Some(p) = c.prov.and_then(|p| p.mod_crawler_width()) {
        out.push(if near(width, p, 0.05) {
            pass("tracks.shoes", "track_shoe", format!("{width:.3} m"), format!("the mod's crawler wheel width {p:.3} m"))
        } else {
            find("tracks.shoes", "track_shoe", format!("{width:.3} m"), format!("the mod's {p:.3} m"), Level::Warn, format!("the shoe is not the mod's width: {} overrides the mod's `<physics width>`; right only if it is the maker's figure", c.spec_line("shoe_width")))
        });
    }
    if out.is_empty() {
        out.push(pass("tracks.shoes", "track_shoe", format!("{width:.3} m"), "the treads' soil width"));
    }
    out
}

fn tracks_frames(c: &Ctx) -> Vec<Finding> {
    if !c.gear.tracked {
        return Vec::new();
    }
    let mut out = Vec::new();
    for (b, role) in c.gear.roles.iter().enumerate() {
        if *role != Role::TrackFrame {
            continue;
        }
        let joints: Vec<_> = c.model.joints_of(b).collect();
        let stated = c.published("frame_travel").is_some();
        out.push(match joints.first() {
            None => pass("tracks.frames", c.name(b), "rigid to the chassis", "rigid unless a pivot is published"),
            Some(j) if stated => pass("tracks.frames", c.name(b), format!("pivots on {}", j.name), "published pivot"),
            Some(j) => {
                let r = j.range.map_or_else(|| "free".to_owned(), |r| format!("±{:.1}°", r[1].to_degrees()));
                find("tracks.frames", c.name(b), format!("pivots {r} on `{}`", j.name), "rigid to the chassis", Level::Fail, format!("the track frame rocks against the chassis, which no one's machine does: a pivoting undercarriage only where the maker publishes its travel ({})", c.spec_line("[dozer] frame_swing")))
            }
        });
    }
    out
}

fn axle_rocks(c: &Ctx) -> Vec<Finding> {
    if c.gear.tracked || c.gear.wheels.len() < 4 {
        return Vec::new();
    }
    let give: Vec<String> = c
        .gear
        .roles
        .iter()
        .enumerate()
        .filter(|(_, r)| matches!(r, Role::Axle | Role::Suspension | Role::Bogie))
        .map(|(b, r)| format!("{} ({})", c.name(b), r.word()))
        .collect();
    // A skid steer drives each side as one and steers by them: its axles
    // are rigid, as the real machine's are.
    let steered = c.gear.roles.iter().any(|r| matches!(r, Role::Steer | Role::Articulation));
    if give.is_empty() && !steered && c.model.actuator("function.track_left").is_some() {
        return vec![pass("axle.rocks", "chassis", "rigid axles, skid-steered", "a skid steer's rigid axles")];
    }
    if give.is_empty() {
        vec![find("axle.rocks", "chassis", "every wheel rigid to the frame", "an axle that rocks, or springs", Level::Fail, "on a rigid frame one tyre of four carries nothing over a 20 cm bump: hang an axle on the mod's `componentJoint` (its rotLimit), or state `[axle]` in the spec")]
    } else {
        vec![pass("axle.rocks", "chassis", give.join(", "), "an axle that rocks, or springs")]
    }
}

// --- mass ---------------------------------------------------------------

fn mass_total(c: &Ctx) -> Vec<Finding> {
    let (built, _) = c.mass();
    // The build leaves its tool's mass to the tool it is given.
    let tool = c.model.numeric("built.tool_mass").unwrap_or(0.0);
    let m = built + tool;
    let id = "mass.total";
    // The machine's weight over its drawn box: earthmovers run 150 to 700
    // kg/m³ of it; far off, the weight is a game's.
    let pts: Vec<DVec3> = c.model.geoms.iter().filter(|g| g.shape == Shape::Mesh && !g.collides() && c.model.machine().contains(&g.body)).flat_map(|g| c.model.points(g)).collect();
    if pts.len() > 100 {
        let lo = pts.iter().copied().reduce(DVec3::min).unwrap_or_default();
        let hi = pts.iter().copied().reduce(DVec3::max).unwrap_or_default();
        let size = hi - lo;
        let volume = (size.x * size.y * size.z).max(1e-3);
        let density = m / volume;
        let class = c.prov.map_or("", |p| p.class.as_str());
        let finding = match class_density(class) {
            // A class with a stock machine to go by: its weight for the box.
            Some((reference, by)) => {
                let estimate = reference * volume;
                let ratio = m / estimate;
                let measured = format!("{m:.0} kg in a {:.1}×{:.1}×{:.1} m box: {:.2} × the {estimate:.0} kg its size suggests", size.x, size.y, size.z, ratio);
                let expected = format!("0.5..2 × {estimate:.0} kg ({reference:.0} kg/m³, as the {by} weighs for its box)");
                if (0.5..=2.0).contains(&ratio) {
                    pass("mass.size", "machine", measured, expected)
                } else {
                    find("mass.size", "machine", measured, expected, Level::Fail, format!("its weight is not a machine of its size's: the mod's component masses are a game's; state the maker's operating weight as {} (about {:.1} t for its size, if the sheet is not to hand)", c.spec_line("[published] mass"), estimate / 1000.0))
                }
            }
            None if (80.0..=1500.0).contains(&density) => pass("mass.size", "machine", format!("{density:.0} kg/m³ of its {:.1}×{:.1}×{:.1} m box", size.x, size.y, size.z), "80..1500 kg/m³"),
            None => find("mass.size", "machine", format!("{m:.0} kg in a {:.1}×{:.1}×{:.1} m box: {density:.0} kg/m³", size.x, size.y, size.z), "80..1500 kg/m³, as earthmovers weigh", Level::Fail, format!("its weight is not a machine of its size's: the mod's component masses are a game's; state the maker's operating weight as {}", c.spec_line("[published] mass"))),
        };
        out_size(finding)
    } else {
        Vec::new()
    }
    .into_iter()
    .chain(mass_total_published(c, m, id))
    .collect()
}

/// What a stock machine of `class` weighs for its drawn box, kg/m³, and which
/// one: the yardstick a new mod's weight is set against.
fn class_density(class: &str) -> Option<(f64, &'static str)> {
    match class {
        "dozer" => Some((330.0, "D71PX")),
        "loader" | "wheel_loader" => Some((280.0, "L90 and the 33xP")),
        "excavator" => Some((200.0, "EWR170E and R924")),
        "grader" => Some((95.0, "GD655")),
        "truck" => Some((127.0, "FH16, empty")),
        _ => None,
    }
}

fn out_size(f: Finding) -> Vec<Finding> {
    vec![f]
}

fn mass_total_published(c: &Ctx, m: f64, id: &'static str) -> Vec<Finding> {
    match c.published("mass") {
        Some(p) if near(m, p, 0.05) => vec![pass(id, "machine", format!("{m:.0} kg"), format!("published {p:.0} kg ±5%"))],
        Some(p) => vec![find(id, "machine", format!("{m:.0} kg"), format!("published {p:.0} kg ±5%"), Level::Fail, "the bodies' masses do not sum to the operating weight: the class rule weighs the chassis as the rest of it")],
        None => vec![find(id, "machine", format!("{m:.0} kg"), "a published operating weight", Level::Warn, format!("no published mass to weigh it against: state {} (kg) from the spec sheet", c.spec_line("[published] mass")))],
    }
}

/// The support polygon's corners in xy: the wheels' contact points.
fn support(c: &Ctx) -> Vec<(f64, f64)> {
    c.gear.wheels.iter().map(|w| (w.centre.x, w.centre.y + w.side * 0.0)).collect()
}

fn mass_com(c: &Ctx) -> Vec<Finding> {
    let (m, com) = c.mass();
    if m <= 0.0 || c.gear.wheels.is_empty() {
        return Vec::new();
    }
    let pts = support(c);
    let xmax = pts.iter().map(|p| p.0).fold(f64::NEG_INFINITY, f64::max);
    let xmin = pts.iter().map(|p| p.0).fold(f64::INFINITY, f64::min);
    let ymax = pts.iter().map(|p| p.1).fold(f64::NEG_INFINITY, f64::max);
    let ymin = pts.iter().map(|p| p.1).fold(f64::INFINITY, f64::min);
    let h = (com.z - c.gear.ground).max(0.01);
    let margins = [("fore", xmax - com.x), ("aft", com.x - xmin), ("left", ymax - com.y), ("right", com.y - ymin)];
    let mut out = Vec::new();
    for (side, margin) in margins {
        let tip = margin.atan2(h).to_degrees();
        let min = if side == "fore" || side == "aft" { 8.0 } else { 20.0 };
        out.push(if tip >= min {
            pass("mass.com", side, format!("{margin:.2} m, tips at {tip:.0}°"), format!(">= {min:.0}°"))
        } else {
            find("mass.com", side, format!("{margin:.2} m, tips at {tip:.0}°"), format!(">= {min:.0}°"), Level::Fail, "the centre of mass is near or past the wheels' or rollers' edge: it tips or rocks at rest (a chassis CoM from the mesh box; `carrier_com_x` on the R924 was this)")
        });
    }
    out.push(pass("mass.com", "centre", format!("x {:.2} y {:+.2} z {:.2} m, {:.2} m over the ground", com.x, com.y, com.z, h), "inside the wheels"));
    // Each axle's (or each side's) share at rest, by the lever rule in x.
    if !c.gear.tracked && xmax > xmin {
        let front = (com.x - xmin) / (xmax - xmin);
        out.push(pass("mass.axles", "front/rear", format!("{:.0}% / {:.0}%", front * 100.0, (1.0 - front) * 100.0), "the share each end carries at rest"));
    } else if c.gear.tracked {
        let shoe = c.model.meshes.get("track_shoe").map(|s| s.scale.y);
        if let Some(w) = shoe {
            let kpa = m * G / (2.0 * w * (xmax - xmin).max(0.1)) / 1000.0;
            out.push(pass("mass.pressure", "tracks", format!("{kpa:.0} kPa on {w:.2} m shoes over {:.2} m", xmax - xmin), "ground pressure, idler to sprocket"));
        }
    }
    out
}

fn mass_bodies(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let mut out = Vec::new();
    for b in m.machine() {
        let body = &m.bodies[b];
        if body.mass <= 0.0 {
            continue;
        }
        let pts: Vec<DVec3> = m.geoms.iter().filter(|g| g.body == b && g.shape == Shape::Mesh && !g.collides()).flat_map(|g| m.points(g)).collect();
        if pts.len() < 8 {
            continue;
        }
        let lo = pts.iter().copied().reduce(DVec3::min).unwrap_or_default();
        let hi = pts.iter().copied().reduce(DVec3::max).unwrap_or_default();
        let size = (hi - lo).max(DVec3::splat(0.02));
        let density = body.mass / (size.x * size.y * size.z);
        if density < 20.0 && body.mass > 50.0 {
            out.push(find("mass.density", &body.name, format!("{:.0} kg over a {:.2}×{:.2}×{:.2} m box: {density:.0} kg/m³", body.mass, size.x, size.y, size.z), ">= 20 kg/m³ for a heavy part", Level::Warn, "almost weightless for its size: its mass was left on a neighbour, or its art belongs elsewhere"));
        }
        // Against its neighbours across joints: the median of its parent's
        // and children's masses.
        let mut near: Vec<f64> = m.children(b).chain(body.parent).map(|x| m.bodies[x].mass).filter(|x| *x > 0.0).collect();
        near.sort_by(f64::total_cmp);
        if let Some(&mid) = near.get(near.len() / 2)
            && m.joints_of(b).next().is_some()
            && body.mass < mid / 200.0
            && body.mass > 0.5
        {
            out.push(find("mass.neighbours", &body.name, format!("{:.1} kg among neighbours of {mid:.1} kg", body.mass), "within 200× of its neighbours", Level::Warn, "an outlier among the bodies it is jointed to: a mass typed in the wrong unit, or one part's weight on another"));
        }
        if density > 8000.0 {
            out.push(find("mass.density", &body.name, format!("{:.0} kg in a {:.2}×{:.2}×{:.2} m box: {density:.0} kg/m³", body.mass, size.x, size.y, size.z), "<= 8000 kg/m³ (solid steel fills its box at 7850)", Level::Warn, "heavier than solid steel in its drawn box: its mass belongs to other parts too, or its art is missing"));
        }
        // Inertia: positive, triangle inequality, against its box.
        let i = body.inertia;
        let tri = i.x + i.y >= i.z * 0.999 && i.y + i.z >= i.x * 0.999 && i.x + i.z >= i.y * 0.999;
        if i.min_element() <= 0.0 || !tri {
            out.push(find("mass.inertia", &body.name, format!("{:.3} {:.3} {:.3} kg m²", i.x, i.y, i.z), "positive, each <= the sum of the others", Level::Fail, "not a body's inertia: MuJoCo rejects or misbehaves on it"));
        } else {
            let boxed = body.mass * (size.length_squared()) / 12.0;
            let sum = i.x + i.y + i.z;
            let ratio = sum / (2.0 * boxed);
            if !(0.02..=20.0).contains(&ratio) {
                out.push(find("mass.inertia", &body.name, format!("{ratio:.2} × its drawn box's"), "0.02..20 ×", Level::Warn, "its inertia is far from what its drawn size gives: a shell's taken for a solid's, or a box that is not its art's"));
            } else if ratio > 1.6 && body.mass > 100.0 {
                out.push(find("mass.shell", &body.name, format!("{ratio:.2} × a solid box's"), "<= 1.6 × for a solid part", Level::Warn, "its inertia is a hollow shell's: its mass sits at its skin (a mesh's `inertia=\"shell\"` taken for its body), so it swings slower than it should"));
            }
        }
        // Across a joint, the solver wants ratios of a thousand or less.
        if let Some(p) = body.parent {
            let pm = m.bodies[p].mass;
            if pm > 0.0 && m.joints_of(b).next().is_some() && (pm / body.mass > 1000.0) {
                out.push(find("mass.ratio", &body.name, format!("{:.1} kg under {} {:.0} kg", body.mass, m.bodies[p].name, pm), "<= 1:1000 across a joint", Level::Warn, "a light body on a heavy one across a joint: the solver struggles; give it an armature or a mass"));
            }
        }
    }
    out
}

fn mass_timescale(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let dt = m.timestep;
    let mut out = Vec::new();
    for j in m.joints.iter().filter(|j| matches!(j.kind, JointKind::Hinge | JointKind::Slide)) {
        // The armature against the inertia it is added to: far above it, the
        // joint moves as if that much heavier.
        let (mass, com) = m.mass_of(&m.subtree(j.body));
        let own = match j.kind {
            JointKind::Hinge => {
                let r = (com - j.anchor).reject_from(j.axis).length();
                let b = &m.bodies[j.body];
                mass * r * r + b.inertia.max_element()
            }
            _ => mass,
        };
        if j.armature > 10.0 * own.max(1e-3) && own > 1e-3 {
            out.push(find("mass.armature", &j.name, format!("armature {:.1} against {own:.2}", j.armature), "<= 10 × the inertia it acts on", Level::Warn, "the joint's armature outweighs what it moves tenfold: it is sluggish and hides a wrong mass"));
        }
        if j.stiffness <= 0.0 {
            continue;
        }
        let inertia = match j.kind {
            JointKind::Hinge => {
                let r = (com - j.anchor).reject_from(j.axis).length();
                mass * r * r + j.armature
            }
            _ => mass + j.armature,
        }
        .max(1e-6);
        let w = (j.stiffness / inertia).sqrt();
        if w * dt > 0.3 {
            out.push(find("mass.timescale", &j.name, format!("ω·dt {:.2}", w * dt), "<= 0.3", Level::Warn, "a spring stiffer than the step can hold: it rings or blows up; soften it or add armature"));
        }
    }
    out
}

// --- drive --------------------------------------------------------------

fn drive_speed(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let Some(r) = c.drive_radius() else { return Vec::new() };
    let mut out = Vec::new();
    let top = c.published("top_speed").or_else(|| m.numerics.get("drive.forward").and_then(|v| v.iter().copied().reduce(f64::max)));
    for name in ["function.drive", "function.track_left", "function.track_right"] {
        let Some(a) = m.actuator(name) else { continue };
        let Some(range) = a.ctrlrange else {
            out.push(find("drive.speed", name, "no ctrlrange", "the top speed over the radius", Level::Fail, "an unlimited drive servo runs away"));
            continue;
        };
        let v = range[1] * r;
        match top {
            Some(t) if near(v, t, 0.05) => out.push(pass("drive.speed", name, format!("{:.1} km/h", v * 3.6), format!("published {:.1} km/h ±5%", t * 3.6))),
            Some(t) => out.push(find("drive.speed", name, format!("{:.1} km/h ({:.3} rad/s at r {r:.3})", v * 3.6, range[1]), format!("published {:.1} km/h", t * 3.6), Level::Fail, "the drive's full lever is not the published top speed: its ctrlrange was set over a different radius, or from a class default")),
            None => out.push(find("drive.speed", name, format!("{:.1} km/h", v * 3.6), "a published top speed", Level::Warn, format!("no published top speed to set it against: state {} (km/h)", c.spec_line("[published] top_speed")))),
        }
    }
    out
}

fn drive_force(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let (mass, _) = c.mass();
    let Some(r) = c.drive_radius() else { return Vec::new() };
    let mut pull = 0.0;
    let mut named = Vec::new();
    for name in ["function.drive", "function.track_left", "function.track_right"] {
        if let Some(f) = m.actuator(name).and_then(|a| a.forcerange) {
            pull += f[1] / r;
            named.push(name);
        }
    }
    if named.is_empty() || mass <= 0.0 {
        return Vec::new();
    }
    let share = pull / (mass * G);
    let part = named.join("+");
    let measured = format!("{:.0} kN, {share:.2} of its weight", pull / 1000.0);
    // A crawler built to its maker's drawbar pull, past its tracks' drag:
    // the soil's grip, not the sprocket, decides what it pulls.
    let rated = m.numeric("drive.rimpull").filter(|&p| (p..=1.15 * p).contains(&pull));
    let mut out = vec![if let Some(p) = rated {
        pass("drive.force", &part, &measured, format!("the published {:.0} kN past its tracks' drag", p / 1000.0))
    } else if (0.3..=1.1).contains(&share) {
        pass("drive.force", &part, &measured, "0.3..1.1 of its weight")
    } else if (1.1..=1.5).contains(&share) {
        find("drive.force", &part, &measured, "0.3..1.1 of its weight", Level::Warn, "more pull than its weight grips: fine for a machine rated loaded (a truck), else it spins or lifts an end")
    } else {
        find("drive.force", &part, &measured, "0.3..1.1 of its weight", Level::Fail, if share > 1.5 { "far more pull than its weight can grip: it lifts its own end on a stop (the EWR's 357 kN was twice its weight)" } else { "too weak to climb or push" })
    }];
    // What the drive line's drag and damping cost at top speed.
    let top = c.published("top_speed").or_else(|| m.numerics.get("drive.forward").and_then(|v| v.iter().copied().reduce(f64::max)));
    if let Some(v) = top {
        let loss: f64 = c
            .gear
            .wheels
            .iter()
            .filter_map(|w| w.spin.map(|j| (&m.joints[j], w.radius)))
            .map(|(j, r)| {
                let w = v / r;
                (j.frictionloss + j.damping * w) * w
            })
            .sum();
        let budget = m.numeric("drive.power").unwrap_or(0.15 * mass * G * v);
        let share = loss / budget;
        let measured = format!("{:.0} kW at {:.1} km/h, {share:.2} of {:.0} kW", loss / 1000.0, v * 3.6, budget / 1000.0);
        out.push(if share < 0.6 {
            pass("drive.losses", "drive line", measured, "< 0.6 of the drive's power")
        } else if share < 0.9 {
            find("drive.losses", "drive line", measured, "< 0.6 of the drive's power", Level::Warn, "most of the power goes into the drive line's own drag at top speed: it gets there slowly")
        } else {
            find("drive.losses", "drive line", measured, "< 0.6 of the drive's power", Level::Fail, "the spin joints' frictionloss and damping eat the power at top speed: it never reaches it (the class rule's track drag and damping, or the spec's track_drag/track_damping)")
        });
    }
    out
}

fn drive_once(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let geared = m.numerics.contains_key("drive.forward");
    let rated = m.numerics.contains_key("drive.rimpull");
    let mut out = Vec::new();
    let power = m.numeric("drive.power");
    out.push(if geared && rated {
        find("drive.once", "drive", "a transmission and a track rating", "one limit", Level::Fail, "two limits on one drive: the slower wins and the other hides it")
    } else {
        pass("drive.once", "drive", power.map_or_else(|| "no power figure".to_owned(), |p| format!("{:.0} kW, {}", p / 1000.0, if geared { "the transmission's" } else { "the tracks' rating" })), "one limit")
    });
    if let (Some(p), Some(prov)) = (power, c.prov)
        && let Some(hp) = prov.mod_hp() {
            let engine = hp * 0.7457;
            let ratio = p / 1000.0 / engine;
            // A tyred machine's figure is at the tyres, about 0.75 of its engine.
            let want = if geared { 0.75 } else { 1.0 };
            out.push(if (ratio - want).abs() < 0.03 {
                pass("drive.power", "drive", format!("{:.0} kW", p / 1000.0), format!("{want:.2} of the mod's {hp:.0} hp ({engine:.0} kW)"))
            } else {
                find("drive.power", "drive", format!("{:.0} kW = {ratio:.2} of the mod's {hp:.0} hp", p / 1000.0), format!("{want:.2} of {engine:.0} kW"), Level::Warn, format!("two figures for one engine: {} gives a {:.0} kW engine, the mod's `motorConfiguration hp` a {engine:.0} kW one; keep the maker's, and let nothing else rate the drive (earth-sim's RigSpec once rated the L90 from the mod's while its transmission held the spec's)", c.spec_line("[published] power"), p / 1000.0 / want))
            });
        }
    out
}

fn drive_brakes(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let mut out = Vec::new();
    if c.gear.tracked {
        return out;
    }
    let drive = m.actuator("function.drive").and_then(|a| a.forcerange).map(|f| f[1]);
    for w in &c.gear.wheels {
        let Some(spin) = w.spin.map(|j| &m.joints[j]) else { continue };
        let brake = m.actuators.iter().find(|a| a.joint.as_deref() == Some(&spin.name) && a.name.starts_with("brake."));
        let name = c.name(w.body);
        match (brake, drive) {
            (None, _) => out.push(find("drive.brakes", name, "no brake", "a brake on each hub", Level::Fail, "a hub with no brake rolls on a slope and lets an open differential walk the machine")),
            (Some(b), Some(d)) => {
                let hold = b.forcerange.map_or(f64::INFINITY, |f| f[1]);
                let n = c.gear.wheels.len() as f64;
                let share = hold * n / d;
                if hold.is_infinite() {
                    out.push(find("drive.brakes", name, "unlimited", "about 2/3 of the drive's torque", Level::Fail, "an unlimited damper brake throws the machine when it bites (EWR: 28 cm up)"));
                } else if share > 0.3 {
                    out.push(pass("drive.brakes", name, format!("{:.0} kN m, all hubs {share:.2} of the drive", hold / 1000.0), "> 0.3 of the drive"));
                } else {
                    out.push(find("drive.brakes", name, format!("{share:.2} of the drive"), "> 0.3", Level::Fail, "too weak to hold on a slope"));
                }
            }
            _ => {}
        }
        // Drag in the drive line: a share of the torque it is given.
        if let Some(d) = drive {
            let per = d / c.gear.wheels.len() as f64;
            if spin.frictionloss > 0.1 * per {
                out.push(find("drive.losses", name, format!("{:.0} N m friction", spin.frictionloss), format!("< 0.1 of its {per:.0} N m drive"), Level::Fail, "the hub's friction out-drags the drive: it crawls, will not turn, or holds a wheel that the differential should let spin"));
            }
        }
    }
    out
}

// --- steering -----------------------------------------------------------

fn steer(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let mut out = Vec::new();
    let steers: Vec<usize> = c.gear.roles.iter().enumerate().filter(|(_, r)| **r == Role::Steer).map(|(b, _)| b).collect();
    let artic: Vec<usize> = c.gear.roles.iter().enumerate().filter(|(_, r)| **r == Role::Articulation).map(|(b, _)| b).collect();
    for &b in steers.iter().chain(&artic) {
        for j in m.joints_of(b) {
            if j.range.is_none() {
                out.push(find("steer.range", &j.name, "unlimited", "a lock", Level::Fail, "a steer joint with no lock"));
            }
        }
    }
    let (mass, com) = c.mass();
    let _ = mass;
    // Ackermann on the steered axle: its two knuckles' angles, each a
    // polynomial of the command joint they follow.
    let poly = |p: &[f64], x: f64| p.iter().enumerate().map(|(k, a)| a * x.powi(i32::try_from(k).unwrap_or(0))).sum::<f64>();
    let follows = |joint: &str| m.equalities.iter().find(|e| e.tag == "joint" && e.a.as_deref() == Some(joint));
    let pairs: Vec<(&super::model::Joint, &super::model::Joint)> = {
        let js: Vec<&super::model::Joint> = steers.iter().flat_map(|&b| m.joints_of(b)).filter(|j| j.kind == JointKind::Hinge).collect();
        let mut v = Vec::new();
        for l in js.iter().filter(|j| j.anchor.y > com.y) {
            if let Some(r) = js.iter().find(|r| r.anchor.y < com.y && (r.anchor.x - l.anchor.x).abs() < 0.1) {
                v.push((*l, *r));
            }
        }
        v
    };
    let fixed_x: Vec<f64> = c
        .gear
        .wheels
        .iter()
        .filter(|w| !steers.iter().any(|&s| m.is_under(w.body, s)))
        .map(|w| w.centre.x)
        .collect();
    let rear_x = if fixed_x.is_empty() { None } else { Some(fixed_x.iter().sum::<f64>() / fixed_x.len() as f64) };
    for (l, r) in pairs {
        let (Some(el), Some(er)) = (follows(&l.name), follows(&r.name)) else { continue };
        let Some(cmd) = el.b.as_deref().and_then(|n| m.joint(n)) else { continue };
        let Some(range) = cmd.range else { continue };
        let Some(rx) = rear_x else { continue };
        let base = (l.anchor.x - rx).abs();
        let track = (l.anchor.y - r.anchor.y).abs();
        let mut worst: f64 = 0.0;
        let mut at_lock = (0.0, 0.0);
        for k in 1..=5 {
            let x = range[1] * f64::from(k) / 5.0;
            let (a, b) = (poly(&el.polycoef, x), poly(&er.polycoef, x));
            let (inner, outer) = if a.abs() > b.abs() { (a.abs(), b.abs()) } else { (b.abs(), a.abs()) };
            if inner < 1e-3 {
                continue;
            }
            // cot(outer) - cot(inner) = track / base.
            let ideal = (1.0 / (1.0 / inner.tan() + track / base)).atan();
            worst = worst.max((outer - ideal).abs().to_degrees());
            at_lock = (inner, outer);
        }
        let radius = base / at_lock.1.sin().max(1e-6) + track / 2.0;
        out.push(if worst < 2.0 {
            pass("steer.ackermann", format!("{}/{}", l.name, r.name), format!("worst {worst:.1}° off Ackermann, lock {:.0}°/{:.0}°", at_lock.0.to_degrees(), at_lock.1.to_degrees()), "< 2°")
        } else {
            find("steer.ackermann", format!("{}/{}", l.name, r.name), format!("worst {worst:.1}° off Ackermann"), "< 2°", Level::Warn, "inner and outer wheels steer at angles that do not share a centre: the tyres scrub in a turn (the tie rod's linkage or the follow polynomials)")
        });
        out.push(match c.published("turn_radius") {
            Some(p) if near(radius, p, 0.15) => pass("steer.radius", "front axle", format!("{radius:.1} m"), format!("published {p:.1} m ±15%")),
            Some(p) => find("steer.radius", "front axle", format!("{radius:.1} m"), format!("published {p:.1} m"), Level::Warn, "its lock does not turn it at the published radius"),
            None => pass("steer.radius", "front axle", format!("{radius:.1} m to the outside tyre (rear steer locked)"), "(no published figure)"),
        });
    }
    for &b in &artic {
        let Some(j) = m.joints_of(b).next() else { continue };
        let Some(range) = j.range else { continue };
        let front: Vec<f64> = c.gear.wheels.iter().filter(|w| m.is_under(w.body, b)).map(|w| w.centre.x).collect();
        let rear: Vec<f64> = c.gear.wheels.iter().filter(|w| !m.is_under(w.body, b)).map(|w| w.centre.x).collect();
        if front.is_empty() || rear.is_empty() {
            continue;
        }
        let a = (front.iter().sum::<f64>() / front.len() as f64 - j.anchor.x).abs();
        let bb = (j.anchor.x - rear.iter().sum::<f64>() / rear.len() as f64).abs();
        let t = range[1];
        let track = c.gear.wheels.iter().map(|w| w.centre.y).fold(f64::NEG_INFINITY, f64::max) - c.gear.wheels.iter().map(|w| w.centre.y).fold(f64::INFINITY, f64::min);
        let radius = (a * t.cos() + bb) / t.sin().max(1e-6) + track / 2.0;
        out.push(match c.published("turn_radius") {
            Some(p) if near(radius, p, 0.15) => pass("steer.radius", &j.name, format!("{radius:.1} m at {:.0}°", t.to_degrees()), format!("published {p:.1} m ±15%")),
            Some(p) => find("steer.radius", &j.name, format!("{radius:.1} m at {:.0}°", t.to_degrees()), format!("published {p:.1} m"), Level::Warn, "its articulation's lock does not turn it at the published radius: the mod's `articulatedAxis` rotMax"),
            None => pass("steer.radius", &j.name, format!("{radius:.1} m to the outside tyre at {:.0}°", t.to_degrees()), "(no published figure)"),
        });
    }
    out
}

// --- contact --------------------------------------------------------------

fn contact(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let mut out = Vec::new();
    let mut frictions: Vec<f64> = c.gear.wheels.iter().map(|w| m.geoms[w.geom].friction[0]).collect();
    frictions.sort_by(f64::total_cmp);
    let median = frictions.get(frictions.len() / 2).copied().unwrap_or(1.0);
    for w in &c.gear.wheels {
        let g = &m.geoms[w.geom];
        let name = g.label(m, w.geom);
        if (g.friction[0] - median).abs() > 0.05 || g.condim < 3 {
            out.push(find("contact.friction", &name, format!("μ {:.2} condim {}", g.friction[0], g.condim), format!("μ {median:.2} as the rest, condim >= 3"), Level::Warn, "one ground shape grips unlike the others: it pulls or hops (the R924's μ 1.1 hopped)"));
        }
    }
    if !frictions.is_empty() {
        out.push(pass("contact.friction", "ground shapes", format!("μ {median:.2}"), "one friction for all"));
    }
    // A shape that is not a wheel below the ground line, or near it.
    for (gi, g) in m.geoms.iter().enumerate() {
        if !g.collides() || !m.machine().contains(&g.body) || c.gear.wheels.iter().any(|w| w.geom == gi) {
            continue;
        }
        let Some(low) = m.lowest(g) else { continue };
        let clear = low - c.gear.ground;
        if clear < 0.05 {
            let name = g.label(m, gi);
            out.push(find("contact.hull", &name, format!("{clear:+.3} m over the ground line"), ">= 0.05 m", Level::Fail, format!("a collision shape of {} reaches the ground beside the wheels: it scrapes, or carries the machine (a hull box below the belly)", m.bodies[g.body].name)));
        }
    }
    // Ground shapes the rig and the soil bind by name.
    for w in &c.gear.wheels {
        let g = &m.geoms[w.geom];
        let name = g.name.clone().unwrap_or_default();
        let side = if w.side > 0.0 { "left_" } else { "right_" };
        let part = name.strip_prefix(side).and_then(|n| n.strip_suffix("_tread"));
        let known = part.is_some_and(|p| ["idler", "sprocket", "bogie"].contains(&p) || p.strip_prefix("roller").is_some_and(|k| k.parse::<u32>().is_ok()));
        if !known {
            out.push(find("names.treads", if name.is_empty() { g.label(m, w.geom) } else { name.clone() }, "not bound by name", format!("`{side}<idler|roller<k>|sprocket|bogie>_tread`"), Level::Fail, "earth-sim's rig and soil find a ground shape by this name (mjcf_names' hub rule): unnamed, it neither drives nor bears on the soil"));
        }
    }
    out
}

// --- render -------------------------------------------------------------

fn render_meshes(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let mut out = Vec::new();
    let mut missing = 0;
    for (name, mesh) in &m.meshes {
        if !mesh.found {
            missing += 1;
            if missing <= 5 {
                out.push(find("render.meshes", name, format!("{} missing", mesh.file.display()), "on disk", Level::Fail, "a mesh the MJCF names is not where it says: the build's art did not reach this folder"));
            }
        }
        if mesh.scale.min_element() < 0.0 {
            out.push(find("render.meshes", name, format!("scale {:.2} {:.2} {:.2}", mesh.scale.x, mesh.scale.y, mesh.scale.z), "positive", Level::Warn, "a mirrored mesh: its faces turn inward (the L90's tyres were)"));
        }
    }
    for (gi, g) in m.geoms.iter().enumerate() {
        if let Some(mat) = &g.material
            && !m.materials.contains_key(mat) {
                out.push(find("render.materials", g.label(m, gi), format!("material `{mat}`"), "defined in <asset>", Level::Fail, "MuJoCo will not compile a geom on a material it does not have"));
            }
        if g.shape == Shape::Mesh && !g.collides() {
            let pts = m.points(g);
            let body = m.bodies[g.body].world.pos;
            if let Some(far) = pts.iter().map(|p| (*p - body).length()).reduce(f64::min)
                && far > 15.0 {
                    out.push(find("render.far", g.label(m, gi), format!("{far:.1} m from its body"), "< 15 m", Level::Warn, "art left far from the body that carries it"));
                }
        }
    }
    if out.is_empty() {
        out.push(pass("render.meshes", "meshes", format!("{} meshes, all found", m.meshes.len()), "on disk, not mirrored, materials defined"));
    }
    out
}

// --- names ----------------------------------------------------------------

fn names(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let mut out = Vec::new();
    let chassis = m.body("chassis_tilt");
    out.push(match (chassis, m.root()) {
        (Some(b), Some(r)) if b == r => pass("names.chassis", "chassis_tilt", "the free body", "chassis_tilt with the free joint"),
        _ => find("names.chassis", "chassis_tilt", "missing or not the free body", "the free body", Level::Fail, "earth-sim hangs every machine from `chassis_tilt` (mjcf_names::CHASSIS)"),
    });
    for a in &m.actuators {
        if let Some(f) = a.name.strip_prefix("function.") {
            let ok = match (&a.joint, &a.tendon) {
                (Some(j), _) => j == &a.name || j == &format!("ram.{f}.slide"),
                (_, Some(_)) => true,
                _ => false,
            };
            if !ok {
                out.push(find("names.functions", &a.name, format!("drives {:?}", a.joint), format!("joint `{}` or `ram.{f}.slide`", a.name), Level::Ok, "read by its joint's own name, not the interface's"));
            }
            if a.ctrlrange.is_none_or(|r| !r[0].is_finite() || !r[1].is_finite() || r[1] <= 0.0) {
                out.push(find("names.functions", &a.name, "no finite ctrlrange", "the full-lever rate", Level::Fail, "a lever with no range"));
            }
        }
        if a.name.starts_with("brake.") && a.joint.as_deref().and_then(|j| m.joint(j)).is_none() {
            out.push(find("names.brakes", &a.name, "on no joint", "a hub's `_spin`, `swing` or the axle", Level::Fail, "a brake that holds nothing"));
        }
    }
    for e in &m.equalities {
        if let Some(n) = &e.name
            && n == "chassis_anchor" {
                out.push(find("names.stale", n, "present", "gone", Level::Warn, "the anchored chassis was deleted from earth-sim: this weld is dead weight"));
            }
    }
    for j in &m.joints {
        if let Some(r) = j.range
            && !(r[0] < r[1])
        {
            out.push(find("names.ranges", &j.name, format!("range {:.4} .. {:.4}", r[0], r[1]), "its low end below its high", Level::Fail, "MuJoCo will not compile a joint whose range runs backwards: the stops it was solved from (a lift's published reach beyond what its pivot allows, or a mod's rotMin above its rotMax)"));
        }
    }
    let functions: Vec<&str> = m.actuators.iter().filter_map(|a| a.name.strip_prefix("function.")).collect();
    out.push(pass("names.functions", "functions", functions.join(" "), "each with its joint"));
    out
}

/// A dozer's blade has each function its `[published]` states: a tilt
/// (`blade_tilt`, the corner's rise, m) wants `function.tilt` and a hinge
/// about the forward axis under the C-frame reaching the rise over the
/// blade's width either way; an angle (`blade_angle`, degrees) wants
/// `function.angle` and a hinge about the up axis reaching it.
fn blade_functions(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let Some(frame) = m.body("c_frame").filter(|_| c.prov.is_none_or(|p| p.class == "dozer")) else { return Vec::new() };
    // The blade's width: published, else its edge sites' span (each 5 cm in).
    let edge = || Some((m.site("edge_l")?.world.pos - m.site("edge_r")?.world.pos).length() + 0.1);
    let Some(width) = c.published("blade_width").or_else(edge) else { return Vec::new() };
    let mut out = Vec::new();
    let wants = [
        ("blade_tilt", "tilt", DVec3::X, c.published("blade_tilt").map(|rise| (rise / width).clamp(0.0, 1.0).asin())),
        ("blade_angle", "angle", DVec3::Z, c.published("blade_angle").map(f64::to_radians)),
    ];
    for (figure, function, axis, need) in wants {
        let Some(need) = need else { continue };
        let id = "blade.functions";
        let part = format!("function.{function}");
        let joint = m
            .joints
            .iter()
            .filter(|j| j.kind == JointKind::Hinge && j.axis.dot(axis).abs() > 0.9 && m.is_under(j.body, frame) && !m.bodies[j.body].name.starts_with("ram."))
            .max_by(|a, b| reach(a).total_cmp(&reach(b)));
        let expected = format!("±{:.2}° (published {figure})", need.to_degrees());
        let fix = format!("the mod gives its blade no {function}: rig it from the published figure ({})", c.spec_line(&format!("[dozer] {function} = \"published\"")));
        out.push(match (m.actuator(&part), joint) {
            (None, _) | (_, None) => find(id, part, format!("no {function}"), expected, Level::Fail, fix),
            (Some(_), Some(j)) if reach(j) < 0.95 * need => find(id, part, format!("±{:.2}° on `{}`", reach(j).to_degrees(), j.name), expected, Level::Fail, "its stops short of the published: the class rule's limits (max_tilt, max_angle) or the spec's figure"),
            (Some(_), Some(j)) => pass(id, part, format!("±{:.2}° on `{}`", reach(j).to_degrees(), j.name), expected),
        });
    }
    out
}

/// How near a blade's plates' face must stand to its mesh's face to agree, m.
const PLATE_AGREE: f64 = 0.05;
/// The share of a blade's face its plates should agree with, and the least:
/// the D375A's semi-U face, four straight sections a column, agrees over 64 %
/// (its plates in front of it over 23 %); earth-sim's plates before the fit
/// stood up to half a metre off.
const PLATES_AGREE: (f64, f64) = (0.8, 0.5);

/// A blade's soil plates (`soil.plate.<n>` box sites) against the face its
/// meshes draw, both in the blade body's frame: of the 5 cm cells the face
/// covers seen from the front, the share where a plate's face stands within
/// [`PLATE_AGREE`] of the mesh's ([`PLATES_AGREE`]: a warning under the first,
/// a failure under the second). A body with edge sites and no plates has
/// none for earth-sim to bind.
fn blade_plates(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let id = "blade.plates";
    let mut out = Vec::new();
    let mut blades: Vec<usize> = m.sites.iter().filter(|s| s.name.ends_with("edge_l") || s.name.starts_with(crate::plates::SITE)).map(|s| s.body).collect();
    blades.sort_unstable();
    blades.dedup();
    for body in blades {
        let name = m.bodies[body].name.clone();
        let frame = m.bodies[body].world;
        let local = |p: DVec3| frame.rot.inverse() * (p - frame.pos);
        let plates: Vec<crate::plates::Plate> = m
            .sites
            .iter()
            .filter(|s| s.body == body && s.name.starts_with(crate::plates::SITE))
            .map(|s| {
                let size = |k: usize| s.size.get(k).copied().unwrap_or(0.0);
                let axis = |v: DVec3| frame.rot.inverse() * (s.world.rot * v);
                crate::plates::Plate { center: local(s.world.pos), half: DVec3::new(size(0), size(1), size(2)), axes: [axis(DVec3::X), axis(DVec3::Y), axis(DVec3::Z)] }
            })
            .collect();
        let fix = "machine-3d-models' plates::place, called by the class's blade build (dozer, grader, blade)";
        if plates.is_empty() {
            out.push(find(id, name, "no `soil.plate.<n>` sites", "plates fitted to its face", Level::Fail, fix));
            continue;
        }
        let tris: Vec<[DVec3; 3]> = m
            .geoms
            .iter()
            .filter(|g| g.body == body && g.shape == Shape::Mesh)
            .filter_map(|g| Some((g, m.meshes.get(g.mesh.as_ref()?)?)))
            .flat_map(|(g, mesh)| {
                // The full detail the plates were fitted to, where the MJCF
                // names the simplified meshes: simplified, a 5 m blade's face
                // moves by centimetres.
                let full = full_detail(&mesh.file);
                let (vertices, faces) = msh_triangles(&full).or_else(|| msh_triangles(&mesh.file)).unwrap_or_default();
                let at = |i: u32| vertices.get(i as usize).map(|&v| local(g.world.point(v * mesh.scale)));
                faces.into_iter().filter_map(|[a, b, c]| Some([at(a)?, at(b)?, at(c)?])).collect::<Vec<_>>()
            })
            .collect();
        let Some(map) = crate::plates::depth_map(&tris, crate::plates::MAP_CELL) else { continue };
        // Cells: all the face covers, the plates' face within reach of it,
        // in front of it (soil stops short), behind it (soil goes into the
        // drawn blade), and none (no plate over it).
        let mut n = [0_usize; 5];
        for j in 0..map.size[1] {
            for i in 0..map.size[0] {
                let Some(x) = map.at(i, j) else { continue };
                n[0] += 1;
                let [across, up] = map.centre(i, j);
                let nearest = plates.iter().filter_map(|p| p.face_at(across, up)).min_by(|a, b| (a - x).abs().total_cmp(&(b - x).abs()));
                n[match nearest {
                    Some(f) if (f - x).abs() <= PLATE_AGREE => 1,
                    Some(f) if f > x => 2,
                    Some(_) => 3,
                    None => 4,
                }] += 1;
            }
        }
        #[allow(clippy::cast_precision_loss, reason = "cell counts")]
        let pct = |k: usize| 100.0 * n[k] as f64 / n[0].max(1) as f64;
        let share = pct(1) / 100.0;
        let measured = format!(
            "{} plates, their face within {:.0} cm of its mesh's over {:.0} % of it (in front {:.0} %, behind {:.0} %, none {:.0} %)",
            plates.len(),
            PLATE_AGREE * 100.0,
            pct(1),
            pct(2),
            pct(3),
            pct(4)
        );
        let expected = format!(">= {:.0} %", PLATES_AGREE.0 * 100.0);
        out.push(match share {
            s if s >= PLATES_AGREE.0 => pass(id, name, measured, expected),
            s if s >= PLATES_AGREE.1 => find(id, name, measured, expected, Level::Warn, fix),
            _ => find(id, name, measured, expected, Level::Fail, fix),
        });
    }
    out
}

/// A `.msh`'s vertices and triangles.
fn msh_triangles(path: &std::path::Path) -> Option<(Vec<DVec3>, Vec<[u32; 3]>)> {
    let b = std::fs::read(path).ok()?;
    let word = |at: usize| -> Option<[u8; 4]> { b.get(at..at + 4)?.try_into().ok() };
    let int = |i: usize| -> Option<usize> { usize::try_from(i32::from_le_bytes(word(i * 4)?)).ok() };
    let (nv, nn, nt, nf) = (int(0)?, int(1)?, int(2)?, int(3)?);
    let float = |at: usize| -> Option<f64> { Some(f64::from(f32::from_le_bytes(word(at)?))) };
    let vertices = (0..nv).map(|v| Some(DVec3::new(float(16 + v * 12)?, float(20 + v * 12)?, float(24 + v * 12)?))).collect::<Option<Vec<_>>>()?;
    let at = 16 + nv * 12 + nn * 12 + nt * 8;
    let faces = (0..nf).map(|f| Some([0, 1, 2].map(|c| word(at + (f * 3 + c) * 4).map(u32::from_le_bytes)))).map(|t| Some([t?[0]?, t?[1]?, t?[2]?])).collect::<Option<Vec<_>>>()?;
    Some((vertices, faces))
}

/// The full-detail twin of a mesh file under `downscaled/`.
fn full_detail(path: &std::path::Path) -> std::path::PathBuf {
    path.iter().map(|c| if c == "downscaled" { std::ffi::OsStr::new("full_detail") } else { c }).collect()
}

/// How far a hinge turns both ways, rad.
pub(super) fn reach(j: &super::model::Joint) -> f64 {
    j.range.map_or(f64::INFINITY, |[lo, hi]| (-lo).min(hi))
}

pub const CHECKS: &[Check] = &[
    Check { id: "cab.gaps", explain: "What the mod draws or adds that the build left out or still: mirrors with no glass found (cab.mirrors), levers and pedals no input turns (cab.levers), i3ds its own script links in that nothing read (cab.parts), paint copied in linear light (cab.paint).", past: "the ZX300: a flat panel for a mirror, no travel pedals, a paint too red", run: cab_gaps },
    Check { id: "wheels.found", explain: "Finds the running gear by rule: a round collision shape on a body spinning on a horizontal hinge, reaching the ground. Every other wheel check stands on it.", past: "-", run: wheels_found },
    Check { id: "wheels.drawn", explain: "Each wheel's contact radius against its drawn tyre (on a track, the drawn roller plus a shoe), width against the drawn tread, and the drawn tyre's middle against the contact's (render.wheels).", past: "JD335P/JD334P radius 0.42 typed against a 0.468 mesh; R924/ECR145 rollers a link proud (7 cm high); L90 rims only; EWR twins bearing on 0.4 of 0.6 m", run: wheels_drawn },
    Check { id: "wheels.plane", explain: "Every wheel's or roller's lowest point on one ground line, and that line level under the chassis: a wheel off the line rocks the machine, a sloped line stands it tilted.", past: "the D71's belt wrapped a shoe into the ground; the R924's rollers 7 cm proud", run: wheels_plane },
    Check { id: "wheels.pairs", explain: "Left against right (mirrored, same size), and driven tyres on one shaft at one radius (drive.ratios).", past: "-", run: wheels_pairs },
    Check { id: "tracks.rollers", explain: "A track's rollers in order, idler foremost and sprocket last, not overlapping.", past: "the D71's carrier rollers through the belt's top run", run: tracks_rollers },
    Check { id: "tracks.sync", explain: "Wheels coupled to the sprocket turn at their radii's ratio, so the belt runs at one speed.", past: "the D71's roller coupling inverted: 40% of its speed", run: tracks_sync },
    Check { id: "tracks.shoes", explain: "The shoe's width, the soil's bearing width on each roller and the mod's crawler width agree.", past: "the GPU soil had no shoe width per track; the JD335P's 0.45 m against the mod's 0.5", run: tracks_shoes },
    Check { id: "tracks.frames", explain: "A track frame is rigid to its chassis unless the maker publishes a pivoting undercarriage (`published.frame_travel`).", past: "the D71's frames pitched 2° each (taken from a Cat D6): 'no one does that'", run: tracks_frames },
    Check { id: "axle.rocks", explain: "A tyred machine has an axle that rocks or wheels that spring, so all four stay loaded on uneven ground.", past: "R924 rear axle welded (mod's rotLimit 4° ignored); one tyre of four unloaded over a 20 cm bump on every rigid frame", run: axle_rocks },
    Check { id: "mass.total", explain: "The bodies' masses against the published operating weight.", past: "GD655's mod masses treated as game tuning", run: mass_total },
    Check { id: "mass.com", explain: "The centre of mass against the wheels' or rollers' footprint: margins fore, aft and to each side, the angle it tips at, each end's share at rest, a track's ground pressure.", past: "R924 CoM behind the bogie: 108 mdeg rock (carrier_com_x)", run: mass_com },
    Check { id: "mass.density", explain: "Each body's mass over its drawn box (more than solid steel is wrong), its inertia (positive, triangle inequality, near its box's), and mass ratios across joints the solver can hold (mass.inertia, mass.ratio).", past: "the L90's lift ram carrying the front wheels; hull boxes in the ground", run: mass_bodies },
    Check { id: "mass.timescale", explain: "Each joint spring's period against the timestep: stiffer than the step holds, it rings.", past: "the EWR's brake damper buzzing at its limit", run: mass_timescale },
    Check { id: "drive.speed", explain: "The drive's full lever times the wheel's radius against the published top speed.", past: "the R924's sprockets at a generic 2.5 rad/s (4 km/h, published 5); one work speed for every tyred machine", run: drive_speed },
    Check { id: "drive.force", explain: "The drive's most pull against the machine's weight: above it the machine lifts itself, far below it will not climb.", past: "every machine 200 kN m (the EWR 357 kN, twice its weight)", run: drive_force },
    Check { id: "drive.once", explain: "One power limit on the drive, and the stated power against the mod's engine (drive.power).", past: "the L90 limited by its transmission's 97 kW and by earth-sim's 184 hp rating", run: drive_once },
    Check { id: "drive.brakes", explain: "A brake on every tyred hub, limited near 2/3 of the drive, and hub drag a small share of the drive (drive.losses).", past: "the EWR walked 0.6 m with no hub brakes; unlimited brakes threw it 28 cm; 20 kN m hub drag out-drove the drive", run: drive_brakes },
    Check { id: "steer.ackermann", explain: "The steered knuckles' angles through their travel against Ackermann for the wheelbase and track, the turning radius at lock against the published (steer.radius), an articulation's radius, every steer joint locked (steer.range).", past: "+steer turned left on the wheeled excavator", run: steer },
    Check { id: "contact.friction", explain: "One friction and condim for every ground shape; no collision shape other than a wheel near the ground (contact.hull); every ground shape named as the rig and soil bind it (names.treads).", past: "R924 μ 1.1 hopped in a pivot; the L90's boom box in the ground; the JD335P's tracks not bound by side", run: contact },
    Check { id: "render.meshes", explain: "Every mesh found, none mirrored, every material defined, no art far from its body.", past: "the L90's made tyre faced inward", run: render_meshes },
    Check { id: "ripper.reach", explain: "A ripper the catalog hangs at the machine's mount (its own pack's): its shank tips at full lower under the ground line by the maker's penetration, at full raise over it by the clearance (lengths ±4% or 0.1 m; three times that fails), its lift's range the right way round with + raising the tips (ripper.range), and its tips as built, how the machine starts, at that top stop (ripper.rest: under 0.1 m over the ground fails).", past: "the D7's mod folds its shanks from 0.65 m over the ground down to 4 cm over it: it never rips (published 0.644 m under); the LR636 built with its shanks on the ground ripped through its loading cycle", run: rear_tools },
    Check { id: "blade.plates", explain: "A blade's soil plates (`soil.plate.<n>` box sites, earth-sim's soil meets the blade by them) against the face its meshes draw, in the blade's frame: of the 5 cm cells its face covers from the front, at least 80 % with a plate's face within 5 cm of the mesh's (a warning under, a failure under 50 %). A blade body (edge sites) with no plates fails.", past: "earth-sim fitted the plates at load from the meshes on disk: the D375A's and D11's plates stood up to 0.5 m in front of or behind their semi-U faces until the fit", run: blade_plates },
    Check { id: "blade.functions", explain: "A dozer's blade has each function its [published] states: blade_tilt wants function.tilt and a forward hinge under the C-frame reaching the corner's rise over the blade's width either way; blade_angle wants function.angle and an up hinge reaching it.", past: "the D7's and D375A's mods lift their blades alone: no tilt (published 0.5 and 1.17 m), so autos could hold no cross slope", run: blade_functions },
    Check { id: "published.required", explain: "Each figure its class's checks judge it by (published::REQUIRED) is stated under [published], not a scaffold's estimate left marked TODO; a figure no maker's sheet gives is named in `unpublished` and left unjudged. A missing one fails with the doctor's estimate beside it.", past: "game masses (the D7's 10.2 t for 30.7, the D11's 4 t, the D375A's 18 t), a gauge copied from the D71, a drive capped at its weight (the D4's 205 kN drawbar pull unstated), a missing blade tilt: each figure went into a spec one fault at a time", run: super::judge::required },
    Check { id: "figure.static", explain: "The figures the MJCF alone gives (gauge, track on ground, wheelbase, height, the blade's width, lift and drop at its hinge's stops, ground pressure) against [published] within the sheets' tolerance (lengths ±4% or 0.1 m), and the static tipping angles fore-aft and to the side from the centre of mass and the wheel or track lines against the class's least (figure.tipping).", past: "the D4's and D7's gauge copied from the D71; the GD655's wheelbase 1.0 m out; the D375A's hull weighed to its roof tipped at 27° and rolled on a 20° bank", run: super::judge::figures },
    Check { id: "sized.hold", explain: "Every value a rule sized for a requirement it states in provenance, recomputed from the built MJCF: a dozer's rams' hold at the edge and about their hinges (sized.edge), a track servo's creep on its slope (sized.creep), the drive's pull at the ground against the published (sized.pull), each belt's pivot speed (sized.pivot), the hull's centre of mass under its hood line (sized.hull_com).", past: "D71 bores on long levers (the D7 lifted at a third of its speed); lift held by hinge torque, not at the edge (the D11's blade slipped); track hold scaled by weight (park creep); a drive capped at 1.0 of its weight (the D4's 205 kN); pivot at top belt speed (68°/s); hull mass halfway up the art", run: super::judge::sized },
    Check { id: "fit.pack", explain: "Each tool the catalog offers at a mount: from the machine's own pack, a tool pack no machine comes from, or named in the spec's `takes`; its width against the machine's (fit.width: a blade or bucket as wide as its tracks or tyres, a ripper no wider).", past: "the D7's ripper offered on the D4; the D375A's and D7's rippers on the ECR145's telehandler mount", run: super::fit::pack },
    Check { id: "render.boxes", explain: "Each collision box inside the art drawn on its body (render.boxes), no part drawn twice in one place (render.twice), and no drawn part apart from every other (render.floating, named with its gap).", past: "the D4's and D7's lift-only blade drawn twice, its box down the chassis (it rested on its sprockets); a leaning moldboard box under the edge; mirrors floating off the cab", run: super::fit::parts },
    Check { id: "names.chassis", explain: "The names earth-sim binds (docs/machine-interface.md): chassis_tilt as the free body, each function.<x> on its joint or ram slide with a finite range, brakes on joints, no stale welds.", past: "the R924's axle lock bound to front_axle_oscillate only", run: names },
];

/// The tips of a ripper's shanks with its lift at `q`, in its own frame: each
/// `ripper.shank_<n>` box's lower end, turned by the lift and by every joint
/// that follows it (`<equality joint>`) on the way to the shank's body.
fn ripper_tips(t: &Model, q: f64) -> Vec<DVec3> {
    let Some(lead) = t.joint("ripper_lift") else { return Vec::new() };
    let followers: Vec<(&super::model::Joint, f64)> = t
        .equalities
        .iter()
        .filter(|e| e.tag == "joint" && e.b.as_deref() == Some("ripper_lift"))
        .filter_map(|e| Some((t.joint(e.a.as_deref()?)?, e.polycoef.get(1).copied().unwrap_or(1.0))))
        .collect();
    let turn = |p: DVec3, j: &super::model::Joint, a: f64| j.anchor + glam::DQuat::from_axis_angle(j.axis, a) * (p - j.anchor);
    t.sites
        .iter()
        .filter(|s| s.name.starts_with("ripper.shank_"))
        .map(|s| {
            let half = s.size.get(2).copied().unwrap_or(0.0);
            let mut p = s.world.point(DVec3::NEG_Z * half);
            // Deepest first: a follower turns in its leader's frame as built.
            for (j, ratio) in &followers {
                if t.is_under(s.body, j.body) {
                    p = turn(p, j, ratio * q);
                }
            }
            if t.is_under(s.body, lead.body) {
                p = turn(p, lead, q);
            }
            p
        })
        .collect()
}

/// A ripper the catalog hangs at one of this machine's mounts (its own
/// pack's, on a machine that takes only those): its shank tips at full lower
/// under the machine's ground line by about the maker's penetration, at full
/// raise over it by about the clearance, and its lift's range the right way
/// round, `+` raising the tips.
fn rear_tools(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let mut out = Vec::new();
    // A ripper on the machine's own tools (the D11's): its own frame.
    if m.joint("ripper_lift").is_some() {
        ripper_reach(m, &|p| p, c.gear.ground, "ripper_lift".to_owned(), "the spec's [ripper] lift_range, over the mod's stops", &mut out);
    }
    let (Some(dir), Some(stem)) = (m.path.parent(), m.path.file_stem().and_then(|s| s.to_str())) else { return out };
    let Some(cat) = std::fs::read_to_string(dir.join("fs/catalog.toml")).ok().and_then(|t| toml::from_str::<crate::catalog::Catalog>(&t).ok()) else {
        return out;
    };
    let Some(row) = cat.machines.iter().find(|r| r.stem == stem) else { return out };
    for mount in &row.mounts {
        let Some(at) = m.site(&mount.site) else { continue };
        let fits = |i: &crate::tool::Port| {
            i.joint_type == mount.joint_type && (i.sub_types.is_empty() || mount.sub_types.is_empty() || i.sub_types.iter().any(|s| mount.sub_types.contains(s)))
        };
        // What the catalog offers here (`fit.pack` judges the offer).
        for tool in cat.tools.iter().filter(|t| t.joints.iter().any(|j| j == "ripper_lift") && (!row.own_tools || crate::catalog::in_pack(&t.pack, &row.pack)) && (!t.own || crate::catalog::in_pack(&t.pack, &row.pack))) {
            let Some(input) = tool.inputs.iter().find(|i| fits(i)) else { continue };
            let part = format!("{} on {}", tool.id, mount.site);
            let Ok(t) = Model::load(&dir.join(&tool.file)) else {
                out.push(find("ripper.reach", part, "its MJCF unreadable", tool.file.clone(), Level::Warn, "build the tool"));
                continue;
            };
            let (Some(inp), Some(lift)) = (t.site(&input.site), t.joint("ripper_lift")) else { continue };
            // The tool's frame onto the machine's: its input on the mount.
            let on = |p: DVec3| at.world.point(inp.world.rot.inverse() * (p - inp.world.pos));
            if lift.range.is_none() {
                continue;
            }
            ripper_reach(&t, &on, c.gear.ground, part, "the spec's `lift_range` (tools.toml), over the mod's fold stops; or the machine's mount", &mut out);
        }
    }
    out
}

/// A ripper's lift range, its sign and its reach against the published: `t`
/// holds the lift, `on` takes its frame onto the machine's, `stops` says
/// where its lift's stops come from.
fn ripper_reach(t: &Model, on: &dyn Fn(DVec3) -> DVec3, ground: f64, part: String, stops: &str, out: &mut Vec<Finding>) {
    let Some([lo, hi]) = t.joint("ripper_lift").and_then(|j| j.range) else { return };
    if lo >= hi {
        out.push(find("ripper.range", "ripper_lift", format!("{lo:.3} .. {hi:.3}"), "its low end below its high", Level::Fail, "the fold animation's stops, or the spec's `lift_range`, run backwards"));
        return;
    }
    // Each part that follows the lift stops no nearer than its share
    // of the lift's travel: a nearer stop holds the frame short.
    for e in t.equalities.iter().filter(|e| e.tag == "joint" && e.b.as_deref() == Some("ripper_lift")) {
        let (Some(j), Some(&ratio)) = (e.a.as_deref().and_then(|a| t.joint(a)), e.polycoef.get(1)) else { continue };
        let Some([a, b]) = j.range else { continue };
        let (need_lo, need_hi) = ((ratio * lo).min(ratio * hi), (ratio * lo).max(ratio * hi));
        if need_lo < a - 1e-3 || need_hi > b + 1e-3 {
            out.push(find("ripper.range", j.name.clone(), format!("{a:.3} .. {b:.3}"), format!("{need_lo:.3} .. {need_hi:.3}, its share of the lift's"), Level::Fail, "the tool rule's stops for a part nested in the fold's leader (`fold_joints`)"));
        }
    }
    let low = |q: f64| ripper_tips(t, q).into_iter().map(|p| on(p).z).reduce(f64::min);
    let (Some(down), Some(up)) = (low(lo), low(hi)) else { return };
    if up <= down {
        out.push(find("ripper.range", "ripper_lift", format!("tips {up:.3} m at its top stop, {down:.3} at its bottom"), "+ raises the tips", Level::Fail, "the tool rule's sign for the fold's leader (`fold_joints`)"));
    } else {
        out.push(pass("ripper.range", "ripper_lift", format!("{lo:.3} .. {hi:.3} rad, + raises"), "+ raises"));
    }
    // As built is how the machine starts: carried, at its top stop.
    if let Some(rest) = low(0.0) {
        let (clear, top) = (rest - ground, up - ground);
        let level = if clear < 0.1 {
            Level::Fail
        } else if clear < top - 0.05 {
            Level::Warn
        } else {
            Level::Ok
        };
        let fix = "the build poses a rear tool raised to carry (`ripper::carry`, `carry_fold`): its lift's stops, or its sign";
        out.push(find("ripper.rest", part.clone(), format!("tips {clear:+.3} m over the ground as built"), format!("its top stop's {top:.3} m: it starts carried"), level, if level == Level::Ok { "" } else { fix }));
    }
    for (what, measured, key, fix) in [
        ("penetration", ground - down, "ripper.penetration", stops),
        ("clearance", up - ground, "ripper.clearance", stops),
    ] {
        let Some(want) = t.numeric(key) else {
            out.push(pass("ripper.reach", part.clone(), format!("{what} {measured:.3} m"), "no published figure"));
            continue;
        };
        let tol = (0.04 * want.abs()).max(0.1);
        let level = if (measured - want).abs() <= tol { Level::Ok } else { Level::Fail };
        let fix = if level == Level::Ok { "" } else { fix };
        out.push(find("ripper.reach", part.clone(), format!("{what} {measured:.3} m"), format!("{want:.3} m published ±{tol:.3}"), level, fix));
    }
}

/// What the build found undone in the cab.
fn cab_gaps(ctx: &Ctx) -> Vec<Finding> {
    ctx.prov.map(|p| p.gaps.clone()).unwrap_or_default()
}

/// The check whose id or topic is `id`.
#[must_use]
pub fn explain(id: &str) -> Option<&'static Check> {
    CHECKS.iter().find(|c| c.id == id).or_else(|| CHECKS.iter().find(|c| id.split('.').next() == c.id.split('.').next()))
}
