//! A machine's published figures ([`crate::Published`]): read by the class
//! rules in SI units, and written into its MJCF's `<custom>` for earth-sim.

use anyhow::{Result, bail};

use crate::el::El;
use crate::forge::Forge;
use crate::{Machine, Published};

/// What each figure is, for the message when a rule needs one not stated.
const WHAT: [(&str, &str); 7] = [
    ("mass", "kg, the operating weight from the maker's spec sheet"),
    ("top_speed", "km/h, the top travel speed forward from the maker's spec sheet"),
    ("turn_radius", "m, the turning radius to the outside tyre"),
    ("power", "kW its drive may take: the engine's net power, or at the tyres for a tyred machine"),
    ("rimpull", "kN, the most it pulls at the tyres or tracks"),
    ("pump", "l/min, the working hydraulics' pump flow from the spec sheet"),
    ("pivot_speed", "km/h, each track's belt speed counter-rotating at full steer"),
];

impl Published {
    /// The figure `field`, or an error saying what to state and where.
    ///
    /// # Errors
    /// The spec does not state it.
    pub fn need(&self, machine: &Machine, field: &str) -> Result<f64> {
        if let Some(v) = self.get(field) {
            return Ok(v);
        }
        let what = WHAT.iter().find(|(k, _)| *k == field).map_or("", |(_, w)| *w);
        bail!("{}: state `{field}` under [published] in machines/{}.toml ({what})", machine.name, machine.name)
    }

    /// The figure `field` as stated, in its published units.
    #[must_use]
    pub fn get(&self, field: &str) -> Option<f64> {
        match field {
            "mass" => self.mass,
            "top_speed" => self.top_speed,
            "turn_radius" => self.turn_radius,
            "power" => self.power,
            "rimpull" => self.rimpull,
            "pump" => self.pump,
            "pivot_speed" => self.pivot_speed,
            _ => None,
        }
    }

    /// kg.
    ///
    /// # Errors
    /// Not stated.
    pub fn mass(&self, m: &Machine) -> Result<f64> {
        self.need(m, "mass")
    }

    /// m/s.
    ///
    /// # Errors
    /// Not stated.
    pub fn top_speed(&self, m: &Machine) -> Result<f64> {
        Ok(self.need(m, "top_speed")? / 3.6)
    }

    /// m³/s.
    ///
    /// # Errors
    /// Not stated.
    pub fn pump(&self, m: &Machine) -> Result<f64> {
        Ok(self.need(m, "pump")? / 60_000.0)
    }

    /// N.
    ///
    /// # Errors
    /// Not stated.
    pub fn rimpull(&self, m: &Machine) -> Result<f64> {
        Ok(self.need(m, "rimpull")? * 1000.0)
    }

    /// W.
    ///
    /// # Errors
    /// Not stated.
    pub fn power(&self, m: &Machine) -> Result<f64> {
        Ok(self.need(m, "power")? * 1000.0)
    }
}

/// A figure, its unit, and the checks that judge by it.
pub type Need = (&'static str, &'static str, &'static str);

/// The published figures each class's checks judge it by, with the check
/// that needs each and its unit as stated: a spec of that class without one
/// fails the doctor (`published.required`), the doctor's estimate beside it.
/// `[published] unpublished = [..]` names one no maker's sheet gives.
pub const REQUIRED: &[(&str, &[Need])] = &[
    (
        "dozer",
        &[
            ("mass", "kg", "mass.total, mass.size"),
            ("top_speed", "km/h", "drive.speed"),
            ("power", "kW", "drive.losses"),
            ("rimpull", "kN", "sized.pull: the drawbar pull it pushes with"),
            ("pivot_speed", "km/h", "sized.pivot: how fast it turns in place"),
            ("gauge", "m", "figure.gauge, figure.tipping"),
            ("track_on_ground", "m", "figure.track_on_ground, figure.ground_pressure"),
            ("height", "m", "sized.hull_com: the hood line its hull is weighed under"),
            ("blade_width", "m", "fit.width, blade.functions"),
            ("blade_tilt", "m", "blade.functions: a tilt the mod may not draw"),
        ],
    ),
    (
        "crawler_loader",
        &[
            ("mass", "kg", "mass.total, mass.size"),
            ("top_speed", "km/h", "drive.speed"),
            ("power", "kW", "drive.losses"),
            ("rimpull", "kN", "sized.pull"),
            ("pivot_speed", "km/h", "sized.pivot"),
            ("gauge", "m", "figure.gauge, figure.tipping"),
            ("track_on_ground", "m", "figure.track_on_ground, figure.ground_pressure"),
            ("height", "m", "sized.hull_com"),
        ],
    ),
    ("loader", &[("mass", "kg", "mass.total, mass.size"), ("top_speed", "km/h", "drive.speed")]),
    ("wheel_loader", &[("mass", "kg", "mass.total, mass.size"), ("power", "kW", "drive.power"), ("rimpull", "kN", "sized.pull")]),
    ("excavator", &[("mass", "kg", "mass.total, mass.size")]),
    (
        "grader",
        &[
            ("mass", "kg", "mass.total, mass.size"),
            ("power", "kW", "drive.power"),
            ("rimpull", "kN", "sized.pull"),
            ("wheelbase", "m", "figure.wheelbase"),
            ("gauge", "m", "figure.gauge"),
        ],
    ),
    ("truck", &[("mass", "kg", "mass.total, mass.size"), ("power", "kW", "drive.power"), ("rimpull", "kN", "sized.pull")]),
    ("hauler", &[("mass", "kg", "mass.total, mass.size"), ("power", "kW", "drive.power"), ("rimpull", "kN", "sized.pull")]),
];

/// The figures `class` must publish ([`REQUIRED`]).
#[must_use]
pub fn required(class: &str) -> &'static [Need] {
    REQUIRED.iter().find(|(c, _)| *c == class).map_or(&[], |(_, r)| r)
}

/// The spec-sheet figures the doctor's sheets measure, and their units.
pub const FIGURES: &[(&str, &str)] = &[
    ("dig_depth", "m"),
    ("reach_ground", "m"),
    ("cut_height", "m"),
    ("dump_height", "m"),
    ("min_dump_height", "m"),
    ("depth_2440", "m"),
    ("wall_depth", "m"),
    ("bucket_tip_radius", "m"),
    ("bucket_capacity", "m3"),
    ("hinge_pin_height", "m"),
    ("dump_clearance", "m"),
    ("dump_reach", "m"),
    ("loader_dig_depth", "m"),
    ("rollback_ground", "deg"),
    ("rollback_top", "deg"),
    ("dump_angle_top", "deg"),
    ("tipping_load", "kg"),
    ("tipping_load_turn", "kg"),
    ("rated_capacity", "kg"),
    ("lift_capacity", "kg"),
    ("blade_lift", "m"),
    ("blade_drop", "m"),
    ("blade_tilt", "m"),
    ("blade_angle", "deg"),
    ("blade_width", "m"),
    ("blade_capacity", "m3"),
    ("grader_lift", "m"),
    ("grader_cut", "m"),
    ("bank_angle", "deg"),
    ("side_shift", "m"),
    ("shoulder_reach", "m"),
    ("circle_rotation", "deg"),
    ("blade_pitch_range", "deg"),
    ("tip_angle", "deg"),
    ("raised_height", "m"),
    ("rear_clearance", "m"),
    ("length", "m"),
    ("width", "m"),
    ("height", "m"),
    ("wheelbase", "m"),
    ("track_on_ground", "m"),
    ("gauge", "m"),
    ("ground_clearance", "m"),
    ("approach_angle", "deg"),
    ("departure_angle", "deg"),
    ("tail_swing", "m"),
    ("clearance_radius", "m"),
    ("ground_pressure", "kPa"),
];

fn numeric(name: &str, value: f64) -> El {
    El::new("numeric").with("name", name).with("data", format!("{value:.6}"))
}

/// The figures earth-sim reads, into `f`'s `<custom>`: `published.mass`
/// (kg), `published.top_speed` (m/s), `published.turn_radius` (m),
/// `hydraulics.pump` (m³/s), and on a machine with no `[transmission]` its
/// drive's `drive.power` (W) and `drive.rimpull` (N). A tyred machine's drive
/// is its transmission's (`drive.*` from [`crate::tyres`]): limited once. A
/// crawler with a `pivot_speed` has its `drive.pivot` ([`pivot`]).
pub fn write(f: &mut Forge, reversed: &[&str]) {
    let m = f.machine;
    let p = &m.published;
    let tyred = m.transmission.is_some();
    let mut out = Vec::new();
    if let Some(v) = p.mass {
        out.push(numeric("published.mass", v));
    }
    let top = if tyred {
        m.transmission.as_ref().and_then(|t| t.forward.iter().copied().reduce(f64::max))
    } else {
        p.top_speed
    };
    if let Some(v) = top {
        out.push(numeric("published.top_speed", v / 3.6));
    }
    if let Some(v) = p.turn_radius {
        out.push(numeric("published.turn_radius", v));
    }
    if let Some(v) = p.pump {
        out.push(numeric("hydraulics.pump", v / 60_000.0));
    }
    if !tyred {
        if let Some(v) = p.power {
            out.push(numeric("drive.power", v * 1000.0));
        }
        if let Some(v) = p.rimpull {
            out.push(numeric("drive.rimpull", v * 1000.0));
        }
    }
    if let Some(v) = p.pivot_speed {
        out.extend(pivot(f, v / 3.6));
    }
    // What the build leaves to the tool it is given: its operating weight
    // carries one.
    if let Some(t) = m.tool_mass() {
        out.push(numeric("built.tool_mass", t));
    }
    for (k, v) in &p.figures {
        out.push(numeric(&format!("published.{k}"), *v));
    }
    for name in reversed {
        out.push(numeric(&format!("reversed.{name}"), 1.0));
    }
    f.custom.extend(out);
}

/// `drive.pivot`, rad/s: how fast the sprockets (`function.track_*`, in
/// their ctrl's units) turn counter-rotating at full steer, the machine
/// standing, for belts at `belt` m/s, at most the top speed's. The rig
/// gives steer that much of the tracks at rest and all of them at full
/// travel. At their top speed counter-rotating, the D4 spun at 64 deg/s on
/// firm soil and the D7 at 42; a real dozer turns a full circle in 10 to
/// 20 s. None on a machine with no sprocket tread to turn it by.
fn pivot(f: &mut Forge, belt: f64) -> Option<El> {
    let geom = |name: &str| f.bodies.iter().flat_map(|b| &b.items).find(|i| i.tag == "geom" && i.attr("name") == Some(name));
    let radius: f64 = geom("left_sprocket_tread")?.attr("size")?.split_whitespace().next()?.parse().ok()?;
    let top: f64 = f.actuator.iter().find(|a| a.attr("name") == Some("function.track_left"))?.attr("ctrlrange")?.split_whitespace().last()?.parse().ok()?;
    let y = |side: &str| f.body(&format!("{side}_sprocket")).map(|b| f.bodies[b].world.pos.y);
    let gauge = (y("left")? - y("right")?).abs();
    let w = (belt / radius).min(top);
    let yaw = (2.0 * w * radius / gauge).to_degrees();
    f.require(crate::doctor::provenance::Requirement {
        kind: "pivot".into(),
        rule: "published::pivot".into(),
        part: "function.track_left".into(),
        want: belt.min(top * radius),
        given: gauge,
        unit: "m/s".into(),
        why: format!("[published] pivot_speed {:.2} km/h each belt counter-rotating, at most its top speed", belt * 3.6),
        fix: format!("machines/{}.toml [published] pivot_speed", f.machine.name),
        ..Default::default()
    });
    f.note("published", "function.track_*", format!("drive.pivot {w:.4} rad/s ({:.2} of top), {yaw:.0} deg/s if the belts do not slip", w / top), format!("pivot_speed {:.2} km/h at r {radius:.3} m, gauge {gauge:.2} m", belt * 3.6));
    Some(numeric("drive.pivot", w))
}
