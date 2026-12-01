//! The machine judged against the real one: its class's published figures
//! stated (`published.required`), the figures the MJCF alone gives judged
//! against them (`figure.*`: gauge, track on ground, wheelbase, height, the
//! blade's width, lift and drop, ground pressure, static tipping), and each
//! value a rule sized for a stated requirement recomputed from the MJCF
//! (`sized.*`). Every miss is a failure naming the figure, the want and the
//! file to fix.

use glam::{DQuat, DVec3};

use super::checks::{Ctx, find, near, pass};
use super::model::JointKind;
use super::provenance::Requirement;
use super::{Finding, Level};
use crate::published;

const G: f64 = 9.81;

/// The doctor's estimate of each figure `c`'s class must publish: what
/// `machines new` writes beside its blanks.
#[must_use]
pub fn estimates(c: &Ctx) -> Vec<(&'static str, String)> {
    let statics = statics(c);
    let class = c.prov.map_or("", |p| p.class.as_str());
    published::required(class)
        .iter()
        .filter_map(|(f, _, _)| Some((*f, estimate(c, f, &statics)?)))
        .collect()
}

/// What the build can say of a figure itself, for an estimate where the
/// spec states none: measured on the MJCF, else from the mod.
fn estimate(c: &Ctx, figure: &str, statics: &[(String, f64, &str)]) -> Option<String> {
    if let Some((_, v, unit)) = statics.iter().find(|(id, _, _)| id == figure) {
        return Some(format!("{v:.3} {unit} as built"));
    }
    let (mass, _) = c.mass();
    match figure {
        "mass" => Some(format!(
            "{:.0} kg as built",
            mass + c.model.numeric("built.tool_mass").unwrap_or(0.0)
        )),
        "top_speed" => {
            let r = c.drive_radius()?;
            let w = c
                .model
                .actuator("function.track_left")
                .or_else(|| c.model.actuator("function.drive"))?
                .ctrlrange?[1];
            Some(format!("{:.1} km/h as built", w * r * 3.6))
        }
        "power" => c
            .prov
            .and_then(|p| p.mod_hp())
            .map(|hp| format!("{:.0} kW, the mod's {hp:.0} hp (a game's)", hp * 0.7457)),
        "rimpull" => Some(format!(
            "{:.0} kN, 0.9 of its weight as built (no maker's chart)",
            0.9 * mass * G / 1000.0
        )),
        "pivot_speed" => {
            Some("2.8 km/h, a belt speed that turns a crawler in place in 10 to 20 s".to_owned())
        }
        "blade_tilt" => {
            let w = blade_width(c)?;
            let j = c
                .model
                .joint("blade_tilt")
                .map(super::checks::reach)
                .filter(|r| r.is_finite())?;
            Some(format!(
                "{:.3} m: its tilt hinge's ±{:.1}° over {w:.2} m",
                w * j.sin(),
                j.to_degrees()
            ))
        }
        _ => None,
    }
}

/// `published.required`: each figure its class's checks judge it by is
/// stated, not a scaffold's estimate left marked `TODO`.
pub fn required(c: &Ctx) -> Vec<Finding> {
    let Some(p) = c.prov else { return Vec::new() };
    let id = "published.required";
    let statics = statics(c);
    let unpublished = p
        .line("published.unpublished")
        .map(|l| l.value.clone())
        .unwrap_or_default();
    let mut out = Vec::new();
    let mut stated = 0;
    for (figure, unit, by) in published::required(&p.class) {
        let key = format!("published.{figure}");
        let guess = estimate(c, figure, &statics).unwrap_or_else(|| "none".to_owned());
        let spec = format!("machines/{}.toml [published] {figure}", p.machine);
        match p.line(&key) {
            Some(l) if l.todo => out.push(find(
                id,
                *figure,
                format!("{} {unit}, marked TODO", l.value),
                format!("the maker's figure ({by})"),
                Level::Fail,
                format!("a scaffold's estimate, not the maker's: state the spec sheet's figure in {spec} and take its TODO off (the doctor's estimate: {guess})"),
            )),
            Some(_) => stated += 1,
            None if unpublished.contains(&format!("\"{figure}\"")) => out.push(find(
                id,
                *figure,
                "named unpublished",
                format!("the maker's figure ({by})"),
                Level::Warn,
                format!("left unjudged by {by}; the doctor's estimate: {guess}"),
            )),
            None => out.push(find(
                id,
                *figure,
                "not stated",
                format!("{unit}, the maker's figure ({by})"),
                Level::Fail,
                format!("state it as {spec} from the maker's spec sheet (the doctor's estimate: {guess}), or name it in [published] unpublished = [\"{figure}\"] if no sheet gives it"),
            )),
        }
    }
    let wanted = published::required(&p.class).len();
    if wanted > 0 {
        out.push(pass(
            id,
            &p.class,
            format!("{stated} of {wanted} stated"),
            "every figure its class's checks judge by",
        ));
    }
    out
}

/// The blade's width: its edge sites' span, each 5 cm in from its end.
fn blade_width(c: &Ctx) -> Option<f64> {
    let m = c.model;
    Some((m.site("edge_l")?.world.pos - m.site("edge_r")?.world.pos).length() + 0.1)
}

/// The machine's tracks or tyres, each side's wheel centres in y.
fn sides(c: &Ctx) -> Option<(f64, f64)> {
    let mean = |s: f64| {
        let v: Vec<f64> = c.gear.side(s).iter().map(|w| w.centre.y).collect();
        (!v.is_empty()).then(|| v.iter().sum::<f64>() / v.len() as f64)
    };
    Some((mean(1.0)?, mean(-1.0)?))
}

/// The axles' places in x, foremost first: wheel centres within 0.2 m.
fn axles(c: &Ctx) -> Vec<f64> {
    let mut xs: Vec<f64> = c.gear.wheels.iter().map(|w| w.centre.x).collect();
    xs.sort_by(|a, b| b.total_cmp(a));
    let mut out: Vec<Vec<f64>> = Vec::new();
    for x in xs {
        match out.last_mut() {
            Some(a) if (a[0] - x).abs() < 0.2 => a.push(x),
            _ => out.push(vec![x]),
        }
    }
    out.iter()
        .map(|a| a.iter().sum::<f64>() / a.len() as f64)
        .collect()
}

/// The figures the MJCF alone gives: id, value, unit.
pub fn statics(c: &Ctx) -> Vec<(String, f64, &'static str)> {
    let m = c.model;
    let mut out: Vec<(String, f64, &'static str)> = Vec::new();
    let ground = c.gear.ground;
    if let Some((l, r)) = sides(c) {
        out.push(("gauge".into(), l - r, "m"));
    }
    let shoe = m.meshes.get("track_shoe").map(|s| s.scale.y);
    if c.gear.tracked {
        let span = |s: f64| {
            let side = c.gear.side(s);
            let xs = side.iter().map(|w| w.centre.x);
            xs.clone().fold(f64::NEG_INFINITY, f64::max) - xs.fold(f64::INFINITY, f64::min)
        };
        let on_ground = span(1.0).max(span(-1.0));
        if on_ground > 0.0 {
            out.push(("track_on_ground".into(), on_ground, "m"));
            if let Some(w) = shoe {
                let (mass, _) = c.mass();
                let mass = mass + m.numeric("built.tool_mass").unwrap_or(0.0);
                out.push((
                    "ground_pressure".into(),
                    mass * G / (2.0 * w * on_ground) / 1000.0,
                    "kPa",
                ));
            }
        }
    } else {
        let a = axles(c);
        if a.len() >= 2 {
            let rear: Vec<f64> = a[1..].iter().copied().filter(|x| a[1] - x < 2.0).collect();
            out.push((
                "wheelbase".into(),
                a[0] - rear.iter().sum::<f64>() / rear.len() as f64,
                "m",
            ));
        }
    }
    let top = m
        .geoms
        .iter()
        .filter(|g| {
            !g.collides() && g.shape == super::model::Shape::Mesh && m.machine().contains(&g.body)
        })
        .flat_map(|g| m.points(g))
        .map(|p| p.z)
        .fold(f64::NEG_INFINITY, f64::max);
    if top.is_finite() {
        out.push(("height".into(), top - ground, "m"));
    }
    if m.body("c_frame").is_some() {
        if let Some(w) = blade_width(c) {
            out.push(("blade_width".into(), w, "m"));
        }
        // The edge's middle at either stop of the lift's hinge.
        if let (Some(lift), Some(l), Some(r)) =
            (m.joint("function.lift"), m.site("edge_l"), m.site("edge_r"))
            && let Some([lo, hi]) = lift.range
        {
            let mid = (l.world.pos + r.world.pos) / 2.0;
            let at = |q: f64| {
                (lift.anchor + DQuat::from_axis_angle(lift.axis, q) * (mid - lift.anchor)).z
                    - ground
            };
            let (a, b) = (at(lo), at(hi));
            out.push(("blade_lift".into(), a.max(b), "m"));
            out.push(("blade_drop".into(), -a.min(b), "m"));
        }
    }
    out
}

/// The least angle each way the machine tips at standing, as built: its
/// centre of mass against the lines through its outermost wheels' or
/// tracks' centres, degrees.
fn tipping(c: &Ctx) -> Option<(f64, f64)> {
    let (m, com) = c.mass();
    if m <= 0.0 || c.gear.wheels.is_empty() {
        return None;
    }
    let xs = c.gear.wheels.iter().map(|w| w.centre.x);
    let (xmax, xmin) = (
        xs.clone().fold(f64::NEG_INFINITY, f64::max),
        xs.fold(f64::INFINITY, f64::min),
    );
    let (l, r) = sides(c)?;
    let h = (com.z - c.gear.ground).max(0.01);
    let fore_aft = (xmax - com.x).min(com.x - xmin).atan2(h).to_degrees();
    let side = (l - com.y).min(com.y - r).atan2(h).to_degrees();
    Some((fore_aft, side))
}

/// The least static tipping angles a class stands at, degrees, fore-aft and
/// to the side, and why. A crawler working a bank wants a wide margin over
/// the slopes it works.
fn tipping_wants(class: &str) -> (f64, f64, &'static str) {
    match class {
        "dozer" | "crawler_loader" => (
            25.0,
            35.0,
            "a crawler works a 30° bank and its hull stands low: the D375A weighed to its roof tipped at 27°, the LR636 at 27°, both rolling over on a 20° bank",
        ),
        _ => (
            8.0,
            20.0,
            "it stands without rocking and on a working slope",
        ),
    }
}

/// `figure.*`: the figures the MJCF alone gives against the published, and
/// the static tipping angles against the class's least.
pub fn figures(c: &Ctx) -> Vec<Finding> {
    let mut out = Vec::new();
    let spec = |id: &str| c.spec_line(&format!("[published] {id}"));
    for (id, built, unit) in statics(c) {
        let check = "figure.static";
        let part = format!("{id} (as built)");
        let Some(want) = c.published(&id) else {
            out.push(pass(
                check,
                part,
                format!("{built:.3} {unit}"),
                "(no published figure)",
            ));
            continue;
        };
        let tol = super::sheets::tolerance_of(&id, unit, want);
        // A figure the class rule corrects off the mod's: the mod's beside it.
        let corrected = c
            .model
            .numeric(&format!("mod.{id}"))
            .map_or(String::new(), |m| {
                format!(", the mod's {m:.3} {unit} corrected")
            });
        let measured = format!("{built:.3} {unit} ({:+.3}{corrected})", built - want);
        let expected = format!("published {want:.3} {unit} ±{tol:.3}");
        let drawn_off = c
            .prov
            .and_then(|p| p.line(&format!("published.drawn_off.{id}")));
        out.push(if (built - want).abs() <= tol {
            pass(check, part, measured, expected)
        } else if let Some(why) = drawn_off {
            find(
                check,
                part,
                format!("{measured}, the mod's art"),
                expected,
                Level::Warn,
                format!("the mod draws it off the maker's, which nothing but its art stands on: {} ({})", why.value.trim_matches('"'), spec(&format!("drawn_off.{id}"))),
            )
        } else {
            find(
                check,
                part,
                measured,
                expected,
                Level::Fail,
                format!(
                    "off the maker's figure: {}; or the figure in {}",
                    super::sheets::cause(&id),
                    spec(&id)
                ),
            )
        });
    }
    if let Some((fore_aft, side)) = tipping(c) {
        let class = c.prov.map_or("", |p| p.class.as_str());
        let (want_fa, want_side, why) = tipping_wants(class);
        for (part, got, want) in [("fore-aft", fore_aft, want_fa), ("side", side, want_side)] {
            let measured = format!("tips at {got:.1}°");
            let expected = format!(">= {want:.0}° ({why})");
            out.push(if got >= want {
                pass("figure.tipping", part, measured, format!(">= {want:.0}°"))
            } else {
                find("figure.tipping", part, measured, expected, Level::Fail, "its centre of mass stands too high or too near a track or wheel line: the class rule's weighing of its hull (`under_hood`, the [published] height), or its gauge")
            });
        }
    }
    out
}

/// A ram's lever about the hinge its function turns, m of stroke a radian,
/// and the hinge, at the pose as built: `ram.<name>.barrel` pivots at its
/// base, `ram.<name>.eye` pins its rod to the body it drives.
fn ram_lever<'m>(c: &'m Ctx, ram: &str, function: &str) -> Option<(f64, &'m super::model::Joint)> {
    let m = c.model;
    let barrel = m.body(&format!("{ram}.barrel"))?;
    let eye = m
        .equalities
        .iter()
        .find(|e| e.name.as_deref() == Some(&format!("{ram}.eye")))?;
    let rod = m.body(eye.a.as_deref()?)?;
    let driven = m.body(eye.b.as_deref()?)?;
    let eye_at = m.bodies[rod].world.point(eye.anchor.unwrap_or_default());
    let base = m.bodies[barrel].world.pos;
    let u = (eye_at - base).normalize_or_zero();
    let axis = match function {
        "angle" => DVec3::Z,
        "tilt" => DVec3::X,
        _ => DVec3::Y,
    };
    let hinge = if function == "lift" {
        m.joint("function.lift")?
    } else {
        m.joints
            .iter()
            .filter(|j| {
                j.kind == JointKind::Hinge
                    && j.axis.dot(axis).abs() > 0.9
                    && m.is_under(driven, j.body)
                    && !m.is_under(barrel, j.body)
            })
            .max_by_key(|j| m.subtree(j.body).len())?
    };
    let moves = |b: usize| m.is_under(b, hinge.body);
    let v = |p: DVec3| hinge.axis.cross(p - hinge.anchor);
    let lever = match (moves(driven), moves(barrel)) {
        (true, false) => u.dot(v(eye_at)),
        (false, true) => -u.dot(v(base)),
        _ => 0.0,
    };
    Some((lever.abs(), hinge))
}

/// A ram's push at relief, N: the function's actuator on its slide.
fn ram_push(c: &Ctx, ram: &str) -> Option<f64> {
    let slide = format!("{ram}.slide");
    c.model
        .actuators
        .iter()
        .find(|a| a.joint.as_deref() == Some(&slide) && a.name.starts_with("function."))
        .and_then(|a| a.forcerange)
        .map(|f| f[1].abs().max(f[0].abs()))
}

fn weight(c: &Ctx) -> f64 {
    (c.mass().0 + c.model.numeric("built.tool_mass").unwrap_or(0.0)) * G
}

/// `sized.*`: every requirement a rule sized for, recomputed from the MJCF.
pub fn sized(c: &Ctx) -> Vec<Finding> {
    let Some(p) = c.prov else { return Vec::new() };
    p.requirements
        .iter()
        .filter_map(|r| requirement(c, r))
        .collect()
}

fn judged(id: &'static str, r: &Requirement, ok: bool, measured: String) -> Finding {
    let expected = format!(
        "{} {:.3} {} ({})",
        if r.kind == "creep" || r.kind == "hull_com" {
            "at most"
        } else {
            "at least"
        },
        r.want,
        r.unit,
        r.why
    );
    if ok {
        pass(
            id,
            &r.part,
            measured,
            format!("{:.3} {}, {}", r.want, r.unit, r.rule),
        )
    } else {
        find(
            id,
            &r.part,
            measured,
            expected,
            Level::Fail,
            format!(
                "{} sized it for this and the build missed it: {}",
                r.rule, r.fix
            ),
        )
    }
}

fn requirement(c: &Ctx, r: &Requirement) -> Option<Finding> {
    let m = c.model;
    let w = weight(c);
    Some(match r.kind.as_str() {
        "edge" | "torque" => {
            let Some((lever, hinge)) = ram_lever(c, &r.part, &r.function) else {
                return Some(find(
                    "sized.hold",
                    &r.part,
                    "its barrel, eye or hinge not found",
                    r.why.clone(),
                    Level::Fail,
                    format!(
                        "the ram `{}` the rule sized is not in the MJCF as `{0}.barrel`, `{0}.eye`: {}",
                        r.part, r.rule
                    ),
                ));
            };
            let push = ram_push(c, &r.part)?;
            let torque = push * lever / w;
            if r.kind == "torque" {
                let got = torque;
                judged(
                    "sized.hold",
                    r,
                    got >= 0.95 * r.want,
                    format!(
                        "{got:.3} m: {:.0} kN at {lever:.3} m/rad about `{}`",
                        push / 1000.0,
                        hinge.name
                    ),
                )
            } else {
                let (el, er) = (m.site("edge_l")?, m.site("edge_r")?);
                let edge = (el.world.pos + er.world.pos) / 2.0;
                let reach = (edge.x - hinge.anchor.x).hypot(edge.z - hinge.anchor.z);
                let got = torque / reach;
                judged(
                    "sized.edge",
                    r,
                    got >= 0.95 * r.want,
                    format!(
                        "{got:.3} of its weight at the edge: {:.0} kN at {lever:.3} m/rad, the edge {reach:.2} m out",
                        push / 1000.0
                    ),
                )
            }
        }
        "creep" => {
            let a = m.actuator(&r.part)?;
            let kv = a.kv.unwrap_or(0.0);
            let radius = c.drive_radius()?;
            let down = w * r.given.to_radians().sin() / 2.0;
            let creep = down * radius * radius / kv.max(1e-9);
            let held = a.forcerange.is_some_and(|f| f[1] >= down * radius);
            let measured = format!(
                "{creep:.4} m/s on {:.0}° (kv {kv:.0} at r {radius:.3} m){}",
                r.given,
                if held {
                    ""
                } else {
                    ", past its torque: it slides"
                }
            );
            judged("sized.creep", r, held && creep <= 1.05 * r.want, measured)
        }
        "pull" => {
            let radius = c.drive_radius()?;
            let names: &[&str] = if r.part == "function.drive" {
                &["function.drive"]
            } else {
                &["function.track_left", "function.track_right"]
            };
            let mut pull = 0.0;
            let mut drags = Vec::new();
            for name in names {
                let torque = m.actuator(name)?.forcerange?[1];
                // The drag the belt's wheels' spin joints hold, at the sprocket.
                let side = if name.ends_with("right") { -1.0 } else { 1.0 };
                let drag: f64 = if r.part == "function.drive" {
                    0.0
                } else {
                    c.gear
                        .side(side)
                        .iter()
                        .filter_map(|wh| {
                            wh.spin
                                .map(|j| m.joints[j].frictionloss * radius / wh.radius.max(1e-3))
                        })
                        .sum()
                };
                drags.push(drag);
                pull += (torque - drag) / radius;
            }
            let drag = drags.iter().copied().fold(0.0, f64::max);
            let measured = format!(
                "{:.0} kN at the ground, {:.2} of its weight (drag {drag:.0} N m a side)",
                pull / 1000.0,
                pull / w
            );
            judged("sized.pull", r, pull >= 0.97 * r.want, measured)
        }
        "pivot" => {
            let radius = c.drive_radius()?;
            let spin = m.numeric("drive.pivot")?;
            let belt = spin * radius;
            let gauge = sides(c).map_or(r.given, |(l, rr)| l - rr);
            let yaw = (2.0 * belt / gauge.max(0.1)).to_degrees();
            let measured = format!(
                "{:.2} km/h a belt ({spin:.3} rad/s at r {radius:.3} m): {yaw:.0}°/s, a turn in {:.0} s if the belts do not slip",
                belt * 3.6,
                360.0 / yaw.max(1e-3)
            );
            judged("sized.pivot", r, near(belt, r.want, 0.03), measured)
        }
        "hull_com" => {
            let b = m.body(&r.part)?;
            let z = m.bodies[b].com.z;
            judged(
                "sized.hull_com",
                r,
                z <= r.want + 0.02,
                format!("{z:.3} m, {:.3} m over the ground line", z - c.gear.ground),
            )
        }
        other => find(
            "sized.hold",
            &r.part,
            format!("a requirement `{other}`"),
            "one the doctor recomputes",
            Level::Warn,
            format!(
                "{} states a requirement the doctor cannot recompute: add it to judge.rs",
                r.rule
            ),
        ),
    })
}
