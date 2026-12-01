//! Tool fit and the drawn parts: each tool the catalog offers is the
//! machine's own pack's, a tool pack's or named in its spec (`fit.pack`) and
//! as wide as it should be against the machine (`fit.width`); each collision
//! box lies in the art drawn on its body (`render.boxes`); nothing is drawn
//! twice in one place (`render.twice`); no drawn part stands apart from
//! every other (`render.floating`).

use glam::DVec3;

use super::checks::{Ctx, find, pass};
use super::model::{Model, Shape};
use super::{Finding, Level};
use crate::catalog::Catalog;

/// The catalog beside the MJCF and this machine's row in it.
fn catalog(m: &Model) -> Option<(Catalog, usize)> {
    let dir = m.path.parent()?;
    let stem = m.path.file_stem()?.to_str()?;
    let cat: Catalog =
        toml::from_str(&std::fs::read_to_string(dir.join("fs/catalog.toml")).ok()?).ok()?;
    let row = cat.machines.iter().position(|r| r.stem == stem)?;
    Some((cat, row))
}

/// The machine's outer width over its tracks or tyres, m.
fn outer_width(c: &Ctx) -> Option<f64> {
    let shoe = c.model.meshes.get("track_shoe").map(|s| s.scale.y);
    let edge = |s: f64| {
        c.gear
            .side(s)
            .iter()
            .map(|w| {
                s * w.centre.y
                    + if c.gear.tracked {
                        shoe.unwrap_or(w.width)
                    } else {
                        w.width
                    } / 2.0
            })
            .fold(f64::NEG_INFINITY, f64::max)
    };
    let w = edge(1.0) + edge(-1.0);
    w.is_finite().then_some(w)
}

/// A bucket's width by its id, from `dig_tools.toml`'s cavity, m.
fn bucket_width(m: &Model, id: &str) -> Option<f64> {
    let text = std::fs::read_to_string(m.path.parent()?.join("fs/dig_tools.toml")).ok()?;
    let t: toml::Table = text.parse().ok()?;
    Some(2.0 * t.get(id)?.get("cavity")?.get("half_width")?.as_float()?)
}

/// A ripper's shanks' span across, m: its MJCF's `ripper.shank_*` sites.
fn shank_span(t: &Model) -> Option<f64> {
    let s: Vec<DVec3> = t
        .sites
        .iter()
        .filter(|s| s.name.starts_with("ripper.shank_"))
        .map(|s| s.world.pos)
        .collect();
    let mut span: f64 = 0.0;
    for a in &s {
        for b in &s {
            span = span.max((*a - *b).length());
        }
    }
    (!s.is_empty()).then_some(span + 0.1)
}

/// `fit.pack` and `fit.width`.
pub fn pack(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let mut out = Vec::new();
    let outer = outer_width(c);
    let class = c.prov.map_or("", |p| p.class.as_str());
    let spec = c.prov.map_or_else(
        || "its spec".to_owned(),
        |p| format!("machines/{}.toml", p.machine),
    );
    // A dozer's blade as wide as its tracks.
    if let (Some(w), Some(o)) = (
        m.site("edge_l")
            .zip(m.site("edge_r"))
            .map(|(l, r)| (l.world.pos - r.world.pos).length() + 0.1),
        outer,
    ) && m.body("c_frame").is_some()
    {
        let measured = format!("blade {w:.2} m over tracks {o:.2} m wide");
        out.push(if w >= 0.98 * o && w <= 2.0 * o {
            pass("fit.width", "blade", measured, "as wide as its tracks, at most twice")
        } else {
            find("fit.width", "blade", measured, format!("{:.2}..{:.2} m", 0.98 * o, 2.0 * o), Level::Fail, "a blade narrower than its tracks, or far wider: the mod's blade is not this machine's (a pack's other dozer), or the edge sites (`edge_l`, `edge_r`) are not at its ends")
        });
    }
    // A ripper of its own as no wider than it.
    if let (Some(span), Some(o)) = (shank_span(m), outer) {
        out.push(width_of_ripper("its ripper", span, o));
    }
    let Some((cat, row)) = catalog(m) else {
        return out;
    };
    let row = &cat.machines[row];
    let takes = c
        .prov
        .and_then(|p| p.line("takes"))
        .map(|l| l.value.clone())
        .unwrap_or_default();
    let mut offered = 0;
    for mount in &row.mounts {
        let fits = |i: &crate::tool::Port| {
            i.joint_type == mount.joint_type
                && (i.sub_types.is_empty()
                    || mount.sub_types.is_empty()
                    || i.sub_types.iter().any(|s| mount.sub_types.contains(s)))
        };
        // What the catalog offers here: by joint type, a machine taking
        // only its own pack's tools those, a tool taken only by its own
        // pack's machines (`own`) to those.
        let offers = |t: &&crate::tool::ToolRow| {
            (!row.own_tools || crate::catalog::in_pack(&t.pack, &row.pack))
                && (!t.own || crate::catalog::in_pack(&t.pack, &row.pack))
                && t.inputs.iter().any(&fits)
        };
        for tool in cat.tools.iter().filter(offers) {
            offered += 1;
            let part = format!("{} on {}", tool.id, mount.site);
            // Another machine's own tool: one of another class's (a loader's
            // shovel on an excavator), unless the spec names it.
            let class_of = |stem: &str| {
                m.path
                    .parent()
                    .and_then(|d| {
                        super::provenance::Provenance::beside(&d.join(format!("{stem}.xml")))
                    })
                    .map(|p| p.class)
            };
            let owner = cat.machines.iter().find(|r| {
                crate::catalog::in_pack(&tool.pack, &r.pack)
                    && r.pack != row.pack
                    && class_of(&r.stem).as_deref() != Some(class)
            });
            let named = takes.contains(&format!("\"{}\"", tool.id))
                || takes.contains(&format!("\"{}\"", tool.pack));
            if let Some(owner) = owner.filter(|_| !named) {
                out.push(find(
                    "fit.pack",
                    &part,
                    format!("the {}'s own tool (pack `{}`)", owner.stem, tool.pack),
                    format!("its own pack's (`{}`), a tool pack's, one of its class's, or named in `takes`", row.pack),
                    Level::Fail,
                    format!("another machine's tool offered at this mount by its joint type alone (the catalog's fit, earth-sim's CatalogMachine::takes): if it truly fits, state `takes = [\"{}\"]` in {spec}; else the fit keeps a machine's own tools to it", tool.id),
                ));
                continue;
            }
            let Some(o) = outer else { continue };
            if matches!(class, "loader" | "wheel_loader" | "crawler_loader")
                && let Some(w) = bucket_width(m, &tool.id)
            {
                let measured = format!("{w:.2} m over its {o:.2} m");
                out.push(if w >= 0.95 * o {
                    pass("fit.width", &part, measured, "a loader's bucket as wide as its tracks or tyres")
                } else {
                    find("fit.width", &part, measured, format!(">= {:.2} m", 0.95 * o), Level::Fail, "a bucket narrower than the machine it loads with: a pack's other bucket, or the tool's cavity (tools.toml) measured short")
                });
            }
            if tool.joints.iter().any(|j| j == "ripper_lift")
                && let Some(span) = m
                    .path
                    .parent()
                    .and_then(|d| Model::load(&d.join(&tool.file)).ok())
                    .and_then(|t| shank_span(&t))
            {
                out.push(width_of_ripper(&part, span, o));
            }
        }
    }
    if out.iter().all(|f| f.check != "fit.pack") {
        out.push(pass(
            "fit.pack",
            &row.stem,
            format!("{offered} tools offered, each its own pack's or a tool pack's"),
            "its own, a tool pack's, or named in `takes`",
        ));
    }
    out
}

fn width_of_ripper(part: &str, span: f64, outer: f64) -> Finding {
    let measured = format!("shanks over {span:.2} m, its tracks {outer:.2} m");
    if span <= outer {
        pass("fit.width", part, measured, "a ripper inside its tracks")
    } else {
        find(
            "fit.width",
            part,
            measured,
            format!("<= {outer:.2} m"),
            Level::Fail,
            "a ripper wider than the machine that pulls it: another machine's (a pack's larger dozer's)",
        )
    }
}

/// A geom's world box.
fn bounds(m: &Model, g: &super::model::Geom) -> Option<(DVec3, DVec3)> {
    let p = m.points(g);
    let lo = p.iter().copied().reduce(DVec3::min)?;
    let hi = p.iter().copied().reduce(DVec3::max)?;
    Some((lo, hi))
}

/// How far box `a` lies from box `b`, m: 0 where they touch.
fn gap(a: (DVec3, DVec3), b: (DVec3, DVec3)) -> f64 {
    let d = (b.0 - a.1).max(a.0 - b.1).max(DVec3::ZERO);
    d.length()
}

/// How far box `a` reaches outside box `b`, m.
fn beyond(a: (DVec3, DVec3), b: (DVec3, DVec3)) -> f64 {
    ((b.0 - a.0).max(a.1 - b.1)).max(DVec3::ZERO).max_element()
}

/// Names of the shapes FS's game logic uses, none of them a part.
const FS_HELPERS: &[&str] = &[
    "shadowfocusbox",
    "trigger",
    "tensionbelt",
    "exactfillrootnode",
    "fillvolume",
    "dischargenode",
];

/// Whether bodies `a` and `b` move as one: no joint between them.
fn rigid(m: &Model, a: usize, b: usize) -> bool {
    let path = |mut x: usize| {
        let mut v = vec![x];
        while let Some(p) = m.bodies[x].parent {
            v.push(p);
            x = p;
        }
        v
    };
    let (pa, pb) = (path(a), path(b));
    let Some(&top) = pa.iter().find(|x| pb.contains(x)) else {
        return false;
    };
    pa.iter()
        .chain(&pb)
        .filter(|&&x| x != top)
        .all(|&x| m.joints_of(x).next().is_none())
}

/// `render.boxes`, `render.twice`, `render.floating`.
pub fn parts(c: &Ctx) -> Vec<Finding> {
    let m = c.model;
    let machine = m.machine();
    let wheels: Vec<usize> = c.gear.wheels.iter().map(|w| w.geom).collect();
    let drawn: Vec<(usize, (DVec3, DVec3))> = m
        .geoms
        .iter()
        .enumerate()
        .filter(|(_, g)| !g.collides() && g.shape == Shape::Mesh && machine.contains(&g.body))
        .filter_map(|(i, g)| Some((i, bounds(m, g)?)))
        .collect();
    let mut out = Vec::new();
    // Each collision shape within the art drawn on its body.
    let mut boxes = 0;
    for (i, g) in m.geoms.iter().enumerate() {
        if !g.collides()
            || g.shape == Shape::Plane
            || !machine.contains(&g.body)
            || wheels.contains(&i)
        {
            continue;
        }
        let art: Vec<(DVec3, DVec3)> = drawn
            .iter()
            .filter(|(k, _)| m.geoms[*k].body == g.body)
            .map(|(_, b)| *b)
            .collect();
        let Some(b) = bounds(m, g) else { continue };
        let Some(within) = art
            .iter()
            .copied()
            .reduce(|a, b| (a.0.min(b.0), a.1.max(b.1)))
        else {
            continue;
        };
        boxes += 1;
        let out_by = beyond(b, within);
        if out_by > 0.1 {
            out.push(find(
                "render.boxes",
                g.label(m, i),
                format!("{out_by:.2} m outside the art of `{}`", m.bodies[g.body].name),
                "within its body's drawn art, 0.1 m",
                Level::Fail,
                "a collision box beyond the part it stands for: it carries the machine or the tool where nothing is drawn (a box laid from the wrong node, or the art put on another body: the class rule's hull or moldboard box)",
            ));
        }
    }
    // An FS helper made a collision shape: a game's trigger, shadow box,
    // strap or fill point, no part of the machine.
    for (i, g) in m.geoms.iter().enumerate() {
        let Some(mesh) = g
            .mesh
            .as_deref()
            .filter(|_| g.collides() && machine.contains(&g.body))
        else {
            continue;
        };
        let lower = mesh.to_lowercase();
        if let Some(helper) = FS_HELPERS.iter().find(|h| lower.contains(*h)) {
            out.push(find(
                "render.boxes",
                g.label(m, i),
                format!("an FS `{helper}` collides"),
                "only the machine's own parts collide",
                Level::Fail,
                "a game's helper shape taken for a collision part: i3d-to-mjcf's art::gather takes every non-renderable shape for collision, physics or none, trigger or not (the truck's fill volume is one too: it wants its own home)",
            ));
        }
    }
    if boxes > 0 && out.is_empty() {
        out.push(pass(
            "render.boxes",
            "collision shapes",
            format!("{boxes} within their bodies' art"),
            "within 0.1 m",
        ));
    }
    // Nothing drawn twice in one place: two drawn meshes whose points, to
    // 5 mm, are nine in ten the same.
    #[allow(clippy::cast_possible_truncation, reason = "a 5 mm grid cell")]
    let cells = |g: usize| -> std::collections::HashSet<[i64; 3]> {
        m.points(&m.geoms[g])
            .iter()
            .map(|p| {
                let q = (*p / 0.005).round();
                [q.x as i64, q.y as i64, q.z as i64]
            })
            .collect()
    };
    let mut twice = 0;
    for (k, (a, ba)) in drawn.iter().enumerate() {
        for (b, bb) in &drawn[k + 1..] {
            let close = (ba.0 - bb.0).abs().max_element() < 0.01
                && (ba.1 - bb.1).abs().max_element() < 0.01;
            if !close {
                continue;
            }
            let (ca, cb) = (cells(*a), cells(*b));
            let shared = ca.intersection(&cb).count();
            if ca.len() > 8 && shared * 10 >= 9 * ca.len().max(cb.len()) {
                twice += 1;
                // Two bodies no joint parts: one shape over another, seen once.
                let (ba, bb) = (m.geoms[*a].body, m.geoms[*b].body);
                let level = if rigid(m, ba, bb) {
                    Level::Warn
                } else {
                    Level::Fail
                };
                out.push(find(
                    "render.twice",
                    format!("{} / {}", m.geoms[*a].label(m, *a), m.geoms[*b].label(m, *b)),
                    format!("one part drawn on `{}` and `{}` in one place", m.bodies[m.geoms[*a].body].name, m.bodies[m.geoms[*b].body].name),
                    "each part drawn once",
                    level,
                    "the same art claimed by two bodies: one is not where the other moves it (a lift-only blade drawn with the chassis and the blade); the class rule's claim of the mod's nodes, or the spec's `hidden`",
                ));
            }
        }
    }
    // No drawn part apart from every other.
    let shapes: Vec<(usize, (DVec3, DVec3))> = m
        .geoms
        .iter()
        .enumerate()
        .filter(|(_, g)| machine.contains(&g.body) && g.shape != Shape::Plane)
        .filter_map(|(i, g)| Some((i, bounds(m, g)?)))
        .collect();
    let mut floating = 0;
    for (a, ba) in &drawn {
        let nearest = shapes
            .iter()
            .filter(|(b, _)| b != a)
            .map(|(_, bb)| gap(*ba, *bb))
            .fold(f64::INFINITY, f64::min);
        if nearest > 0.05 && nearest.is_finite() {
            floating += 1;
            out.push(find(
                "render.floating",
                m.geoms[*a].label(m, *a),
                format!("{nearest:.2} m from every other part, on `{}`", m.bodies[m.geoms[*a].body].name),
                "touching another part, within 0.05 m",
                Level::Fail,
                "a drawn part attached to nothing: the mod node's placement read wrong, or a part of another configuration shown (the spec's `hidden`, `configs`)",
            ));
        }
    }
    out.push(pass(
        "render.twice",
        "drawn parts",
        format!("{} drawn, {twice} twice, {floating} apart", drawn.len()),
        "each once, each touching another",
    ));
    out
}
