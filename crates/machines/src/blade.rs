//! A skid-steer grader blade, as a chain tool: a frame on the quick-attach
//! running forward to a two-wheel axle that rocks on a fore-aft pin, under it
//! a blade frame carrying a turntable and on it the blade.
//!
//! The one mod of this class is FS17's, whose vehicle XML the reader does not
//! follow past its i3d, so its few node names are here.

use std::collections::BTreeMap;

use anyhow::{Context, Result};
use i3d_to_mjcf::Loaded;
use i3d_to_mjcf::assembly::graft_parts;
use i3d_to_mjcf::i3d::NodeId;
use i3d_to_mjcf::math::Frame;
use i3d_to_mjcf::vehicle::Graft;
use glam::{DMat3, DQuat, DVec3};
use serde::Deserialize;

use crate::el::El;
use crate::excavator::{limited, masts, site, sweep};
use crate::forge::{Forge, Inertial, Placed, along, mass_box, v3};
use crate::tool::{Port, ToolRow};

const ATTACHER: &str = "attacherJoint";
const LIFT: &str = "bladeFrameRotX";
const BLADE_FRAME: &str = "bladeFrame_col";
const TURNTABLE: &str = "turnTable_vis";
const BLADE: &str = "blade_vis";
const AXLE_PIN: &str = "axlePivot";
const AXLE: &str = "axle_col";
/// Barrel, eye, rod, the body the barrel rides, the body the eye rides.
const RAMS: [(&str, &str, &str, &str, &str); 4] = [
    ("cylinderTiltLeft", "ramTiltLeft", "ramTiltLeft_vis", "frame", "blade_frame"),
    ("cylinderTiltRight", "ramTiltRight", "ramTiltRight_vis", "frame", "blade_frame"),
    ("cylinderAngleLeft", "ramAngleLeft", "ramAngleLeft_vis", "turntable", "blade_frame"),
    ("cylinderAngleRight", "ramAngleRight", "ramAngleRight_vis", "turntable", "blade_frame"),
];
/// The base game's truck tyre and steel rim, shrunk to this tyre.
const TYRE: &str = "$data/shared/wheels/tires/continental/contiCrossTracHD3/315_80R22_5.i3d";
const RIM: &str = "$data/shared/wheels/rims/rim001.i3d";
const HUB: &str = "$data/shared/wheels/hubs/hubTrucks.i3d";
const TYRE_DONOR_RADIUS: f64 = 0.54;
const INCH: f64 = 0.0254;

/// One function's oil column.
#[derive(Clone, Copy, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Function {
    /// Radians, or metres for the shift, each way.
    pub span: f64,
    pub rate: f64,
    pub kp: f64,
    pub damping: f64,
    pub force: f64,
}

/// What the mod does not state.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Spec {
    /// `frame`, `blade_frame`, `turntable`, `blade`, `axle`, `dolly`, `wheel`.
    pub mass: BTreeMap<String, f64>,
    /// `blade_lift`, `blade_tilt`, `blade_angle`, `blade_shift`.
    pub function: BTreeMap<String, Function>,
    pub tyre_radius: f64,
    pub tyre_half_width: f64,
    pub axle_roll: f64,
}

/// Link the donor tyre, rim, disc and hub onto both wheels.
///
/// # Errors
/// The spec is missing.
pub fn fit_wheels(machine: &crate::Machine, loaded: &mut Loaded, data: &[std::path::PathBuf]) -> Result<()> {
    let spec = machine.blade.as_ref().context("a blade has a [blade] table")?;
    let k = spec.tyre_radius / TYRE_DONOR_RADIUS;
    let inches = |w: f64, d: f64| DVec3::new(w * INCH * k, d * INCH * k, d * INCH * k);
    let mut grafts = Vec::new();
    for (link, left) in [("wheelLeft", true), ("wheelRight", false)] {
        let part = |file: &str, path: &str, x: f64, scale: DVec3| Graft {
            file: file.to_owned(),
            path: path.to_owned(),
            link: link.to_owned(),
            translation: DVec3::X * if left { x } else { -x },
            rotation: None,
            scale: Some(scale),
            hide: Vec::new(),
            reveal: true,
        };
        grafts.push(part(TYRE, "0|0", 0.0, DVec3::splat(k)));
        grafts.push(part(RIM, "0|0", 0.0, inches(9.8, 22.3)));
        grafts.push(part(RIM, if left { "2|0" } else { "2|1" }, 0.0, inches(9.8, 22.3)));
        grafts.push(part(HUB, if left { "0|0" } else { "0|1" }, 0.07 * k, inches(10.0, 22.3)));
    }
    let mut vehicle = loaded.vehicle.clone();
    vehicle.grafts = grafts;
    graft_parts(&vehicle, &mut loaded.scene, &mut loaded.shapes, data);
    Ok(())
}

fn mass(spec: &Spec, part: &str) -> Result<f64> {
    spec.mass.get(part).copied().with_context(|| format!("the mass of `{part}`"))
}

fn square(pos: DVec3) -> Frame {
    Frame { rot: DQuat::IDENTITY, pos }
}

/// A body at `at` drawing `start`'s subtree.
fn drawn(f: &mut Forge, name: &str, parent: usize, at: DVec3, start: NodeId) -> (usize, Vec<Placed>) {
    let world = square(at);
    let body = f.add_body(name, Some(parent), world);
    let pieces = sweep(f, start, world);
    f.dress(body, &pieces, "exc_brand");
    (body, pieces)
}

fn weigh(f: &mut Forge, body: usize, kg: f64, pieces: &[Placed]) {
    let (lo, hi) = mass_box(pieces);
    f.bodies[body].inertial = Some(Inertial::solid_box(kg, lo, hi));
}

fn function(f: &mut Forge, spec: &Spec, body: usize, name: &str, kind: &str, axis: DVec3) -> Result<()> {
    let c = spec.function.get(name).with_context(|| format!("function `{name}`"))?;
    let joint = El::new("joint").with("name", name).with("type", kind).with("axis", v3(axis));
    f.bodies[body].items.push(limited(joint, -c.span, c.span).with("damping", c.damping.to_string()).with("armature", "1"));
    Ok(())
}

/// Build the blade.
///
/// # Errors
/// A node is missing, or a file cannot be written.
pub fn build(f: &mut Forge) -> Result<()> {
    let m = f.machine;
    let spec = m.blade.as_ref().context("a blade has a [blade] table")?;
    let id = |f: &Forge, name: &str| f.named(name);
    let attach = f.pos(id(f, ATTACHER)?);
    let (lift, blade_frame, turntable, blade_node) =
        (id(f, LIFT)?, id(f, BLADE_FRAME)?, id(f, TURNTABLE)?, id(f, BLADE)?);
    let (axle_pin, axle_node) = (id(f, AXLE_PIN)?, id(f, AXLE)?);
    let sides = [("left", id(f, "dolleyLeft")?, id(f, "wheelLeft")?), ("right", id(f, "dolleyRight")?, id(f, "wheelRight")?)];
    for node in [lift, turntable, blade_node] {
        f.claimed.insert(node);
    }
    for (_, dolly, wheel) in sides {
        f.claimed.insert(dolly);
        f.claimed.insert(wheel);
    }
    let mut rams = Vec::new();
    for (barrel, eye, rod, base, target) in RAMS {
        let (b, e, r) = (id(f, barrel)?, id(f, eye)?, id(f, rod)?);
        f.claimed.insert(b);
        f.claimed.insert(r);
        rams.push((b, e, r, base, target));
    }

    // The root is the canonical attacher frame; `frame` under it turns into
    // the mod's own axes, +X ahead, +Y left, +Z up, origin at the attacher.
    let turn = DQuat::from_mat3(&DMat3::from_cols(DVec3::Z, DVec3::NEG_X, DVec3::NEG_Y));
    let root = f.add_body("root", None, Frame { rot: turn.inverse(), pos: attach });
    f.bodies[root].inertial = Some(Inertial { pos: DVec3::ZERO, mass: 1e-3, diagonal: DVec3::splat(1e-5) });
    f.bodies[root].items.push(site("input_skid_steer", DVec3::ZERO, 5, 0.04).with("rgba", "1 0.5 0 0.5"));
    let top = *f.loaded.scene.roots.first().context("a scene root")?;
    let (frame, pieces) = drawn(f, "frame", root, attach, top);
    weigh(f, frame, mass(spec, "frame")?, &pieces);

    let (carrier, pieces) = {
        let world = square(f.pos(lift));
        let body = f.add_body("blade_frame", Some(frame), world);
        let pieces = sweep(f, blade_frame, world);
        f.dress(body, &pieces, "exc_brand");
        (body, pieces)
    };
    function(f, spec, carrier, "blade_lift", "hinge", DVec3::Y)?;
    function(f, spec, carrier, "blade_tilt", "hinge", DVec3::X)?;
    weigh(f, carrier, mass(spec, "blade_frame")?, &pieces);

    let (table, pieces) = drawn(f, "turntable", carrier, f.pos(turntable), turntable);
    function(f, spec, table, "blade_angle", "hinge", DVec3::Z)?;
    weigh(f, table, mass(spec, "turntable")?, &pieces);

    let (blade, pieces) = drawn(f, "blade", table, f.pos(blade_node), blade_node);
    function(f, spec, blade, "blade_shift", "slide", DVec3::Y)?;
    weigh(f, blade, mass(spec, "blade")?, &pieces);
    edge_sites(f, blade, blade_node);
    crate::plates::place(f, blade);

    // The second FS component: an axle, a castering dolly a side, a wheel.
    let (axle, pieces) = drawn(f, "axle", frame, f.pos(axle_pin), axle_node);
    let roll = limited(
        El::new("joint").with("name", "axle_roll").with("type", "hinge").with("axis", "1 0 0"),
        -spec.axle_roll,
        spec.axle_roll,
    )
    .with("damping", "200")
    .with("armature", "1");
    f.bodies[axle].items.push(roll);
    weigh(f, axle, mass(spec, "axle")?, &pieces);
    for (side, dolly_node, wheel_node) in sides {
        let name = format!("dolly_{side}");
        let (dolly, pieces) = drawn(f, &name, axle, f.pos(dolly_node), dolly_node);
        f.bodies[dolly].items.push(free_hinge(&format!("{name}_caster"), DVec3::Z, 40.0, 0.5, 25.0));
        weigh(f, dolly, mass(spec, "dolly")?, &pieces);
        let name = format!("wheel_{side}");
        let (wheel, _) = drawn(f, &name, dolly, f.pos(wheel_node), wheel_node);
        f.bodies[wheel].items.push(free_hinge(&format!("{name}_spin"), DVec3::Y, 3.0, 0.3, 3.0));
        let (r, w, k) = (spec.tyre_radius, spec.tyre_half_width, mass(spec, "wheel")?);
        let across = k * (3.0 * r * r + 4.0 * w * w) / 12.0;
        f.bodies[wheel].inertial =
            Some(Inertial { pos: DVec3::ZERO, mass: k, diagonal: DVec3::new(across, k * r * r / 2.0, across) });
        // Not `_tread`: the soil reads that as a stretch of one belt.
        f.bodies[wheel].items.push(
            El::new("geom")
                .with("name", format!("{name}_tyre_contact"))
                .with("type", "ellipsoid")
                .with("size", format!("{r} {r} {w}"))
                .with("zaxis", "0 1 0")
                .with("density", "0")
                .with("rgba", "0.95 0.45 0.10 0.45")
                .with("group", "4")
                .with("condim", "3")
                .with("friction", "2 0.005 0.0001")
                .with("contype", "2")
                .with("conaffinity", "3"),
        );
    }
    for (index, &(barrel, eye, rod, base, target)) in rams.iter().enumerate() {
        ram(f, index, barrel, eye, rod, base, target)?;
    }
    for name in ["blade_lift", "blade_tilt", "blade_angle", "blade_shift"] {
        let c = spec.function.get(name).with_context(|| format!("function `{name}`"))?;
        f.actuator.push(
            El::new("intvelocity")
                .with("name", format!("function.{name}"))
                .with("joint", name)
                .with("ctrlrange", format!("{} {}", -c.rate, c.rate))
                .with("actrange", format!("{} {}", -c.span, c.span))
                .with("kp", c.kp.to_string())
                .with("kv", "0")
                .with("forcerange", format!("{} {}", -c.force, c.force)),
        );
    }
    masts(f);
    Ok(())
}

fn free_hinge(name: &str, axis: DVec3, damping: f64, armature: f64, friction: f64) -> El {
    El::new("joint")
        .with("name", name)
        .with("type", "hinge")
        .with("axis", v3(axis))
        .with("damping", damping.to_string())
        .with("armature", armature.to_string())
        .with("frictionloss", friction.to_string())
}

/// The soil's blade contract: `edge_c` at the cutting edge with its +Z up
/// the moldboard, `edge_l` and `edge_r` in from its ends, `edge_back` up the
/// face, measured off the blade's mesh.
fn edge_sites(f: &mut Forge, blade: usize, node: NodeId) {
    let world = f.bodies[blade].world;
    let pts: Vec<DVec3> = f.points(node, &[]).iter().map(|p| world.local_point(*p)).collect();
    let z0 = pts.iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    let half = pts.iter().map(|p| p.y.abs()).fold(0.0, f64::max);
    let front = |dz: f64| {
        pts.iter().filter(|p| (p.z - z0 - dz).abs() < 0.015).map(|p| p.x).fold(f64::NEG_INFINITY, f64::max)
    };
    let (x, up) = (front(0.0), front(0.2));
    mark_edge(f, blade, DVec3::new(x, half, z0), (x - up).atan2(0.2));
}

/// The soil's blade contract on body `blade`, x its working way: its edge at
/// `corner`'s x and z, `corner`'s y its half width; `lean` how far its face
/// leans back over the edge, rad. `edge_c` has its +Z up the face.
pub(crate) fn mark_edge(f: &mut Forge, blade: usize, corner: DVec3, lean: f64) {
    let DVec3 { x, y: half, z: z0 } = corner;
    let mark = |name: &str, p: DVec3| site(name, p, 2, 0.05).with("rgba", "0 0.8 0 0.4");
    let back = DVec3::new(x - 0.3 * lean.sin(), 0.0, z0 + 0.3 * lean.cos());
    let items = &mut f.bodies[blade].items;
    items.push(mark("edge_c", DVec3::new(x, 0.0, z0)).with("euler", format!("0 {:.6} 0", -lean)));
    items.push(mark("edge_l", DVec3::new(x, half - 0.05, z0)));
    items.push(mark("edge_r", DVec3::new(x, -(half - 0.05), z0)));
    items.push(mark("edge_back", back));
}

/// A weightless barrel on a ball, a free rod, its tip `<connect>`ed to the eye.
fn ram(f: &mut Forge, index: usize, barrel: NodeId, eye: NodeId, rod: NodeId, base: &str, target: &str) -> Result<()> {
    let base = f.body(base).context("a ram's base")?;
    let target = f.body(target).context("a ram's target")?;
    let (origin, at) = (f.pos(barrel), f.pos(eye));
    let length = (at - origin).length();
    let base_world = f.bodies[base].world;
    let aim = base_world.local_dir(at - origin);
    let world = Frame { rot: (base_world.rot * along(aim, DVec3::Y)).normalize(), pos: origin };
    let tiny = |x: f64| Inertial { pos: DVec3::X * x, mass: 1e-6, diagonal: DVec3::splat(1e-8) };
    let name = format!("ram{index}");
    let cylinder = f.add_body(&name, Some(base), world);
    f.bodies[cylinder].inertial = Some(tiny(length * 0.3));
    f.bodies[cylinder].items.push(
        El::new("joint").with("name", format!("{name}_pivot")).with("type", "ball").with("damping", "20").with("armature", "0.2"),
    );
    let pieces = sweep(f, barrel, world);
    f.dress_as(cylinder, &pieces, "exc_ram_barrel");
    let moving = f.add_body(&format!("{name}_rod"), Some(cylinder), world);
    f.bodies[moving].inertial = Some(tiny(length * 0.7));
    f.bodies[moving].items.push(
        El::new("joint")
            .with("name", format!("{name}_slide"))
            .with("type", "slide")
            .with("axis", "1 0 0")
            .with("damping", "50")
            .with("armature", "2"),
    );
    let pieces = sweep(f, rod, world);
    f.dress_as(moving, &pieces, "exc_ram_rod");
    f.bodies[moving].items.push(site(&format!("{name}_tip"), DVec3::X * length, 3, 0.015));
    let local = f.bodies[target].world.local_point(at);
    f.bodies[target].items.push(site(&format!("{name}_target"), local, 3, 0.015));
    f.equality.push(
        El::new("connect")
            .with("name", format!("{name}_connect"))
            .with("site1", format!("{name}_tip"))
            .with("site2", format!("{name}_target"))
            .with("solref", "0.004 1")
            .with("solimp", "0.9 0.95 0.01"),
    );
    Ok(())
}

/// Its row in the tool catalog.
#[must_use]
pub fn row(id: &str, pack: &str, label: &str, file: &str) -> ToolRow {
    ToolRow {
        id: id.to_owned(),
        pack: pack.to_owned(),
        label: label.to_owned(),
        file: file.to_owned(),
        root: format!("{id}_root"),
        inputs: vec![Port {
            joint_type: "skidSteer".to_owned(),
            sub_types: Vec::new(),
            site: format!("{id}_input_skid_steer"),
            tips: true,
        }],
        outputs: Vec::new(),
        joints: ["blade_angle", "blade_lift", "blade_shift", "blade_tilt"].map(str::to_owned).to_vec(),
        bucket: None,
        blade: true,
        own: false,
    }
}
