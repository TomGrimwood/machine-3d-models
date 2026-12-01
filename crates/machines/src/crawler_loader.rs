//! The crawler loader class (the Liebherr LR636): a loader arm on a chassis
//! that runs on two tracks, its arm the mod's own or an item its store file
//! bundles ([`crate::store`]), its bucket a tool from the catalog hung on the
//! arm's coupler. The importer reads the arm, its linkage and rams off the mod
//! ([`adopt`]), as it does a wheel loader's; these rules name what earth-sim
//! binds (`boom`, `coupler_tilt`, `function.lift`, `function.tilt`), drive the
//! rams with oil, and lay the tracks as a dozer's are: every crawler wheel a
//! tread at its axle's height, the belt's shoes round them, a velocity servo
//! on each sprocket. A ripper on its own component at the back
//! (`ripper_lift`) is worked at its hinge, its shanks `ripper.shank_<n>`.

use std::collections::BTreeMap;

use anyhow::{Context, Result, bail, ensure};
use glam::{DQuat, DVec3};
use i3d_to_mjcf::math::{Frame, z_up};
use i3d_to_mjcf::vehicle::Motion;
use i3d_to_mjcf::rig::{JointKind, JointRole, Rig};
use serde::Deserialize;

use crate::adopt::{self, Feel};
use crate::belt;
use crate::el::El;
use crate::excavator::{cab_levers, exhaust, joint_eq, levers, masts, site, sweep, track_wheel, type_slug};
use crate::forge::{Forge, Inertial, quat, v3};
use crate::loader::{Bucket, FIT, Solved, oil, reference_bucket};
use crate::ram::{self, Cylinder, Servo};
use crate::skins;
use crate::wheel_loader::RamFigures;

const FEEL: Feel = Feel { damping: 2000.0, armature: 20.0, min_mass: 20.0 };
/// The tracks' rolling drag, a share of the weight on a side at the sprocket.
const TRACK_DRAG: f64 = 0.06;
/// Its viscous drag a sixth of the rolling drag at top speed.
const TRACK_DAMPING_SHARE: f64 = 1.0 / 6.0;
const TRACK_ARMATURE: f64 = 300.0;
/// Sprocket torque pulls this x the weight on a side, so a track slips first.
const TRACTION: f64 = 1.0;
/// The slope a centred lever holds the machine on, degrees, and how fast it
/// may creep down it, m/s (the dozers' hold).
const HOLD: (f64, f64) = (15.0, 0.01);
const ROLLER_MASS: f64 = 120.0;
/// A ripper frame's pins, and how far it gives against its oil at the limit.
const RIPPER_PIN: (f64, f64, f64) = (20_000.0, 50.0, 2000.0);
const RIPPER_GIVE: f64 = 0.01;

/// What a crawler loader's mod does not state: published figures.
#[derive(Clone, Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Spec {
    /// Pa.
    pub relief: f64,
    /// m³/s at full flow: from `[published]`.
    #[serde(skip)]
    pub pump: f64,
    /// kg and km/h: from `[published]`.
    #[serde(skip)]
    pub total_mass: f64,
    #[serde(skip)]
    pub top_speed: f64,
    /// N, both tracks at the ground: from `[published]` `rimpull`.
    #[serde(skip)]
    pub rimpull: Option<f64>,
    /// `lift`, `tilt`.
    pub rams: BTreeMap<String, RamFigures>,
    /// rad the mod's stops on the tilt linkage are widened by either way.
    #[serde(default)]
    pub linkage_slack: f64,
    /// m the tilt ram strokes past the mod's drawn stroke, retracting and
    /// extending (less where negative): FS turns its tool by script and
    /// draws the ram to follow, so its drawn ends need not be the bucket's.
    #[serde(default)]
    pub tilt_reach: [f64; 2],
    /// rad, the coupler's stop dumping. None: where the bucket is dumped as
    /// far as `[published] dump_angle_top` at full lift, else the tilt ram's
    /// stroke stops it.
    #[serde(default)]
    pub dump_stop: Option<f64>,
    /// s the arm takes to come down from full lift on its own weight.
    #[serde(default)]
    pub lower_time: Option<f64>,
    /// m the bucket's edge reaches under the ground line at the arm's bottom
    /// stop, the bucket as it hangs ([`lay`]).
    #[serde(default)]
    pub dig_depth: f64,
    /// rad the boom drops from the pose it is built in to its bottom stop:
    /// from [`lay`].
    #[serde(skip)]
    pub drop: f64,
    /// The shoes' pitch and thickness, m; their width the mod's crawler
    /// wheels' unless stated.
    pub shoe_pitch: f64,
    pub shoe_thickness: f64,
    #[serde(default)]
    pub shoe_width: Option<f64>,
    pub bucket: Bucket,
    /// kg of the arm's parts by body (`boom`, `coupler`): an item's art the
    /// importer leaves at its least weight.
    #[serde(default)]
    pub part_mass: BTreeMap<String, f64>,
}

/// A driven ram as the mod draws it.
struct Ram {
    name: &'static str,
    barrel: String,
    rod: Option<String>,
    eye: String,
    eye_body: String,
    stroke: (f64, f64),
}

struct Found {
    coupler: usize,
    rams: Vec<Ram>,
    /// Each side's crawler wheels, front to back.
    sides: [Vec<i3d_to_mjcf::i3d::NodeId>; 2],
    ripper: Option<String>,
}

/// Build a crawler loader.
///
/// # Errors
/// The mod lacks a part a crawler loader has, or a file cannot be written.
pub fn build(f: &mut Forge) -> Result<()> {
    let spec = f.machine.crawler_loader.clone().context("a crawler loader has a [crawler_loader] table")?;
    let mut rig = adopt::read(f)?;
    let found = shape(f, &mut rig, &spec)?;
    // The bucket's attacher: of those at the coupler's pin, the one its
    // bucket's input takes. The LR636's arm offers five there; the nearest,
    // a skid steer's, hung a skid steer's 1.1 m3 bucket on it by default.
    let pin = rig.bodies[found.coupler].frame.pos;
    let takes = bucket_points(f.mods, &f.data, &spec.bucket)?.0;
    let mut near: Vec<(f64, &i3d_to_mjcf::vehicle::Attacher)> =
        f.loaded.vehicle.attachers.iter().filter_map(|a| Some((f.pos(f.node(&a.node).ok()?).distance(pin), a))).collect();
    near.sort_by(|a, b| a.0.total_cmp(&b.0));
    let nearest = near.first().map(|n| n.0).context("a crawler loader has an attacher for its bucket")?;
    let attach = near
        .iter()
        .filter(|(d, _)| *d < nearest + AT_PIN)
        .find(|(_, a)| takes.as_deref() == Some(a.joint_type.as_str()))
        .or(near.first())
        .map(|(_, a)| (*a).clone())
        .context("a crawler loader has an attacher for its bucket")?;
    let (edge, _) = reference_bucket(f, &spec.bucket, &attach.node)?;

    adopt::claim(f, &rig);
    for ram in &found.rams {
        for (node, part) in [(Some(&ram.barrel), "barrel"), (ram.rod.as_ref(), "rod")] {
            let Some(node) = node else { continue };
            let id = f.node(node)?;
            f.claimed.insert(id);
            f.owners.insert(id, format!("ram.{}.{part}", ram.name));
        }
    }
    for &w in found.sides.iter().flatten() {
        f.claimed.insert(w);
    }
    // FS's physics stand-ins for the drawn arm (a tool's node whose drawn
    // part is its `delayedNode`): their collision shapes stood at the arm's
    // drawn pose on the chassis, and its box with them.
    for t in f.loaded.vehicle.tools.clone() {
        if t.delayed.is_some()
            && let Ok(id) = f.node(&t.node)
        {
            f.claimed.insert(id);
        }
    }
    for (node, _) in levers(f) {
        f.claimed.insert(node);
    }
    let hoses = skins::discover(f);
    let index = adopt::adopt(f, &rig, FEEL)?;

    let chassis = index[0];
    f.bodies[chassis].items.insert(0, El::new("freejoint").with("name", "chassis_free"));
    if let Some(camera) = f.loaded.vehicle.inside_camera.clone() {
        let eye = f.bodies[chassis].world.local_point(f.pos(f.node(&camera)?));
        f.bodies[chassis].items.push(
            El::new("camera").with("name", "cab").with("pos", v3(eye)).with("xyaxes", "0 -1 0  0.208 0 0.978").with("fovy", "70"),
        );
    }
    cab_levers(f, chassis);
    // Its hull's weight under its hood line, as a dozer's: weighed up to its
    // cab's roof, the LR636 stood its centre of mass 1.8 m up and tipped over
    // a 26 degree bank.
    let art = f.bodies[chassis].art.values().flat_map(|m| m.positions.iter().map(|p| f64::from(p[2])));
    let (lo, hi) = art.fold((f64::INFINITY, f64::NEG_INFINITY), |(a, z), p| (a.min(p), z.max(p)));
    let top = crate::dozer::under_hood(f.machine, lo, hi);
    if let Some(i) = f.bodies[chassis].inertial.as_mut().filter(|_| lo < hi) {
        i.pos.z = i.pos.z.min((lo + top) / 2.0);
        crate::dozer::hull_requirement(f, "crawler_loader::build", (lo + top) / 2.0);
    }
    for (part, &mass) in &spec.part_mass {
        let b = f.body(part).with_context(|| format!("[crawler_loader.part_mass] names no body `{part}`"))?;
        let (lo, hi) = f.bodies[b]
            .art
            .values()
            .flat_map(|m| m.positions.iter().map(|p| DVec3::from(p.map(f64::from))))
            .fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, z), p| (a.min(p), z.max(p)));
        if lo.x <= hi.x {
            f.bodies[b].inertial = Some(Inertial::solid_box(mass, lo, hi));
        }
    }
    mount(f, index[found.coupler], &attach, edge)?;
    let oil = oil(spec.relief);
    for r in &found.rams {
        place_ram(f, &spec, &oil, r, chassis)?;
    }
    tracks(f, &spec, chassis, &found.sides)?;
    if let Some(ripper) = &found.ripper {
        ripper_drive(f, ripper)?;
    }
    skins::emit(f, &hoses);
    exhaust(f);
    masts(f);
    weigh(f, &spec)
}

/// Weigh the chassis so the machine with its bucket is the published
/// operating weight: the mod's component masses are a game's.
fn weigh(f: &mut Forge, spec: &Spec) -> Result<()> {
    let bucket = f.machine.tool_mass().unwrap_or(0.0);
    let total: f64 = f.bodies.iter().filter_map(|b| b.inertial.as_ref().map(|i| i.mass)).sum();
    let chassis = f.body("chassis_tilt").context("the chassis")?;
    let own = f.bodies[chassis].inertial.as_ref().map_or(0.0, |i| i.mass);
    let want = spec.total_mass - bucket - (total - own);
    ensure!(want > 0.2 * own.max(1.0), "{}: its parts outweigh the published {:.0} kg less its bucket", f.machine.name, spec.total_mass);
    let k = want / own.max(1.0);
    if let Some(i) = &mut f.bodies[chassis].inertial {
        i.mass *= k;
        i.diagonal *= k;
    }
    f.note("crawler_loader", "chassis_tilt", format!("weighed ×{k:.3}: {own:.0} → {want:.0} kg"), format!("[published] mass {:.0} kg less its {bucket:.0} kg bucket (tools.toml)", spec.total_mass));
    Ok(())
}

fn joints_of(rig: &Rig, role: &dyn Fn(&JointRole) -> bool) -> Vec<(usize, usize)> {
    rig.bodies
        .iter()
        .enumerate()
        .flat_map(|(b, body)| body.joints.iter().enumerate().map(move |(j, joint)| (b, j, joint)))
        .filter(|(_, _, j)| role(&j.role))
        .map(|(b, j, _)| (b, j))
        .collect()
}

/// Name what earth-sim binds, take out FS's levelling stand-ins, the rams the
/// oil will drive and the crawler wheels the tracks replace, and turn each
/// joint the way earth-sim reads it.
fn shape(f: &Forge, rig: &mut Rig, spec: &Spec) -> Result<Found> {
    let root = rig.bodies[0].name.clone();
    rig.rename_body(&root, "chassis_tilt");

    // The boom: the operator's joint on the chassis that carries another
    // (FS hangs the bucket's attacher on its physics stand-ins, which the
    // importer leaves to the drawn arm they lead).
    let tools = joints_of(rig, &|r| matches!(r, JointRole::Tool { .. }));
    let &(boom, j) = tools
        .iter()
        .find(|&&(b, _)| rig.bodies[b].parent == Some(0) && tools.iter().any(|&(c, _)| c != b && rig.is_under(c, b)))
        .with_context(|| {
            let say = |b: usize| format!("{}<{}", rig.bodies[b].name, rig.bodies[b].parent.map_or("-".to_owned(), |p| rig.bodies[p].name.clone()));
            format!(
                "{}: a boom on the chassis carrying another of the operator's joints (they are on {})",
                f.machine.name,
                tools.iter().map(|&(b, _)| say(b)).collect::<Vec<_>>().join(", ")
            )
        })?;
    let name = rig.bodies[boom].name.clone();
    rig.rename_body(&name, "boom");
    let old = rig.bodies[boom].joints[j].name.clone();
    adopt::rename_joint(rig, &old, "boom")?;

    // FS holds the tool level against the boom with parts that turn back as
    // much as it turns; the linkage does that here.
    let levelling: Vec<usize> = (0..rig.bodies.len())
        .filter(|&b| b != boom && rig.is_under(b, boom))
        .filter(|&b| {
            rig.bodies[b].joints.iter().any(|j| {
                rig.couplings.iter().any(|c| {
                    c.follower == j.name && c.leader == "boom" && (c.poly[0].abs() - 1.0).abs() < 0.02 && c.poly[1..].iter().all(|k| k.abs() < 0.02)
                })
            })
        })
        .collect();
    for &gone in &levelling {
        let parent = rig.bodies[gone].parent.context("a levelling part's parent")?;
        for b in 0..rig.bodies.len() {
            if rig.bodies[b].parent == Some(gone) {
                adopt::rehang(rig, b, parent);
            }
        }
    }

    // The coupler: the operator's joint further out on the boom.
    let &(coupler, j) = tools
        .iter()
        .find(|&&(b, _)| b != boom && rig.is_under(b, boom) && !levelling.contains(&b))
        .context("a coupler on the boom")?;
    let name = rig.bodies[coupler].name.clone();
    rig.rename_body(&name, "coupler");
    let old = rig.bodies[coupler].joints[j].name.clone();
    adopt::rename_joint(rig, &old, "coupler_tilt")?;
    rig.bodies[coupler].joints[j].range = None;
    for b in 0..rig.bodies.len() {
        if b != boom && b != coupler && rig.is_under(b, boom) && !levelling.contains(&b) {
            for joint in &mut rig.bodies[b].joints {
                if let (JointKind::Hinge, Some([lo, hi])) = (joint.kind, joint.range) {
                    joint.range = Some([lo - spec.linkage_slack, hi + spec.linkage_slack]);
                }
            }
        }
    }

    // + raises the boom; + dumps the tool, its edge going down.
    let at = |rig: &Rig, b: usize| rig.bodies[b].frame.pos;
    let (bj, cj) = (rig.bodies[boom].joints[0].clone(), rig.bodies[coupler].joints[j].clone());
    if bj.axis.cross(at(rig, coupler) - bj.pos).z < 0.0 {
        adopt::flip(rig, "boom")?;
    }
    if cj.axis.cross(DVec3::X).z > 0.0 {
        adopt::flip(rig, "coupler_tilt")?;
    }
    // Built with its bucket on the ground ([`lay`]), maybe past the mod's
    // bottom stop: the boom stops `drop` under that.
    let boom_joint = rig.bodies[boom].joints.iter_mut().find(|x| x.name == "boom").context("the boom's joint")?;
    if let Some([lo, hi]) = boom_joint.range {
        boom_joint.range = Some([(-spec.drop).min(lo.min(0.0)), hi.max(0.0)]);
    }
    let (pin, lifts, top) = (boom_joint.pos, boom_joint.axis, boom_joint.range.map_or(0.0, |r| r[1]));
    // The coupler stops dumping where the maker's bucket is dumped at full
    // lift (`[published] dump_angle_top`): built with its floor level, the
    // floor pitches edge down by the coupler's turn about the world's Y less
    // the boom's. The tilt ram's stroke took the LR636's to 31 deg; a stop
    // where its stroke ends past it, as the L90's (`dump_stop`).
    let tilts = rig.bodies[coupler].joints[j].axis;
    let stop = spec.dump_stop.or_else(|| {
        let dump = f.machine.published.figures.get("dump_angle_top")?.to_radians();
        (tilts.y.abs() > 0.5).then(|| (dump - top * lifts.y) / tilts.y)
    });
    if let Some(stop) = stop {
        rig.bodies[coupler].joints[j].range = Some([-std::f64::consts::PI, stop]);
    }

    // The driven rams: those on the chassis. The one that lifts the boom is
    // the lift; the other works the linkage.
    let mut rams = Vec::new();
    let mut gone = levelling;
    for part in f.loaded.vehicle.parts.iter().filter(|p| !p.rods.is_empty()) {
        let (Some(barrel), Some(eye)) = (f.node(&part.node).ok(), part.reference_point.as_deref()) else { continue };
        let Some(b) = rig.body_of(barrel) else { continue };
        if rig.bodies[b].parent != Some(0) {
            continue;
        }
        let eye_body = adopt::body_of(rig, f, f.node(eye)?).context("a ram's eye body")?;
        if !rig.is_under(eye_body, boom) {
            continue;
        }
        let name = if eye_body == boom { "lift" } else { "tilt" };
        let rod = &part.rods[0].node;
        let rod_body = rig.body_of(f.node(rod)?).context("a ram's rod body")?;
        let [lo, hi] = rig.bodies[rod_body].joints.iter().find(|j| j.kind == JointKind::Slide).and_then(|j| j.range).context("a ram's stroke")?;
        let stroke = if name == "tilt" {
            (lo - spec.tilt_reach[0], hi + spec.tilt_reach[1])
        } else {
            // The lift strokes to the boom's bottom stop and its pose as
            // built, wherever the mod's drawn stroke ends.
            let (origin, at) = (f.pos(barrel), f.pos(f.node(eye)?));
            let down = DQuat::from_axis_angle(lifts, -spec.drop) * (at - pin) + pin;
            let change = (down - origin).length() - (at - origin).length();
            (lo.min(0.0).min(change), hi.max(0.0).max(change))
        };
        rams.push(Ram { name, barrel: part.node.clone(), rod: Some(rod.clone()), eye: eye.to_owned(), eye_body: rig.bodies[eye_body].name.clone(), stroke });
        gone.extend([b, rod_body]);
    }
    ensure!(
        rams.iter().filter(|r| r.name == "lift").count() == 1 && rams.iter().filter(|r| r.name == "tilt").count() == 1,
        "{}: a lift and a tilt ram on the chassis, found {:?}",
        f.machine.name,
        rams.iter().map(|r| r.name).collect::<Vec<_>>()
    );

    // The crawler wheels: the tracks lay their own, at their nodes.
    let mut sides: [Vec<(f64, i3d_to_mjcf::i3d::NodeId)>; 2] = [Vec::new(), Vec::new()];
    for w in &f.loaded.vehicle.wheels {
        let node = f.node(&w.repr)?;
        let p = f.pos(node);
        sides[usize::from(p.y < 0.0)].push((p.x, node));
        if let Some(b) = rig.body_of(node) {
            gone.push(b);
        }
    }
    for side in &mut sides {
        side.sort_by(|a, b| b.0.total_cmp(&a.0));
        ensure!(side.len() >= 2, "{}: a track runs on two wheels at least", f.machine.name);
    }

    // A ripper: a tool named for it turns a component of its own at the
    // back, and FS draws the frame and shanks on a part that follows it (the
    // LR636's `ripperJoint` and `ripper`). The tool's hinge is worked
    // (`ripper_lift`); of the hinged bodies on the chassis named for the
    // ripper, the one carrying the most of the mod's nodes carries the
    // shanks (`ripper_lift_link`).
    let lead: Vec<i3d_to_mjcf::i3d::NodeId> = f
        .loaded
        .vehicle
        .tools
        .iter()
        .filter(|t| t.node.to_lowercase().contains("ripper") && !t.component_joints.is_empty())
        .filter_map(|t| f.node(&t.node).ok())
        .collect();
    let scene = &f.loaded.scene;
    let below = |b: usize| rig.bodies[b].node.map_or(0, |n| (0..scene.nodes.len()).filter(|&i| scene.is_under(i3d_to_mjcf::i3d::NodeId(i as u32), n)).count());
    let hinge = |rig: &Rig, b: usize| rig.bodies[b].joints.iter().find(|j| j.kind == JointKind::Hinge).map(|j| j.name.clone());
    let hinged: Vec<usize> = (1..rig.bodies.len())
        .filter(|_| !lead.is_empty())
        .filter(|&b| rig.bodies[b].parent == Some(0) && rig.bodies[b].name.to_lowercase().contains("ripper") && hinge(rig, b).is_some())
        .collect();
    let frame = hinged.iter().copied().max_by_key(|&b| below(b)).filter(|&b| below(b) > 1);
    let driven = hinged.iter().copied().find(|&b| rig.bodies[b].node.is_some_and(|n| lead.contains(&n))).or(frame);
    let ripper = match (frame, driven.and_then(|d| hinge(rig, d))) {
        (Some(b), Some(joint)) => {
            adopt::rename_joint(rig, &joint, "ripper_lift")?;
            let name = rig.bodies[b].name.clone();
            rig.rename_body(&name, "ripper_lift_link");
            Some("ripper_lift_link".to_owned())
        }
        _ => None,
    };

    let keep = |rig: &Rig, b: usize| rig.bodies[b].name.clone();
    let coupler = keep(rig, coupler);
    gone.sort_unstable();
    gone.dedup();
    adopt::prune(rig, &gone);
    Ok(Found {
        coupler: rig.body(&coupler).context("the coupler after pruning")?,
        rams,
        sides: sides.map(|s| s.into_iter().map(|(_, n)| n).collect()),
        ripper,
    })
}

/// How far over the ground line a crawler loader is built with its bucket,
/// m, as a dozer is with its blade.
const LAY_CLEARANCE: f64 = 0.015;

/// Every crawler loader is built with its bucket on the ground, as a dozer is
/// with its blade: the scene posed ([`crate::pose`]) with the bucket, the
/// spec's hung on the attacher its input takes, turned until its floor (edge
/// to heel, its `tip`) is level and the boom let down until its lowest stands
/// [`LAY_CLEARANCE`] over the ground line, past the mod's bottom stop where
/// that holds it higher. The LR636's mod draws its bucket rolled back, the
/// edge 0.26 m up and 0.17 m at the stop: its cycle dug only with the bucket
/// dumped onto its edge. The boom's input is the operator's tool that moves
/// that attacher furthest, the tilt's the other that turns it most.
///
/// The scene's worlds as drawn, for [`Forge::set_drawn`], and how far the
/// boom drops past the pose built to put the edge `dig_depth` under the
/// ground, rad; `None` with no bucket to lay.
///
/// # Errors
/// The spec's bucket cannot be read.
pub fn lay(machine: &crate::Machine, loaded: &mut i3d_to_mjcf::Loaded, mods: &std::path::Path, data: &[std::path::PathBuf]) -> Result<Option<(Vec<glam::DAffine3>, f64)>> {
    use crate::pose::solve_at;
    use i3d_to_mjcf::mechanism::{DofRole, Mechanism};
    let Some(spec) = &machine.crawler_loader else { return Ok(None) };
    let Some(tip) = spec.bucket.tip else { return Ok(None) };
    let (takes, points) = bucket_points(mods, data, &spec.bucket)?;
    let (v, scene) = (&loaded.vehicle, &loaded.scene);
    let Some(attacher) = v.attachers.iter().find(|a| Some(a.joint_type.as_str()) == takes.as_deref()).and_then(|a| v.node(scene, &a.node)) else {
        return Ok(None);
    };
    let mechanism = Mechanism::new(v, scene);
    if mechanism.dofs.is_empty() {
        return Ok(None);
    }
    let rest = solve_at(&mechanism, &[]);
    let frame = |w: &[glam::DAffine3]| Frame::rigid(i3d_to_mjcf::math::affine_z_up(w[attacher.index()]));
    let tools: Vec<(usize, Frame)> = (0..mechanism.dofs.len())
        .filter(|&k| matches!(mechanism.dofs[k].role, DofRole::Tool { .. }))
        .map(|k| (k, frame(&solve_at(&mechanism, &[(k, 0.02)]))))
        .collect();
    let still = frame(&rest);
    let moved = |f: &Frame| (f.pos - still.pos).length();
    let turned = |f: &Frame| f.rot.angle_between(still.rot);
    let Some(&(boom, _)) = tools.iter().filter(|(_, f)| moved(f) > 1e-4).max_by(|a, b| moved(&a.1).total_cmp(&moved(&b.1))) else { return Ok(None) };
    let Some(&(tilt, _)) = tools.iter().filter(|(k, f)| *k != boom && turned(f) > 1e-4).max_by(|a, b| turned(&a.1).total_cmp(&turned(&b.1))) else { return Ok(None) };
    // At boom `b` and tilt `t`: the floor's rise from heel to edge, the
    // edge's height and the lowest of the bucket, m.
    let at = |b: f64, t: f64| {
        let f = frame(&solve_at(&mechanism, &[(boom, b), (tilt, t)]));
        let (edge, heel) = (f.point(tip.j()).z, f.point(DVec3::from_array(tip.z)).z);
        (edge - heel, edge, points.iter().map(|&p| f.point(p).z).fold(f64::INFINITY, f64::min))
    };
    // The root of `g` in `0..reach` along whichever sign of `x` takes it down.
    let root = |g: &dyn Fn(f64) -> f64, reach: f64| {
        let down = if g(0.02) < g(-0.02) { 1.0 } else { -1.0 };
        if g(0.0) <= 0.0 {
            return 0.0;
        }
        let (mut a, mut b) = (0.0, reach);
        for _ in 0..50 {
            let m = 0.5 * (a + b);
            if g(down * m) > 0.0 { a = m } else { b = m }
        }
        down * 0.5 * (a + b)
    };
    let (mut b, mut t) = (0.0, 0.0);
    for _ in 0..4 {
        let level = |x: f64| at(b, x).0;
        let rise = level(0.0);
        t = if rise > 0.0 { root(&level, 0.8) } else { root(&|x| -level(x), 0.8) };
        b = root(&|x| at(x, t).2 - LAY_CLEARANCE, 1.2);
    }
    let dig = root(&|x| at(x, t).1 + spec.dig_depth, 1.2);
    let drawn = crate::pose::place(loaded, &rest, &solve_at(&mechanism, &[(boom, b), (tilt, t)]));
    Ok(Some((drawn, (dig - b).abs())))
}

/// The attacher type the spec's bucket's input takes, and its drawn points
/// in that input's frame, Z up.
fn bucket_points(mods: &std::path::Path, data: &[std::path::PathBuf], bucket: &crate::loader::Bucket) -> Result<(Option<String>, Vec<DVec3>)> {
    let options = i3d_to_mjcf::Options { pose: i3d_to_mjcf::StartPose::Authored, data_dirs: data.to_vec(), ..i3d_to_mjcf::Options::default() };
    let loaded = i3d_to_mjcf::assemble(&mods.join(&bucket.source), &options, &()).context("the reference bucket")?;
    let world: Vec<_> = loaded.scene.worlds().into_iter().map(i3d_to_mjcf::math::affine_z_up).collect();
    let input = loaded.vehicle.node(&loaded.scene, &bucket.attacher).context("the bucket's attacher")?;
    let root = loaded.vehicle.node(&loaded.scene, &bucket.root).context("the bucket's root")?;
    let frame = Frame::rigid(world[input.index()]);
    let visible = loaded.scene.visibility();
    let points = i3d_to_mjcf::art::gather(&loaded.scene, &loaded.shapes, &world)
        .iter()
        .filter(|p| !p.collision && visible[p.node.index()] && loaded.scene.is_under(p.node, root))
        .flat_map(|p| p.positions.iter().map(|v| frame.local_point(*v)))
        .collect();
    Ok((loaded.vehicle.inputs.first().map(|i| i.joint_type.clone()), points))
}

/// Attachers this much further from the coupler's pin than the nearest are
/// at it too, m.
const AT_PIN: f64 = 0.3;


/// The site a tool's input snaps to, on the coupler.
fn mount(f: &mut Forge, coupler: usize, attach: &i3d_to_mjcf::vehicle::Attacher, edge: DVec3) -> Result<()> {
    let mount = f.frame(f.node(&attach.node)?);
    let relative = f.bodies[coupler].world.relative(mount);
    let name = format!("mount_{}", type_slug(&attach.joint_type));
    f.frame_fix = Some(crate::catalog::mount_frame_fix(mount, edge));
    f.ports.push(crate::tool::Port { joint_type: attach.joint_type.clone(), sub_types: attach.sub_types.clone(), site: name.clone(), tips: false });
    f.bodies[coupler].items.push(site(&name, relative.pos, 5, 0.05).with("quat", quat(relative.rot)).with("rgba", "0 0.5 1 0.5"));
    Ok(())
}

fn place_ram(f: &mut Forge, spec: &Spec, oil: &ram::Oil, r: &Ram, base: usize) -> Result<()> {
    let figures = spec.rams.get(r.name).with_context(|| format!("[crawler_loader.rams.{}]", r.name))?;
    let mut s = Solved { stroke: r.stroke, bore: figures.bore, count: f64::from(figures.count), ..Solved::default() };
    s.speed = (spec.pump / (s.head() * s.count) * 1e4).round() / 1e4;
    s.stiffness = oil.column(s.head(), (s.stroke.1 - s.stroke.0) / 2.0) * s.count;
    let barrel = f.node(&r.barrel)?;
    let rod = r.rod.as_deref().map(|n| f.node(n)).transpose()?;
    let (origin, eye) = (f.pos(barrel), f.pos(f.node(&r.eye)?));
    ram::place(
        f,
        &Cylinder {
            name: r.name,
            barrel,
            rod,
            origin,
            eye,
            base,
            eye_body: &r.eye_body,
            ball: false,
            mass: figures.mass,
            stroke: Some(s.stroke),
            fit: FIT,
            driven: Some((s.armature(spec.relief), s.force(spec.relief))),
            keep: None,
        },
    )?;
    ram::servo(
        f,
        &Servo {
            function: r.name,
            ram: r.name,
            speed: s.speed,
            retract: s.speed,
            stroke: s.stroke,
            stiffness: s.stiffness,
            force: s.force(spec.relief),
            areas: s.areas(),
            meter_kv: s.meter_kv(spec.relief),
            oil,
        },
    );
    // An arm let down comes on its own weight, metered out of the head side.
    let mut areas = s.areas();
    let mut retract = (spec.pump / areas.1 * 1e4).round() / 1e4;
    if r.name == "lift"
        && let Some(t) = spec.lower_time
    {
        retract = ((s.stroke.1 - s.stroke.0) / t * 1e4).round() / 1e4;
        areas.1 = 0.0;
    }
    let (servo, meter) = (format!("function.{}", r.name), format!("ram.{}.meter", r.name));
    for a in &mut f.actuator {
        let name = a.attr("name").map(str::to_owned);
        if name.as_deref() == Some(servo.as_str()) {
            a.set("user", format!("{:.6e} {:.6e} {}", areas.0, areas.1, oil.back_pressure));
        }
        if [Some(servo.as_str()), Some(meter.as_str())].contains(&name.as_deref()) {
            a.set("ctrlrange", format!("{} {}", -retract, s.speed));
        }
    }
    Ok(())
}

/// Every crawler wheel a tread at its axle's height, front the idler, back
/// the sprocket; the belt's shoes round them; each side's sprocket driven.
fn tracks(f: &mut Forge, spec: &Spec, chassis: usize, sides: &[Vec<i3d_to_mjcf::i3d::NodeId>; 2]) -> Result<()> {
    let shoe_width = match spec.shoe_width {
        Some(w) => w,
        None => f
            .loaded
            .vehicle
            .wheels
            .iter()
            .find_map(|w| w.width)
            .context("the mod's crawler wheels state no width: state `shoe_width`")?,
    };
    let weight = spec.total_mass * 9.81;
    let t = spec.shoe_thickness;
    let mut sprocket_r = 0.0;
    for (k, side) in ["left", "right"].into_iter().enumerate() {
        let row = &sides[k];
        let n = row.len();
        let driven = f.pos(row[n - 1]);
        sprocket_r = driven.z;
        let drag = TRACK_DRAG * weight / 2.0 * driven.z;
        let damp = TRACK_DAMPING_SHARE * drag / (spec.top_speed / driven.z);
        for (i, &node) in row.iter().enumerate() {
            let role = match i {
                0 => "idler".to_owned(),
                _ if i + 1 == n => "sprocket".to_owned(),
                _ => format!("roller{i}"),
            };
            let pos = f.pos(node);
            let name = format!("{side}_{role}");
            track_wheel(f, chassis, &name, pos, pos.z, false, 0.0);
            let body = f.body(&name).context("just added")?;
            if let Some(inertial) = &mut f.bodies[body].inertial {
                inertial.mass = ROLLER_MASS;
            }
            let ratio = pos.z / driven.z;
            for item in &mut f.bodies[body].items {
                if item.tag == "joint" {
                    item.set("frictionloss", format!("{:.4}", drag / n as f64 * ratio));
                    item.set("damping", format!("{:.4}", damp / n as f64 * ratio * ratio));
                    item.set("armature", format!("{:.4}", TRACK_ARMATURE / n as f64 * ratio * ratio));
                } else if item.attr("name").is_some_and(|a| a.ends_with("_tread")) {
                    item.set("user", format!("{}", shoe_width / 2.0));
                }
            }
            // Rigid, the LR636 hopped on its wheels pivoting, at 5 deg/s.
            crate::dozer::give_wheel(f, body, &name, weight / (2 * n) as f64);
            let at = Frame { rot: DQuat::IDENTITY, pos };
            let pieces = sweep(f, node, at);
            f.dress(body, &pieces, "exc_brand");
            if role != "sprocket" {
                let joint = format!("{name}_spin");
                f.equality.push(joint_eq(&format!("{side}_track_sync_{joint}"), &format!("{side}_sprocket_spin"), Some(&joint), [0.0, (ratio * 1e6).round() / 1e6, 0.0, 0.0, 0.0], true));
            }
        }
        // The belt: under the wheels, up round the idler and over to the
        // sprocket, half a shoe off the steel.
        let (idler, sprocket) = (f.pos(row[0]), driven);
        let steel = |p: DVec3, r: f64| ((p.x, p.z), r + t / 2.0);
        // The mod's own belt, where it bakes one; else round the wheels.
        let path = match crate::dozer::mod_track(f, side == "left") {
            Some(own) => own.ring,
            None => belt::over_carriers(steel(sprocket, sprocket.z - t), steel(idler, idler.z - t), Vec::new(), spec.shoe_pitch),
        };
        let y = (idler.y + sprocket.y) / 2.0;
        let shoe_paint = crate::dozer::belt_paint(f)?;
        for (i, (x, z, heading)) in belt::links(&path).into_iter().enumerate() {
            f.worldbody.push(
                El::new("body")
                    .with("name", format!("shoe_{side}_{i:02}"))
                    .with("mocap", "true")
                    .with("pos", format!("{x:.5} {y:.5} {z:.5}"))
                    .with("euler", format!("0 {:.5} 0", -heading))
                    .child_el(El::new("geom").with("mesh", "track_shoe").with("class", format!("{}_visual", f.machine.name)).with("material", &shoe_paint)),
            );
        }
    }
    for side in ["left", "right"] {
        for body in f.bodies.iter().filter(|b| b.name.starts_with(&format!("{side}_"))).map(|b| b.name.clone()).collect::<Vec<_>>() {
            f.contact.push(El::new("exclude").with("body1", "chassis_tilt").with("body2", body));
        }
    }
    let (shoe_file, link, height) = match crate::dozer::mod_track(f, true) {
        Some(own) => (crate::dozer::save_shoe(f, &own.shoe)?, own.pitch, own.size[2]),
        None => ("track/shoe.msh".to_owned(), spec.shoe_pitch, t),
    };
    f.assets.push(El::new("mesh").with("name", "track_shoe").with("file", shoe_file).with("scale", format!("{link} {shoe_width} {height}")));
    // Each side holds half the machine's weight down the hold's slope at the
    // creep speed; pulls its weight's share at full lever.
    let w = (spec.top_speed / sprocket_r * 1e4).round() / 1e4;
    let drag = TRACK_DRAG * weight / 2.0 * sprocket_r;
    let torque = crate::dozer::sprocket_torque(weight, TRACTION, spec.rimpull, drag, sprocket_r);
    let (slope, creep) = HOLD;
    let kv = (weight * slope.to_radians().sin() * sprocket_r * sprocket_r / (2.0 * creep)).round();
    crate::dozer::track_requirements(f, "crawler_loader::track_drive", spec.total_mass, spec.rimpull, drag, true);
    for side in ["left", "right"] {
        f.actuator.push(
            El::new("velocity")
                .with("name", format!("function.track_{side}"))
                .with("joint", format!("{side}_sprocket_spin"))
                .with("kv", kv.to_string())
                .with("ctrlrange", format!("{} {w}", -w))
                .with("forcerange", format!("{} {torque}", -torque)),
        );
    }
    Ok(())
}

/// The ripper on its component: worked at its hinge (`+` raises its tips),
/// its shanks found on its art, as a dozer's own ripper is ([`crate::ripper`]).
fn ripper_drive(f: &mut Forge, body: &str) -> Result<()> {
    let b = f.body(body).context("the ripper's body")?;
    let world = f.bodies[b].world;
    let points: Vec<DVec3> = f.bodies[b].art.values().flat_map(|m| m.positions.iter().map(|p| world.point(DVec3::from(p.map(f64::from))))).collect();
    let hb = f
        .bodies
        .iter()
        .position(|x| x.items.iter().any(|i| i.tag == "joint" && i.attr("name") == Some("ripper_lift")))
        .context("the ripper's hinge")?;
    let hinge_world = f.bodies[hb].world;
    let pin = f.bodies[hb].items.iter().find(|i| i.tag == "joint" && i.attr("name") == Some("ripper_lift")).cloned().context("the ripper's hinge")?;
    let parse = |a: &str| -> Option<DVec3> {
        let v: Vec<f64> = pin.attr(a)?.split_whitespace().filter_map(|x| x.parse().ok()).collect();
        (v.len() == 3).then(|| DVec3::new(v[0], v[1], v[2]))
    };
    let at = hinge_world.point(parse("pos").unwrap_or(DVec3::ZERO));
    let axis = hinge_world.rot * parse("axis").context("the ripper hinge's axis")?;
    let range: Vec<f64> = pin.attr("range").unwrap_or("-0.5 0.5").split_whitespace().filter_map(|x| x.parse().ok()).collect();
    let [mut lo, mut hi] = [range[0], range[1]];
    let spec = f.machine.ripper.clone().unwrap_or_default();
    // The spec's stops are the mod's tool's, in its sense; the scene stands
    // carried ([`crate::ripper::carry`]), so they are about its pose now, and
    // the hinge the importer rigged may turn the other way.
    let tool = f.loaded.vehicle.tools.iter().find_map(|t| match t.motion {
        Some(Motion::Rotation { axis, .. }) if t.node.to_lowercase().contains("ripper") && !t.component_joints.is_empty() => Some((f.node(&t.node).ok()?, axis)),
        _ => None,
    });
    let (node, along) = tool.context("the ripper's tool")?;
    if let Some([a, z]) = spec.lift_range {
        let n = f.loaded.scene.node(node);
        let rest = n.rotation[along].to_radians();
        let parent = n.parent.map_or(Frame::IDENTITY, |p| f.frame(p));
        let own = (parent.rot * z_up(n.euler_axis(along))).normalize();
        (lo, hi) = (a.to_radians() - rest, z.to_radians() - rest);
        if own.dot(axis) < 0.0 {
            (lo, hi) = (-hi, -lo);
        }
    }
    // Its shanks' tips stand furthest from the pin: carried, the lowest of
    // its art is the frame's.
    let reach = |p: &DVec3| (*p - at - axis * (*p - at).dot(axis)).length();
    let far = points.iter().copied().max_by(|a, b| reach(a).total_cmp(&reach(b))).context("the ripper draws nothing")?;
    let rises = (DQuat::from_axis_angle(axis, 1e-3) * (far - at)).z > (far - at).z;
    let axis = if rises { axis } else { -axis };
    if !rises {
        // Turned the other way round, + raises.
        for item in &mut f.bodies[hb].items {
            if item.tag == "joint" && item.attr("name") == Some("ripper_lift") {
                let local = hinge_world.local_dir(axis);
                item.set("axis", v3(local));
                item.set("range", format!("{:.6} {:.6}", -hi, -lo));
            }
        }
        // What follows it by its coupling follows the turned value: each odd
        // power's coefficient changes sign.
        for e in f.equality.iter_mut().filter(|e| e.attr("joint2") == Some("ripper_lift")) {
            let Some(poly) = e.attr("polycoef") else { continue };
            let turned: Vec<String> = poly.split_whitespace().enumerate().map(|(k, c)| c.parse::<f64>().map_or_else(|_| c.to_owned(), |c| format!("{:.7}", if k % 2 == 1 { -c } else { c }))).collect();
            e.set("polycoef", turned.join(" "));
        }
        (lo, hi) = (-hi, -lo);
    } else if spec.lift_range.is_some() {
        for item in &mut f.bodies[hb].items {
            if item.tag == "joint" && item.attr("name") == Some("ripper_lift") {
                item.set("range", format!("{lo:.6} {hi:.6}"));
            }
        }
    }
    // What follows the lift keeps to it by its coupling, over any range:
    // the mod's stops for them were for its own, shorter lift.
    let followers: Vec<String> = f.equality.iter().filter(|e| e.attr("joint2") == Some("ripper_lift")).filter_map(|e| e.attr("joint1").map(str::to_owned)).collect();
    for body in &mut f.bodies {
        for item in &mut body.items {
            if item.tag == "joint" && item.attr("name").is_some_and(|n| followers.iter().any(|x| x == n)) {
                item.attrs.retain(|(k, _)| k != "range" && k != "limited");
            }
        }
    }
    let (damping, armature, friction) = RIPPER_PIN;
    for item in &mut f.bodies[hb].items {
        if item.tag == "joint" && item.attr("name") == Some("ripper_lift") {
            item.set("damping", damping.to_string());
            item.set("armature", armature.to_string());
            item.set("frictionloss", friction.to_string());
        }
    }
    let tips = crate::tool::shanks(f, b, &points, f.bodies[0].world.pos, f.to_drawn(node));
    let n = tips.len().max(1) as f64;
    let lever = (tips.iter().map(|&q| (q - at - axis * (q - at).dot(axis)).length()).sum::<f64>() / n).max(0.3);
    let weight = f.bodies[b].inertial.as_ref().map_or(1000.0, |i| i.mass) * 9.81;
    let p = spec.published;
    let down = p.penetration_force.map_or(10.0 * weight, |k| k * 1000.0) * lever;
    let up = p.pryout_force.map_or(10.0 * weight, |k| k * 1000.0) * lever;
    if spec.mass > 0.0
        && let Some(i) = &mut f.bodies[b].inertial
    {
        let k = spec.mass / i.mass;
        i.mass = spec.mass;
        i.diagonal *= k;
    }
    let rate = 0.3;
    f.actuator.push(
        El::new("intvelocity")
            .with("name", "function.ripper_lift")
            .with("joint", "ripper_lift")
            .with("ctrlrange", format!("{:.5} {rate:.5}", -rate))
            .with("actrange", format!("{lo:.5} {hi:.5}"))
            .with("kp", format!("{:.4e}", down.max(up) / RIPPER_GIVE))
            .with("kv", "0")
            .with("forcerange", format!("{:.0} {:.0}", -down, up)),
    );
    for (name, value) in [("ripper.penetration", p.penetration), ("ripper.clearance", p.clearance)] {
        if let Some(v) = value {
            f.custom.push(El::new("numeric").with("name", name).with("data", format!("{v:.4}")));
        }
    }
    f.contact.push(El::new("exclude").with("body1", "chassis_tilt").with("body2", body));
    f.note("ripper", "function.ripper_lift", format!("{:.0} kN m down, {:.0} up", down / 1e3, up / 1e3), format!("its tips {lever:.2} m from the pin; the [ripper] published forces, else 10 of its weight"));
    if tips.is_empty() {
        bail!("{}: its ripper has no shank to find", f.machine.name);
    }
    Ok(())
}
