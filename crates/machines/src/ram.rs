//! A hydraulic ram as every linkage class builds it: a barrel pivoting on one
//! body, a rod sliding in it, an eye pinned to another, and for a driven ram a
//! velocity servo on its oil column with a metering valve beside it.

use anyhow::Result;
use i3d_to_mjcf::i3d::NodeId;
use i3d_to_mjcf::math::Frame;
use glam::DVec3;

use crate::el::El;
use crate::excavator::{limited, sweep};
use crate::forge::{Forge, Inertial, along};

/// The oil a class's rams work in.
#[derive(Clone, Copy, Debug)]
pub struct Oil {
    /// Pa.
    pub relief: f64,
    /// Rod face over head face.
    pub retract: f64,
    /// Pa.
    pub bulk_modulus: f64,
    /// m³ of line each side of each cylinder.
    pub line_volume: f64,
    /// Seconds of spool and pilot lag.
    pub valve_delay: f64,
    /// Pa.
    pub back_pressure: f64,
}

impl Oil {
    /// One cylinder's two oil columns in series with its load, N/m, at half
    /// stroke.
    #[must_use]
    pub fn column(&self, head: f64, half_stroke: f64) -> f64 {
        let rod = self.retract * head;
        self.bulk_modulus
            * (head * head / (head * half_stroke + self.line_volume) + rod * rod / (rod * half_stroke + self.line_volume))
    }
}

/// A class's sizing of its ram bodies.
#[derive(Clone, Copy, Debug)]
pub struct Fit {
    /// Bending inertia over `mass x length²`, of the barrel and the rod.
    pub barrel_bend: f64,
    pub rod_bend: f64,
    /// Added to the barrel's and the rod's inertia, kg m².
    pub barrel_floor: f64,
    pub rod_floor: f64,
    pub pivot_damping: f64,
    pub pivot_armature: f64,
    /// An undriven rod's slide: damping, armature.
    pub idle_slide: (f64, f64),
    /// The eye's pin, `solref` time constant, s.
    pub eye_timeconst: f64,
}

/// One ram to place.
pub struct Cylinder<'a> {
    pub name: &'a str,
    pub barrel: NodeId,
    pub rod: Option<NodeId>,
    /// World pin at the barrel, and at the eye.
    pub origin: DVec3,
    pub eye: DVec3,
    pub base: usize,
    pub eye_body: &'a str,
    /// A ball at the base, for an eye that moves in two freedoms.
    pub ball: bool,
    pub mass: f64,
    /// Rod travel about rest, m. None leaves a passive rod free.
    pub stroke: Option<(f64, f64)>,
    pub fit: Fit,
    /// For a driven ram: its rod's armature and its force at relief.
    pub driven: Option<(f64, (f64, f64))>,
    /// Which of its nodes' faces are its art, by their centre, world: one
    /// of a pair the mod draws on one node. None draws them all.
    pub keep: Option<&'a dyn Fn(DVec3) -> bool>,
}

/// Add a ram's barrel, rod and eye.
///
/// # Errors
/// A body the ram names is missing.
pub fn place(f: &mut Forge, ram: &Cylinder) -> Result<()> {
    let name = ram.name;
    let base_world = f.bodies[ram.base].world;
    let length = (ram.eye - ram.origin).length();
    let aim = base_world.local_dir(ram.eye - ram.origin);
    let world = Frame { rot: (base_world.rot * along(aim, DVec3::Y)).normalize(), pos: ram.origin };

    let barrel = f.add_body(&format!("ram.{name}.barrel"), Some(ram.base), world);
    let bend = ram.fit.barrel_bend * ram.mass * length * length + ram.fit.barrel_floor;
    f.bodies[barrel].inertial = Some(Inertial {
        pos: DVec3::X * 0.3 * length,
        mass: 0.6 * ram.mass,
        diagonal: DVec3::new(ram.fit.barrel_floor, bend, bend),
    });
    let pivot = El::new("joint").with("name", format!("ram.{name}.pivot"));
    let pivot = if ram.ball { pivot.with("type", "ball") } else { pivot.with("type", "hinge").with("axis", "0 1 0") };
    f.bodies[barrel].items.push(
        pivot
            .with("damping", ram.fit.pivot_damping.to_string())
            .with("armature", ram.fit.pivot_armature.to_string()),
    );
    let pieces = sweep(f, ram.barrel, world);
    f.dress_kept(barrel, &pieces, "exc_ram_barrel", ram.keep);

    let rod = f.add_body(&format!("ram.{name}.rod"), Some(barrel), world);
    let bend = ram.fit.rod_bend * ram.mass * length * length + ram.fit.rod_floor;
    f.bodies[rod].inertial = Some(Inertial {
        pos: DVec3::X * 0.7 * length,
        mass: 0.4 * ram.mass,
        diagonal: DVec3::new(ram.fit.rod_floor, bend, bend),
    });
    let slide = El::new("joint")
        .with("name", format!("ram.{name}.slide"))
        .with("type", "slide")
        .with("axis", "1 0 0");
    let slide = match ram.stroke {
        Some((lo, hi)) => limited(slide, lo - 0.01, hi + 0.01),
        None => slide,
    };
    let slide = match ram.driven {
        Some((armature, (lo, hi))) => slide
            .with("damping", "0")
            .with("armature", armature.to_string())
            .with("actuatorfrclimited", "true")
            .with("actuatorfrcrange", format!("{} {}", lo.round(), hi.round())),
        None => slide
            .with("damping", ram.fit.idle_slide.0.to_string())
            .with("armature", ram.fit.idle_slide.1.to_string()),
    };
    f.bodies[rod].items.push(slide);
    if let Some(node) = ram.rod {
        let pieces = sweep(f, node, world);
        f.dress_kept(rod, &pieces, "exc_ram_rod", ram.keep);
    }
    f.equality.push(
        El::new("connect")
            .with("name", format!("ram.{name}.eye"))
            .with("body1", format!("ram.{name}.rod"))
            .with("body2", ram.eye_body)
            .with("anchor", format!("{length:.5} 0 0"))
            .with("solref", format!("{} 1", ram.fit.eye_timeconst))
            .with("solimp", "0.9 0.95 0.001"),
    );
    Ok(())
}

/// A driven ram's servo and metering valve.
pub struct Servo<'a> {
    /// The function its lever works.
    pub function: &'a str,
    pub ram: &'a str,
    /// Full-flow rod speed out, m/s.
    pub speed: f64,
    /// Full-flow rod speed in, m/s: the pump's flow over the smaller rod side
    /// draws it in faster than it pushes it out.
    pub retract: f64,
    pub stroke: (f64, f64),
    /// Oil column, N/m.
    pub stiffness: f64,
    /// What the column pulls and pushes with, N.
    pub force: (f64, f64),
    /// Head and rod-side area, m².
    pub areas: (f64, f64),
    pub meter_kv: f64,
    pub oil: &'a Oil,
}

/// Add a ram's `function.<x>` servo and `ram.<x>.meter`.
pub fn servo(f: &mut Forge, s: &Servo) {
    let (v, back) = (s.speed, s.retract);
    let joint = format!("ram.{}.slide", s.ram);
    let lag = |e: El| {
        e.with("nsample", ((s.oil.valve_delay * 1000.0) as u32 + 10).to_string())
            .with("delay", s.oil.valve_delay.to_string())
            .with("interp", "linear")
    };
    f.actuator.push(
        lag(El::new("intvelocity")
            .with("name", format!("function.{}", s.function))
            .with("joint", joint.clone())
            .with("ctrlrange", format!("{} {v}", -back))
            .with("actrange", format!("{:.5} {:.5}", s.stroke.0, s.stroke.1))
            .with("kp", format!("{:.4e}", s.stiffness))
            .with("kv", "0")
            .with("forcerange", format!("{} {}", s.force.0.round(), s.force.1.round())))
        .with("user", format!("{:.6e} {:.6e} {}", s.areas.0, s.areas.1, s.oil.back_pressure)),
    );
    f.actuator.push(lag(El::new("velocity")
        .with("name", format!("ram.{}.meter", s.ram))
        .with("joint", joint)
        .with("kv", format!("{:.4e}", s.meter_kv))
        .with("ctrlrange", format!("{} {v}", -back))));
}
