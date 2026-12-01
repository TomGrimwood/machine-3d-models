//! The scene posed before the build reads it, by FS's own kinematics
//! ([`Mechanism`]): a machine is built in the pose it starts in (a rear tool
//! carried, [`crate::ripper::carry`]; a crawler loader's bucket on the
//! ground, [`crate::crawler_loader::lay`]). What an input moves moves with
//! it, a component hung on its joint included, and every ram re-aims at its
//! moved eye, so the rig's rest lengths and stops are of the posed scene.

use glam::{DAffine3, DMat3, DQuat, DVec3};
use i3d_to_mjcf::Loaded;
use i3d_to_mjcf::i3d::NodeId;
use i3d_to_mjcf::mechanism::Mechanism;

/// Every node's world, FS's Y up, with `mechanism`'s input `dof` at `value`
/// and every other at rest.
#[must_use]
pub fn solve(mechanism: &Mechanism, dof: usize, value: f64) -> Vec<DAffine3> {
    solve_at(mechanism, &[(dof, value)])
}

/// [`solve`] with several inputs set: `(dof, value)`.
#[must_use]
pub fn solve_at(mechanism: &Mechanism, set: &[(usize, f64)]) -> Vec<DAffine3> {
    let mut q = vec![0.0; mechanism.dofs.len()];
    for &(dof, value) in set {
        q[dof] = value;
    }
    let mut pose = mechanism.pose();
    mechanism.solve_all(&q, &mut pose);
    pose.world
}

/// Pose the scene: each node as drawn, moved as the mechanism moved it from
/// `rest` to `posed` ([`solve`]). The scene's worlds as they were.
pub fn place(loaded: &mut Loaded, rest: &[DAffine3], posed: &[DAffine3]) -> Vec<DAffine3> {
    let scene = &loaded.scene;
    let drawn = scene.worlds();
    let world: Vec<DAffine3> = (0..drawn.len()).map(|i| posed[i] * rest[i].inverse() * drawn[i]).collect();
    let mut placed = Vec::new();
    for (i, n) in scene.nodes.iter().enumerate() {
        let parent = n.parent.map_or(DAffine3::IDENTITY, |p| world[p.index()]);
        let before = n.parent.map_or(DAffine3::IDENTITY, |p| drawn[p.index()]).inverse() * drawn[i];
        let local = parent.inverse() * world[i];
        if (local.translation - before.translation).length() < 1e-9 && local.matrix3.abs_diff_eq(before.matrix3, 1e-9) {
            continue;
        }
        let rot = local.matrix3 * DMat3::from_diagonal(DVec3::ONE / n.scale);
        let (z, y, x) = DQuat::from_mat3(&rot).normalize().to_euler(glam::EulerRot::ZYX);
        placed.push((i, local.translation, DVec3::new(x, y, z) * 180.0 / std::f64::consts::PI));
    }
    for (i, at, rotation) in placed {
        let node = loaded.scene.node_mut(NodeId(i as u32));
        (node.translation, node.rotation) = (at, rotation);
    }
    drawn
}
