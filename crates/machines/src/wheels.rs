//! A truck's tyre, rim and hub of our own, for a mod that wears the base
//! game's: the FH16, the wheeled R924 and the grader blade name
//! `$data/shared/wheels/…`, files that come with the game and with no
//! download. Written as small i3ds at the paths the mods name, so a machine
//! is built the same either way.

use std::f64::consts::TAU;
use std::fmt::Write as _;
use std::path::Path;

use anyhow::{Context, Result};
use glam::DVec3;

use crate::mesh::Mesh;
use crate::tread::{self, Figures, Fit, Pattern};

const TYRE: &str = "shared/wheels/tires/continental/contiCrossTracHD3/315_80R22_5";
const RIM: &str = "shared/wheels/rims/rim001.i3d";
const HUB: &str = "shared/wheels/hubs/hubTrucks.i3d";
/// A 315/80 R22.5: its size is its name.
const RADIUS: f64 = 0.54;
const WIDTH: f64 = 0.315;
const SEAT: f64 = 0.2858;
/// The rims and hubs a mod picks between, by their place in the file.
const RIMS: usize = 11;
const HUBS: usize = 10;
const ROUND: usize = 48;
const NUTS: usize = 10;

/// A closed profile (along the axle, out from it) turned about X.
fn turned(profile: &[(f64, f64)]) -> Mesh {
    let mut mesh = Mesh::default();
    for (a, b) in profile.iter().zip(profile.iter().cycle().skip(1)) {
        // Each band has its own vertices, so the edges between bands are crisp.
        let mut band = (Vec::new(), Vec::new(), Vec::new());
        for i in 0..=ROUND {
            let turn = TAU * i as f64 / ROUND as f64;
            for (x, r) in [a, b] {
                band.0.push([*x, r * turn.cos(), r * turn.sin()].map(|v| v as f32));
                band.1.push([(i as f32) / ROUND as f32, *r as f32]);
            }
        }
        for i in 0..ROUND as u32 {
            let k = 2 * i;
            band.2.extend([[k, k + 2, k + 1], [k + 1, k + 2, k + 3]]);
        }
        mesh.extend(&band.0, &band.1, &band.2);
    }
    mesh
}

/// `mesh` on the other side of the wheel.
fn mirrored(mesh: &Mesh) -> Mesh {
    let positions: Vec<_> = mesh.positions.iter().map(|[x, y, z]| [-x, *y, *z]).collect();
    let faces: Vec<_> = mesh.faces.iter().map(|[a, b, c]| [*a, *c, *b]).collect();
    let mut out = Mesh::default();
    out.extend(&positions, &mesh.uvs, &faces);
    out
}

/// The rim's barrel, a metre wide and across: a mod states its size.
fn barrel() -> Mesh {
    turned(&[(-0.5, 0.5), (-0.5, 0.52), (-0.42, 0.5), (-0.3, 0.47), (0.3, 0.47), (0.42, 0.5), (0.5, 0.52), (0.5, 0.5), (0.4, 0.46), (0.28, 0.44), (-0.28, 0.44), (-0.4, 0.46)])
}

/// The dished disc in a left wheel's rim.
fn disc() -> Mesh {
    turned(&[(0.07, 0.0), (0.07, 0.3), (0.0, 0.4), (0.0, 0.45), (-0.04, 0.45), (-0.04, 0.4), (0.03, 0.29), (0.03, 0.0)])
}

/// A left wheel's hub: a flange, its cap and a ring of nuts.
fn hub() -> Mesh {
    let mut mesh = turned(&[(0.18, 0.0), (0.18, 0.13), (0.15, 0.17), (0.08, 0.18), (0.08, 0.32), (0.0, 0.34), (0.0, 0.0)]);
    let nut = turned(&[(0.12, 0.0), (0.12, 0.02), (0.07, 0.024), (0.07, 0.0)]);
    for i in 0..NUTS {
        let (s, c) = (TAU * i as f64 / NUTS as f64).sin_cos();
        let at: Vec<_> = nut.positions.iter().map(|[x, y, z]| [*x, y + (0.26 * c) as f32, z + (0.26 * s) as f32]).collect();
        mesh.extend(&at, &nut.uvs, &nut.faces);
    }
    mesh
}

/// An i3d with its shapes written out: `parts` are groups of the numbers of
/// the shapes in them.
fn i3d(name: &str, material: &str, shapes: &[Mesh], parts: &[Vec<usize>]) -> String {
    let mut out = format!(
        "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<i3D name=\"{name}\" version=\"1.6\">\n<Materials><Material name=\"{material}\" materialId=\"1\"><CustomParameter name=\"colorScale\" value=\"0.6 0.6 0.6\"/></Material></Materials>\n<Shapes>\n"
    );
    for (i, mesh) in shapes.iter().enumerate() {
        let _ = writeln!(out, "<IndexedTriangleSet name=\"{name}{i}\" shapeId=\"{}\"><Vertices count=\"{}\">", i + 1, mesh.positions.len());
        for ([x, y, z], [u, v]) in mesh.positions.iter().zip(&mesh.uvs) {
            let _ = writeln!(out, "<v p=\"{x:.5} {y:.5} {z:.5}\" t0=\"{u:.4} {v:.4}\"/>");
        }
        let _ = writeln!(out, "</Vertices><Triangles count=\"{}\">", mesh.faces.len());
        for [a, b, c] in &mesh.faces {
            let _ = writeln!(out, "<t vi=\"{a} {b} {c}\"/>");
        }
        out.push_str("</Triangles></IndexedTriangleSet>\n");
    }
    out.push_str("</Shapes>\n<Scene>\n");
    let mut id = 0;
    let mut next = || {
        id += 1;
        id
    };
    for (i, part) in parts.iter().enumerate() {
        let _ = writeln!(out, "<TransformGroup name=\"{name}Part{i}\" nodeId=\"{}\">", next());
        for shape in part {
            let _ = writeln!(out, "<Shape name=\"{name}Shape{shape}\" shapeId=\"{}\" materialIds=\"1\" nodeId=\"{}\"/>", shape + 1, next());
        }
        out.push_str("</TransformGroup>\n");
    }
    out.push_str("</Scene>\n</i3D>\n");
    out
}

/// Write the wheel under `data`, which then stands in for the game's `$data`.
///
/// # Errors
/// A file cannot be written.
pub fn write(data: &Path) -> Result<()> {
    let put = |file: &str, text: String| {
        let path = data.join(file);
        std::fs::create_dir_all(path.parent().context("a wheel's folder")?)?;
        std::fs::write(&path, text).with_context(|| format!("write {}", path.display()))
    };
    let fit = Fit { radius: RADIUS, width: WIDTH, rim: SEAT, centre: DVec3::ZERO, axis: DVec3::X };
    let figures = Figures { lugs: Some(36), depth: Some(0.016), lug_width: Some(0.055), ..Figures::of(Pattern::Chevron) };
    put(&format!("{TYRE}.i3d"), i3d("tyre", "rubberBlack_mat", &[tread::tyre(&fit, &figures.tread())], &[vec![0]]))?;
    let left = disc();
    let right = mirrored(&left);
    // As the game's: the barrel twice, then the discs in pairs.
    let rims = (0..RIMS).map(|i| if i < 2 { vec![0] } else { vec![1, 2] }).collect::<Vec<_>>();
    put(RIM, i3d("rim", "rim_mat", &[barrel(), left, right], &rims))?;
    let left = hub();
    let right = mirrored(&left);
    put(HUB, i3d("hub", "hub_mat", &[left, right], &vec![vec![0, 1]; HUBS]))?;
    put(
        &format!("{TYRE}.xml"),
        format!(
            "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n<wheel><default>\n\
             <physics radius=\"{RADIUS}\" width=\"{WIDTH}\" mass=\"0.109\" tireType=\"offRoad\" frictionScale=\"1.6\"/>\n\
             <tire filename=\"$data/{TYRE}.i3d\" nodeLeft=\"0|0\" nodeRight=\"0|0\"/>\n\
             <outerRim filename=\"$data/{RIM}\" node=\"0|0\" widthAndDiam=\"9.8 22.3\"/>\n\
             <innerRim filename=\"$data/{HUB}\" nodeLeft=\"0|0\" nodeRight=\"0|1\" offset=\"0.07\" widthAndDiam=\"10 22.3\"/>\n\
             </default></wheel>\n"
        ),
    )
}
