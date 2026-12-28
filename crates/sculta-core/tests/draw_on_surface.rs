//! Drawing 2D shapes onto curved surfaces (`imprint(shape, dir=)`).

use sculta_core::boolean::{check_self_intersections, OverlapCheck, SELF_INTERSECTION_BUDGET};
use sculta_core::draw::{draw, outlines, Ink, View};
use sculta_core::invariants::MeshInvariants;
use sculta_core::ops::ImprintCurve;
use sculta_core::math::Vec3;
use sculta_core::mesh::PolyMesh;
use sculta_core::primitives::{make_box, make_sphere_with_max_segs};
use std::f64::consts::PI;

const RED: [f32; 4] = [0.8, 0.1, 0.1, 1.0];

fn circle(r: f64, at: (f64, f64), n: u32) -> ImprintCurve {
    let point = |i| {
        let (s, c) = (2.0 * PI * f64::from(i) / f64::from(n)).sin_cos();
        (at.0 + r * c, at.1 + r * s)
    };
    ImprintCurve::Poly2D { pts: (0..n).map(point).collect(), closed: true }
}

fn ball(r: f64, segs: usize, rings: usize) -> PolyMesh {
    make_sphere_with_max_segs(r, segs, rings, 256, 128, 1)
}

fn front() -> View {
    View::new(-Vec3::Y).expect("a direction")
}

fn paint(mesh: &PolyMesh, curves: &[ImprintCurve], widths: &[f64], view: &View) -> PolyMesh {
    let ink = Ink { on: None, color: Some(RED), tags: &["ink"] };
    let out = draw(mesh, &outlines(curves, widths, view, Vec3::ZERO), view, &ink).expect("draws");
    let inv = MeshInvariants::compute(&out);
    assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0, "{inv:?}");
    // Without the certificates, so that the check really runs.
    let mut plain = PolyMesh::new();
    plain.verts.clone_from(&out.verts);
    plain.faces.clone_from(&out.faces);
    assert_eq!(check_self_intersections(&plain, SELF_INTERSECTION_BUDGET), OverlapCheck::Clear);
    out
}

fn face_area(mesh: &PolyMesh, fi: usize) -> f64 {
    let at = |c: usize| mesh.verts[mesh.faces[fi].verts[c]];
    mesh.triangulate_face_corners(fi).iter().map(|&[a, b, c]| 0.5 * (at(b) - at(a)).cross(at(c) - at(a)).len()).sum()
}

/// The area of the painted faces as the viewer sees it.
fn seen_area(mesh: &PolyMesh, view: &View) -> f64 {
    let faces = (0..mesh.faces.len()).filter(|&fi| mesh.faces[fi].has_tag("ink"));
    faces.map(|fi| face_area(mesh, fi) * mesh.face_normal(fi).dot(view.toward)).sum()
}

#[test]
fn border_is_as_crisp_on_a_coarse_ball_as_on_a_fine_one() {
    let area = 0.5 * 64.0 * 9.0 * (2.0 * PI / 64.0).sin();
    for (segs, rings) in [(12, 6), (32, 16), (128, 64)] {
        let mesh = ball(10.0, segs, rings);
        let out = paint(&mesh, &[circle(3.0, (1.0, 2.0), 64)], &[], &front());
        let seen = seen_area(&out, &front());
        assert!((seen / area - 1.0).abs() < 0.004, "{segs} segments: {seen} for {area}");
        for f in &out.faces {
            for &v in &f.verts {
                let p = out.verts[v];
                let r = (p.x - 1.0).hypot(p.z - 2.0);
                let inked = f.has_tag("ink");
                assert!(if inked { r < 3.01 } else { p.y > 0.0 || r > 2.98 }, "{segs} segments: a corner at {r}, painted: {inked}");
            }
        }
    }
}

#[test]
fn new_corners_follow_the_shading_of_a_coarse_ball() {
    let mesh = ball(10.0, 24, 12);
    let out = paint(&mesh, &[circle(4.0, (0.0, 0.0), 64)], &[], &front());
    let flattest = |m: &PolyMesh| m.verts.iter().map(|v| v.len()).fold(f64::INFINITY, f64::min);
    assert!(flattest(&out) > 9.85, "{}", flattest(&out));
    assert!(out.verts.iter().all(|v| v.len() < 10.02));
}

#[test]
fn flat_parts_keep_their_exact_shape() {
    let cube = make_box(10.0, 10.0, 10.0, 1);
    // Runs over the edge between the front and the top.
    let view = View::new(Vec3::new(0.0, -1.0, 1.0)).expect("a direction");
    let out = paint(&cube, &[circle(3.0, (0.0, 0.0), 48)], &[], &view);
    assert!((MeshInvariants::compute(&out).volume - 1000.0).abs() < 1e-9);
    let area = 0.5 * 48.0 * 9.0 * (2.0 * PI / 48.0).sin();
    assert!((seen_area(&out, &view) / area - 1.0).abs() < 0.004);
}

#[test]
fn only_what_the_viewer_sees_is_drawn_on() {
    let mut two = ball(5.0, 32, 16);
    let mut behind = ball(5.0, 32, 16);
    for v in &mut behind.verts {
        *v += Vec3::new(2.0, 20.0, 0.0);
    }
    let split = two.faces.len();
    two.append_mesh(&behind);
    assert!(split < two.faces.len());
    let out = paint(&two, &[circle(4.0, (0.0, 0.0), 48)], &[], &front());
    let farthest = |i: usize| out.faces[i].verts.iter().map(|&v| out.verts[v].y).fold(f64::NEG_INFINITY, f64::max);
    assert!((0..out.faces.len()).all(|i| !out.faces[i].has_tag("ink") || farthest(i) < 0.0));
}

#[test]
fn paint_and_uvs_around_a_drawing_stay() {
    let mut mesh = ball(10.0, 24, 12);
    let look = |p: Vec3| [(p.z * 0.04 + 0.5) as f32, (p.x * 0.04 + 0.5) as f32];
    let verts = mesh.verts.clone();
    for f in &mut mesh.faces {
        f.uvs = f.verts.iter().map(|&v| look(verts[v])).collect();
        f.colors = f.uvs.iter().map(|&[u, v]| [u, v, 0.5, 1.0]).collect();
    }
    let out = paint(&mesh, &[circle(3.0, (0.0, 0.0), 48)], &[], &front());
    assert_eq!(out.materials.len(), 2);
    let mut kept = 0;
    for f in &out.faces {
        assert_eq!(f.uvs.len(), f.verts.len());
        if f.has_tag("ink") {
            assert!(f.colors.is_empty() && out.materials[f.mat_id as usize].color == RED);
            continue;
        }
        assert_eq!(f.colors.len(), f.verts.len());
        for (c, &v) in f.verts.iter().enumerate() {
            let ([u, v], [x, y]) = (look(out.verts[v]), f.uvs[c]);
            // New corners bulge out a little, so they lie off their share of the edge.
            assert!((u - x).abs() < 0.02 && (v - y).abs() < 0.02, "{u} {v} for {x} {y}");
            assert!(f.colors[c][0] == x && f.colors[c][1] == y);
            kept += 1;
        }
    }
    assert!(kept > 1000);
}

#[test]
fn strokes_have_their_width_and_run_out_in_points() {
    let slab = make_box(40.0, 4.0, 40.0, 1);
    let line = |pts: &[(f64, f64)], closed| ImprintCurve::Poly2D { pts: pts.to_vec(), closed };
    let seen = |curve, widths: &[f64]| seen_area(&paint(&slab, &[curve], widths, &front()), &front());
    let straight = line(&[(-8.0, 0.0), (8.0, 0.0)], false);
    let near = |a: f64, b: f64| assert!((a / b - 1.0).abs() < 0.01, "{a} for {b}");
    near(seen(straight, &[1.0]), 16.0 + PI / 4.0);
    // Widths go along the length, so a stroke needs a point wherever they change.
    let bent = line(&[(-8.0, 0.0), (0.0, 0.0), (8.0, 0.0)], false);
    near(seen(bent, &[0.0, 2.0, 0.0]), 16.0);
    // A line that crosses itself has no hole there, and a closed one is a ring.
    let cross = line(&[(-5.0, 0.0), (5.0, 0.0), (5.0, 5.0), (0.0, 5.0), (0.0, -5.0)], false);
    near(seen(cross, &[1.0]), 30.0 + PI / 4.0 - 1.0);
    near(seen(line(&[(-5.0, -5.0), (5.0, -5.0), (5.0, 5.0), (-5.0, 5.0)], true), &[1.0]), 40.0);
}

#[test]
fn a_drawing_beside_the_part_is_an_error() {
    let mesh = ball(5.0, 16, 8);
    let ink = Ink { on: None, color: None, tags: &["ink"] };
    let beside = draw(&mesh, &outlines(&[circle(1.0, (20.0, 0.0), 16)], &[], &front(), Vec3::ZERO), &front(), &ink);
    assert!(beside.expect_err("nothing to draw on").contains("visible"));
    let line = ImprintCurve::Poly2D { pts: vec![(0.0, 0.0), (1.0, 0.0)], closed: false };
    let flat = draw(&mesh, &outlines(&[line], &[], &front(), Vec3::ZERO), &front(), &ink);
    assert!(flat.expect_err("no area").contains("width="));
}
