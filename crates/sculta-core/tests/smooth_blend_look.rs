//! What smooth blends carry over from their inputs: vertex colors, materials and tags.

use sculta_core::export::write_glb_bytes;
use sculta_core::math::Vec3;
use sculta_core::mesh::{Material, PolyMesh};
use sculta_core::ops::{op_vcolor, VColorParams};
use sculta_core::primitives::{make_box, make_sphere};
use sculta_core::render::render_view_png_bytes;
use sculta_core::sdf_blend::{smooth_boolean, SmoothBoolOp};
use sculta_core::MeshInvariants;

mod support;

const RED: [f32; 4] = [0.9, 0.1, 0.1, 1.0];
const BLUE: [f32; 4] = [0.1, 0.2, 0.9, 1.0];
const WHITE: [f32; 4] = [1.0; 4];

fn paint(m: &PolyMesh, color: [f32; 4]) -> PolyMesh {
    op_vcolor(m, &VColorParams { color: Some(color), ..Default::default() }).expect("vcolor")
}

fn with_mat(mut m: PolyMesh, name: &str, color: [f32; 4]) -> PolyMesh {
    m.assign_material(Material { name: name.into(), color, ..Material::default() }, None);
    m
}

/// A 4-unit cube with a ball of radius 1.4 on its top face.
fn cube_and_ball() -> (PolyMesh, PolyMesh) {
    let mut ball = make_sphere(1.4, 28, 18, 2);
    ball.translate(Vec3::new(0.0, 0.0, 2.6));
    (make_box(4.0, 4.0, 4.0, 1), ball)
}

fn assert_watertight(m: &PolyMesh) {
    let inv = MeshInvariants::compute(m);
    assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0, "{inv:?}");
}

fn near(a: [f32; 4], b: [f32; 4]) -> bool {
    a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-3)
}

/// Every corner with its color.
fn corners(m: &PolyMesh) -> impl Iterator<Item = (Vec3, [f32; 4])> + '_ {
    m.faces.iter().flat_map(|f| {
        assert_eq!(f.colors.len(), f.verts.len(), "every corner is painted");
        f.verts.iter().zip(&f.colors).map(|(&vi, &c)| (m.verts[vi], c))
    })
}

#[test]
fn colors_of_both_inputs_survive_and_mix_across_the_blend() {
    let (cube, ball) = cube_and_ball();
    let r = 0.3;
    let out = smooth_boolean(&paint(&cube, RED), &paint(&ball, BLUE), SmoothBoolOp::Union, r, 0.12, 3).unwrap();
    assert_watertight(&out);

    let (mut red, mut blue, mut mixed) = (0, 0, 0);
    let mut mixes: Vec<f32> = Vec::new();
    for (p, c) in corners(&out) {
        // Distances to the two inputs, in the parts of the surface where they are easy to state.
        let to_ball = ((p - Vec3::new(0.0, 0.0, 2.6)).len() - 1.4).abs();
        if p.z < 1.0 {
            assert!(near(c, RED), "far from the ball the cube keeps its color: {c:?} at {p:?}");
            red += 1;
        } else if p.z > 3.2 {
            assert!(near(c, BLUE), "far from the cube the ball keeps its color: {c:?} at {p:?}");
            blue += 1;
        } else if to_ball < 2.0 * r && !near(c, RED) && !near(c, BLUE) {
            // A mix lies on the line between the two colors.
            let t = (c[2] - RED[2]) / (BLUE[2] - RED[2]);
            for k in 0..3 {
                assert!((c[k] - (RED[k] + (BLUE[k] - RED[k]) * t)).abs() < 1e-3, "{c:?}");
            }
            mixes.push(t);
            mixed += 1;
        }
    }
    // The cube has few corners there, as its faces stay whole.
    assert!(red > 20 && blue > 100 && mixed > 100, "red {red}, blue {blue}, mixed {mixed}");
    // The transition is gradual: every tenth between the two colors occurs.
    for tenth in 1..9 {
        let (lo, hi) = (tenth as f32 * 0.1, tenth as f32 * 0.1 + 0.1);
        assert!(mixes.iter().any(|&t| t >= lo && t < hi), "no color between {lo} and {hi}");
    }

    let glb = write_glb_bytes(&out, true).expect("glb");
    assert!(String::from_utf8_lossy(&glb).contains("COLOR_0"));
}

#[test]
fn neighbouring_corners_of_a_blend_agree_on_their_color() {
    let (cube, ball) = cube_and_ball();
    let out = smooth_boolean(&paint(&cube, RED), &paint(&ball, BLUE), SmoothBoolOp::Union, 0.3, 0.15, 3).unwrap();
    let mut at_vertex: Vec<Option<[f32; 4]>> = vec![None; out.verts.len()];
    for f in &out.faces {
        for (&vi, &c) in f.verts.iter().zip(&f.colors) {
            assert!(near(*at_vertex[vi].get_or_insert(c), c), "color seam at vertex {vi}");
        }
    }
}

#[test]
fn an_unpainted_body_counts_as_white_but_an_unpainted_cutter_leaves_the_color_alone() {
    let (cube, ball) = cube_and_ball();
    let red = paint(&cube, RED);
    let added = smooth_boolean(&red, &ball, SmoothBoolOp::Union, 0.3, 0.15, 3).unwrap();
    assert!(corners(&added).any(|(p, c)| p.z > 3.2 && near(c, WHITE)));
    let added = smooth_boolean(&cube, &paint(&ball, BLUE), SmoothBoolOp::Union, 0.3, 0.15, 3).unwrap();
    assert!(corners(&added).any(|(p, c)| p.z < 1.0 && near(c, WHITE)));
    assert!(corners(&added).any(|(p, c)| p.z > 3.2 && near(c, BLUE)));

    for op in [SmoothBoolOp::Difference, SmoothBoolOp::Intersection] {
        let cut = smooth_boolean(&red, &ball, op, 0.2, 0.15, 3).unwrap();
        assert_watertight(&cut);
        assert!(corners(&cut).all(|(_, c)| near(c, RED)), "{op:?}");
    }
    let cut = smooth_boolean(&red, &paint(&ball, BLUE), SmoothBoolOp::Difference, 0.2, 0.15, 3).unwrap();
    assert!(corners(&cut).any(|(_, c)| near(c, BLUE)), "a painted cutter paints the hollow");
}

#[test]
fn unpainted_inputs_give_an_unpainted_result_without_materials() {
    let (cube, ball) = cube_and_ball();
    for op in [SmoothBoolOp::Union, SmoothBoolOp::Difference, SmoothBoolOp::Intersection] {
        let out = smooth_boolean(&cube, &ball, op, 0.2, 0.15, 3).unwrap();
        assert!(out.faces.iter().all(|f| f.colors.is_empty() && f.mat_id == 0), "{op:?}");
        assert!(out.materials.is_empty(), "{op:?}");
        let glb = write_glb_bytes(&out, true).expect("glb");
        assert!(!String::from_utf8_lossy(&glb).contains("COLOR_0"), "{op:?}");
    }
}

/// Material name of every face, with the mean of its corners.
fn face_mats(m: &PolyMesh) -> impl Iterator<Item = (Vec3, &str)> + '_ {
    m.faces.iter().map(|f| {
        let mid = f.verts.iter().fold(Vec3::ZERO, |s, &v| s + m.verts[v]) * (1.0 / f.verts.len() as f64);
        (mid, m.materials[f.mat_id as usize].name.as_str())
    })
}

#[test]
fn every_material_survives_a_chain_of_blends() {
    let (cube, ball) = cube_and_ball();
    let mut side = make_sphere(1.2, 28, 18, 4);
    side.translate(Vec3::new(2.4, 0.0, -0.5));
    let one = smooth_boolean(&with_mat(cube, "skin", RED), &with_mat(ball, "sleeve", BLUE), SmoothBoolOp::Union, 0.3, 0.15, 3).unwrap();
    let two = smooth_boolean(&one, &with_mat(side, "skin", RED), SmoothBoolOp::Union, 0.3, 0.15, 5).unwrap();
    assert_watertight(&two);
    let names: Vec<_> = two.materials.iter().map(|m| m.name.as_str()).collect();
    assert_eq!(names, ["skin", "sleeve"], "equal materials share a slot");
    for (p, name) in face_mats(&two) {
        if p.z > 3.0 {
            assert_eq!(name, "sleeve", "{p:?}");
        } else if p.z < 1.0 {
            assert_eq!(name, "skin", "{p:?}");
        }
    }
}

#[test]
fn a_plain_body_keeps_the_default_material_and_a_plain_tool_takes_the_look_of_the_body() {
    let (cube, ball) = cube_and_ball();
    let out = smooth_boolean(&cube, &with_mat(ball.clone(), "blue", BLUE), SmoothBoolOp::Union, 0.3, 0.15, 3).unwrap();
    assert!(face_mats(&out).all(|(p, name)| if p.z > 3.0 { name == "blue" } else { p.z > 1.0 || name == "default" }));
    let out = smooth_boolean(&with_mat(cube, "red", RED), &ball, SmoothBoolOp::Difference, 0.3, 0.15, 3).unwrap();
    assert!(face_mats(&out).all(|(_, name)| name == "red"));
}

/// The border between two materials follows the middle of the blend instead of stepping along
/// the cells of the grid.
#[test]
fn the_border_between_two_materials_is_smooth() {
    let cube = make_box(6.0, 6.0, 2.0, 1);
    let mut ball = make_sphere(1.5, 48, 32, 2);
    ball.translate(Vec3::new(0.0, 0.0, 1.4));
    let h = 0.2;
    let out = smooth_boolean(&with_mat(cube, "red", RED), &with_mat(ball, "blue", BLUE), SmoothBoolOp::Union, 0.35, h, 3).unwrap();
    assert_watertight(&out);
    // Vertices shared by faces of both materials, by distance from the axis.
    let mut mats = vec![[false; 2]; out.verts.len()];
    for f in &out.faces {
        for &v in &f.verts {
            mats[v][f.mat_id as usize] = true;
        }
    }
    let radii: Vec<f64> = (0..out.verts.len())
        .filter(|&v| mats[v] == [true, true])
        .map(|v| out.verts[v].x.hypot(out.verts[v].y))
        .collect();
    let (lo, hi) = radii.iter().fold((f64::MAX, 0.0f64), |(lo, hi), &r| (lo.min(r), hi.max(r)));
    assert!(radii.len() > 30 && hi - lo < 0.25 * h, "{} border vertices, radius {lo:.3}..{hi:.3}", radii.len());
}

#[test]
fn faces_keep_the_tags_of_the_nearest_input_face() {
    let (cube, ball) = cube_and_ball();
    let out = smooth_boolean(&cube, &ball, SmoothBoolOp::Union, 0.3, 0.15, 3).unwrap();
    let bottom: Vec<_> = out.faces.iter().filter(|f| f.has_tag("bottom")).collect();
    assert!(!bottom.is_empty());
    assert!(bottom.iter().all(|f| f.verts.iter().all(|&v| out.verts[v].z < -1.5)));
    assert!(out.faces.iter().any(|f| f.has_tag("smooth")));
}

#[test]
fn the_preview_shows_the_colors_of_a_blend() {
    let (cube, ball) = cube_and_ball();
    let out = smooth_boolean(&paint(&cube, RED), &paint(&ball, BLUE), SmoothBoolOp::Union, 0.3, 0.15, 3).unwrap();
    let count = |m: &PolyMesh, test: fn(&[u8]) -> bool| {
        let (_, _, rgb) = support::decode_png_rgb(&render_view_png_bytes(m, 200, "front").expect("render"));
        rgb.chunks_exact(3).filter(|px| test(px)).count()
    };
    let red = |px: &[u8]| px[0] > 90 && px[1] < 70 && px[2] < 70;
    let blue = |px: &[u8]| px[2] > 170 && px[0] < 110 && px[1] < 125;
    let mixed = |px: &[u8]| px[0].min(px[2]) > px[1].saturating_add(15) && px[0].abs_diff(px[2]) < 90;
    let (reds, blues, mixes) = (count(&out, red), count(&out, blue), count(&out, mixed));
    assert!(reds > 2000 && blues > 500 && mixes > 50, "red {reds}, blue {blues}, mixed {mixes}");
    let plain = smooth_boolean(&cube, &ball, SmoothBoolOp::Union, 0.3, 0.15, 3).unwrap();
    assert_eq!((count(&plain, red), count(&plain, blue), count(&plain, mixed)), (0, 0, 0));
}
