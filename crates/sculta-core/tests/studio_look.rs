//! The opt-in look of previews: soft light, glow and background.

mod support;

use sculta_core::math::Vec3;
use sculta_core::mesh::{Material, PolyMesh};
use sculta_core::primitives::{make_box, make_icosphere};
use sculta_core::render::{render_view_png_bytes, render_view_png_with_options, Look, PreviewOptions, RenderMode};

const SIZE: usize = 256;

fn paint(mut m: PolyMesh, name: &str, emissive_strength: f32) -> PolyMesh {
    let color = [0.8, 0.8, 0.8, 1.0];
    let glow = if emissive_strength > 0.0 { [0.2, 0.6, 1.0] } else { [0.0; 3] };
    m.materials = vec![Material { name: name.into(), color, emissive: glow, emissive_strength, ..Material::default() }];
    m
}

fn at(mut m: PolyMesh, to: Vec3) -> PolyMesh {
    m.verts.iter_mut().for_each(|v| *v += to);
    m
}

fn ball(r: f64, to: Vec3) -> PolyMesh {
    at(make_icosphere(r, 4, 1), to)
}

fn block(x: f64, y: f64, z: f64, to: Vec3) -> PolyMesh {
    at(make_box(x, y, z, 1), to)
}

/// A lamp between two posts that keep the frame the same.
fn lamp(strength: f32, at: Vec3) -> PolyMesh {
    let mut m = paint(block(1.0, 1.0, 40.0, Vec3::new(-20.0, 0.0, 0.0)), "post", 0.0);
    m.append_mesh(&paint(block(1.0, 1.0, 40.0, Vec3::new(20.0, 0.0, 0.0)), "post", 0.0));
    m.append_mesh(&paint(block(8.0, 1.0, 8.0, Vec3::ZERO), "shade", 0.0));
    m.append_mesh(&paint(ball(3.0, at), "lamp", strength));
    m
}

fn picture(m: &PolyMesh, view: &str, look: Look) -> Vec<[f64; 3]> {
    let options = PreviewOptions { look, hide_labels: true, ..PreviewOptions::default() };
    let png = render_view_png_with_options(m, SIZE, view, options).expect("render");
    let (w, h, rgb) = support::decode_png_rgb(&png);
    assert_eq!((w, h), (SIZE as u32, SIZE as u32));
    rgb.chunks_exact(3).map(|p| [p[0], p[1], p[2]].map(f64::from)).collect()
}

fn linear(c: f64) -> f64 {
    let c = c / 255.0;
    if c <= 0.04045 { c / 12.92 } else { ((c + 0.055) / 1.055).powf(2.4) }
}

/// The light in the blue channel of a ring around the middle.
fn halo(p: &[[f64; 3]], near: f64, far: f64) -> f64 {
    let mid = SIZE as f64 / 2.0;
    let of = |i: usize| ((i % SIZE) as f64 + 0.5 - mid).hypot((i / SIZE) as f64 + 0.5 - mid);
    let ring: Vec<f64> = (0..p.len()).filter(|&i| (near..far).contains(&of(i))).map(|i| linear(p[i][2])).collect();
    ring.iter().sum::<f64>() / ring.len() as f64
}

const BLACK: Look = Look { soft: false, bloom: 0.0, background: Some([0.0; 3]), lines: None };
const IN_FRONT: Vec3 = Vec3 { x: 0.0, y: -10.0, z: 0.0 };

#[test]
fn glow_grows_with_the_strength_and_with_bloom() {
    let glow = |strength: f32, bloom: f32| halo(&picture(&lamp(strength, IN_FRONT), "front", Look { bloom, ..BLACK }), 40.0, 60.0);
    let (none, one, two, four) = (glow(1.0, 0.0), glow(1.0, 1.0), glow(2.0, 1.0), glow(4.0, 1.0));
    assert_eq!(none, 0.0);
    assert!(one > 5e-4, "{one}");
    assert!((two / one - 2.0).abs() < 0.2, "{one} {two}");
    assert!((four / two - 2.0).abs() < 0.2, "{two} {four}");
    assert!((glow(2.0, 2.0) / four - 1.0).abs() < 0.02);
}

#[test]
fn what_hides_a_lamp_hides_its_glow() {
    let look = Look { bloom: 1.0, ..BLACK };
    let behind = lamp(4.0, Vec3::new(0.0, 10.0, 0.0));
    assert_eq!(halo(&picture(&behind, "front", look), 40.0, 60.0), 0.0);
    assert!(halo(&picture(&behind, "back", look), 40.0, 60.0) > 1e-3);
}

#[test]
fn a_look_changes_nothing_else() {
    let m = lamp(4.0, IN_FRONT);
    let dull = lamp(0.0, IN_FRONT);
    for view in ["quad", "iso"] {
        let plain = render_view_png_bytes(&m, SIZE, view).expect("render");
        let dull_plain = render_view_png_bytes(&dull, SIZE, view).expect("render");
        let with = |m: &PolyMesh, look, mode| {
            render_view_png_with_options(m, SIZE, view, PreviewOptions { look, mode, ..PreviewOptions::default() }).expect("render")
        };
        let full = Look { soft: true, bloom: 1.0, background: Some([0.1, 0.1, 0.2]), lines: Some(true) };
        let styled = with(&m, full, RenderMode::Shaded);
        assert!(styled != plain);
        assert!(styled == with(&m, full, RenderMode::Shaded), "the same input gives the same picture");
        assert!(plain == render_view_png_bytes(&m, SIZE, view).expect("render"), "nothing is left over for the next render");
        assert!(dull_plain == with(&dull, Look { bloom: 1.0, ..Look::default() }, RenderMode::Shaded), "nothing here glows");
        assert!(with(&m, Look::default(), RenderMode::Wire) == with(&m, full, RenderMode::Wire), "diagnostic modes stay plain");
    }
}

/// A ball above a floor, seen from above. The brightness over the floor, sorted.
fn floor(scale: f64, look: Look) -> Vec<f64> {
    let mut m = paint(block(60.0, 60.0, 2.0, Vec3::new(0.0, 0.0, -13.0)), "floor", 0.0);
    m.append_mesh(&paint(ball(8.0, Vec3::ZERO), "ball", 0.0));
    m.verts.iter_mut().for_each(|v| *v = *v * scale);
    let p = picture(&m, "top", look);
    // Leave out the ball in the middle and the border around the floor.
    let mid = SIZE as f64 / 2.0;
    let mut light: Vec<f64> = (0..p.len())
        .filter_map(|i| {
            let (x, y) = ((i % SIZE) as f64 + 0.5 - mid, (i / SIZE) as f64 + 0.5 - mid);
            (x.hypot(y) > 45.0 && x.abs().max(y.abs()) < 85.0).then_some(p[i][1])
        })
        .collect();
    light.sort_by(f64::total_cmp);
    light
}

#[test]
fn soft_light_casts_shadows_with_soft_borders() {
    let hard = floor(1.0, Look::default());
    assert!(hard[hard.len() - 1] - hard[0] < 12.0, "the studio lights cast no shadows");
    let soft = floor(1.0, Look { soft: true, ..Look::default() });
    let (dark, bright) = (soft[soft.len() / 200], soft[soft.len() * 9 / 10]);
    assert!(bright - dark > 25.0, "{dark} {bright}");
    // Between dark and bright lies a wide border, without a gap in the shades.
    let between = soft.iter().filter(|&&l| (dark + 4.0..bright - 4.0).contains(&l)).count();
    assert!(between > soft.len() / 10, "{between} of {}", soft.len());
    let gap = soft.windows(2).map(|w| w[1] - w[0]).fold(0.0, f64::max);
    assert!(gap <= 6.0, "{gap}");
}

#[test]
fn soft_light_does_not_depend_on_the_unit() {
    let look = Look { soft: true, ..Look::default() };
    let normal = floor(1.0, look);
    for scale in [1e-3, 1e3] {
        let off = floor(scale, look).iter().zip(&normal).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
        assert!(off <= 3.0, "{scale}: {off}");
    }
}

#[test]
fn a_ball_lit_softly_has_no_speckles() {
    let p = picture(&paint(ball(10.0, Vec3::ZERO), "ball", 0.0), "front", Look { soft: true, ..Look::default() });
    for y in SIZE / 2 - 50..SIZE / 2 + 50 {
        for x in SIZE / 2 - 50..SIZE / 2 + 50 {
            let at = |x: usize, y: usize| p[y * SIZE + x][1];
            let around = (at(x - 1, y) + at(x + 1, y) + at(x, y - 1) + at(x, y + 1)) / 4.0;
            assert!((at(x, y) - around).abs() < 6.0, "({x}, {y}): {} in {around}", at(x, y));
        }
    }
}

#[test]
fn glow_brings_its_own_opacity_to_a_transparent_picture() {
    let options = PreviewOptions {
        look: Look { soft: true, bloom: 1.0, ..Look::default() },
        transparent: true,
        hide_labels: true,
        ..PreviewOptions::default()
    };
    let png = render_view_png_with_options(&lamp(4.0, IN_FRONT), SIZE, "front", options).expect("render");
    let (_, _, channels, p) = support::decode_png(&png);
    assert_eq!(channels, 4);
    let px = |x: usize, y: usize| &p[(y * SIZE + x) * 4..][..4];
    let mid = SIZE / 2;
    assert_eq!(px(mid, mid)[3], 255, "the lamp");
    assert_eq!(px(2, 2)[3], 0, "far from it");
    let glow = px(mid + 32, mid);
    assert!((20..220).contains(&glow[3]) && glow[2] > 200 && glow[0] < 160, "{glow:?}");
}

#[test]
fn hidden_and_missing_geometry_is_fine() {
    let look = Look { soft: true, bloom: 1.0, ..Look::default() };
    let mut flat = PolyMesh::new();
    flat.verts = vec![Vec3::ZERO, Vec3::X, Vec3::Z];
    flat.add_face(vec![0, 1, 2], 1, None);
    for m in [PolyMesh::new(), flat] {
        for view in ["front", "quad"] {
            let options = PreviewOptions { look, transparent: true, ..PreviewOptions::default() };
            // The same answer as without a look: a picture, or the same error.
            let plain = render_view_png_with_options(&m, SIZE, view, PreviewOptions::default());
            assert_eq!(render_view_png_with_options(&m, SIZE, view, options).is_ok(), plain.is_ok());
        }
    }
}
