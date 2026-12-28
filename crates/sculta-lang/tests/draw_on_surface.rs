//! `imprint` with `dir=`, `at=`, `width=` or `color=` draws onto curved surfaces.

use sculta_core::mesh::PolyMesh;
use sculta_core::scene::Scene;
use sculta_lang::{eval_script, Dialect};

fn part(code: &str) -> PolyMesh {
    let mut s = Scene::new();
    s.strict_manifold = true;
    eval_script(&mut s, Dialect::Pipe, code).unwrap_or_else(|e| panic!("{e}\n{code}"));
    PolyMesh::clone(s.get_part("a").expect("a"))
}

fn error(code: &str) -> String {
    eval_script(&mut Scene::new(), Dialect::Pipe, code).expect_err(code)
}

/// The centers of the faces with a tag, and the area they cover seen from the front.
fn seen(m: &PolyMesh, tag: &str) -> (f64, Vec<[f64; 3]>) {
    let mut area = 0.0;
    let mut centers = Vec::new();
    for f in m.faces.iter().filter(|f| f.has_tag(tag)) {
        let p: Vec<_> = f.verts.iter().map(|&v| m.verts[v]).collect();
        assert_eq!(p.len(), 3);
        area += 0.5 * ((p[1].x - p[0].x) * (p[2].z - p[0].z) - (p[1].z - p[0].z) * (p[2].x - p[0].x)).abs();
        let c = (p[0] + p[1] + p[2]) * (1.0 / 3.0);
        centers.push([c.x, c.y, c.z]);
    }
    (area, centers)
}

#[test]
fn draws_from_a_direction_in_a_color() {
    let a = part(r#"a = sphere(10) | mat("skin", color=(0.9, 0.7, 0.6)) | imprint(rect2d(4, 2), at=(1, 0, 3), color=(0.1, 0.3, 0.8), tag="patch")"#);
    let (area, at) = seen(&a, "patch");
    assert!((area - 8.0).abs() < 0.03, "{area}");
    assert!(at.iter().all(|c| (c[0] - 1.0).abs() < 2.0 && c[1] < 0.0 && (c[2] - 3.0).abs() < 1.0));
    for f in &a.faces {
        let color = a.materials[f.mat_id as usize].color;
        assert_eq!(color, if f.has_tag("patch") { [0.1, 0.3, 0.8, 1.0] } else { [0.9, 0.7, 0.6, 1.0] });
        assert_eq!(f.has_tag("patch"), f.has_tag("imprint"));
    }
    // Looking from behind, right is -X.
    let (_, at) = seen(&part(r#"a = sphere(10) | imprint(circle2d(1, at=(5, 2)), dir="back", tag="p")"#), "p");
    assert!(!at.is_empty() && at.iter().all(|c| c[0] < -3.9 && c[1] > 0.0 && c[2] > 0.9));
    // From above, X is right and Y is up. Curves in space are seen from there as well.
    let (_, at) = seen(&part(r#"a = sphere(10) | imprint([(2, 1, 0), (6, 1, 9), (4, 5, -7)], closed=true, dir=(0, 0, 2), tag="p")"#), "p");
    assert!(!at.is_empty() && at.iter().all(|c| c[0] > 2.0 && c[0] < 6.0 && c[1] > 1.0 && c[2] > 0.0));
}

#[test]
fn a_tagged_area_limits_the_next_drawing_and_takes_materials() {
    let a = part(
        r#"a = sphere(10) | imprint(rect2d(6, 2), tag="eye", color=(1, 1, 1)) | imprint(circle2d(2, segs=64), faces="eye", tag="iris", color=(0.1, 0.4, 0.4)) | mat("glow", color=(0.2, 0.9, 0.9), emissive=(0.2, 0.9, 0.9), faces="iris")"#,
    );
    // What is left of a circle of radius 2 between z = -1 and z = 1.
    let (area, at) = seen(&a, "iris");
    let want = 4.0 * (std::f64::consts::PI / 6.0 + 3f64.sqrt() / 4.0) * 2.0;
    // Borders may cut corners by 0.15% of the size of a shape.
    assert!((area - want).abs() < 0.1, "{area} for {want}");
    assert!(at.iter().all(|c| c[2].abs() < 1.0));
    assert!(a.faces.iter().all(|f| (a.materials[f.mat_id as usize].name == "glow") == f.has_tag("iris")));
}

#[test]
fn colors_all_of_a_shape_in_a_hollow() {
    // The new corners of a smooth waist lie behind its old flat faces, which must not hide them.
    for z in [-1, 0, 1, 2] {
        let a = part(&format!(r#"a = revolve([(0,-10), (9,-10), (6.2,-4), (5,0), (6.2,4), (9,10), (0,10)], segs=24) | smooth(60) | imprint(circle2d(1.5, at=(0.4, {z}), segs=48), color=(1, 1, 0), tag="p")"#));
        let area = seen(&a, "p").0;
        assert!((area - 7.05).abs() < 0.05, "{area} at {z}");
    }
}

#[test]
fn strokes_and_text() {
    let line = |w: &str| seen(&part(&format!(r#"a = box(20, 20, 20) | imprint([(-4, 0), (0, 0), (4, 0)], width={w}, tag="p")"#)), "p").0;
    assert!((line("1") - (8.0 + std::f64::consts::PI / 4.0)).abs() < 0.03);
    assert!((line("[0, 1, 0]") - 4.0).abs() < 0.03);
    let ring = part(r#"a = box(20, 20, 20) | imprint([(-4, -4), (4, -4), (4, 4), (-4, 4), (-4, -4)], width=0.5, tag="p")"#);
    assert!((seen(&ring, "p").0 - 16.0).abs() < 0.05);
    let text = part(r#"a = sphere(10) | imprint(text("O", 6, 1), dir="front", tag="p")"#);
    let (area, at) = seen(&text, "p");
    assert!(area > 4.0 && at.iter().all(|c| c[0].hypot(c[2]) > 1.0), "the hole of the letter stays open");
}

#[test]
fn says_what_is_wrong() {
    let ball = "a = sphere(5) | imprint(";
    assert!(error(&format!("{ball}circle2d(1), at=(20, 0, 0), color=(1, 0, 0))")).contains("visible"));
    assert!(error(&format!("{ball}circle2d(1), dir=(0, 0, 0))")).contains("dir"));
    assert!(error(&format!("{ball}[(0, 0), (1, 1)], width=-1)")).contains("width"));
    assert!(error(&format!("{ball}[(0, 0), (1, 1)], width=[0, 0])")).contains("width"));
    assert!(error(&format!("{ball}[(0, 0), (1, 1)], color=(1, 0, 0))")).contains("width="));
}
