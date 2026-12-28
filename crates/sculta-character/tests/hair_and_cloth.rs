//! Hair, creases and hanging cloth as scripts use them: closed, repeatable, and where they belong.

use sculta_core::boolean::{check_self_intersections, OverlapCheck};
use sculta_core::deform::SurfaceQuery;
use sculta_core::math::Vec3;
use sculta_core::mesh::PolyMesh;
use sculta_core::{MeshInvariants, Scene};
use sculta_lang::{eval_script, Dialect};

/// A ball for a head, and three guides from the top over its front to below its middle.
const HEAD: &str = r#"
head = sphere(20, segs=48, rings=32)
def g(a) = [(2*sin(a), -2*cos(a), 20), (14*sin(a), -14*cos(a), 14.5), (20.3*sin(a), -20.3*cos(a), 0), (21*sin(a), -21*cos(a), -14)]
_guides = [g(-0.8), g(0), g(0.8)]
"#;
/// A thin sleeve around an elbow that is bent by 90 degrees.
const SLEEVE: &str = r#"
rig = skeleton([("upper",(0,0,0)), ("fore","upper",(30,0,0)), ("hand","fore",(60,0,0),(68,0,0))]) | turn("fore", (0,0,-90))
_bend = [joint(rig, "upper"), joint(rig, "fore"), joint(rig, "hand")]
plain = cyl(9, 60, segs=64) | cut(cyl(8, 70, segs=64)) | rot(0, 90, 0) | move(30, 0, 0) | pose(rig)
"#;

fn eval(script: &str) -> Result<Scene, String> {
    let mut scene = Scene::new();
    scene.strict_manifold = true;
    eval_script(&mut scene, Dialect::Pipe, script).map(|_| scene)
}

fn part(scene: &Scene, name: &str) -> PolyMesh {
    PolyMesh::clone(scene.get_part(name).unwrap_or_else(|e| panic!("{e}")))
}

fn run(script: &str) -> PolyMesh {
    part(&eval(script).unwrap_or_else(|e| panic!("{e}\n{script}")), "p")
}

fn error(script: &str) -> String {
    match eval(script) {
        Err(e) => e,
        Ok(_) => panic!("must fail: {script}"),
    }
}

fn assert_sound(m: &PolyMesh, what: &str) -> MeshInvariants {
    let inv = MeshInvariants::compute(m);
    assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0, "{what}: {inv:?}");
    assert_eq!(check_self_intersections(m, u64::MAX), OverlapCheck::Clear, "{what}: runs through itself");
    inv
}

fn hair(args: &str) -> PolyMesh {
    run(&format!("{HEAD}p = head | hair(_guides, {args})"))
}

#[test]
fn hair_is_one_closed_part_for_any_seed_and_count() {
    for seed in 0..6 {
        for count in [1, 7, 24] {
            let what = format!("{count} locks, seed {seed}");
            assert_sound(&hair(&format!("count={count}, seed={seed}, clump=0.8")), &what);
        }
    }
}

#[test]
fn the_same_seed_gives_the_same_hair() {
    let verts = |seed: u32| hair(&format!("seed={seed}")).verts;
    assert_eq!(verts(3), verts(3));
    assert_ne!(verts(3), verts(4));
}

#[test]
fn hair_lies_on_the_scalp() {
    let m = hair("count=16, thickness=2, seed=2");
    let mut near = 0;
    for v in m.verts.iter().filter(|v| v.z > 0.0) {
        let above = v.len() - 20.0;
        assert!((-3.0..5.0).contains(&above), "{v:?} is {above} above the scalp");
        near += usize::from(above < 1.0);
    }
    assert!(near > 200, "the inner side touches the scalp: {near}");
}

#[test]
fn length_and_clump_do_what_they_say() {
    let lowest = |m: &PolyMesh| MeshInvariants::compute(m).bbox_min[2];
    let (short, long) = (lowest(&hair("length=0.6, vary=0")), lowest(&hair("length=1.2, vary=0")));
    assert!(short > 0.0 && long < -18.0, "{short} {long}");
    // How wide the ends of all locks are spread when they belong to one clump.
    let spread = |clump: f64| {
        let m = hair(&format!("clump={clump}, clumps=1, vary=0"));
        let xs = m.verts.iter().filter(|v| v.z < -12.0).map(|v| v.x);
        xs.clone().fold(f64::MIN, f64::max) - xs.fold(f64::MAX, f64::min)
    };
    assert!(spread(1.0) < 0.4 * spread(0.0), "{} {}", spread(1.0), spread(0.0));
}

#[test]
fn one_guide_makes_one_lock_and_hair_leaves_the_head_alone() {
    let scene = eval(&format!("{HEAD}hair = head | hair(g(0)) | mat(\"hair\", color=(0.2, 0.1, 0.1))")).expect("script");
    assert_eq!(MeshInvariants::compute(&part(&scene, "hair")).components, 1);
    assert!(scene.consumed_helper_names().is_empty(), "the head is not a helper of the hair");
}

#[test]
fn hair_says_what_is_wrong() {
    for (args, says) in [
        ("[]", "at least one guide"),
        ("[(0,0,20)]", "list of guide curves"),
        ("[[(0,0,20), (0,0,20)]]", "two different points"),
        ("_guides, count=0", "at least 1"),
        ("_guides, count=2.5", "whole number"),
        ("_guides, length=0", "above 0"),
        ("[g(0), g(1)], closed=true", "3 or more"),
        ("_guides, wide=3", "width"),
    ] {
        let e = error(&format!("{HEAD}p = head | hair({args})"));
        assert!(e.contains(says), "{args}: {e}");
    }
}

#[test]
fn creases_press_into_a_thin_sleeve_without_breaking_it() {
    let plain = run(&format!("{SLEEVE}p = plain"));
    let flat = SurfaceQuery::build(&plain).expect("surface");
    let before = MeshInvariants::compute(&plain).volume;
    for seed in 0..5 {
        let m = run(&format!("{SLEEVE}p = plain | creases(_bend, depth=1.5, seed={seed})"));
        let inv = assert_sound(&m, &format!("seed {seed}"));
        assert_eq!(inv.genus, 1, "still open at both ends");
        // Both sides move alike, so the cloth keeps its thickness, and thereby its volume.
        assert!((inv.volume / before - 1.0).abs() < 0.08, "{} of {before}", inv.volume);
        let deepest = m.verts.iter().map(|&v| (v - flat.closest_point(v).0).len()).fold(0.0, f64::max);
        assert!((0.6..1.7).contains(&deepest), "{deepest} deep");
    }
}

#[test]
fn creases_stay_near_the_bend_and_off_other_faces() {
    let ends = |m: &PolyMesh| m.verts.iter().filter(|v| v.x < 1.0).count();
    let (plain, m) = (run(&format!("{SLEEVE}p = plain")), run(&format!("{SLEEVE}p = plain | creases(_bend, reach=12)")));
    assert_eq!(ends(&plain), ends(&m));
    // With only the tagged half free, all corners of the other half stay on the plain sleeve.
    let half = |z: f64| {
        let m = run(&format!("{SLEEVE}p = plain | imprint(rect2d(200, 200), dir=top, tag=\"upper\") | creases(_bend, faces=\"upper\", seed=1)"));
        let flat = SurfaceQuery::build(&plain).expect("surface");
        m.verts.iter().filter(|v| v.z * z > 0.5).map(|&v| (v - flat.closest_point(v).0).len()).fold(0.0, f64::max)
    };
    assert!(half(1.0) > 0.4 && half(-1.0) < 0.05, "{} {}", half(1.0), half(-1.0));
}

#[test]
fn creases_leave_a_body_beside_the_elbow_alone() {
    // An arm bent like a hook, with its elbow close to the trunk it grows from.
    let body = "body = sweep(circle2d(8, segs=32), [(0,0,-30), (0,0,30)]) | smooth_add(sweep(circle2d(4, segs=32), bezier([(0,0,20), (18,0,20), (19,0,14), (18,0,0)], segs=16)) | smooth_add(sweep(circle2d(4, segs=32), [(18,0,0), (18,-22,0)], cap=\"round\"), 1), 2)\n";
    let plain = run(&format!("{body}p = body"));
    let m = run(&format!("{body}p = body | creases([(18,0,16), (18,0,0), (18,-22,0)], depth=0.8, reach=16)"));
    assert_sound(&m, "body");
    let flat = SurfaceQuery::build(&plain).expect("surface");
    let deepest = |on: fn(&Vec3) -> bool| m.verts.iter().filter(|v| on(v)).map(|&v| (v - flat.closest_point(v).0).len()).fold(0.0, f64::max);
    let (trunk, arm) = (deepest(|v| v.x < 9.0 && v.z < 8.0), deepest(|v| v.x > 13.0));
    assert!(arm > 0.35 && trunk < 0.03, "{arm} {trunk}");
}

#[test]
fn a_finely_sided_sleeve_does_not_break_into_needles() {
    let m = run(&format!("{SLEEVE}p = plain"));
    assert!(m.faces.len() < 16_000, "posed: {} faces", m.faces.len());
    let m = run(&format!("{SLEEVE}p = plain | creases(_bend)"));
    assert!(m.faces.len() < 45_000, "creased: {} faces", m.faces.len());
}

#[test]
fn creases_say_what_is_wrong() {
    for (args, says) in [
        ("", "which bend"),
        ("[(0,0,0), (30,0,0)]", "three points"),
        ("[(0,0,0), (30,0,0), (60,0,0)]", "straight"),
        ("[(0,0,0), (0,0,0), (60,0,0)]", "three different points"),
        ("_bend, depth=0", "above 0"),
    ] {
        let e = error(&format!("{SLEEVE}p = plain | creases({args})"));
        assert!(e.contains(says), "{args}: {e}");
    }
}

/// A ring of points around a body.
const RING: &str = "body = sphere(10, segs=48, rings=32) | scale(1.2, 1, 2) | move(0, 0, 40)\n_ring = [(13*sin(2*pi*i/12), -11*cos(2*pi*i/12), 46) for i in range(12)]\n";

#[test]
fn cloth_hangs_in_folds_and_keeps_off_the_body() {
    for seed in 0..5 {
        let scene = eval(&format!("{RING}p = _ring | drape(25, folds=10, thickness=0.6, gap=0.3, over=body, seed={seed}, closed=true)")).expect("script");
        let m = part(&scene, "p");
        let inv = assert_sound(&m, &format!("seed {seed}"));
        assert_eq!((inv.genus, inv.components), (1, 1), "a tube");
        assert!((inv.bbox_min[2] - 21.0).abs() < 0.6, "hangs 25 down from 46: {}", inv.bbox_min[2]);
        let body = SurfaceQuery::build(&part(&scene, "body")).expect("surface");
        for &v in m.verts.iter().filter(|v| v.z < 44.0) {
            let (foot, n) = body.closest_point(v);
            assert!((v - foot).dot(n) > 0.0, "seed {seed}: {v:?} lies inside the body");
        }
        // The hem is wavy, the top is not.
        let far = |lo: f64, hi: f64| {
            let r = m.verts.iter().filter(|v| (lo..hi).contains(&v.z)).map(|v| (v.x / 13.0).hypot(v.y / 11.0));
            r.clone().fold(f64::MIN, f64::max) - r.fold(f64::MAX, f64::min)
        };
        assert!(far(20.0, 22.0) > 2.0 * far(45.0, 47.0), "{} {}", far(20.0, 22.0), far(45.0, 47.0));
    }
}

#[test]
fn an_open_line_makes_a_panel_and_a_closed_one_a_tube() {
    let panel = run("p = [(0,0,30), (20,0,30)] | drape(30, folds=4)");
    assert_eq!(assert_sound(&panel, "panel").genus, 0);
    // A line that comes back to its first point is closed without saying so.
    let tube = run(&format!("{RING}p = [(13*sin(2*pi*i/12), -11*cos(2*pi*i/12), 46) for i in range(13)] | drape(20)"));
    assert_eq!(assert_sound(&tube, "tube").genus, 1);
    let blown = run("p = [(0,0,30), (20,0,30)] | drape(30, folds=0, dir=(0, 1, -1), thickness=0.5)");
    let inv = MeshInvariants::compute(&blown);
    assert!(inv.bbox_max[1] > 21.0 && inv.bbox_min[2] > 8.0, "{inv:?}");
}

#[test]
fn folds_that_do_not_fit_get_shallower_with_a_warning_or_fail() {
    let script = format!("{RING}p = _ring | drape(25, folds=14, depth=6, thickness=1, closed=true)");
    let mut scene = Scene::new();
    let warnings = eval_script(&mut scene, Dialect::Pipe, &script).expect("script").warnings;
    assert_sound(&part(&scene, "p"), "eased");
    assert!(warnings.iter().any(|w| w.contains("would run into each other")), "{warnings:?}");
    for (args, says) in [("", "how long"), ("0", "above 0"), ("20, flare=89", "flare"), ("20, folds=100, thickness=3", "fewer folds")] {
        let e = error(&format!("{RING}p = _ring | drape({args})"));
        assert!(e.contains(says), "{args}: {e}");
    }
    assert!(error("p = box(1,1,1) | drape(3)").contains("the line the cloth hangs from"));
}

#[test]
fn names_stay_free_for_scripts() {
    // Older scripts may have parts or macros with these names.
    let m = run("def hair(x) = box(x, x, x)\ndrape = 2\ncreases = hair(drape)\np = creases");
    assert!((MeshInvariants::compute(&m).volume - 8.0).abs() < 1e-9);
}

#[test]
fn a_moved_bend_moves_its_creases() {
    let at = Vec3::new(5.0, -3.0, 2.0);
    let here = run(&format!("{SLEEVE}p = plain | creases(_bend, seed=2)"));
    let there = run(&format!("{SLEEVE}p = plain | move(5, -3, 2) | creases([(p[0]+5, p[1]-3, p[2]+2) for p in _bend], seed=2)"));
    let (a, b) = (MeshInvariants::compute(&here), MeshInvariants::compute(&there));
    assert!((a.volume - b.volume).abs() < 1e-3 * a.volume);
    assert!((a.bbox_min[0] + at.x - b.bbox_min[0]).abs() < 0.05);
}
