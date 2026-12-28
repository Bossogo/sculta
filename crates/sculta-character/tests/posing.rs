//! Skeletons as scripts use them: bodies follow a pose, stay closed and never run through themselves.

use sculta_core::boolean::{check_self_intersections, OverlapCheck};
use sculta_core::math::Vec3;
use sculta_core::mesh::PolyMesh;
use sculta_core::{MeshInvariants, Scene};
use sculta_lang::{eval_script, Dialect};

/// A straight arm along X with an elbow at 45 and a wrist at 70, built without a ring at the elbow.
const ARM: &str = r#"
rig = skeleton([("chest",(0,0,0)), ("upper","chest",(20,0,0)), ("fore","upper",(45,0,0)), ("hand","fore",(70,0,0),(78,0,0))])
_arm = sweep(circle2d(5, segs=20), [(8,0,0),(74,0,0)], cap="round")
"#;

fn run(script: &str) -> Scene {
    let mut scene = Scene::new();
    scene.strict_manifold = true;
    eval_script(&mut scene, Dialect::Pipe, script).unwrap_or_else(|e| panic!("{e}\n{script}"));
    scene
}

fn arm(script: &str) -> PolyMesh {
    part(&run(&format!("{ARM}{script}")), "p")
}

fn part(scene: &Scene, name: &str) -> PolyMesh {
    PolyMesh::clone(scene.get_part(name).unwrap_or_else(|e| panic!("{e}")))
}

fn error(script: &str) -> String {
    let mut scene = Scene::new();
    match eval_script(&mut scene, Dialect::Pipe, &format!("{ARM}{script}")) {
        Err(e) => e,
        Ok(_) => panic!("must fail: {script}"),
    }
}

/// Closed, in one piece without holes through it, and not running through itself.
fn assert_sound(m: &PolyMesh, what: &str) -> MeshInvariants {
    let inv = MeshInvariants::compute(m);
    assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0, "{what}: {inv:?}");
    assert_eq!(check_self_intersections(m, u64::MAX), OverlapCheck::Clear, "{what}: runs through itself");
    inv
}

fn dist_to_segment(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let d = b - a;
    (p - a - d * ((p - a).dot(d) / d.len_sq()).clamp(0.0, 1.0)).len()
}

#[test]
fn an_elbow_stays_closed_and_as_thick_as_the_arm_at_every_angle() {
    let straight = MeshInvariants::compute(&arm("p = _arm")).volume;
    for deg in [15.0_f64, 40.0, 70.0, 90.0, 110.0, 130.0, 145.0] {
        for (axis, turn) in [("z", format!("(0,0,-{deg})")), ("y", format!("(0,{deg},0)")), ("both", format!("({},0,-{deg})", 0.4 * deg))] {
            let m = arm(&format!("p = _arm | pose(rig | turn(\"fore\", {turn}))"));
            let what = format!("{deg} degrees about {axis}");
            let inv = assert_sound(&m, &what);
            // The inside of a closed elbow has to go somewhere, but not much of it.
            assert!(inv.volume > 0.88 * straight && inv.volume < 1.01 * straight, "{what}: {} of {straight}", inv.volume);
            if axis == "both" {
                continue;
            }
            // Nothing bulges out: every point is within the radius of the bones, and the outside of
            // the elbow is as far from the joint as it was.
            let elbow = Vec3::new(45.0, 0.0, 0.0);
            let (s, c) = deg.to_radians().sin_cos();
            let along = if axis == "z" { Vec3::new(c, -s, 0.0) } else { Vec3::new(c, 0.0, -s) };
            let far = m.verts.iter().map(|&p| dist_to_segment(p, Vec3::ZERO, elbow).min(dist_to_segment(p, elbow, elbow + along * 40.0)));
            let far = far.fold(0.0, f64::max);
            assert!(far < 5.3, "{what}: bulges to {far}");
            let out = (Vec3::new(1.0, 0.0, 0.0) - along).normalized();
            let tip = m.verts.iter().map(|&p| (p - elbow).dot(out)).fold(0.0, f64::max);
            assert!(tip > 4.75, "{what}: the elbow is {tip} thick");
        }
    }
}

#[test]
fn angular_and_uneven_limbs_stay_closed_too() {
    for (name, limb) in [
        ("box", "box(66, 9, 7, at=(41,0,0))"),
        ("tapered", "sweep(circle2d(1, segs=24), bezier([(8,0,0),(30,2,1),(50,-1,0),(74,0,0)], segs=24), scales=[7,6,4,3], cap=\"round\")"),
        ("blended", "sweep(circle2d(1, segs=24), [(8,0,0),(74,0,0)], scales=[6,3.5], cap=\"round\") | smooth_add(sphere(5) | move(34,0,3), 2, voxel_size=0.7)"),
    ] {
        for deg in [35, 80, 120] {
            let m = arm(&format!("p = {limb} | pose(rig | turn(\"fore\", (0,0,{deg})) | turn(\"hand\", (0,30,0)))"));
            assert_sound(&m, &format!("{name} at {deg} degrees"));
        }
    }
}

#[test]
fn a_twist_runs_out_along_the_limb() {
    let m = arm("p = _arm | pose(rig | turn(\"fore\", 90, axis=(1,0,0)))");
    let inv = assert_sound(&m, "twist");
    assert!((inv.volume / MeshInvariants::compute(&arm("p = _arm")).volume - 1.0).abs() < 0.03, "{}", inv.volume);
    // The first corner of each round end tells how far it has turned.
    let rest = arm("p = _arm");
    let at = |x: f64| rest.verts.iter().position(|v| (v.x - x).abs() < 1e-9 && v.y > 4.0).unwrap_or_else(|| panic!("a ring at {x}"));
    assert!((m.verts[at(8.0)] - rest.verts[at(8.0)]).len() < 1e-6);
    let v = rest.verts[at(74.0)];
    assert!((m.verts[at(74.0)] - Vec3::new(v.x, -v.z, v.y)).len() < 1e-6);
}

#[test]
fn paint_materials_and_tags_stay_where_they_were() {
    let m = arm(
        r#"_l = box(37, 9, 7, at=(26.5,0,0)) | vcolor((0.8,0.1,0.1)) | mat("sleeve", (1,1,1))
_r = box(29, 9, 7, at=(59.5,0,0)) | vcolor((0.1,0.1,0.8)) | mat("skin", (1,1,1))
p = _l | add(_r) | pose(rig | turn("fore", (0,0,90)))"#,
    );
    assert_sound(&m, "painted");
    let names: Vec<&str> = m.materials.iter().map(|m| m.name.as_str()).collect();
    let (mut sleeve, mut skin) = (0, 0);
    for f in &m.faces {
        assert_eq!(f.colors.len(), f.verts.len());
        assert!(!f.tags.is_empty());
        let red = f.colors.iter().all(|c| (c[0] - 0.8).abs() < 1e-5 && c[2] < 0.2);
        let blue = f.colors.iter().all(|c| (c[2] - 0.8).abs() < 1e-5 && c[0] < 0.2);
        // The edge between them lies at the elbow and stays a clean line.
        match names[f.mat_id as usize] {
            "sleeve" => sleeve += usize::from(red),
            "skin" => skin += usize::from(blue),
            other => panic!("material {other}"),
        }
    }
    assert_eq!(sleeve + skin, m.faces.len());
    assert!(sleeve > 50 && skin > 50, "{sleeve} {skin}");
}

#[test]
fn the_rest_pose_changes_nothing_and_a_turned_root_moves_the_body_as_one() {
    let (rest, posed) = (arm("p = _arm"), arm("p = _arm | pose(rig)"));
    assert_eq!(rest.verts, posed.verts);
    assert_eq!(rest.faces.len(), posed.faces.len());
    let moved = arm("p = _arm | pose(rig | turn(\"chest\", (0,0,90), move=(1,2,3)))");
    assert_eq!(rest.faces.len(), moved.faces.len());
    for (a, b) in rest.verts.iter().zip(&moved.verts) {
        assert!((Vec3::new(1.0 - a.y, 2.0 + a.x, 3.0 + a.z) - *b).len() < 1e-9, "{a:?} {b:?}");
    }
}

/// A figure in one piece, arms and legs apart from the trunk.
const FIGURE: &str = r#"
rig = skeleton([
  ("hips",(0,0,96)), ("chest","hips",(0,0,116)), ("head","chest",(0,0,152),(0,0,176)),
  ("arm_l","chest",(16,0,140)), ("fore_l","arm_l",(36,0,122)), ("hand_l","fore_l",(54,0,106),(60,0,100)),
  ("arm_r","chest",(-16,0,140)), ("fore_r","arm_r",(-36,0,122)), ("hand_r","fore_r",(-54,0,106),(-60,0,100)),
  ("leg_l","hips",(9,0,92)), ("shin_l","leg_l",(11,0,50)), ("foot_l","shin_l",(12,0,8),(12,-12,4)),
  ("leg_r","hips",(-9,0,92)), ("shin_r","leg_r",(-11,0,50)), ("foot_r","shin_r",(-12,0,8),(-12,-12,4))])
def limb(path, a, b) = sweep(circle2d(1, segs=20), path, scales=[a, b], cap="round")
_trunk = sweep(ellipse2d(1, 0.7, segs=32), [(0,0,92),(0,0,112),(0,0,138)], scales=[14,12,16], cap="round")
_trunk = _trunk | smooth_add(limb([(0,0,140),(0,0,158)], 6, 5), 4, voxel_size=1.2) | smooth_add(sphere(12) | move(0,0,166), 3, voxel_size=1.2)
_arm = limb([(12,0,141),(36,0,122),(58,0,102)], 6, 3)
_leg = limb([(8.5,0,92),(11,0,50),(12,0,6)], 8.5, 4)
_body = _trunk | smooth_add(_arm | mirror(x), 4, voxel_size=1.2) | smooth_add(_leg | mirror(x), 3, voxel_size=1.2)
"#;

#[test]
fn a_whole_body_follows_its_pose() {
    let scene = run(&format!(
        r#"{FIGURE}
_pose = rig | turn("chest", (5,0,15)) | turn("head", (0,0,-40)) | turn("arm_r", (0,30,0)) | turn("fore_r", (0,0,-80))
_pose = _pose | reach("hand_l", (14,-26,146), bend=(1,0,-1)) | turn([("leg_l",(-60,0,0)), ("shin_l",(85,0,0)), ("leg_r",(15,0,0)), ("shin_r",(20,0,0))])
rest = _body
posed = _body | pose(_pose)
hand = sphere(1) | move(joint(_pose, "hand_l"))
foot = sphere(1) | move(joint(_pose, "foot_l"))"#
    ));
    let (rest, posed) = (part(&scene, "rest"), part(&scene, "posed"));
    let inv = assert_sound(&posed, "body");
    assert!((inv.volume / MeshInvariants::compute(&rest).volume - 1.0).abs() < 0.05, "{}", inv.volume);
    let center = |name: &str| {
        let m = part(&scene, name);
        m.verts.iter().fold(Vec3::ZERO, |s, &v| s + v) * (1.0 / m.verts.len() as f64)
    };
    assert!((center("hand") - Vec3::new(14.0, -26.0, 146.0)).len() < 1e-6, "{:?}", center("hand"));
    // The flesh is where the joints went (rings of the limbs are up to 7 apart), and no longer where
    // they were.
    let nearest = |p: Vec3| posed.verts.iter().map(|&v| (v - p).len()).fold(f64::INFINITY, f64::min);
    for (joint, was) in [("hand", Vec3::new(54.0, 0.0, 106.0)), ("foot", Vec3::new(12.0, 0.0, 8.0))] {
        assert!(nearest(center(joint)) < 7.0, "{joint}: {}", nearest(center(joint)));
        assert!(nearest(was) > 12.0, "{joint} left some behind");
    }
}

#[test]
fn a_turned_head_leaves_the_shoulders_alone() {
    let scene = run(&format!("{FIGURE}\nrest = _body\nposed = _body | pose(rig | turn(\"head\", (0,0,60)))"));
    let (rest, posed) = (part(&scene, "rest"), part(&scene, "posed"));
    let (s, c) = 60.0_f64.to_radians().sin_cos();
    for (a, b) in rest.verts.iter().zip(&posed.verts) {
        if a.z < 124.0 {
            assert!((*a - *b).len() < 1e-6, "{a:?} moved to {b:?}");
        } else if a.x.abs() > 16.0 {
            assert!((*a - *b).len() < 3.0, "{a:?} moved to {b:?}");
        } else if a.z > 160.0 {
            assert!((Vec3::new(c * a.x - s * a.y, s * a.x + c * a.y, a.z) - *b).len() < 1e-6, "{a:?} moved to {b:?}");
        }
    }
}

#[test]
fn a_rigid_part_moves_with_its_bone_and_keeps_its_shape() {
    let scene = run(&format!(
        r#"{ARM}
_pose = rig | turn("fore", (0,0,-90)) | turn("hand", (40,0,0))
rest = box(4, 20, 2, at=(74,0,0))
held = rest | attach(_pose, "hand")
from_origin = box(4, 20, 2, at=(4,0,0)) | attach(_pose, "hand", origin=true)"#
    ));
    let (rest, held, other) = (part(&scene, "rest"), part(&scene, "held"), part(&scene, "from_origin"));
    assert_eq!(rest.faces.len(), held.faces.len());
    for (i, a) in held.verts.iter().enumerate() {
        assert!((*a - other.verts[i]).len() < 1e-9);
        for (k, b) in held.verts.iter().enumerate() {
            assert!(((*a - *b).len() - (rest.verts[i] - rest.verts[k]).len()).abs() < 1e-9);
        }
    }
    // The hand points along -Y now, 25 below the elbow, and the blade 4 further.
    let center = held.verts.iter().fold(Vec3::ZERO, |s, &v| s + v) * (1.0 / held.verts.len() as f64);
    assert!((center - Vec3::new(45.0, -29.0, 0.0)).len() < 1e-9, "{center:?}");
}

#[test]
fn a_limb_can_name_its_bones() {
    // The arm lies next to the hip bone here. Alone, some of it would stay with the hip.
    let rig = r#"rig = skeleton([("hips",(0,0,0)), ("leg","hips",(6,0,0),(6,0,-40)), ("arm","hips",(12,0,40)), ("fore","arm",(12,0,20),(12,0,0))])
_arm = sweep(circle2d(3, segs=16), [(12,0,40),(12,0,-2)], cap="round")
"#;
    for bones in ["bones=\"arm\"", "bones=[\"arm\", \"fore\"]"] {
        let scene = run(&format!("{rig}p = _arm | pose(rig | turn(\"arm\", (0,-90,0)), {bones})"));
        // The whole arm lies along X now.
        let m = part(&scene, "p");
        assert_sound(&m, bones);
        assert!(m.verts.iter().all(|v| (v.z - 40.0).abs() < 3.001 && v.x > 8.9), "{bones}");
    }
}

#[test]
fn names_of_the_helpers_stay_free_for_macros_and_variables() {
    let scene = run("def joint(r) = sphere(r)\ndef pose(m, d) = m | move(d, 0, 0)\nreach = 3\nball = joint(2) | pose(reach)");
    let m = part(&scene, "ball");
    assert!(m.verts.iter().all(|v| v.x > 0.99 && v.x < 5.01));
}

#[test]
fn mistakes_say_what_to_change() {
    for (script, wanted) in [
        ("p = _arm | pose(rig | turn(\"elbow\", (0,0,9)))", "no bone 'elbow'; bones: chest, upper, fore, hand"),
        ("p = _arm | pose(_arm)", "expected a skeleton made with skeleton([...])"),
        ("p = _arm | turn(\"fore\", (0,0,9))", "expected a skeleton made with skeleton([...])"),
        ("p = rig | pose(_arm)", "works on a part"),
        ("p = _arm | pose(rig, bones=[])", "nothing to follow"),
        ("p = _arm | pose(rig | turn(\"fore\", 40))", "an angle needs an axis"),
        ("p = _arm | pose(rig | turn(\"fore\", (0,0,1), move=(1,0,0)))", "only the first bone 'chest' can move"),
        ("p = _arm | pose(rig | reach(\"hand\", (30,-20,0)))", "say which way 'fore' bends"),
        ("p = _arm | attach(rig)", "attach to which bone?"),
        ("s = skeleton([(\"a\",(0,0,0)), (\"b\",\"c\",(1,0,0))])", "no bone 'c'"),
        ("s = skeleton(3)", "expected a list of bones"),
        ("q = rig | joint(\"hand\")", "call it as joint(...)"),
        ("p = _arm | pose(rig, bone=\"fore\")", "unknown keyword argument 'bone'"),
    ] {
        let e = error(script);
        assert!(e.contains(wanted), "{script}: {e}");
    }
}

#[test]
fn a_target_out_of_reach_and_a_bend_too_sharp_are_reported() {
    for (script, wanted) in [
        ("p = _arm | pose(rig | reach(\"hand\", (20,-90,0), bend=(1,0,0)))", "'hand' stops 40.000 short of the target"),
        ("p = _arm | pose(rig | turn(\"fore\", (0,0,170)))", "'fore' bends by 170 degrees"),
    ] {
        let mut scene = Scene::new();
        let seen = eval_script(&mut scene, Dialect::Pipe, &format!("{ARM}{script}")).unwrap_or_else(|e| panic!("{e}"));
        assert!(seen.warnings.iter().any(|w| w.contains(wanted)), "{script}: {:?}", seen.warnings);
    }
}
