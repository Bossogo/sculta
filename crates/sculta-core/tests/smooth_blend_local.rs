//! Smooth blends re-mesh only where the two bodies meet, at the voxel size that was asked for.

use sculta_core::boolean::{boolean_op, check_self_intersections, BoolOp, OverlapCheck, SELF_INTERSECTION_BUDGET};
use sculta_core::math::Vec3;
use sculta_core::mesh::PolyMesh;
use sculta_core::primitives::{make_box, make_capsule, make_cylinder, make_icosphere, make_sphere, make_sweep, make_torus};
use sculta_core::sdf_blend::{smooth_boolean, SmoothBoolOp};
use sculta_core::MeshInvariants;

const OUT: u32 = 900;
const OPS: [SmoothBoolOp; 3] = [SmoothBoolOp::Union, SmoothBoolOp::Difference, SmoothBoolOp::Intersection];

fn at(mut m: PolyMesh, x: f64, y: f64, z: f64) -> PolyMesh {
    m.translate(Vec3::new(x, y, z));
    m
}

fn volume(m: &PolyMesh) -> f64 {
    m.signed_volume()
}

fn assert_solid(m: &PolyMesh, what: &str) {
    let inv = MeshInvariants::compute(m);
    assert!(inv.watertight && inv.non_manifold_edges == 0 && inv.boundary_edges == 0, "{what}: {inv:?}");
    assert!(volume(m) > 0.0, "{what}: volume {}", volume(m));
    // Without the certificates, so that the check really runs.
    let mut plain = PolyMesh::new();
    plain.verts.clone_from(&m.verts);
    plain.faces.clone_from(&m.faces);
    assert_eq!(check_self_intersections(&plain, SELF_INTERSECTION_BUDGET), OverlapCheck::Clear, "{what}: passes through itself");
}

/// Faces that still are the ones of an input.
fn kept(m: &PolyMesh) -> usize {
    m.faces.iter().filter(|f| f.op_id != OUT).count()
}

fn median(mut v: Vec<f64>) -> f64 {
    v.sort_by(f64::total_cmp);
    v[v.len() / 2]
}

/// The edge lengths of the blended faces.
fn blend_edges(m: &PolyMesh) -> Vec<f64> {
    let mut out = Vec::new();
    for f in m.faces.iter().filter(|f| f.op_id == OUT) {
        for (i, &v) in f.verts.iter().enumerate() {
            out.push((m.verts[v] - m.verts[f.verts[(i + 1) % f.verts.len()]]).len());
        }
    }
    out
}

#[test]
fn faces_away_from_the_blend_stay_exactly_as_they_were() {
    let bar = make_cylinder(1.0, 40.0, 24, 1);
    let bar = at(bar, 0.0, 0.0, 20.0);
    let ball = at(make_sphere(1.6, 24, 16, 2), 0.0, 0.0, 40.0);
    let out = smooth_boolean(&bar, &ball, SmoothBoolOp::Union, 0.5, 0.2, OUT).unwrap();
    assert_solid(&out, "bar and ball");

    // The far end of the bar, and the far side of the ball.
    let is_vert = |p: Vec3| out.verts.iter().any(|q| (*q - p).len() == 0.0);
    assert!(bar.verts.iter().filter(|v| v.z < 1.0).all(|&v| is_vert(v)));
    assert!(ball.verts.iter().filter(|v| v.z > 41.4).all(|&v| is_vert(v)));
    let cap = out.faces.iter().find(|f| f.verts.iter().all(|&v| out.verts[v].z < 1e-9)).expect("the cap of the bar");
    assert_eq!(cap.verts.len(), 24, "the cap is still one face");
    assert!(blend_edges(&out).len() > 200);
    assert!(out.faces.iter().filter(|f| f.op_id == OUT).all(|f| f.verts.iter().all(|&v| out.verts[v].z > 35.0)));
}

#[test]
fn voxel_size_is_the_size_of_the_blended_faces() {
    // Before, a grid of at most 96 cells spanned both bodies, however small the voxel size.
    let bar = make_cylinder(1.0, 200.0, 24, 1);
    let knob = at(make_sphere(0.9, 32, 20, 2), 1.0, 0.0, 30.0);
    for voxel in [0.3, 0.15, 0.08] {
        let out = smooth_boolean(&bar, &knob, SmoothBoolOp::Union, 0.4, voxel, OUT).unwrap();
        assert_solid(&out, "knob");
        let m = median(blend_edges(&out));
        assert!(m > 0.5 * voxel && m < 1.3 * voxel, "voxel size {voxel}, median edge {m}");
    }
}

#[test]
fn the_blend_is_where_the_formula_puts_it() {
    // Two balls, whose exact distances are known. `smin` with the band `k = 2 r`.
    let (r, c) = (0.5, Vec3::new(2.2, 0.0, 0.0));
    let k = 2.0 * r;
    let smin = |a: f64, b: f64| {
        let h = (0.5 + 0.5 * (b - a) / k).clamp(0.0, 1.0);
        b * (1.0 - h) + a * h - k * h * (1.0 - h)
    };
    let balls = |subdiv: usize| (make_icosphere(1.5, subdiv, 1), at(make_icosphere(1.2, subdiv, 2), c.x, c.y, c.z));
    let worst = |out: &PolyMesh, sign: f64| {
        out.verts
            .iter()
            .map(|&p| {
                let (a, b) = (p.len() - 1.5, (p - c).len() - 1.2);
                if sign > 0.0 { smin(a, b).abs() } else { smin(-a, b).abs() }
            })
            .fold(0.0, f64::max)
    };
    for (op, sign) in [(SmoothBoolOp::Union, 1.0), (SmoothBoolOp::Difference, -1.0)] {
        let (a, b) = balls(4);
        let out = smooth_boolean(&a, &b, op, r, 0.1, OUT).unwrap();
        assert_solid(&out, "balls");
        assert!(kept(&out) > 500, "{op:?} kept {}", kept(&out));
        assert!(worst(&out, sign) < 0.006, "{op:?} is off by {}", worst(&out, sign));
        // Coarse balls are smooth-shaded, and blend as the round shapes they stand for.
        let (a, b) = balls(2);
        let out = smooth_boolean(&a, &b, op, r, 0.1, OUT).unwrap();
        assert_solid(&out, "coarse balls");
        assert!(worst(&out, sign) < 0.03, "coarse {op:?} is off by {}", worst(&out, sign));
    }
}

#[test]
fn flat_faces_stay_flat_and_sharp_edges_stay_sharp() {
    let (cube, post) = (make_box(6.0, 6.0, 2.0, 1), at(make_cylinder(1.0, 4.0, 32, 2), 0.0, 0.0, 2.0));
    let out = smooth_boolean(&cube, &post, SmoothBoolOp::Union, 0.5, 0.15, OUT).unwrap();
    assert_solid(&out, "post on a slab");
    assert!(kept(&out) > 0);
    // Nothing on the outside of the slab moved.
    for v in &out.verts {
        assert!(v.x.abs() < 3.0 + 1e-9 && v.y.abs() < 3.0 + 1e-9 && v.z > -1.0 - 1e-9, "{v:?}");
        let from_post = v.x.hypot(v.y);
        if from_post > 2.2 && v.z > 0.0 && v.x.abs().max(v.y.abs()) < 2.99 {
            assert!((v.z - 1.0).abs() < 1e-9, "the top is still flat at {v:?}");
        }
    }
    // An edge that runs into the blend: a post on the rim of the slab.
    let rim = smooth_boolean(&cube, &at(post, 3.0, 0.0, 0.0), SmoothBoolOp::Union, 0.3, 0.1, OUT).unwrap();
    assert_solid(&rim, "post on the rim");
}

#[test]
fn a_rim_inside_the_blend_is_not_frayed() {
    // The rim of the disk is close enough to the rod to be re-meshed, but the blend hardly moves it.
    let disk = make_cylinder(2.0, 1.0, 64, 1);
    let rod = make_cylinder(1.0, 6.0, 40, 2);
    let out = smooth_boolean(&disk, &rod, SmoothBoolOp::Union, 0.55, 0.2, OUT).unwrap();
    assert_solid(&out, "disk on a rod");
    let rim: Vec<Vec3> = out.verts.iter().copied().filter(|v| v.x.hypot(v.y) > 1.9 && v.z.abs() > 0.45).collect();
    let on_it = rim.iter().filter(|v| (v.x.hypot(v.y) - 2.0).abs() < 0.03 && (v.z.abs() - 0.5).abs() < 0.03).count();
    assert!(rim.len() > 100 && on_it * 10 > rim.len() * 8, "{on_it} of {} points are on the rim", rim.len());
}

#[test]
fn volumes_bracket_the_plain_boolean() {
    let a = make_box(4.0, 4.0, 4.0, 1);
    let b = at(make_sphere(1.6, 40, 28, 2), 0.3, 0.2, 2.1);
    for (op, plain) in OPS.into_iter().zip([BoolOp::Union, BoolOp::Difference, BoolOp::Intersect]) {
        let sharp = volume(&boolean_op(&a, &b, plain, None, 5).unwrap());
        for r in [0.0, 0.1, 0.3] {
            let out = smooth_boolean(&a, &b, op, r, 0.12, OUT).unwrap();
            assert_solid(&out, "cube and ball");
            let v = volume(&out);
            // Fillets add material to a union and take it from the others.
            let gain = if op == SmoothBoolOp::Union { v - sharp } else { sharp - v };
            assert!(gain > -0.05 && gain < 0.05 + 12.0 * r * r, "{op:?} r={r}: {v} against {sharp}");
        }
    }
}

#[test]
fn bodies_apart_from_each_other_are_only_put_together() {
    let (a, b) = (make_box(2.0, 2.0, 2.0, 1), at(make_sphere(1.0, 16, 10, 2), 9.0, 0.0, 0.0));
    let both = smooth_boolean(&a, &b, SmoothBoolOp::Union, 0.3, 0.1, OUT).unwrap();
    assert_eq!((both.verts.len(), both.faces.len()), (a.verts.len() + b.verts.len(), a.faces.len() + b.faces.len()));
    let cut = smooth_boolean(&a, &b, SmoothBoolOp::Difference, 0.3, 0.1, OUT).unwrap();
    assert_eq!((cut.verts.len(), cut.faces.len()), (a.verts.len(), a.faces.len()));
    assert!((volume(&cut) - 8.0).abs() < 1e-9);
}

#[test]
fn a_body_inside_another_disappears_or_leaves_a_hollow() {
    let (a, b) = (make_box(6.0, 6.0, 6.0, 1), make_sphere(1.0, 24, 16, 2));
    let union = smooth_boolean(&a, &b, SmoothBoolOp::Union, 0.2, 0.1, OUT).unwrap();
    assert!((volume(&union) - 216.0).abs() < 1e-9 && union.faces.len() == 6);
    let common = smooth_boolean(&a, &b, SmoothBoolOp::Intersection, 0.2, 0.1, OUT).unwrap();
    assert!((volume(&common) - volume(&b)).abs() < 1e-9);
    let hollow = smooth_boolean(&a, &b, SmoothBoolOp::Difference, 0.2, 0.1, OUT).unwrap();
    assert!((volume(&hollow) - (216.0 - volume(&b))).abs() < 1e-9);
    // And nothing at all is an error, as before.
    assert!(smooth_boolean(&b, &a, SmoothBoolOp::Difference, 0.2, 0.1, OUT).is_err());
}

#[test]
fn bodies_that_are_not_clean_still_go_through_the_grid() {
    let ball = at(make_sphere(1.0, 20, 14, 2), 0.0, 0.0, 1.5);
    // Two boxes in one mesh that overlap, and a box turned inside out.
    let mut overlapping = make_box(2.0, 2.0, 2.0, 1);
    let second = at(make_box(2.0, 2.0, 2.0, 1), 0.7, 0.3, 0.2);
    let base = overlapping.verts.len();
    overlapping.verts.extend(&second.verts);
    overlapping.faces.extend(second.faces.iter().cloned().map(|mut f| {
        f.verts.iter_mut().for_each(|v| *v += base);
        f
    }));
    let mut inverted = make_box(2.0, 2.0, 2.0, 1);
    inverted.faces.iter_mut().for_each(|f| f.verts.reverse());
    for (name, body) in [("overlapping", overlapping), ("inverted", inverted)] {
        let out = smooth_boolean(&body, &ball, SmoothBoolOp::Union, 0.2, 0.1, OUT).unwrap();
        assert_solid(&out, name);
        assert_eq!(kept(&out), 0, "{name} is re-meshed as a whole");
    }
}

#[test]
fn results_do_not_depend_on_the_threads() {
    let a = make_sweep(&circle(1.0, 20), &[Vec3::ZERO, Vec3::new(2.0, 0.0, 6.0), Vec3::new(0.0, 3.0, 12.0)], false, 1).unwrap();
    let b = at(make_sphere(1.7, 30, 20, 2), 1.8, 0.1, 6.0);
    let run = || smooth_boolean(&a, &b, SmoothBoolOp::Union, 0.6, 0.12, OUT).unwrap();
    let alone = run();
    assert_solid(&alone, "elbow");
    // At the same time, so that some of them find the worker threads taken.
    std::thread::scope(|s| {
        let runs: Vec<_> = (0..4).map(|_| s.spawn(run)).collect();
        for r in runs {
            let r = r.join().unwrap();
            assert!(r.verts == alone.verts);
            assert!(r.faces.iter().map(|f| &f.verts).eq(alone.faces.iter().map(|f| &f.verts)));
        }
    });
}

fn circle(r: f64, n: usize) -> Vec<(f64, f64)> {
    (0..n).map(|i| i as f64 / n as f64 * std::f64::consts::TAU).map(|t| (r * t.cos(), r * t.sin())).collect()
}

struct Rng(u64);

impl Rng {
    fn unit(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }

    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }

    fn body(&mut self, op_id: u32) -> PolyMesh {
        let mut m = match (self.unit() * 6.0) as u32 {
            0 => make_box(self.range(1.0, 3.0), self.range(1.0, 3.0), self.range(1.0, 3.0), op_id),
            1 => make_sphere(self.range(0.6, 1.6), 20, 14, op_id),
            2 => make_cylinder(self.range(0.3, 1.0), self.range(2.0, 5.0), 18, op_id),
            3 => make_torus(self.range(1.0, 1.6), self.range(0.2, 0.5), 28, 12, op_id),
            4 => make_capsule(self.range(0.4, 0.8), self.range(2.5, 4.0), 20, 'z', op_id).expect("capsule"),
            _ => {
                let path = [Vec3::new(0.0, 0.0, -2.0), Vec3::new(self.range(0.0, 1.0), 0.3, 0.0), Vec3::new(0.0, self.range(0.0, 1.0), 2.0)];
                make_sweep(&circle(self.range(0.4, 0.8), 14), &path, false, op_id).expect("sweep")
            }
        };
        m.rotate_deg(self.range(0.0, 360.0), self.range(0.0, 360.0), self.range(0.0, 360.0));
        m
    }
}

fn fuzz(seeds: std::ops::Range<u64>) {
    let mut local = 0;
    let n = seeds.end - seeds.start;
    for seed in seeds {
        let mut rng = Rng(0x9E37_79B9_7F4A_7C15 ^ (seed + 1).wrapping_mul(0xD1B5_4A32_D192_ED03));
        let a = rng.body(1);
        let b = at(rng.body(2), rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), rng.range(-1.0, 1.0));
        let op = OPS[(rng.unit() * 3.0) as usize];
        let (r, voxel) = (rng.range(0.0, 0.4), rng.range(0.08, 0.25));
        let what = format!("seed {seed} {op:?} r={r:.3} voxel={voxel:.3}");
        let out = match smooth_boolean(&a, &b, op, r, voxel, OUT) {
            Ok(out) => out,
            // Nothing left.
            Err(e) if op != SmoothBoolOp::Union => {
                assert!(e.contains("empty") || e.contains("no "), "{what}: {e}");
                continue;
            }
            Err(e) => panic!("{what}: {e}"),
        };
        assert_solid(&out, &what);
        let (va, vb, v) = (volume(&a), volume(&b), volume(&out));
        match op {
            SmoothBoolOp::Union => assert!(v > va.max(vb) * 0.97, "{what}: {v} from {va} and {vb}"),
            SmoothBoolOp::Difference => assert!(v < va * 1.03, "{what}: {v} from {va}"),
            SmoothBoolOp::Intersection => assert!(v < va.min(vb) * 1.03, "{what}: {v} from {va} and {vb}"),
        }
        local += u64::from(kept(&out) > 0);
    }
    assert!(local * 10 >= n * 8, "only {local} of {n} were blended locally");
}

#[test]
fn random_bodies_blend_into_solids_1() {
    fuzz(0..60);
}

#[test]
fn random_bodies_blend_into_solids_2() {
    fuzz(60..120);
}
