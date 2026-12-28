//! Lets go of skin that a bend pressed through itself.
//!
//! Next to a hip or an armpit the flesh of several bones meets, and a deep bend can leave the skin
//! crossed there. Such a spot is found with the check that guards strict mode, and smoothed until it
//! is gone: a crease fills up when its skin is relaxed. Everything else stays where it is.

use sculta_core::boolean::{check_self_intersections_with_witness, OverlapCheck, SELF_INTERSECTION_BUDGET};
use sculta_core::math::Vec3;
use sculta_core::mesh::PolyMesh;
use smallvec::SmallVec;

/// Spots worked on before giving up.
const MAX_SPOTS: usize = 60;
/// Size of a spot in distances to the bend, how much a spot that comes back grows, and how large it
/// may get. Smoothing more than that would wear the limb away.
const SPOT: f64 = 0.3;
const GROW: f64 = 1.25;
const LARGEST: f64 = 0.8;
/// Rounds of smoothing for each spot.
const ROUNDS: usize = 12;

/// Smooths the skin wherever it crosses itself near a bend. `room` is the distance from each vertex
/// to the nearest bend. Returns a point where parts of the body still run through each other.
pub(crate) fn untangle(mesh: &mut PolyMesh, rest: &PolyMesh, room: &[f64]) -> Option<Vec3> {
    let mut around: Vec<SmallVec<[usize; 8]>> = Vec::new();
    let mut spots: Vec<Vec3> = Vec::new();
    loop {
        let (found, at) = check_self_intersections_with_witness(mesh, SELF_INTERSECTION_BUDGET);
        let at = match (found, at) {
            (OverlapCheck::Overlap, Some(at)) => at,
            (OverlapCheck::Clear, _) => {
                mesh.add_certificates(true, false);
                return None;
            }
            _ => return None,
        };
        if spots.is_empty() {
            // What was crossed before the bend is not for the bend to repair.
            if check_self_intersections_with_witness(rest, SELF_INTERSECTION_BUDGET).0 != OverlapCheck::Clear {
                return None;
            }
            around = neighbors(mesh);
        }
        let nearest = (0..mesh.verts.len()).min_by(|&a, &b| (mesh.verts[a] - at).len_sq().total_cmp(&(mesh.verts[b] - at).len_sq()))?;
        if spots.len() >= MAX_SPOTS || !room[nearest].is_finite() {
            return Some(at);
        }
        let size = SPOT * room[nearest];
        let again = spots.iter().filter(|&&s| (s - at).len() < size).count();
        spots.push(at);
        let size = size * GROW.powi(i32::try_from(again).unwrap_or(i32::MAX));
        if size > LARGEST * room[nearest] || !smooth(&mut mesh.verts, &around, at, size) {
            return Some(at);
        }
    }
}

fn neighbors(mesh: &PolyMesh) -> Vec<SmallVec<[usize; 8]>> {
    let mut around: Vec<SmallVec<[usize; 8]>> = vec![SmallVec::new(); mesh.verts.len()];
    for f in &mesh.faces {
        // Every edge has two faces that run along it in opposite directions.
        for (i, &v) in f.verts.iter().enumerate() {
            around[v].push(f.verts[(i + 1) % f.verts.len()]);
        }
    }
    around
}

/// Smooths the skin within `size` of a point, most at the point itself. Refuses when two patches meet
/// there that are not connected close by, such as a hand and the belly.
fn smooth(verts: &mut [Vec3], around: &[SmallVec<[usize; 8]>], at: Vec3, size: f64) -> bool {
    let inside = |v: usize, r: f64| (verts[v] - at).len_sq() < r * r;
    let spot: Vec<usize> = (0..verts.len()).filter(|&v| inside(v, size)).collect();
    let Some(&first) = spot.first() else { return false };
    let mut seen = std::collections::HashSet::from([first]);
    let mut open = vec![first];
    while let Some(v) = open.pop() {
        for &w in &around[v] {
            if inside(w, 3.0 * size) && seen.insert(w) {
                open.push(w);
            }
        }
    }
    if spot.iter().any(|v| !seen.contains(v)) {
        return false;
    }
    let pull: Vec<f64> = spot.iter().map(|&v| 1.0 - ((verts[v] - at).len() / size).powi(2)).collect();
    for _ in 0..ROUNDS {
        let to: Vec<Vec3> = spot
            .iter()
            .zip(&pull)
            .map(|(&v, w)| {
                let mean = around[v].iter().fold(Vec3::ZERO, |s, &n| s + verts[n]) * (1.0 / around[v].len() as f64);
                verts[v] + (mean - verts[v]) * *w
            })
            .collect();
        for (&v, p) in spot.iter().zip(to) {
            verts[v] = p;
        }
    }
    true
}
