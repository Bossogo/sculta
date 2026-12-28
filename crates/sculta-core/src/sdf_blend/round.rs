//! Rounds the facets of the inputs off a blended surface, and keeps their sharp edges.
//!
//! A cylinder of 20 sides looks round because its normals are smoothed, but its distance field has
//! 20 flat sides, and cells finer than those would show every one of them. So the blended surface
//! moves onto the curve that the smooth normals describe, by the amount they bulge out between the
//! corners of a face: an arc through the corners, to second order. The seam moves along, and the
//! clipped faces lead from there to the corners of the inputs, which stay.
//!
//! Sharp edges of the inputs that reach into the blend stay sharp: the grid would cut them off a
//! little differently in every cell, so the points next to them move onto them.

use super::tidy::{Rank, Seam};
use super::{Field, Look, Near};
use crate::fasthash::FastMap;
use crate::math::{Aabb, Vec3};
use crate::spatial::closest_barycentric_on_tri;
use smallvec::SmallVec;

/// Corners whose normal leans farther from the face than this (40 degrees) are left sharp.
const SHARP: f64 = 0.766;

/// How a large triangle of an input continues at its corners and edges.
struct Shape {
    /// The smoothed normals at the corners.
    normals: [Vec3; 3],
    /// The corners with a crease.
    creased: [bool; 3],
    /// The edges that are creases, each from the corner with the same index to the next one.
    creases: [Option<Crease>; 3],
}

/// A sharp edge of an input.
#[derive(Clone, Copy)]
struct Crease {
    /// Halfway between the normals of both faces.
    dir: Vec3,
    /// How far the crease moves along `dir` when both faces move out, and in, by one. On its round
    /// side the surfaces at a distance from it are round, on the other they have a crease as well.
    out: f64,
    back: f64,
}

/// Moves the points of a seam, except the corners of the inputs. `cell_of` is the grid cell of a
/// point and the part of it that a point may move in.
pub(super) fn round_off(seam: &mut Seam, near: &[Near], field: &Field<'_>, look: &Look<'_>, cell_of: impl Fn(Vec3) -> (u64, Aabb)) {
    let shapes = [0, 1].map(|side| shapes(near, look, side, seam.h));
    if shapes.iter().all(FastMap::is_empty) {
        return;
    }
    let creases = creases(&shapes, field, look, seam.h, &cell_of);
    for ((p, near), rank) in seam.verts.iter_mut().zip(near).zip(&seam.rank) {
        if *rank == Rank::Input || near.side.is_nan() {
            continue;
        }
        if *rank == Rank::Blend && !creases.is_empty() {
            let apart = |q: &&(Vec3, bool)| if q.1 { 0.0 } else { (q.0 - *p).len_sq() };
            let best = creases.get(&cell_of(*p).0).and_then(|on| on.iter().min_by(|q, r| apart(q).total_cmp(&apart(r))));
            if let Some(&(q, _)) = best {
                *p = q;
                continue;
            }
        }
        if field.k <= 1e-12 {
            continue;
        }
        let share = 0.5 + 0.5 * (near.side / field.k).clamp(-1.0, 1.0);
        let mut by = Vec3::ZERO;
        for (side, share) in [(0, 1.0 - share), (1, share)] {
            let ti = near.tris[side];
            let Some(Shape { normals, creased, .. }) = shapes[side].get(&ti) else { continue };
            let tri = &look.input(side).1.tris[ti as usize];
            let Some((_, w)) = closest_barycentric_on_tri(*p, tri) else { continue };
            // An edge of the input that is a crease belongs to the faces on both sides.
            if *rank == Rank::EdgeCut && (0..3).all(|i| creased[i] || w[i] < 1e-6) {
                continue;
            }
            let q = tri[0] * w[0] + tri[1] * w[1] + tri[2] * w[2];
            for i in 0..3 {
                by += normals[i] * (0.5 * w[i] * share * (tri[i] - q).dot(normals[i]));
            }
        }
        *p += by;
    }
}

/// Points along the creases of the inputs, moved by as much as the blend moves the surface there,
/// by the grid cell they are in. Corners where creases meet are marked: they go first.
fn creases(shapes: &[FastMap<u32, Shape>; 2], field: &Field<'_>, look: &Look<'_>, h: f64, cell_of: &impl Fn(Vec3) -> (u64, Aabb)) -> FastMap<u64, SmallVec<[(Vec3, bool); 4]>> {
    let mut found: FastMap<u64, SmallVec<[(Vec3, bool); 4]>> = FastMap::default();
    let (s, sa, sb) = field.signs();
    for (side, sign) in [(0, s * sa), (1, s * sb)] {
        let mut tris: Vec<u32> = shapes[side].iter().filter(|(_, s)| s.creases.iter().any(Option::is_some)).map(|(&ti, _)| ti).collect();
        tris.sort_unstable();
        let mut hint = [0; 2];
        for ti in tris {
            let tri = &look.input(side).1.tris[ti as usize];
            let shape = &shapes[side][&ti];
            hint[side] = ti;
            for i in 0..3 {
                let Some(crease) = shape.creases[i] else { continue };
                let (a, d) = (tri[i], tri[(i + 1) % 3] - tri[i]);
                let steps = (d.len() / (0.25 * h)).ceil().clamp(1.0, 1e5);
                let is_corner = shape.creases[(i + 2) % 3].is_some() && d.dot(tri[(i + 2) % 3] - a) > -0.7 * d.len() * (tri[(i + 2) % 3] - a).len();
                for step in 0..steps as u32 {
                    let q = a + d * (f64::from(step) / steps);
                    let f = field.at(q, &mut hint);
                    // Farther off, the grid is fine enough for the shape the crease has turned into.
                    if f.abs() > 0.7 * h {
                        continue;
                    }
                    let by = -f * sign;
                    let q = q + crease.dir * (by * if by > 0.0 { crease.out } else { crease.back });
                    let (id, room) = cell_of(q);
                    if q.max(room.min).min(room.max) == q {
                        found.entry(id).or_default().push((q, step == 0 && is_corner && f.abs() < 0.05 * h));
                    }
                }
            }
        }
    }
    found
}

/// A corner of a face: its normal, its angle, and the sides that meet in it. Normals are weighted
/// by the angle, so that how a face is split does not matter.
struct Wedge {
    normal: Vec3,
    angle: f64,
    sides: [Vec3; 2],
}

/// The shape of every triangle the points lie on that is large enough for its flatness to show,
/// unless it lies in a plane with everything around it.
fn shapes(near: &[Near], look: &Look<'_>, side: usize, h: f64) -> FastMap<u32, Shape> {
    let (mesh, sdf) = look.input(side);
    let mut found: FastMap<u32, Shape> = FastMap::default();
    let Some(angle) = mesh.smooth_angle_deg else { return found };
    let crease = angle.to_radians().cos().max(SHARP);

    let mut tris: Vec<u32> = near.iter().filter(|n| !n.side.is_nan()).map(|n| n.tris[side]).collect();
    tris.sort_unstable();
    tris.dedup();
    let large = 4.0 * h * h;
    tris.retain(|&ti| {
        let [a, b, c] = sdf.tris[ti as usize];
        (b - a).len_sq().max((c - b).len_sq()).max((a - c).len_sq()) > large
    });
    if tris.is_empty() {
        return found;
    }

    // The faces around every corner of these triangles.
    let corners = |ti: u32| {
        let (fi, c) = sdf.src[ti as usize];
        c.map(|c| mesh.faces[fi as usize].verts[c as usize])
    };
    let mut star_of = vec![u32::MAX; mesh.verts.len()];
    let mut stars: Vec<SmallVec<[Wedge; 8]>> = Vec::new();
    for v in tris.iter().flat_map(|&ti| corners(ti)) {
        if star_of[v] == u32::MAX {
            star_of[v] = stars.len() as u32;
            stars.push(SmallVec::new());
        }
    }
    for f in &mesh.faces {
        let n = f.verts.len();
        for (i, &v) in f.verts.iter().enumerate() {
            if star_of[v] != u32::MAX {
                let to = |j: usize| mesh.verts[f.verts[j % n]] - mesh.verts[v];
                let sides = [to(i + 1), to(i + n - 1)];
                let [e0, e1] = sides.map(Vec3::normalized);
                stars[star_of[v] as usize].push(Wedge { normal: e0.cross(e1).normalized(), angle: e0.dot(e1).clamp(-1.0, 1.0).acos(), sides });
            }
        }
    }
    for ti in tris {
        let [a, b, c] = sdf.tris[ti as usize];
        let flat = (b - a).cross(c - a).normalized();
        let (mut normals, mut creased, mut creases) = ([flat; 3], [false; 3], [None; 3]);
        for (i, v) in corners(ti).into_iter().enumerate() {
            let tri = sdf.tris[ti as usize];
            let own = [tri[(i + 1) % 3] - tri[i], tri[(i + 2) % 3] - tri[i]];
            let mut sum = Vec3::ZERO;
            for wedge in &stars[star_of[v] as usize] {
                let cos = wedge.normal.dot(flat);
                if cos <= crease {
                    creased[i] = true;
                    if let Some(k) = wedge.sides.iter().position(|e| *e == own[0]) {
                        let dir = (flat + wedge.normal).normalized();
                        let (round, sharp) = (1.0, 1.0 / dir.dot(flat).max(0.3));
                        let is_ridge = wedge.sides[1 - k].dot(flat) < 0.0;
                        let (out, back) = if is_ridge { (round, sharp) } else { (sharp, round) };
                        creases[i] = Some(Crease { dir, out, back });
                    }
                    continue;
                }
                // A bend toward a much shorter face is not spread over this one: the side of a
                // capsule is straight up to its round ends.
                let toward = wedge.normal - flat * cos;
                let extent = |sides: [Vec3; 2], sign: f64| sides.iter().map(|s| sign * s.dot(toward)).fold(0.0, f64::max);
                let (theirs, ours) = (extent(wedge.sides, 1.0).max(extent(wedge.sides, -1.0)), extent(own, -1.0).max(extent(own, 1.0)));
                let share = if ours > 2.0 * theirs { (2.0 * theirs / ours).powi(2) } else { 1.0 };
                sum += wedge.normal * (wedge.angle * share);
            }
            if sum.len_sq() > 1e-12 {
                normals[i] = sum.normalized();
            }
        }
        if creases.iter().any(Option::is_some) || normals.iter().any(|n| n.dot(flat) < 1.0 - 1e-9) {
            found.insert(ti, Shape { normals, creased, creases });
        }
    }
    found
}
