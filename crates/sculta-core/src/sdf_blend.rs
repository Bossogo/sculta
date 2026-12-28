//! Pure-Rust Localized Signed Distance Field (SDF) Smooth Boolean Blending
//! ("Fillet Any Boolean": `smooth_add`, `smooth_cut`, `smooth_intersect`).
//!
//! Combines Sculta's fast exact X-scanline Jordan-curve sign rasterizer with `Bvh4`
//! exact triangle distances, C¹ polynomial smooth-min/max blending (`k = radius`),
//! `Q_3` manifold topology guarantee (`WT=ok NM=0 B=0`), and Newton-Raphson zero-level
//! surface projection for smooth organic/cast fillets without external dependencies.
//!
//! The re-meshed surface takes its look from the inputs: each vertex mixes the nearest vertex
//! colors of `a` and `b` across the blend band, and each face takes the material and tags of the
//! nearest input face (see [`transfer_look`]).

use crate::boolean::{check_overlapping_components, connected_face_groups, check_self_intersections, has_inverted_outer_shell, OverlapCheck, SELF_INTERSECTION_BUDGET};
use crate::bvh4::Bvh4;
use crate::invariants::MeshInvariants;
use crate::math::{Aabb, Vec3};
use crate::fasthash::FastMap;
use crate::mesh::{edge_key, Face, Material, PolyMesh};
use crate::spatial::{closest_barycentric_on_tri, closest_pt_on_tri, mix_corner_colors};
use smallvec::{smallvec, SmallVec};

mod local;
mod round;
mod tidy;

/// Smooth SDF boolean operation kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SmoothBoolOp {
    /// Smooth filleted union (`smin(da, db, radius)`).
    Union,
    /// Smooth filleted difference (`smax(da, -db, radius)`).
    Difference,
    /// Smooth filleted intersection (`smax(da, db, radius)`).
    Intersection,
}

#[inline]
fn aabb_contains(bb: &Aabb, p: Vec3) -> bool {
    p.x >= bb.min.x
        && p.x <= bb.max.x
        && p.y >= bb.min.y
        && p.y <= bb.max.y
        && p.z >= bb.min.z
        && p.z <= bb.max.z
}

struct SdfMesh {
    tris: Vec<[Vec3; 3]>,
    /// Source face of each triangle, and the triangle's corners in that face.
    src: Vec<(u32, [u32; 3])>,
    /// Every triangle and its bounds in the order of the leaves of `bvh`, so that a leaf is read in
    /// one go, and which triangle it is.
    leaves: Vec<(Aabb, [Vec3; 3], u32)>,
    bvh: Bvh4,
    bounds: Aabb,
    /// The largest coordinate, to tell a distance from rounding.
    scale: f64,
}

impl SdfMesh {
    fn build(mesh: &PolyMesh) -> Result<Self, String> {
        let mut tris = Vec::with_capacity(mesh.faces.len() * 2);
        let mut src = Vec::with_capacity(mesh.faces.len() * 2);
        let mut tri_aabbs = Vec::with_capacity(mesh.faces.len() * 2);
        let mut bounds = Aabb::empty();
        for fi in 0..mesh.faces.len() {
            let ring = &mesh.faces[fi].verts;
            for corners in mesh.triangulate_face_corners(fi) {
                let [a, b, c] = corners.map(|ci| mesh.verts[ring[ci]]);
                let ab = Aabb {
                    min: a.min(b).min(c),
                    max: a.max(b).max(c),
                };
                bounds.min = bounds.min.min(ab.min);
                bounds.max = bounds.max.max(ab.max);
                tris.push([a, b, c]);
                src.push((fi as u32, corners.map(|ci| ci as u32)));
                tri_aabbs.push(ab);
            }
        }
        if tris.is_empty() {
            return Err("smooth boolean: empty mesh".into());
        }
        #[cfg(not(target_arch = "wasm32"))]
        let mut bvh = Bvh4::build_parallel_f32(tri_aabbs.len(), |i| tri_aabbs[i], |i| tri_aabbs[i].center());
        #[cfg(target_arch = "wasm32")]
        let mut bvh = Bvh4::build_f32(tri_aabbs.len(), |i| tri_aabbs[i], |i| tri_aabbs[i].center());
        let leaves = bvh.indices.iter().map(|&ti| (tri_aabbs[ti as usize], tris[ti as usize], ti)).collect();
        bvh.indices.iter_mut().zip(0..).for_each(|(slot, at)| *slot = at);
        Ok(Self {
            tris,
            src,
            leaves,
            bvh,
            bounds,
            scale: bounds.min.x.abs().max(bounds.min.y.abs()).max(bounds.min.z.abs()).max(bounds.max.x.abs()).max(bounds.max.y.abs()).max(bounds.max.z.abs()),
        })
    }

    /// Distance from `p` to the surface and the triangle it is measured to. `hint` is any
    /// triangle: one near `p`, such as the answer for a point next to it, prunes the search.
    fn nearest(&self, p: Vec3, hint: u32) -> (f64, u32) {
        // `f64::max` also has to deal with NaN.
        let max = |a: f64, b: f64| if a > b { a } else { b };
        let mut best_ti = hint;
        let t = &self.tris[hint as usize];
        let mut best_d2 = (closest_pt_on_tri(p, t[0], t[1], t[2]) - p).len_sq();
        self.bvh.traverse_nearest(p, &mut best_d2, |leaf, best| {
            for &at in leaf {
                let (bb, t, ti) = &self.leaves[at as usize];
                let dx = max(max(bb.min.x - p.x, p.x - bb.max.x), 0.0);
                let dy = max(max(bb.min.y - p.y, p.y - bb.max.y), 0.0);
                let dz = max(max(bb.min.z - p.z, p.z - bb.max.z), 0.0);
                if dx * dx + dy * dy + dz * dz >= *best {
                    continue;
                }
                let d2 = (closest_pt_on_tri(p, t[0], t[1], t[2]) - p).len_sq();
                if d2 < *best {
                    *best = d2;
                    best_ti = *ti;
                }
            }
        });
        (best_d2.sqrt(), best_ti)
    }

    /// Exact point-in-solid parity using an X raycast against the BVH, toward the nearer end of
    /// the bounds (jittered to avoid vertex/edge grazes).
    fn is_inside_point(&self, p: Vec3) -> bool {
        if !aabb_contains(&self.bounds, p) {
            return false;
        }
        let py = p.y + 1.137e-9;
        let pz = p.z + 2.713e-9;
        let forward = self.bounds.max.x - p.x < p.x - self.bounds.min.x;
        let mut winding = 0i32;
        self.bvh.traverse_axis_ray(Vec3::new(p.x, py, pz), 0, forward, 1e-9, |leaf| {
            for &at in leaf {
                let (_, [v0, v1, v2], _) = self.leaves[at as usize];
                let d1y = v1.y - v0.y;
                let d1z = v1.z - v0.z;
                let d2y = v2.y - v0.y;
                let d2z = v2.z - v0.z;
                let det = d1y * d2z - d1z * d2y;
                if det.abs() < 1e-18 {
                    continue;
                }
                let ry = py - v0.y;
                let rz = pz - v0.z;
                let inv = 1.0 / det;
                let u = (ry * d2z - rz * d2y) * inv;
                let v = (d1y * rz - d1z * ry) * inv;
                if u >= 0.0 && v >= 0.0 && u + v <= 1.0 {
                    let x_hit = v0.x + u * (v1.x - v0.x) + v * (v2.x - v0.x);
                    if (x_hit > p.x) == forward {
                        winding += if det < 0.0 { 1 } else { -1 };
                    }
                }
            }
            true
        });
        winding != 0
    }

    /// Signed distance from `p` (negative inside) and its gradient, which points away from the
    /// surface outside and toward it inside. Updates `hint` to the nearest triangle.
    fn signed(&self, p: Vec3, hint: &mut u32) -> (f64, Vec3) {
        let (d, ti) = self.nearest(p, *hint);
        *hint = ti;
        self.with_sign(p, d, ti)
    }

    /// [`Self::signed`] when the nearest triangle and the distance to it are known.
    fn with_sign(&self, p: Vec3, d: f64, ti: u32) -> (f64, Vec3) {
        let [a, b, c] = self.tris[ti as usize];
        let n = (b - a).cross(c - a);
        let to_p = p - closest_pt_on_tri(p, a, b, c);
        // Straight above or below a triangle its own normal tells the side. Next to an edge or
        // corner that depends on the other triangles there.
        let above = to_p.dot(n);
        let straight = d * n.len();
        let inside = if above.abs() > 0.999_999 * straight && straight > 0.0 { above < 0.0 } else { self.is_inside_point(p) };
        let sign = if inside { -1.0 } else { 1.0 };
        let grad = if d > 1e-9 * (1.0 + self.scale) { to_p * (sign / d) } else { n.normalized() };
        (sign * d, grad)
    }
}

/// The blended field of two solids.
///
/// Every operation is `s * smin(sa * da, sb * db)` for signs that depend on the operation only.
/// The arguments of the minimum are called `u` and `v` below.
struct Field<'a> {
    a: &'a SdfMesh,
    b: &'a SdfMesh,
    op: SmoothBoolOp,
    /// Width of the blend band: where `|u - v| >= k`, the field is that of one input.
    k: f64,
}

/// The distances to the inputs at a point.
#[derive(Clone, Copy)]
struct Probe {
    u: f64,
    v: f64,
    /// The triangle of each input nearest to the point.
    tris: [u32; 2],
}

impl Field<'_> {
    /// The signs `s`, `sa` and `sb`.
    fn signs(&self) -> (f64, f64, f64) {
        match self.op {
            SmoothBoolOp::Union => (1.0, 1.0, 1.0),
            SmoothBoolOp::Difference => (-1.0, -1.0, 1.0),
            SmoothBoolOp::Intersection => (-1.0, -1.0, -1.0),
        }
    }

    /// `tris` is a triangle of each input near `p`.
    fn probe(&self, p: Vec3, mut tris: [u32; 2]) -> Probe {
        let (_, sa, sb) = self.signs();
        let u = sa * self.a.signed(p, &mut tris[0]).0;
        let v = sb * self.b.signed(p, &mut tris[1]).0;
        Probe { u, v, tris }
    }

    /// [`Self::probe`], when the blended surface or the part of an input it replaces may pass
    /// within `reach`. Most points are settled by the unsigned distances, which cost less.
    fn near_blend(&self, p: Vec3, reach: f64, hint: [u32; 2]) -> Option<Probe> {
        let (da, ta) = self.a.nearest(p, hint[0]);
        // Every distance changes by at most the distance moved.
        if da > 1.25 * self.k + reach {
            return None;
        }
        let (db, tb) = self.b.nearest(p, hint[1]);
        if da.max(db) > 1.25 * self.k + reach || da.min(db) > 0.25 * self.k + reach || (da - db).abs() > self.k + 2.0 * reach {
            return None;
        }
        let (_, sa, sb) = self.signs();
        let u = sa * self.a.with_sign(p, da, ta).0;
        let v = sb * self.b.with_sign(p, db, tb).0;
        let (sharp, blended) = (u.min(v), smin_poly(u, v, self.k));
        // Between the two surfaces there is nothing to mesh.
        let near = (u - v).abs() <= self.k + 2.0 * reach && blended <= reach && sharp >= -reach && (blended >= -reach || sharp <= reach);
        near.then_some(Probe { u, v, tris: [ta, tb] })
    }

    /// Whether the surface of an input (0 for `a`, 1 for `b`) at `p`, away from the blend, is part
    /// of the result.
    fn keeps(&self, p: Vec3, side: usize) -> bool {
        let (_, sa, sb) = self.signs();
        let (other, sign) = if side == 0 { (self.b, sb) } else { (self.a, sa) };
        other.is_inside_point(p) == (sign < 0.0)
    }

    /// The field at a point. Updates `hint` to the nearest triangles.
    fn at(&self, p: Vec3, hint: &mut [u32; 2]) -> f64 {
        let Probe { u, v, tris } = self.probe(p, *hint);
        *hint = tris;
        self.signs().0 * smin_poly(u, v, self.k)
    }

    /// Moves a point near the blended surface onto it, without leaving `cell`.
    fn project(&self, mut p: Vec3, tris: [u32; 2], cell: Aabb, h: f64) -> (Vec3, Near) {
        let (_, sa, sb) = self.signs();
        let mut near = Near { tris, side: 0.0 };
        for _ in 0..3 {
            let (da, ga) = self.a.signed(p, &mut near.tris[0]);
            let (db, gb) = self.b.signed(p, &mut near.tris[1]);
            near.side = da.abs() - db.abs();
            let (u, v) = (sa * da, sb * db);
            let g = smin_poly(u, v, self.k);
            if g.abs() < h * 1e-3 {
                break;
            }
            let mix = if self.k > 1e-12 { 0.5 * (self.k - (u - v).abs()).max(0.0) / self.k } else { 0.0 };
            let (wu, wv) = if u <= v { (1.0 - mix, mix) } else { (mix, 1.0 - mix) };
            let grad = ga * (sa * wu) + gb * (sb * wv);
            let g2 = grad.len_sq();
            if g2 < 1e-6 {
                break;
            }
            let step = grad * (g / g2);
            let len = step.len();
            let to = p - step * (0.45 * h / len.max(0.45 * h));
            p = to.max(cell.min).min(cell.max);
            // The error left after a step is of the order of its square.
            if len < 0.03 * h && p == to {
                break;
            }
        }
        (p, near)
    }
}

/// The input triangles nearest to a point, and how much farther `a` is than `b`.
#[derive(Clone, Copy)]
struct Near {
    tris: [u32; 2],
    side: f64,
}

/// Maps items in order, on several threads when there are more than a few chunks of them. `f` must
/// depend on its item only, so that the result does not depend on how the work was shared out.
fn par_map<T: Sync, R: Send>(items: &[T], chunk: usize, f: impl Fn(&T) -> R + Sync) -> Vec<R> {
    #[cfg(not(target_arch = "wasm32"))]
    {
        if items.len() >= 8 * chunk {
            let next = std::sync::atomic::AtomicUsize::new(0);
            let work = || {
                let mut done = Vec::new();
                loop {
                    let start = next.fetch_add(chunk, std::sync::atomic::Ordering::Relaxed);
                    if start >= items.len() {
                        return done;
                    }
                    let part = &items[start..items.len().min(start + chunk)];
                    done.push((start, part.iter().map(&f).collect::<Vec<R>>()));
                }
            };
            let (a, b, c, d) = crate::boolean::csg_worker::join4(work, work, work, work);
            let mut parts: Vec<(usize, Vec<R>)> = [a, b, c, d].into_iter().flatten().collect();
            parts.sort_unstable_by_key(|p| p.0);
            let mut all = Vec::with_capacity(items.len());
            parts.into_iter().for_each(|p| all.extend(p.1));
            return all;
        }
    }
    let _ = chunk;
    items.iter().map(f).collect()
}

/// Runs two independent jobs, at the same time where there are threads.
fn join<A: Send, B: Send>(a: impl FnOnce() -> A, b: impl FnOnce() -> B + Send) -> (A, B) {
    #[cfg(not(target_arch = "wasm32"))]
    return crate::boolean::csg_worker::join(a, b);
    #[cfg(target_arch = "wasm32")]
    (a(), b())
}

/// Runs four independent jobs, at the same time where there are threads.
fn join4<A, B: Send, C: Send, D: Send>(
    a: impl FnOnce() -> A,
    b: impl FnOnce() -> B + Send,
    c: impl FnOnce() -> C + Send,
    d: impl FnOnce() -> D + Send,
) -> (A, B, C, D) {
    #[cfg(not(target_arch = "wasm32"))]
    return crate::boolean::csg_worker::join4(a, b, c, d);
    #[cfg(target_arch = "wasm32")]
    (a(), b(), c(), d())
}

/// Fast X-scanline Jordan-curve inside/outside grid for a triangle list (same O(T*proj + N^3)
/// method as `remesh_voxel`, avoiding per-grid-point raycasts!).
fn rasterize_inside_grid(
    tris: &[[Vec3; 3]],
    origin: Vec3,
    nx: usize,
    ny: usize,
    nz: usize,
    h: f64,
) -> Vec<bool> {
    let inv_h = 1.0 / h;
    let eps_y = 1.137e-7 * h;
    let eps_z = 2.713e-7 * h;
    let mut scanlines: Vec<Vec<(f64, i32)>> = vec![Vec::new(); ny * nz];

    for &[v0, v1, v2] in tris {
        let min_y = v0.y.min(v1.y).min(v2.y);
        let max_y = v0.y.max(v1.y).max(v2.y);
        let min_z = v0.z.min(v1.z).min(v2.z);
        let max_z = v0.z.max(v1.z).max(v2.z);
        let y_lo =
            (((min_y - origin.y) * inv_h).floor() as isize).clamp(0, ny as isize - 1) as usize;
        let y_hi =
            (((max_y - origin.y) * inv_h).ceil() as isize).clamp(0, ny as isize - 1) as usize;
        let z_lo =
            (((min_z - origin.z) * inv_h).floor() as isize).clamp(0, nz as isize - 1) as usize;
        let z_hi =
            (((max_z - origin.z) * inv_h).ceil() as isize).clamp(0, nz as isize - 1) as usize;

        let d1y = v1.y - v0.y;
        let d1z = v1.z - v0.z;
        let d2y = v2.y - v0.y;
        let d2z = v2.z - v0.z;
        let det = d1y * d2z - d1z * d2y;
        if det.abs() < 1e-18 {
            continue;
        }
        let inv_det = 1.0 / det;
        let d1x = v1.x - v0.x;
        let d2x = v2.x - v0.x;
        let delta = if det < 0.0 { 1 } else { -1 };

        let a_u = d2z * inv_det;
        let b_u = -d2y * inv_det;
        let a_v = -d1z * inv_det;
        let b_v = d1y * inv_det;
        let du_dy = a_u * h;
        let dv_dy = a_v * h;
        let ry0 = (origin.y + eps_y - v0.y) + (y_lo as f64) * h;
        let rz_base = origin.z + eps_z - v0.z;
        let u_base = ry0 * a_u;
        let v_base = ry0 * a_v;

        for iz in z_lo..=z_hi {
            let rz = rz_base + (iz as f64) * h;
            let mut u = u_base + rz * b_u;
            let mut v = v_base + rz * b_v;
            let row = iz * ny;
            for iy in y_lo..=y_hi {
                if u >= 0.0 && v >= 0.0 && u + v <= 1.0 {
                    let x_hit = v0.x + u * d1x + v * d2x;
                    scanlines[row + iy].push((x_hit, delta));
                }
                u += du_dy;
                v += dv_dy;
            }
        }
    }

    let mut inside = vec![false; nx * ny * nz];
    for iz in 1..(nz - 1) {
        let row_off = iz * ny;
        for iy in 1..(ny - 1) {
            let xs = &mut scanlines[row_off + iy];
            if xs.len() < 2 {
                continue;
            }
            xs.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
            let base = (iz * ny + iy) * nx;
            let mut winding = 0i32;
            for k in 0..(xs.len() - 1) {
                winding += xs[k].1;
                if winding != 0 {
                    let ix0 = (((xs[k].0 - origin.x) * inv_h).ceil() as isize)
                        .clamp(1, nx as isize - 2) as usize;
                    let ix1 = (((xs[k + 1].0 - origin.x) * inv_h).floor() as isize)
                        .clamp(1, nx as isize - 2) as usize;
                    if ix0 <= ix1 {
                        for ix in ix0..=ix1 {
                            inside[base + ix] = true;
                        }
                    }
                }
            }
        }
    }
    inside
}

/// C¹ quadratic polynomial smooth-min with exact finite support `|a - b| < k`.
#[inline]
fn smin_poly(a: f64, b: f64, k: f64) -> f64 {
    if k <= 1e-12 {
        return a.min(b);
    }
    let h = (k - (a - b).abs()).max(0.0) / k;
    a.min(b) - h * h * k * 0.25
}

#[inline]
fn combine_sdf(da: f64, db: f64, op: SmoothBoolOp, k: f64) -> f64 {
    match op {
        SmoothBoolOp::Union => smin_poly(da, db, k),
        SmoothBoolOp::Difference => -smin_poly(-da, db, k),
        SmoothBoolOp::Intersection => -smin_poly(-da, -db, k),
    }
}

const fn is_connected_q3(sub: u8) -> bool {
    if sub == 0 {
        return true;
    }
    let start = sub.trailing_zeros() as u8;
    let mut vis = 1u8 << start;
    let mut frontier = vis;
    while frontier != 0 {
        let mut next = 0u8;
        let mut f = frontier;
        while f != 0 {
            let c = f.trailing_zeros() as u8;
            f &= f - 1;
            next |= (1u8 << (c ^ 1)) | (1u8 << (c ^ 2)) | (1u8 << (c ^ 4));
        }
        frontier = next & sub & !vis;
        vis |= frontier;
    }
    vis == sub
}

/// The edges of a grid cell, as pairs of corners with x, y, z in bits 0, 1, 2.
const CUBE_EDGES: [(usize, usize); 12] = [
    (0, 1),
    (2, 3),
    (4, 5),
    (6, 7),
    (0, 2),
    (1, 3),
    (4, 6),
    (5, 7),
    (0, 4),
    (1, 5),
    (2, 6),
    (3, 7),
];

/// Corner sign patterns whose surface is a single sheet.
const MANIFOLD_MASK: [bool; 256] = {
    let mut tbl = [false; 256];
    let mut m = 0usize;
    while m < 256 {
        let b = m as u8;
        tbl[m] = b == 0 || b == 255 || (is_connected_q3(b) && is_connected_q3(!b));
        m += 1;
    }
    tbl
};

/// Colors, materials and tags of the inputs of a blend.
struct Look<'a> {
    a: &'a PolyMesh,
    b: &'a PolyMesh,
    sdf_a: &'a SdfMesh,
    sdf_b: &'a SdfMesh,
    op: SmoothBoolOp,
    /// The materials of both inputs, merged the way an ordinary boolean does.
    materials: Vec<Material>,
    /// The merged slot of each material of `a` and of `b`. An operand `b` without materials takes
    /// the look of `a`, and has no slots.
    slots: [Vec<u16>; 2],
    /// Either input has vertex colors.
    painted: bool,
    /// `b` only cuts, and is not painted, so what it cuts keeps the color of `a`.
    plain_tool: bool,
}

impl<'a> Look<'a> {
    fn new((a, sdf_a): (&'a PolyMesh, &'a SdfMesh), (b, sdf_b): (&'a PolyMesh, &'a SdfMesh), op: SmoothBoolOp) -> Self {
        let mut materials = a.materials.clone();
        // A body without materials joined to one that has them gets the default material.
        if materials.is_empty() && !b.materials.is_empty() {
            materials.push(Material::default());
        }
        let slots_a = (0..materials.len() as u16).collect();
        let slots_b = b
            .materials
            .iter()
            .map(|m| match materials.iter().position(|x| x == m) {
                Some(i) => i as u16,
                None => {
                    materials.push(m.clone());
                    (materials.len() - 1) as u16
                }
            })
            .collect();
        let is_painted = |m: &PolyMesh| m.faces.iter().any(|f| !f.colors.is_empty() && f.colors.len() == f.verts.len());
        let (paint_a, paint_b) = (is_painted(a), is_painted(b));
        Self {
            a,
            b,
            sdf_a,
            sdf_b,
            op,
            materials,
            slots: [slots_a, slots_b],
            painted: paint_a || paint_b,
            plain_tool: op != SmoothBoolOp::Union && !paint_b,
        }
    }

    fn input(&self, side: usize) -> (&'a PolyMesh, &'a SdfMesh) {
        if side == 0 { (self.a, self.sdf_a) } else { (self.b, self.sdf_b) }
    }

    /// The face of an input that a triangle of its distance field belongs to.
    fn source(&self, side: usize, ti: u32) -> usize {
        self.input(side).1.src[ti as usize].0 as usize
    }

    /// Whether the faces of an input point the other way in the result.
    fn flips(&self, side: usize) -> bool {
        side == 1 && self.op == SmoothBoolOp::Difference
    }

    /// The merged material slot of a face of an input at `p`.
    fn material(&self, side: usize, mat_id: u16, p: Vec3) -> u16 {
        if side == 1 && self.slots[1].is_empty() {
            if self.slots[0].is_empty() {
                return 0;
            }
            let ti = self.sdf_a.nearest(p, 0).1;
            return self.a.faces[self.sdf_a.src[ti as usize].0 as usize].mat_id;
        }
        self.slots[side].get(mat_id as usize).copied().unwrap_or(0)
    }

    /// A face with corners `verts` cut out of triangle `ti` of an input.
    fn piece(&self, side: usize, ti: u32, verts: SmallVec<[usize; 4]>, out: &mut PolyMesh) -> Face {
        let (mesh, sdf) = self.input(side);
        let src = &mesh.faces[sdf.src[ti as usize].0 as usize];
        let painted = !src.colors.is_empty() && src.colors.len() == src.verts.len();
        let colors = if painted { verts.iter().map(|&v| color_on((mesh, sdf), ti, out.verts[v])).collect() } else { Vec::new() };
        let mut f = Face { verts, colors, uvs: Vec::new(), surface: None, lineage: out.alloc_lineage(), tags: src.tags.clone(), ..*src };
        self.dress(&mut f, side, &out.verts);
        f
    }

    /// Gives a face taken over from an input its material in the result, the color of the body when
    /// a plain tool left it, and white when only the other input is painted.
    fn dress(&self, f: &mut Face, side: usize, verts: &[Vec3]) {
        f.mat_id = self.material(side, f.mat_id, verts[f.verts[0]]);
        if side == 1 && self.painted && self.plain_tool {
            f.colors = f
                .verts
                .iter()
                .map(|&v| color_on((self.a, self.sdf_a), self.sdf_a.nearest(verts[v], 0).1, verts[v]))
                .collect();
        } else if self.painted && f.colors.is_empty() {
            f.colors = vec![[1.0; 4]; f.verts.len()];
        }
    }
}

/// Gives every face of a blended surface the look of the inputs it was blended from.
///
/// - **Vertex colors** mix from `a` to `b` across the blend band `|da - db| < k`, with exactly
///   the input color outside it. Unpainted faces count as white, as in an ordinary boolean and in
///   glTF, except that an unpainted tool of a cut or intersection leaves the color of `a` alone.
///   When neither input is painted, neither is the result.
/// - **Materials** are one per face, so they cannot mix. Faces are split along the middle of the
///   blend, where `da == db`, so the border between two materials is a clean curve.
/// - **Tags** come from the nearest input face, next to the `smooth` tag every blended face has.
///
/// UVs and analytic surfaces are not carried over: neither describes the blended surface.
/// `near` holds what is nearest to each vertex, when that is known.
fn transfer_look(out: &mut PolyMesh, look: &Look<'_>, field: &Field<'_>, near: Option<Vec<Near>>) {
    let mut near = near.unwrap_or_else(|| {
        let mut last = [0u32; 2];
        let near = out.verts.iter().map(|&p| {
            let (da, ta) = look.sdf_a.nearest(p, last[0]);
            let (db, tb) = look.sdf_b.nearest(p, last[1]);
            last = [ta, tb];
            Near { tris: last, side: da - db }
        });
        near.collect()
    });
    let mut colors: Vec<[f32; 4]> = Vec::new();
    if look.painted {
        colors.extend(out.verts.iter().zip(&near).map(|(&p, &Near { tris: [ta, tb], side })| {
            let color_a = color_on((look.a, look.sdf_a), ta, p);
            let color_b = if look.plain_tool { color_a } else { color_on((look.b, look.sdf_b), tb, p) };
            let t = if field.k > 1e-12 { (0.5 + 0.5 * side / field.k).clamp(0.0, 1.0) } else { f64::from(u8::from(side > 0.0)) };
            let w = (t * t * (3.0 - 2.0 * t)) as f32;
            std::array::from_fn(|c| color_a[c] + (color_b[c] - color_a[c]) * w)
        }));
    }

    if look.materials.len() > 1 {
        split_faces_at_zero(out, &mut near, look.painted.then_some(&mut colors));
    }
    out.materials.clone_from(&look.materials);

    let PolyMesh { verts, faces, .. } = out;
    for f in faces {
        let inv_n = 1.0 / f.verts.len() as f64;
        let mid = f.verts.iter().fold(Vec3::ZERO, |c, &vi| c + verts[vi]) * inv_n;
        let from = usize::from(f.verts.iter().map(|&vi| near[vi].side).sum::<f64>() > 0.0);
        let (mesh, sdf) = look.input(from);
        let face_of = |ti: u32| &mesh.faces[sdf.src[ti as usize].0 as usize];
        let first = near[f.verts[0]].tris[from];
        let mut src = face_of(first);
        // Only where the corners disagree does the middle have to decide.
        if f.verts[1..].iter().any(|&vi| {
            let other = face_of(near[vi].tris[from]);
            other.mat_id != src.mat_id || other.tags != src.tags
        }) {
            src = face_of(sdf.nearest(mid, first).1);
        }
        for tag in &src.tags {
            f.add_tag(tag);
        }
        f.mat_id = look.material(from, src.mat_id, mid);
        if look.painted {
            f.colors = f.verts.iter().map(|&vi| colors[vi]).collect();
        }
    }
}

/// The vertex color of a mesh at `p`, read on its triangle `ti`; white where it is not painted.
fn color_on((mesh, sdf): (&PolyMesh, &SdfMesh), ti: u32, p: Vec3) -> [f32; 4] {
    let (fi, corners) = sdf.src[ti as usize];
    let f = &mesh.faces[fi as usize];
    if f.colors.is_empty() || f.colors.len() != f.verts.len() {
        return [1.0; 4];
    }
    let c = corners.map(|ci| f.colors[ci as usize]);
    match closest_barycentric_on_tri(p, &sdf.tris[ti as usize]) {
        Some((_, w)) => mix_corner_colors(w, &c),
        None => c[0],
    }
}

/// Splits every face that is nearer to `a` at one corner and to `b` at another, so that no face is
/// on both sides. The new vertices lie on the old edges, so the shape does not change.
fn split_faces_at_zero(
    out: &mut PolyMesh,
    near: &mut Vec<Near>,
    mut colors: Option<&mut Vec<[f32; 4]>>,
) {
    let old = std::mem::take(&mut out.faces);
    let mut cuts: FastMap<(usize, usize), usize> = FastMap::default();
    for f in old {
        let n = f.verts.len();
        let above = |near: &[Near], i: usize| near[f.verts[i % n]].side > 0.0;
        let crossings = (0..n).filter(|&i| above(near, i) != above(near, i + 1)).count();
        if crossings == 0 {
            out.faces.push(f);
            continue;
        }
        // Two crossings cut a face in two. A saddle has four, and is cut as two triangles.
        let rings: SmallVec<[SmallVec<[usize; 4]>; 2]> = if crossings == 2 {
            smallvec![f.verts.clone()]
        } else {
            (1..n - 1).map(|i| smallvec![f.verts[0], f.verts[i], f.verts[i + 1]]).collect()
        };
        for ring in rings {
            let mut parts: [SmallVec<[usize; 4]>; 2] = [SmallVec::new(), SmallVec::new()];
            for (i, &u) in ring.iter().enumerate() {
                let v = ring[(i + 1) % ring.len()];
                let (su, sv) = (near[u].side, near[v].side);
                parts[usize::from(su > 0.0)].push(u);
                if (su > 0.0) != (sv > 0.0) {
                    let cut = *cuts.entry(edge_key(u, v)).or_insert_with(|| {
                        let (lo, hi) = edge_key(u, v);
                        // Kept off the ends, so that no edge has zero length.
                        let (s0, s1) = (near[lo].side, near[hi].side);
                        let t = (s0 / (s0 - s1)).clamp(0.02, 0.98);
                        let p = out.verts[lo].lerp(out.verts[hi], t);
                        out.verts.push(p);
                        near.push(Near { side: 0.0, ..near[lo] });
                        if let Some(colors) = colors.as_deref_mut() {
                            let (c0, c1) = (colors[lo], colors[hi]);
                            colors.push(std::array::from_fn(|c| c0[c] + (c1[c] - c0[c]) * t as f32));
                        }
                        out.verts.len() - 1
                    });
                    parts[0].push(cut);
                    parts[1].push(cut);
                }
            }
            for verts in parts {
                if verts.len() >= 3 {
                    let lineage = out.alloc_lineage();
                    out.faces.push(Face { verts, lineage, ..f.clone() });
                }
            }
        }
    }
}

/// Execute a smooth SDF boolean (`Union`, `Difference`, or `Intersection`) between `a` and `b`
/// with smooth fillet radius `radius`.
///
/// Only the surface where the two inputs blend is re-meshed; the rest of both inputs is kept as
/// it is (see [`local`]). Inputs that cannot be joined that way, such as open or self-intersecting
/// ones, are re-meshed as a whole on a coarser grid.
///
/// - `voxel_size`: cell size of the re-meshed part; `0.0` selects one from `radius`.
/// - Returns a guaranteed watertight, zero-non-manifold (`WT=ok NM=0 B=0`) `PolyMesh`.
///
/// # Errors
/// Returns an error if `radius < 0`, `voxel_size < 0`, either mesh is empty, or the smooth
/// boolean produces an empty solid.
pub fn smooth_boolean(
    a: &PolyMesh,
    b: &PolyMesh,
    op: SmoothBoolOp,
    radius: f64,
    voxel_size: f64,
    op_id: u32,
) -> Result<PolyMesh, String> {
    if !radius.is_finite() || radius < 0.0 {
        return Err(format!(
            "smooth boolean: radius must be finite and >= 0 (got {radius})"
        ));
    }
    if !voxel_size.is_finite() || voxel_size < 0.0 {
        return Err(format!(
            "smooth boolean: voxel_size must be finite and >= 0 (got {voxel_size})"
        ));
    }
    let (sdf_a, sdf_b, clean_a, clean_b) = join4(|| SdfMesh::build(a), || SdfMesh::build(b), || is_clean_solid(a), || is_clean_solid(b));
    let (sdf_a, sdf_b) = (sdf_a?, sdf_b?);

    // So that the fillet radius of `smin_poly` matches `radius`.
    let field = Field { a: &sdf_a, b: &sdf_b, op, k: radius * 2.0 };
    let look = Look::new((a, &sdf_a), (b, &sdf_b), op);
    if clean_a && clean_b {
        let all = sdf_a.bounds.max.max(sdf_b.bounds.max) - sdf_a.bounds.min.min(sdf_b.bounds.min);
        let h = if voxel_size > 1e-6 {
            voxel_size
        } else if radius > 1e-6 {
            (radius / 3.0).clamp(all.x.max(all.y).max(all.z) / 400.0, all.len() / 28.0)
        } else {
            all.len() / 128.0
        };
        if let Some(out) = local::smooth_boolean(&field, &look, h, op_id) {
            return Ok(out);
        }
    }
    full_grid(&field, &look, radius, voxel_size, op_id)
}

/// Whether a mesh bounds one body or several apart from each other: closed, facing outward, and
/// nowhere passing through itself.
fn is_clean_solid(mesh: &PolyMesh) -> bool {
    let (uncrossed, manifold) = mesh.certificates();
    (manifold || matches!(MeshInvariants::check_manifold_closure(mesh), (true, _, 0)))
        && mesh.signed_volume() > 0.0
        && (connected_face_groups(mesh).len() == 1
            || (check_overlapping_components(mesh) == OverlapCheck::Clear && !has_inverted_outer_shell(mesh)))
        && (uncrossed || check_self_intersections(mesh, SELF_INTERSECTION_BUDGET) == OverlapCheck::Clear)
}

/// Smooth boolean by re-meshing both inputs as a whole.
fn full_grid(field: &Field<'_>, look: &Look<'_>, radius: f64, voxel_size: f64, op_id: u32) -> Result<PolyMesh, String> {
    let (sdf_a, sdf_b, op, k) = (field.a, field.b, field.op, field.k);
    // Domain bounds depend on the operation: Difference and Intersection live inside A's bounds!
    let pad = radius * 1.25;
    let domain = match op {
        SmoothBoolOp::Union => Aabb {
            min: sdf_a.bounds.min.min(sdf_b.bounds.min) - Vec3::splat(pad),
            max: sdf_a.bounds.max.max(sdf_b.bounds.max) + Vec3::splat(pad),
        },
        SmoothBoolOp::Difference => Aabb {
            min: sdf_a.bounds.min - Vec3::splat(pad * 0.5),
            max: sdf_a.bounds.max + Vec3::splat(pad * 0.5),
        },
        SmoothBoolOp::Intersection => Aabb {
            min: sdf_a.bounds.min.max(sdf_b.bounds.min) - Vec3::splat(pad),
            max: sdf_a.bounds.max.min(sdf_b.bounds.max) + Vec3::splat(pad),
        },
    };
    let sz = domain.size();
    if sz.x <= 1e-12 || sz.y <= 1e-12 || sz.z <= 1e-12 {
        return Err("smooth boolean: empty domain".into());
    }
    let max_axis = sz.x.max(sz.y).max(sz.z);
    let diag = sz.len();

    let mut h = if voxel_size > 1e-6 {
        voxel_size
    } else if radius > 1e-6 {
        (radius / 2.5).clamp(max_axis / 72.0, diag / 28.0)
    } else {
        diag / 32.0
    };
    if max_axis / h > 96.0 {
        h = max_axis / 96.0;
    }

    let nx = ((sz.x / h).ceil() as usize + 5).max(6);
    let ny = ((sz.y / h).ceil() as usize + 5).max(6);
    let nz = ((sz.z / h).ceil() as usize + 5).max(6);
    let center = domain.center();
    let origin = Vec3::new(
        center.x - 0.5 * ((nx - 1) as f64) * h,
        center.y - 0.5 * ((ny - 1) as f64) * h,
        center.z - 0.5 * ((nz - 1) as f64) * h,
    );

    // 1. Fast exact sign grids via X-scanline parity.
    let in_a = rasterize_inside_grid(&sdf_a.tris, origin, nx, ny, nz, h);
    let in_b = rasterize_inside_grid(&sdf_b.tris, origin, nx, ny, nz, h);

    // 2. Evaluate exact combined SDF on grid points that can affect the zero-isosurface:
    //    any point adjacent to a sign boundary OR inside the smooth blend overlap band.
    let idx3 = |x: usize, y: usize, z: usize| -> usize { (z * ny + y) * nx + x };
    let total = nx * ny * nz;
    let mut phi = vec![0.0f64; total];
    let mut inside = vec![false; total];

    let blend_box = Aabb {
        min: sdf_a.bounds.min.max(sdf_b.bounds.min) - Vec3::splat(k + 2.0 * h),
        max: sdf_a.bounds.max.min(sdf_b.bounds.max) + Vec3::splat(k + 2.0 * h),
    };
    let near_a_box = Aabb {
        min: sdf_a.bounds.min - Vec3::splat(2.0 * h),
        max: sdf_a.bounds.max + Vec3::splat(2.0 * h),
    };
    let near_b_box = Aabb {
        min: sdf_b.bounds.min - Vec3::splat(2.0 * h),
        max: sdf_b.bounds.max + Vec3::splat(2.0 * h),
    };

    let has_neighbor_flip = |grid: &[bool], x: usize, y: usize, z: usize| -> bool {
        let c = grid[idx3(x, y, z)];
        for dz in -1isize..=1 {
            for dy in -1isize..=1 {
                for dx in -1isize..=1 {
                    let nx_i = (x as isize + dx).clamp(0, nx as isize - 1) as usize;
                    let ny_i = (y as isize + dy).clamp(0, ny as isize - 1) as usize;
                    let nz_i = (z as isize + dz).clamp(0, nz as isize - 1) as usize;
                    if grid[idx3(nx_i, ny_i, nz_i)] != c {
                        return true;
                    }
                }
            }
        }
        false
    };

    for z in 1..(nz - 1) {
        let pz = origin.z + (z as f64) * h;
        for y in 1..(ny - 1) {
            let py = origin.y + (y as f64) * h;
            // The triangles nearest to the last evaluated point of this row.
            let mut last = [0u32; 2];
            for x in 1..(nx - 1) {
                let px = origin.x + (x as f64) * h;
                let p = Vec3::new(px, py, pz);
                let id = idx3(x, y, z);
                let ia = in_a[id];
                let ib = in_b[id];
                let in_blend = aabb_contains(&blend_box, p);
                let near_surf = in_blend
                    || (aabb_contains(&near_a_box, p) && has_neighbor_flip(&in_a, x, y, z))
                    || (aabb_contains(&near_b_box, p) && has_neighbor_flip(&in_b, x, y, z));

                let val = if near_surf {
                    let (da_abs, ta) = sdf_a.nearest(p, last[0]);
                    let (db_abs, tb) = sdf_b.nearest(p, last[1]);
                    last = [ta, tb];
                    let da = if ia { -da_abs } else { da_abs };
                    let db = if ib { -db_abs } else { db_abs };
                    combine_sdf(da, db, op, k)
                } else {
                    let raw_in = match op {
                        SmoothBoolOp::Union => ia || ib,
                        SmoothBoolOp::Difference => ia && !ib,
                        SmoothBoolOp::Intersection => ia && ib,
                    };
                    if raw_in {
                        -10.0 * h
                    } else {
                        10.0 * h
                    }
                };
                phi[id] = val;
                inside[id] = val <= 0.0;
            }
        }
    }
    // Keep outer boundary strictly outside (`phi > 0`, `inside = false`) so B=0 is guaranteed.
    for z in 0..nz {
        for y in 0..ny {
            for x in 0..nx {
                if x == 0 || y == 0 || z == 0 || x == nx - 1 || y == ny - 1 || z == nz - 1 {
                    let id = idx3(x, y, z);
                    phi[id] = 10.0 * h;
                    inside[id] = false;
                }
            }
        }
    }

    // 3. Monotone Q_3 manifold topology repair (guarantees 0 non-manifold edges & 0 pinch verts).
    let max_passes = (nx + ny + nz).max(64);
    for _ in 0..max_passes {
        let mut changed = false;
        for z in 0..(nz - 1) {
            let z0_in = z >= 1 && z <= nz - 2;
            let z1_in = z < nz - 2;
            for y in 0..(ny - 1) {
                let y0_in = y >= 1 && y <= ny - 2;
                let y1_in = y < ny - 2;
                for x in 0..(nx - 1) {
                    let mut mask = 0u8;
                    if inside[idx3(x, y, z)] {
                        mask |= 1;
                    }
                    if inside[idx3(x + 1, y, z)] {
                        mask |= 2;
                    }
                    if inside[idx3(x, y + 1, z)] {
                        mask |= 4;
                    }
                    if inside[idx3(x + 1, y + 1, z)] {
                        mask |= 8;
                    }
                    if inside[idx3(x, y, z + 1)] {
                        mask |= 16;
                    }
                    if inside[idx3(x + 1, y, z + 1)] {
                        mask |= 32;
                    }
                    if inside[idx3(x, y + 1, z + 1)] {
                        mask |= 64;
                    }
                    if inside[idx3(x + 1, y + 1, z + 1)] {
                        mask |= 128;
                    }
                    if MANIFOLD_MASK[mask as usize] {
                        continue;
                    }
                    let x0_in = x >= 1 && x <= nx - 2;
                    let x1_in = x < nx - 2;
                    let mut interior = 0u8;
                    if x0_in && y0_in && z0_in {
                        interior |= 1;
                    }
                    if x1_in && y0_in && z0_in {
                        interior |= 2;
                    }
                    if x0_in && y1_in && z0_in {
                        interior |= 4;
                    }
                    if x1_in && y1_in && z0_in {
                        interior |= 8;
                    }
                    if x0_in && y0_in && z1_in {
                        interior |= 16;
                    }
                    if x1_in && y0_in && z1_in {
                        interior |= 32;
                    }
                    if x0_in && y1_in && z1_in {
                        interior |= 64;
                    }
                    if x1_in && y1_in && z1_in {
                        interior |= 128;
                    }
                    let avail = interior & !mask;
                    let mut best_add = avail;
                    let mut best_cnt = avail.count_ones() + 1;
                    let mut sub = avail;
                    while sub != 0 {
                        let cnt = sub.count_ones();
                        if cnt <= best_cnt
                            && MANIFOLD_MASK[(mask | sub) as usize]
                            && (cnt < best_cnt || sub < best_add)
                        {
                            best_cnt = cnt;
                            best_add = sub;
                        }
                        sub = (sub - 1) & avail;
                    }
                    if best_add != 0 {
                        if best_add & 1 != 0 {
                            inside[idx3(x, y, z)] = true;
                        }
                        if best_add & 2 != 0 {
                            inside[idx3(x + 1, y, z)] = true;
                        }
                        if best_add & 4 != 0 {
                            inside[idx3(x, y + 1, z)] = true;
                        }
                        if best_add & 8 != 0 {
                            inside[idx3(x + 1, y + 1, z)] = true;
                        }
                        if best_add & 16 != 0 {
                            inside[idx3(x, y, z + 1)] = true;
                        }
                        if best_add & 32 != 0 {
                            inside[idx3(x + 1, y, z + 1)] = true;
                        }
                        if best_add & 64 != 0 {
                            inside[idx3(x, y + 1, z + 1)] = true;
                        }
                        if best_add & 128 != 0 {
                            inside[idx3(x + 1, y + 1, z + 1)] = true;
                        }
                        changed = true;
                    }
                }
            }
        }
        if !changed {
            break;
        }
    }

    // 4. Surface Nets dual vertex placement, projected onto the exact smooth surface.
    let mut out = PolyMesh::new();
    out.smooth_angle_deg = look.a.smooth_angle_deg;
    out.weighted_normals = look.a.weighted_normals;

    let mut near: Vec<Near> = Vec::new();
    let mut cell_vert = vec![u32::MAX; total];

    for z in 0..(nz - 1) {
        let pz0 = origin.z + (z as f64) * h;
        for y in 0..(ny - 1) {
            let py0 = origin.y + (y as f64) * h;
            for x in 0..(nx - 1) {
                let c_ids = [
                    idx3(x, y, z),
                    idx3(x + 1, y, z),
                    idx3(x, y + 1, z),
                    idx3(x + 1, y + 1, z),
                    idx3(x, y, z + 1),
                    idx3(x + 1, y, z + 1),
                    idx3(x, y + 1, z + 1),
                    idx3(x + 1, y + 1, z + 1),
                ];
                let mut mask = 0u8;
                for (bit, &cid) in c_ids.iter().enumerate() {
                    if inside[cid] {
                        mask |= 1u8 << bit;
                    }
                }
                if mask == 0 || mask == 255 {
                    continue;
                }
                let px0 = origin.x + (x as f64) * h;
                let corners = [
                    Vec3::new(px0, py0, pz0),
                    Vec3::new(px0 + h, py0, pz0),
                    Vec3::new(px0, py0 + h, pz0),
                    Vec3::new(px0 + h, py0 + h, pz0),
                    Vec3::new(px0, py0, pz0 + h),
                    Vec3::new(px0 + h, py0, pz0 + h),
                    Vec3::new(px0, py0 + h, pz0 + h),
                    Vec3::new(px0 + h, py0 + h, pz0 + h),
                ];
                let mut sum = Vec3::ZERO;
                let mut cnt = 0usize;
                for &(ea, eb) in &CUBE_EDGES {
                    if ((mask >> ea) & 1) != ((mask >> eb) & 1) {
                        let fa = phi[c_ids[ea]];
                        let fb = phi[c_ids[eb]];
                        let denom = fa - fb;
                        let t = if denom.abs() > 1e-12 {
                            (fa / denom).clamp(0.05, 0.95)
                        } else {
                            0.5
                        };
                        sum += corners[ea].lerp(corners[eb], t);
                        cnt += 1;
                    }
                }
                let margin = Vec3::splat(0.02 * h);
                let cell = Aabb { min: corners[0] + margin, max: corners[7] - margin };
                let last = near.last().map_or([0; 2], |n| n.tris);
                let (p, n) = field.project(sum * (1.0 / (cnt as f64)), last, cell, h);
                near.push(n);
                let vi = out.add_vert(p) as u32;
                cell_vert[c_ids[0]] = vi;
            }
        }
    }

    // 5. Emit Surface Nets dual quads across every interior sign-change grid edge.
    let mut emit_quad = |q: [u32; 4], flip: bool| {
        if q.contains(&u32::MAX) {
            return;
        }
        let ring = if flip {
            [q[0] as usize, q[3] as usize, q[2] as usize, q[1] as usize]
        } else {
            [q[0] as usize, q[1] as usize, q[2] as usize, q[3] as usize]
        };
        out.add_face(
            smallvec![ring[0], ring[1], ring[2], ring[3]],
            op_id,
            Some("smooth"),
        );
    };

    for z in 1..(nz - 1) {
        for y in 1..(ny - 1) {
            for x in 1..(nx - 1) {
                let c0 = inside[idx3(x, y, z)];
                // +X edge
                if x + 1 < nx - 1 {
                    let c1 = inside[idx3(x + 1, y, z)];
                    if c0 != c1 {
                        let q = [
                            cell_vert[idx3(x, y - 1, z - 1)],
                            cell_vert[idx3(x, y, z - 1)],
                            cell_vert[idx3(x, y, z)],
                            cell_vert[idx3(x, y - 1, z)],
                        ];
                        emit_quad(q, !c0);
                    }
                }
                // +Y edge
                if y + 1 < ny - 1 {
                    let c1 = inside[idx3(x, y + 1, z)];
                    if c0 != c1 {
                        let q = [
                            cell_vert[idx3(x - 1, y, z - 1)],
                            cell_vert[idx3(x - 1, y, z)],
                            cell_vert[idx3(x, y, z)],
                            cell_vert[idx3(x, y, z - 1)],
                        ];
                        emit_quad(q, !c0);
                    }
                }
                // +Z edge
                if z + 1 < nz - 1 {
                    let c1 = inside[idx3(x, y, z + 1)];
                    if c0 != c1 {
                        let q = [
                            cell_vert[idx3(x - 1, y - 1, z)],
                            cell_vert[idx3(x, y - 1, z)],
                            cell_vert[idx3(x, y, z)],
                            cell_vert[idx3(x - 1, y, z)],
                        ];
                        emit_quad(q, !c0);
                    }
                }
            }
        }
    }

    if out.faces.is_empty() {
        return Err("smooth boolean produced an empty mesh".into());
    }
    transfer_look(&mut out, look, field, Some(near));
    let inv = MeshInvariants::compute(&out);
    if inv.boundary_edges == 0 && inv.signed_volume < 0.0 {
        out.flip_winding();
    }
    Ok(out)
}
