//! Smooth booleans that re-mesh only where the two surfaces blend.
//!
//! The polynomial smooth minimum has finite support: where the distances to the two inputs
//! differ by the blend band `k` or more, the blended surface *is* one of the inputs. So the
//! result is assembled from three pieces:
//!
//! 1. a **patch**: Surface Nets over the sparse set of grid cells in which blending happens,
//!    found by descending a block tree with the 1-Lipschitz bound of the distance field;
//! 2. the input faces that touch no patch cell, untouched;
//! 3. the input triangles that cross the border of the patch, clipped to the outside of it.
//!
//! Clipping happens exactly on the faces of the grid cells, so the seam is combinatorial: the
//! polyline an input surface draws on a border face becomes a fan around the vertex of the patch
//! cell behind that face, and the point where it crosses a border edge joins the neighboring fans.
//! No point is ever matched by distance.
//!
//! A border the grid cannot resolve (a surface that enters and leaves a cell face through the same
//! edge, say) leaves unpaired edges. The patch then grows over that spot and is built again. When
//! that does not settle, the caller falls back to the full grid.

use super::round::round_off;
use super::tidy::{height, normal, Facet, Rank, Seam};
use super::{join, par_map, smin_poly, transfer_look, Field, Look, Near, Probe, CUBE_EDGES, MANIFOLD_MASK};
use crate::boolean::{check_self_intersections, OverlapCheck, SELF_INTERSECTION_BUDGET};
use crate::fasthash::{FastMap, FastSet};
use crate::invariants::MeshInvariants;
use crate::math::{Aabb, Vec3};
use crate::mesh::{edge_key, Face, PolyMesh};
use smallvec::{smallvec, SmallVec};

/// Blocks of 2x2x2 cells one patch may hold; a finer grid than that is coarsened.
const MAX_BLOCKS: usize = 60_000;
/// How often the patch may grow over a border it cannot resolve.
const MAX_ROUNDS: usize = 5;
/// Where the grid starts, in cells before the zone. Off the round coordinates scripts are full of,
/// so that no vertex lies on it. A body can still graze a grid plane over a long way, or have a tip
/// that ends between the grid points. Then another start does better.
const SHIFTS: [Vec3; 3] = [Vec3::new(0.3184, 0.3679, 0.4441), Vec3::new(0.7171, 0.8281, 0.1459), Vec3::new(0.0902, 0.6180, 0.7716)];
/// Cells along each axis: lattice coordinates pack into 21 bits.
const MAX_AXIS: f64 = (1u32 << 20) as f64;

type Cell = [i32; 3];

#[inline]
fn pack(c: Cell) -> u64 {
    // Cells and corners may sit slightly below the origin after the patch has grown.
    let f = |v: i32| (i64::from(v) + 512) as u64 & 0x1F_FFFF;
    f(c[0]) | f(c[1]) << 21 | f(c[2]) << 42
}

#[inline]
fn offset(c: Cell, d: Cell) -> Cell {
    [c[0] + d[0], c[1] + d[1], c[2] + d[2]]
}

/// The corner `bit` (x, y, z in bits 0, 1, 2) of a cell.
#[inline]
fn corner(c: Cell, bit: usize) -> Cell {
    [c[0] + (bit & 1) as i32, c[1] + ((bit >> 1) & 1) as i32, c[2] + ((bit >> 2) & 1) as i32]
}

#[inline]
fn axis_of(v: Vec3, axis: usize) -> f64 {
    match axis {
        0 => v.x,
        1 => v.y,
        _ => v.z,
    }
}

#[inline]
fn axis_mut(v: &mut Vec3, axis: usize) -> &mut f64 {
    match axis {
        0 => &mut v.x,
        1 => &mut v.y,
        _ => &mut v.z,
    }
}

/// The grid: `world = origin + h * lattice`, cells have integer corners.
#[derive(Clone, Copy)]
struct Lattice {
    origin: Vec3,
    h: f64,
}

impl Lattice {
    #[inline]
    fn world(&self, c: Cell) -> Vec3 {
        self.origin + Vec3::new(f64::from(c[0]), f64::from(c[1]), f64::from(c[2])) * self.h
    }

    #[inline]
    fn local(&self, p: Vec3) -> Vec3 {
        (p - self.origin) * (1.0 / self.h)
    }

    /// The inside of a cell, without its faces: the border of the patch lies on those.
    fn within(&self, c: Cell) -> Aabb {
        let (lo, margin) = (self.world(c), Vec3::splat(1e-3 * self.h));
        Aabb { min: lo + margin, max: lo + Vec3::splat(self.h) - margin }
    }
}

/// A grid corner: the distances to the inputs and the field there, and whether it counts as inside.
struct CornerValue {
    u: f64,
    v: f64,
    f: f64,
    inside: bool,
    tris: [u32; 2],
}

impl CornerValue {
    fn new(field: &Field<'_>, Probe { u, v, tris }: Probe) -> Self {
        let f = field.signs().0 * smin_poly(u, v, field.k);
        Self { u, v, f, inside: f <= 0.0, tris }
    }
}

/// The cells that are re-meshed, with the field at their corners.
struct Patch<'a> {
    field: &'a Field<'a>,
    grid: Lattice,
    /// Where each cell is in `order`.
    cells: FastMap<u64, u32>,
    /// The cells again, as bits by blocks of 8x8x8.
    blocks: FastMap<u64, [u64; 8]>,
    /// Every cell and the values of its corners.
    order: Vec<(Cell, [u32; 8])>,
    corners: FastMap<u64, u32>,
    values: Vec<CornerValue>,
}

/// Where the patch has to grow, or that it cannot.
enum Trouble {
    Grow(Vec<Cell>),
    GiveUp,
}

/// Smooth boolean by re-meshing only the blend, or `None` when the full grid has to do it. Both
/// inputs must be clean solids.
pub(super) fn smooth_boolean(field: &Field<'_>, look: &Look<'_>, h: f64, op_id: u32) -> Option<PolyMesh> {
    let zone = blend_zone(field, h);
    for shift in SHIFTS {
        let mut patch = Patch::find(field, zone, h, shift)?;
        if let Some(mut out) = patch.grow(look, op_id) {
            let (closure, crossing) = join(|| MeshInvariants::check_manifold_closure(&out), || crosses_itself(&out, patch.bounds(zone)));
            if out.faces.is_empty() {
                return None;
            }
            if matches!(closure, (true, _, 0)) && crossing != OverlapCheck::Overlap {
                if crossing == OverlapCheck::Clear {
                    out.add_certificates(true, out.faces_have_distinct_verts(0));
                }
                return Some(out);
            }
        }
    }
    None
}

/// Whether any faces in `zone` pass through each other. All others come from one clean input, or
/// from two that are apart there.
fn crosses_itself(mesh: &PolyMesh, zone: Aabb) -> OverlapCheck {
    let mut near = PolyMesh::new();
    let mut ids = vec![usize::MAX; mesh.verts.len()];
    for f in &mesh.faces {
        let mut bb = Aabb::empty();
        f.verts.iter().for_each(|&v| bb.include(mesh.verts[v]));
        if bb.overlaps(&zone, 0.0) {
            let verts: SmallVec<[usize; 4]> = f
                .verts
                .iter()
                .map(|&v| {
                    if ids[v] == usize::MAX {
                        ids[v] = near.add_vert(mesh.verts[v]);
                    }
                    ids[v]
                })
                .collect();
            near.faces.push(Face::new(verts, 0, 0));
        }
    }
    check_self_intersections(&near, SELF_INTERSECTION_BUDGET)
}

/// The box outside which the inputs cannot blend, which is empty when they are nowhere close.
fn blend_zone(field: &Field<'_>, h: f64) -> Aabb {
    let pad = Vec3::splat(field.k + 2.0 * h);
    let (a, b) = (field.a.bounds, field.b.bounds);
    Aabb { min: a.min.max(b.min) - pad, max: a.max.min(b.max) + pad }
}

impl<'a> Patch<'a> {
    /// The blended mesh, after adding the cells that turn out to be missing.
    fn grow(&mut self, look: &Look<'_>, op_id: u32) -> Option<PolyMesh> {
        for _ in 0..MAX_ROUNDS {
            match self.build(look, op_id) {
                Ok(out) => return Some(out),
                Err(Trouble::GiveUp) => return None,
                Err(Trouble::Grow(cells)) => {
                    let before = self.order.len();
                    for c in cells {
                        for n in 0..27 {
                            self.add(offset(c, [n % 3 - 1, n / 3 % 3 - 1, n / 9 - 1]));
                        }
                    }
                    if self.order.len() == before || self.order.len() > 8 * MAX_BLOCKS {
                        return None;
                    }
                }
            }
        }
        None
    }

    /// Finds every cell the blend passes through.
    fn find(field: &'a Field<'a>, zone: Aabb, mut h: f64, shift: Vec3) -> Option<Self> {
        for _ in 0..4 {
            let grid = Lattice { origin: zone.min - shift * h, h };
            let size = zone.max - grid.origin;
            if size.x.min(size.y).min(size.z) <= 0.0 {
                return Some(Self::from_blocks(field, grid, &[]));
            }
            if size.x.max(size.y).max(size.z) / h > MAX_AXIS {
                return None;
            }
            match blocks(field, grid, size) {
                Ok(blocks) => return Some(Self::from_blocks(field, grid, &blocks)),
                Err(count) => h *= (count as f64 / MAX_BLOCKS as f64).sqrt() * 1.1,
            }
        }
        None
    }

    fn from_blocks(field: &'a Field<'a>, grid: Lattice, blocks: &[Block]) -> Self {
        let mut corners: FastMap<u64, u32> = FastMap::with_capacity_and_hasher(blocks.len() * 10, Default::default());
        let mut todo: Vec<(Cell, &Block)> = Vec::with_capacity(blocks.len() * 10);
        let mut lattice: Vec<[u32; 27]> = Vec::with_capacity(blocks.len());
        for block in blocks {
            lattice.push(std::array::from_fn(|i| {
                let i = i as i32;
                let c = offset(block.at, [i % 3, i / 3 % 3, i / 9]);
                *corners.entry(pack(c)).or_insert_with(|| {
                    todo.push((c, block));
                    todo.len() as u32 - 1
                })
            }));
        }
        let values = par_map(&todo, 64, |&(c, block)| {
            let known = c == offset(block.at, [1; 3]);
            CornerValue::new(field, if known { block.mid } else { field.probe(grid.world(c), block.mid.tris) })
        });
        let mut patch = Self { field, grid, cells: FastMap::default(), blocks: FastMap::default(), order: Vec::with_capacity(blocks.len() * 4), corners, values };
        for (block, ids) in blocks.iter().zip(&lattice) {
            for bit in 0..8 {
                let d = corner([0; 3], bit);
                let ids: [u32; 8] = std::array::from_fn(|b| {
                    let [x, y, z] = corner(d, b);
                    ids[(x + 3 * y + 9 * z) as usize]
                });
                if patch.blends(&ids) {
                    patch.insert(corner(block.at, bit), ids);
                }
            }
        }
        patch
    }

    /// A box around the patch and `zone`.
    fn bounds(&self, zone: Aabb) -> Aabb {
        let mut all = zone;
        for &(c, _) in &self.order {
            all.include(self.grid.world(c));
            all.include(self.grid.world(offset(c, [1; 3])));
        }
        all
    }

    /// Whether the blended surface, or the part of an input it replaces, passes through the cell
    /// with these corners. A pass the corners miss shows up later, as trouble.
    fn blends(&self, ids: &[u32; 8]) -> bool {
        let v = ids.map(|i| &self.values[i as usize]);
        let k = self.field.k + 0.5 * self.grid.h;
        let differs = |f: &dyn Fn(&CornerValue) -> bool| v.iter().any(|x| f(x) != f(v[0]));
        let near = 0.25 * self.grid.h;
        (v.iter().any(|x| (x.u - x.v).abs() < k) || differs(&|x| x.u > x.v))
            && (differs(&|x| x.f <= 0.0) || differs(&|x| x.u.min(x.v) <= 0.0) || v.iter().any(|x| x.u.min(x.v).abs() < near))
    }

    fn insert(&mut self, c: Cell, corners: [u32; 8]) {
        let Self { cells, blocks, order, .. } = self;
        cells.entry(pack(c)).or_insert_with(|| {
            let [x, y, z] = c.map(|v| (v & 7) as usize);
            blocks.entry(pack(c.map(|v| v >> 3))).or_default()[z] |= 1 << (x + 8 * y);
            order.push((c, corners));
            order.len() as u32 - 1
        });
    }

    /// Adds a cell after the first round, with the field at its corners.
    fn add(&mut self, c: Cell) {
        if c.iter().any(|&v| v < -500) || self.has(c) {
            return;
        }
        let ids = std::array::from_fn(|b| {
            let c = corner(c, b);
            let Self { corners, values, field, grid, .. } = self;
            *corners.entry(pack(c)).or_insert_with(|| {
                values.push(CornerValue::new(field, field.probe(grid.world(c), [0; 2])));
                values.len() as u32 - 1
            })
        });
        self.insert(c, ids);
    }

    #[inline]
    fn has(&self, c: Cell) -> bool {
        self.cells.contains_key(&pack(c))
    }

    fn mask(&self, ids: &[u32; 8]) -> u8 {
        ids.iter().enumerate().fold(0, |m, (b, &i)| m | u8::from(self.values[i as usize].inside) << b)
    }

    /// The cells around a corner that are not part of the patch.
    fn missing_around(&self, c: Cell) -> impl Iterator<Item = Cell> + '_ {
        (0..8).map(move |b| offset(corner(c, b), [-1; 3])).filter(|&n| !self.has(n))
    }

    /// Whether any cell from `lo` to `hi` is part of the patch, or that there are too many to tell.
    fn has_any(&self, lo: Cell, hi: Cell) -> bool {
        let (first, last) = (lo.map(|v| v >> 3), hi.map(|v| v >> 3));
        let volume: i64 = (0..3).map(|i| i64::from(last[i] - first[i] + 1)).product();
        if volume > 512 {
            return true;
        }
        for z in first[2]..=last[2] {
            for y in first[1]..=last[1] {
                for x in first[0]..=last[0] {
                    let b = [x, y, z];
                    let Some(cells) = self.blocks.get(&pack(b)) else { continue };
                    let [(x0, x1), (y0, y1), (z0, z1)] = std::array::from_fn(|i| (lo[i].max(b[i] << 3) & 7, hi[i].min((b[i] << 3) + 7) & 7));
                    let row = ((1u64 << (x1 - x0 + 1)) - 1) << x0;
                    let layer = (y0..=y1).fold(0, |m, y| m | row << (8 * y));
                    if cells[z0 as usize..=z1 as usize].iter().any(|c| c & layer != 0) {
                        return true;
                    }
                }
            }
        }
        false
    }

    /// Marks corners as inside until the surface through every cell is a single sheet, which makes
    /// the patch manifold. Corners on the border are shared with the untouched surface and stay.
    fn make_manifold(&mut self) -> Result<(), Trouble> {
        for v in &mut self.values {
            v.inside = v.f <= 0.0;
        }
        let mut work: Vec<u32> = (0..self.order.len() as u32).collect();
        for _ in 0..64 {
            let mut next = Vec::new();
            let mut grow = Vec::new();
            for i in work {
                let (c, ids) = self.order[i as usize];
                let mask = self.mask(&ids);
                if MANIFOLD_MASK[mask as usize] {
                    continue;
                }
                let free = (0..8).filter(|&b| self.missing_around(corner(c, b)).next().is_none()).fold(0u8, |m, b| m | 1 << b);
                let best = |avail: u8| (1..=255u8).filter(|&s| s & !avail == 0 && MANIFOLD_MASK[(mask | s) as usize]).min_by_key(|s| s.count_ones());
                match (best(free & !mask), best(!mask)) {
                    (Some(add), Some(any)) if add.count_ones() == any.count_ones() => {
                        for b in (0..8).filter(|b| add >> b & 1 != 0) {
                            self.values[ids[b] as usize].inside = true;
                            next.extend((0..8).map(|n| self.cells[&pack(offset(corner(corner(c, b), n), [-1; 3]))]));
                        }
                    }
                    _ => (0..8).for_each(|b| grow.extend(self.missing_around(corner(c, b)))),
                }
            }
            if !grow.is_empty() {
                return Err(Trouble::Grow(grow));
            }
            if next.is_empty() {
                return Ok(());
            }
            work = next;
        }
        Err(Trouble::GiveUp)
    }

    /// Meshes the patch and joins it to what is left of the inputs.
    fn build(&mut self, look: &Look<'_>, op_id: u32) -> Result<PolyMesh, Trouble> {
        self.make_manifold()?;
        let grid = self.grid;

        // One vertex in every cell the surface passes through, moved onto the blended surface.
        let mut nets: FastMap<u64, u32> = FastMap::default();
        let mut starts: Vec<(Cell, Vec3, [u32; 2])> = Vec::new();
        for (c, ids) in &self.order {
            let mask = self.mask(ids);
            if mask == 0 || mask == 255 {
                continue;
            }
            let corners = ids.map(|i| &self.values[i as usize]);
            let (mut sum, mut n) = (Vec3::ZERO, 0.0);
            for &(a, b) in &CUBE_EDGES {
                if (mask >> a ^ mask >> b) & 1 != 0 {
                    let (fa, fb) = (corners[a].f, corners[b].f);
                    let t = if (fa - fb).abs() > 1e-12 { (fa / (fa - fb)).clamp(0.05, 0.95) } else { 0.5 };
                    sum += grid.world(corner(*c, a)).lerp(grid.world(corner(*c, b)), t);
                    n += 1.0;
                }
            }
            nets.insert(pack(*c), starts.len() as u32);
            starts.push((*c, sum * (1.0 / n), corners[0].tris));
        }
        let points = par_map(&starts, 64, |&(c, p, tris)| {
            self.field.project(p, tris, grid.within(c), grid.h)
        });

        // What is left of the inputs, and the border it draws on the patch.
        let (a, b) = join(|| Remainder::cut(self, look, 0), || Remainder::cut(self, look, 1));
        let sides = [a?, b?];
        self.stitch(look, op_id, &nets, &points, &sides)
    }

    fn stitch(&self, look: &Look<'_>, op_id: u32, nets: &FastMap<u64, u32>, points: &[(Vec3, Near)], sides: &[Remainder; 2]) -> Result<PolyMesh, Trouble> {
        let mut verts: Vec<Vec3> = points.iter().map(|p| p.0).collect();
        let mut near: Vec<Near> = points.iter().map(|p| p.1).collect();
        let mut rank = vec![Rank::Blend; verts.len()];

        // Points of the border become shared vertices of the patch and the clipped faces.
        let mut ids: [FastMap<u32, u32>; 2] = [FastMap::default(), FastMap::default()];
        let mut crossing: FastMap<(u8, u64), u32> = FastMap::default();
        let mut facets: Vec<Facet> = Vec::new();
        let mut border: Vec<(u32, u32)> = Vec::new();
        let mut trouble: Vec<Cell> = Vec::new();
        let mut vertex = |side: usize, p: u32, tris: [u32; 2], ids: &mut [FastMap<u32, u32>; 2]| {
            let next = verts.len() as u32;
            let id = *ids[side].entry(p).or_insert(next);
            if id == next {
                let at = sides[side].world(p, self.grid, look.input(side).0);
                verts.push(at);
                rank.push(sides[side].rank(p));
                near.push(Near { tris, side: f64::NAN });
            }
            (id, id == next)
        };
        for (side, rest) in sides.iter().enumerate() {
            for &(cell, u, v) in &rest.border {
                let Some(&center) = nets.get(&pack(cell)) else {
                    trouble.push(cell);
                    continue;
                };
                let [u, v] = [u, v].map(|p| {
                    let (id, new) = vertex(side, p, points[center as usize].1.tris, &mut ids);
                    if new {
                        if let Some(edge) = rest.grid_edge(p) {
                            if crossing.insert(edge, id).is_some() {
                                trouble.push(cell);
                            }
                        }
                    }
                    id
                });
                border.push((u, v));
                facets.push(Facet { ring: smallvec![center, v, u], from: None });
            }
        }

        // The quad across every grid edge that changes sign. On the border it shrinks to the
        // triangles between the patch cells that are there and the point on the edge.
        const AROUND: [[Cell; 4]; 3] = [
            [[0, -1, -1], [0, 0, -1], [0, 0, 0], [0, -1, 0]],
            [[-1, 0, -1], [-1, 0, 0], [0, 0, 0], [0, 0, -1]],
            [[-1, -1, 0], [0, -1, 0], [0, 0, 0], [-1, 0, 0]],
        ];
        let mut seen: FastSet<(u8, u64)> = FastSet::default();
        for (c, ids) in &self.order {
            let mask = self.mask(ids);
            if mask == 0 || mask == 255 {
                continue;
            }
            for &(ea, eb) in &CUBE_EDGES {
                let inside = mask >> ea & 1 != 0;
                if inside == (mask >> eb & 1 != 0) {
                    continue;
                }
                let from = corner(*c, ea);
                let axis = (eb - ea).trailing_zeros() as usize;
                let key = (axis as u8, pack(from));
                if !seen.insert(key) {
                    continue;
                }
                let cells = AROUND[axis].map(|d| offset(from, d));
                let mut ring = cells.map(|n| nets.get(&pack(n)).copied().unwrap_or(u32::MAX));
                if !ring.contains(&u32::MAX) {
                    if !inside {
                        ring.swap(1, 3);
                    }
                    facets.push(Facet { ring: SmallVec::from(ring), from: None });
                    continue;
                }
                let Some(&x) = crossing.get(&key) else {
                    trouble.extend(cells.iter().filter(|&&n| !self.has(n)));
                    continue;
                };
                for i in 0..4 {
                    let (p, q) = (ring[i], ring[(i + 1) % 4]);
                    if p != u32::MAX && q != u32::MAX {
                        facets.push(Facet { ring: if inside { smallvec![p, q, x] } else { smallvec![q, p, x] }, from: None });
                    }
                }
            }
        }

        // Every edge of the patch must be paired, inside the patch or with the border.
        let mut edges: FastMap<(u32, u32), i32> = FastMap::with_capacity_and_hasher(facets.len() * 2, Default::default());
        let patch_edges = facets.iter().flat_map(|f| (0..f.ring.len()).map(|i| (f.ring[i], f.ring[(i + 1) % f.ring.len()])));
        for (u, v) in patch_edges.chain(border) {
            let (key, dir) = if u < v { ((u, v), 1) } else { ((v, u), 1 << 8) };
            *edges.entry(key).or_insert(0) += dir;
        }
        let unpaired: Vec<(u32, u32)> = edges.iter().filter(|(_, &n)| n != 1 | 1 << 8).map(|(&e, _)| e).collect();

        // The clipped faces join in.
        for (side, rest) in sides.iter().enumerate() {
            for &(ti, ring) in &rest.pieces {
                let tris = if side == 0 { [ti, 0] } else { [0, ti] };
                let mut ring = ring.map(|p| vertex(side, p, tris, &mut ids).0);
                if look.flips(side) {
                    ring.reverse();
                }
                facets.push(Facet { ring: SmallVec::from_slice(&ring), from: Some((side as u8, ti)) });
            }
        }
        trouble.extend(unpaired.iter().map(|&(u, v)| {
            let p = self.grid.local((verts[u as usize] + verts[v as usize]) * 0.5);
            [p.x, p.y, p.z].map(|c| c.floor() as i32)
        }));
        if !trouble.is_empty() {
            trouble.sort_unstable();
            trouble.dedup();
            return Err(Trouble::Grow(trouble));
        }

        // Then the seam is freed of slivers.
        let mut outside = FastSet::default();
        for (side, rest) in sides.iter().enumerate() {
            let mesh = look.input(side).0;
            let mut touched = vec![false; mesh.verts.len()];
            for &p in ids[side].keys() {
                if let Some(t) = touched.get_mut(p as usize) {
                    *t = true;
                }
            }
            for &fi in &rest.whole {
                let ring = &mesh.faces[fi as usize].verts;
                for (i, &u) in ring.iter().enumerate() {
                    let v = ring[(i + 1) % ring.len()];
                    if touched[u] && touched[v] {
                        let (u, v) = (ids[side][&(u as u32)], ids[side][&(v as u32)]);
                        outside.insert((u.min(v), u.max(v)));
                    }
                }
            }
        }

        // Clipping a face with more than three corners shows the diagonals it was split along. One
        // that joins two corners with an edge elsewhere gets a corner of its own.
        let mut inner: FastMap<(u32, u32), SmallVec<[u32; 2]>> = FastMap::default();
        for (i, f) in facets.iter().enumerate() {
            let Some((side, ti)) = f.from else { continue };
            if look.input(usize::from(side)).0.faces[look.source(usize::from(side), ti)].verts.len() == 3 {
                continue;
            }
            for k in 0..3 {
                let (u, v) = (f.ring[k], f.ring[(k + 1) % 3]);
                if rank[u as usize] == Rank::Input && rank[v as usize] == Rank::Input {
                    inner.entry((u.min(v), u.max(v))).or_default().push(i as u32);
                }
            }
        }
        let mut doubled: Vec<_> = inner.into_iter().filter(|(e, on)| on.len() + 2 * usize::from(outside.contains(e)) > 2).collect();
        doubled.sort_unstable();
        for ((u, v), on) in doubled {
            let face = |f: u32| facets[f as usize].from.map(|(side, ti)| (side, look.source(usize::from(side), ti)));
            let Some((&f, &g)) = on.iter().enumerate().find_map(|(i, f)| on[i + 1..].iter().find(|&&g| face(*f) == face(g)).map(|g| (f, g))) else {
                continue;
            };
            let mid = verts.len() as u32;
            verts.push((verts[u as usize] + verts[v as usize]) * 0.5);
            rank.push(Rank::EdgeCut);
            near.push(Near { side: f64::NAN, ..near[u as usize] });
            for f in [f, g] {
                let Facet { ring, from } = &mut facets[f as usize];
                let mut other = ring.clone();
                ring.iter_mut().filter(|w| **w == u).for_each(|w| *w = mid);
                other.iter_mut().filter(|w| **w == v).for_each(|w| *w = mid);
                let from = *from;
                facets.push(Facet { ring: other, from });
            }
        }
        let mut seam = Seam { verts, rank, facets, outside, h: self.grid.h };
        // The points of the border have not been measured yet.
        let mut open: Vec<u32> = Vec::new();
        for &v in seam.facets.iter().flat_map(|f| &f.ring) {
            let n = &mut near[v as usize];
            if n.side.is_nan() {
                n.side = 0.0;
                open.push(v);
            }
        }
        let measured = par_map(&open, 64, |&v| {
            let (p, hint) = (seam.verts[v as usize], near[v as usize].tris);
            let ((da, ta), (db, tb)) = (self.field.a.nearest(p, hint[0]), self.field.b.nearest(p, hint[1]));
            Near { tris: [ta, tb], side: da - db }
        });
        open.iter().zip(measured).for_each(|(&v, n)| near[v as usize] = n);
        round_off(&mut seam, &near, self.field, look, |p| {
            let p = self.grid.local(p);
            let c = [p.x, p.y, p.z].map(|v| v.floor() as i32);
            (pack(c), self.grid.within(c))
        });
        seam.tidy();
        Ok(self.assemble(look, op_id, seam, &near, sides, &ids))
    }

    /// The result: the blended faces, then the clipped and the untouched faces of the inputs.
    fn assemble(&self, look: &Look<'_>, op_id: u32, seam: Seam, near: &[Near], sides: &[Remainder; 2], ids: &[FastMap<u32, u32>; 2]) -> PolyMesh {
        let mut out = PolyMesh::new();
        out.smooth_angle_deg = look.a.smooth_angle_deg;
        out.weighted_normals = look.a.weighted_normals;
        out.faces.reserve(seam.facets.len() + sides[0].whole.len() + sides[1].whole.len());
        out.verts.reserve(seam.verts.len() + sides[0].whole.len() + sides[1].whole.len());
        let mut placed = vec![usize::MAX; seam.verts.len()];
        let mut place = |out: &mut PolyMesh, v: u32| {
            let at = &mut placed[v as usize];
            if *at == usize::MAX {
                *at = out.verts.len();
                out.verts.push(seam.verts[v as usize]);
            }
            *at
        };

        let mut blend_near: Vec<Near> = Vec::with_capacity(seam.verts.len());
        for f in seam.facets.iter().filter(|f| f.from.is_none()) {
            let verts: SmallVec<[usize; 4]> = f
                .ring
                .iter()
                .map(|&v| {
                    let at = place(&mut out, v);
                    if at == blend_near.len() {
                        blend_near.push(near[v as usize]);
                    }
                    at
                })
                .collect();
            out.add_face(verts, op_id, Some("smooth"));
        }
        transfer_look(&mut out, look, self.field, Some(blend_near));

        for f in &seam.facets {
            let Some((side, ti)) = f.from else { continue };
            let verts = f.ring.iter().map(|&v| place(&mut out, v)).collect();
            let mut face = look.piece(usize::from(side), ti, verts, &mut out);
            // A piece narrower than a cell is part of the blend as far as anyone can see.
            if self.field.k > 0.0 && height(&seam.verts, &f.ring, normal(&seam.verts, &f.ring)) < self.grid.h {
                face.add_tag("smooth");
            }
            out.faces.push(face);
        }
        for (side, rest) in sides.iter().enumerate() {
            let mesh = look.input(side).0;
            let mut placed = vec![usize::MAX; mesh.verts.len()];
            for &v in rest.whole.iter().flat_map(|&fi| &mesh.faces[fi as usize].verts) {
                if placed[v] == usize::MAX {
                    placed[v] = match ids[side].get(&(v as u32)) {
                        Some(&id) => place(&mut out, id),
                        None => out.add_vert(mesh.verts[v]),
                    };
                }
            }
            let first = out.faces.len();
            let faces = par_map(&rest.whole, 512, |&fi| {
                let mut f = Face { uvs: Vec::new(), surface: None, ..mesh.faces[fi as usize].clone() };
                f.verts.iter_mut().for_each(|v| *v = placed[*v]);
                if look.flips(side) {
                    f.verts.reverse();
                    f.colors.reverse();
                }
                look.dress(&mut f, side, &out.verts);
                f
            });
            out.faces.extend(faces);
            for i in first..out.faces.len() {
                out.faces[i].lineage = out.alloc_lineage();
            }
        }
        out
    }
}

/// Eight cells that the blend may pass through, and the field in their middle.
struct Block {
    at: Cell,
    mid: Probe,
}

/// The 2x2x2 blocks that the blend may pass through, or an estimate of their number when there are
/// too many.
fn blocks(field: &Field<'_>, grid: Lattice, size: Vec3) -> Result<Vec<Block>, usize> {
    // Halves blocks down to `until`, dropping those the blend is nowhere near.
    let descend = |start: (Cell, i32, [u32; 2]), until: i32| {
        let mut stack = vec![start];
        let mut found = Vec::new();
        while let Some((at, side, tris)) = stack.pop() {
            let half = f64::from(side) * 0.5;
            let mid = grid.world(at) + Vec3::splat(half * grid.h);
            let Some(mid) = field.near_blend(mid, half * grid.h * 3f64.sqrt(), tris) else { continue };
            if side == until {
                found.push((side, Block { at, mid }));
                if found.len() > 4 * MAX_BLOCKS {
                    break;
                }
                continue;
            }
            let s = side / 2;
            for bit in 0..8 {
                let d = corner([0; 3], bit);
                stack.push((offset(at, d.map(|v| v * s)), s, mid.tris));
            }
        }
        found
    };
    let cells = (size.x.max(size.y).max(size.z) / grid.h).ceil() as i32 + 1;
    let top = (cells as u32).next_power_of_two().max(16) as i32;
    let coarse = descend(([0; 3], top, [0; 2]), (top / 16).max(8));
    let found: Vec<_> = par_map(&coarse, 1, |(side, b)| descend((b.at, *side, b.mid.tris), 2)).into_iter().flatten().map(|f| f.1).collect();
    if found.len() > MAX_BLOCKS { Err(found.len()) } else { Ok(found) }
}

/// What a point of a clipped triangle lies on, beyond the triangle itself.
#[derive(Clone, Copy)]
enum On {
    /// A grid plane and an edge of the input.
    Edge,
    /// Two grid planes, by label.
    Planes(Label, Label),
}

/// What the polygon edge after a point lies on: `-1 - i` is edge `i` of the triangle, others are
/// grid planes.
type Label = i32;

/// Lattice coordinates of the inputs stay below this, so that every plane has a positive label.
const MAX_COORD: i32 = 1 << 28;

#[inline]
fn plane_label(axis: usize, at: i32) -> Label {
    axis as i32 + 3 * (at + MAX_COORD)
}

/// The axis and coordinate of a grid plane.
#[inline]
fn plane_of(label: Label) -> (usize, i32) {
    (label.rem_euclid(3) as usize, label.div_euclid(3) - MAX_COORD)
}

type Poly = SmallVec<[(u32, Label); 8]>;

/// The faces of one input outside the patch.
struct Remainder {
    /// Points in lattice coordinates: the input vertices, then the cuts.
    points: Vec<Vec3>,
    /// What each cut lies on.
    cuts: Vec<On>,
    first_cut: usize,
    /// Untouched faces of the input.
    whole: Vec<u32>,
    /// Pieces of clipped faces: the triangle of the distance field and three points.
    pieces: Vec<(u32, [u32; 3])>,
    /// The border: a patch cell, and an edge of a kept piece on one of its faces.
    border: Vec<(Cell, u32, u32)>,
}

impl Remainder {
    fn world(&self, p: u32, grid: Lattice, mesh: &PolyMesh) -> Vec3 {
        match mesh.verts.get(p as usize) {
            Some(&v) => v,
            None => grid.origin + self.points[p as usize] * grid.h,
        }
    }

    fn rank(&self, p: u32) -> Rank {
        match (p as usize).checked_sub(self.first_cut).map(|i| &self.cuts[i]) {
            None => Rank::Input,
            Some(On::Edge) => Rank::EdgeCut,
            Some(On::Planes(..)) => Rank::Cut,
        }
    }

    /// The grid edge a point lies on, when it lies on two grid planes.
    fn grid_edge(&self, p: u32) -> Option<(u8, u64)> {
        let On::Planes(p1, p2) = *self.cuts.get((p as usize).checked_sub(self.first_cut)?)? else { return None };
        let q = self.points[p as usize];
        let mut c = [q.x, q.y, q.z].map(|v| v.floor() as i32);
        let ((a1, at1), (a2, at2)) = (plane_of(p1), plane_of(p2));
        c[a1] = at1;
        c[a2] = at2;
        Some(((3 - a1 - a2) as u8, pack(c)))
    }

    /// Clips input `side` to the outside of the patch and drops what the boolean removes.
    fn cut(patch: &Patch<'_>, look: &Look<'_>, side: usize) -> Result<Self, Trouble> {
        let (mesh, sdf) = look.input(side);
        let mut cutter = Cutter {
            patch,
            points: mesh.verts.iter().map(|&p| patch.grid.local(p)).collect(),
            cuts: Vec::new(),
            ids: FastMap::default(),
            edge_cuts: FastMap::default(),
            lines: Vec::new(),
            kept: Vec::new(),
            tri: 0,
            ring: [0; 3],
            degenerate: false,
        };
        let mut bounds = Aabb::empty();
        for (c, _) in &patch.order {
            bounds.include(Vec3::new(f64::from(c[0]), f64::from(c[1]), f64::from(c[2])));
        }
        bounds.max += Vec3::splat(1.0);

        if !cutter.points.iter().all(|p| p.x.abs().max(p.y.abs()).max(p.z.abs()) < f64::from(MAX_COORD - 1)) {
            return Err(Trouble::GiveUp);
        }

        // Pass 1: cut the triangles that cross the patch. `kept` ranges are per triangle.
        let corner_ids = |ti: usize| {
            let (fi, c) = sdf.src[ti];
            c.map(|c| mesh.faces[fi as usize].verts[c as usize] as u32)
        };
        let mut ranges: Vec<Option<(u32, u32)>> = vec![None; sdf.tris.len()];
        let mut line_ranges = vec![(0u32, 0u32); sdf.tris.len()];
        for ti in 0..sdf.tris.len() {
            let ring = corner_ids(ti);
            let [a, b, c] = ring.map(|v| cutter.points[v as usize]);
            let bb = Aabb { min: a.min(b).min(c), max: a.max(b).max(c) };
            if !bb.overlaps(&bounds, 0.0) {
                continue;
            }
            cutter.tri = ti as u32;
            cutter.ring = ring;
            let (start, first_line) = (cutter.kept.len(), cutter.lines.len());
            let poly: Poly = (0..3).map(|i| (ring[i], -1 - i as i32)).collect();
            if cutter.clip(poly) {
                ranges[ti] = Some((start as u32, cutter.kept.len() as u32));
                cutter.lines[first_line..].sort_unstable();
                line_ranges[ti] = (first_line as u32, cutter.lines.len() as u32);
            } else {
                cutter.kept.truncate(start);
                cutter.lines.truncate(first_line);
            }
        }
        if cutter.degenerate {
            return Err(Trouble::GiveUp);
        }
        // Cuts that ended up in no piece need not show in the faces next to them.
        let used: FastSet<u32> = ranges
            .iter()
            .flatten()
            .flat_map(|&(s, e)| &cutter.kept[s as usize..e as usize])
            .flatten()
            .map(|&(p, _)| p)
            .collect();
        let mut on_cut_edge = vec![false; mesh.verts.len()];
        cutter.edge_cuts.retain(|&(u, w), v| {
            v.retain(|p| used.contains(p));
            let keep = !v.is_empty();
            on_cut_edge[u] |= keep;
            on_cut_edge[w] |= keep;
            keep
        });

        // Pass 2: a face without any cut is kept or dropped as a whole.
        let mut out = Self {
            points: Vec::new(),
            cuts: Vec::new(),
            first_cut: mesh.verts.len(),
            whole: Vec::new(),
            pieces: Vec::new(),
            border: Vec::new(),
        };
        let mut ti = 0;
        while ti < sdf.src.len() {
            let fi = sdf.src[ti].0;
            let end = ti + sdf.src[ti..].iter().take_while(|s| s.0 == fi).count();
            let f = &mesh.faces[fi as usize];
            let n = f.verts.len();
            let is_cut = ranges[ti..end].iter().any(Option::is_some)
                || (0..n).any(|i| {
                    let (u, v) = (f.verts[i], f.verts[(i + 1) % n]);
                    on_cut_edge[u] && on_cut_edge[v] && cutter.edge_cuts.contains_key(&edge_key(u, v))
                });
            if !is_cut {
                let t = sdf.tris[ti];
                if patch.field.keeps((t[0] + t[1] + t[2]) * (1.0 / 3.0), side) {
                    out.whole.push(fi);
                }
            }
            for ti in ti..end {
                if !is_cut {
                    break;
                }
                let ring = corner_ids(ti);
                let whole = [(0..3).map(|i| (ring[i], -1 - i as i32)).collect::<Poly>()];
                cutter.ring = ring;
                let polys = match ranges[ti] {
                    Some((s, e)) => &cutter.kept[s as usize..e as usize],
                    None => &whole[..],
                };
                for poly in polys {
                    cutter.finish(poly, ti as u32, line_ranges[ti], side, look.flips(side), &mut out)?;
                }
            }
            ti = end;
        }
        out.points = cutter.points;
        out.cuts = cutter.cuts;
        Ok(out)
    }
}

/// Cuts the triangles of one input along the cells of the patch.
struct Cutter<'a> {
    patch: &'a Patch<'a>,
    points: Vec<Vec3>,
    cuts: Vec<On>,
    /// Every cut by what it lies on, so that both sides of a cut share it.
    ids: FastMap<(u64, u64), u32>,
    /// The cuts on each edge of the input.
    edge_cuts: FastMap<(usize, usize), SmallVec<[u32; 4]>>,
    /// The grid planes the pieces of a triangle end on, each with the points there. Sorted within
    /// the range of every triangle.
    lines: Vec<(Label, u32)>,
    kept: Vec<Poly>,
    /// The triangle being cut, and its corners.
    tri: u32,
    ring: [u32; 3],
    /// A point of the input lies exactly on a grid plane.
    degenerate: bool,
}

impl Cutter<'_> {
    /// Collects the parts of `poly` outside the patch in `kept`. Returns false when it lies
    /// outside altogether.
    fn clip(&mut self, poly: Poly) -> bool {
        let mut bb = Aabb::empty();
        poly.iter().for_each(|&(p, _)| bb.include(self.points[p as usize]));
        let lo = [bb.min.x, bb.min.y, bb.min.z].map(|v| v.floor() as i32);
        let hi = [bb.max.x, bb.max.y, bb.max.z].map(|v| v.ceil() as i32 - 1);
        let span: [i32; 3] = std::array::from_fn(|i| hi[i] - lo[i]);
        if !self.patch.has_any(lo, hi) {
            self.note(&poly);
            self.kept.push(poly);
            return false;
        }
        let axis = (0..3).max_by_key(|&i| span[i]).unwrap_or(0);
        if span[axis] <= 0 {
            // A single cell, and it is part of the patch.
            self.note(&poly);
            return true;
        }
        let at = lo[axis] + span[axis] / 2 + 1;
        let (below, above) = self.split(&poly, axis, at);
        if below.len() < 3 || above.len() < 3 {
            self.degenerate = true;
            return true;
        }
        let start = self.kept.len();
        let cut = [self.clip(below), self.clip(above)];
        if cut == [false, false] {
            // Neither half touches the patch, so the split was for nothing.
            self.kept.truncate(start);
            self.note(&poly);
            self.kept.push(poly);
            return false;
        }
        true
    }

    fn note(&mut self, poly: &Poly) {
        for (i, &(p, label)) in poly.iter().enumerate() {
            if label >= 0 {
                self.lines.extend([(label, p), (label, poly[(i + 1) % poly.len()].0)]);
            }
        }
    }

    /// Splits a convex polygon by the grid plane `axis = at`.
    fn split(&mut self, poly: &Poly, axis: usize, at: i32) -> (Poly, Poly) {
        let plane = plane_label(axis, at);
        let level = f64::from(at);
        let side = |s: &Self, p: u32| axis_of(s.points[p as usize], axis) - level;
        let (mut below, mut above) = (Poly::new(), Poly::new());
        for i in 0..poly.len() {
            let (p, label) = poly[i];
            let q = poly[(i + 1) % poly.len()].0;
            let (sp, sq) = (side(self, p), side(self, q));
            if sp == 0.0 {
                self.degenerate = true;
            }
            if sp < 0.0 {
                below.push((p, label));
            } else {
                above.push((p, label));
            }
            if (sp < 0.0) != (sq < 0.0) {
                let cut = self.cut_point(p, q, label, axis, plane, level);
                if sp < 0.0 {
                    below.push((cut, plane));
                    above.push((cut, label));
                } else {
                    above.push((cut, plane));
                    below.push((cut, label));
                }
            }
        }
        (below, above)
    }

    fn cut_point(&mut self, p: u32, q: u32, label: Label, axis: usize, plane: i32, level: f64) -> u32 {
        let (key, on, ends) = if label < 0 {
            let (u, v) = self.edge(label);
            (((u as u64) << 32 | v as u64, plane as u32 as u64), On::Edge, (u as u32, v as u32))
        } else {
            let (a, b) = (label.min(plane), label.max(plane));
            ((1 << 63 | u64::from(self.tri), (a as u32 as u64) << 32 | b as u32 as u64), On::Planes(a, b), (p, q))
        };
        if let Some(&id) = self.ids.get(&key) {
            return id;
        }
        let (a, b) = (self.points[ends.0 as usize], self.points[ends.1 as usize]);
        let (sa, sb) = (axis_of(a, axis) - level, axis_of(b, axis) - level);
        let mut x = a.lerp(b, sa / (sa - sb));
        *axis_mut(&mut x, axis) = level;
        let id = self.points.len() as u32;
        self.points.push(x);
        self.cuts.push(on);
        self.ids.insert(key, id);
        if label < 0 {
            self.edge_cuts.entry((ends.0 as usize, ends.1 as usize)).or_default().push(id);
        }
        id
    }

    /// The input edge of a label that names one.
    fn edge(&self, label: Label) -> (usize, usize) {
        let i = (-1 - label) as usize;
        edge_key(self.ring[i] as usize, self.ring[(i + 1) % 3] as usize)
    }

    /// Triangulates a piece outside the patch, with every point its neighbors have on the shared
    /// edges, and records the edges it has on the border.
    fn finish(&self, poly: &Poly, tri: u32, lines: (u32, u32), side: usize, flip: bool, out: &mut Remainder) -> Result<(), Trouble> {
        let mid = poly.iter().fold(Vec3::ZERO, |s, &(p, _)| s + self.points[p as usize]) * (1.0 / poly.len() as f64);
        if !self.patch.field.keeps(self.patch.grid.origin + mid * self.patch.grid.h, side) {
            return Ok(());
        }
        let lines = &self.lines[lines.0 as usize..lines.1 as usize];
        let mut ring: SmallVec<[(u32, Label); 16]> = SmallVec::new();
        for (i, &(p, label)) in poly.iter().enumerate() {
            let q = poly[(i + 1) % poly.len()].0;
            ring.push((p, label));
            let mut on_line: SmallVec<[u32; 16]> = SmallVec::new();
            if label >= 0 {
                let line = &lines[lines.partition_point(|l| l.0 < label)..];
                on_line.extend(line.iter().take_while(|l| l.0 == label).map(|l| l.1));
                on_line.dedup();
            } else if let Some(cuts) = self.edge_cuts.get(&self.edge(label)) {
                on_line.extend_from_slice(cuts);
            }
            if on_line.iter().all(|&x| x == p || x == q) {
                continue;
            }
            let (from, to) = (self.points[p as usize], self.points[q as usize]);
            let dir = to - from;
            let len2 = dir.len_sq();
            let mut between: SmallVec<[(f64, u32); 8]> = on_line
                .iter()
                .filter(|&&x| x != p && x != q)
                .map(|&x| ((self.points[x as usize] - from).dot(dir) / len2, x))
                .filter(|&(t, _)| t > 0.0 && t < 1.0)
                .collect();
            between.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
            ring.extend(between.iter().map(|&(_, x)| (x, label)));
        }
        for (i, &(u, label)) in ring.iter().enumerate() {
            if label < 0 {
                continue;
            }
            let v = ring[(i + 1) % ring.len()].0;
            let (axis, at) = plane_of(label);
            let m = (self.points[u as usize] + self.points[v as usize]) * 0.5;
            let mut cell = [m.x, m.y, m.z].map(|c| c.floor() as i32);
            // The cell across the plane from this piece.
            cell[axis] = if axis_of(mid, axis) > f64::from(at) { at - 1 } else { at };
            if self.patch.has(cell) {
                out.border.push(if flip { (cell, v, u) } else { (cell, u, v) });
            }
        }
        let points: SmallVec<[Vec3; 16]> = ring.iter().map(|&(p, _)| self.points[p as usize]).collect();
        for t in triangulate_convex(&points).ok_or(Trouble::GiveUp)? {
            out.pieces.push((tri, t.map(|i| ring[i].0)));
        }
        Ok(())
    }
}

/// Triangulates a convex polygon that may have points along its edges, best corner first.
/// `None` when it has no area.
fn triangulate_convex(points: &[Vec3]) -> Option<SmallVec<[[usize; 3]; 8]>> {
    let mut left: SmallVec<[usize; 16]> = (0..points.len()).collect();
    let mut out = SmallVec::new();
    let area = |r: &[usize]| (1..r.len() - 1).fold(Vec3::ZERO, |s, i| s + (points[r[i]] - points[r[0]]).cross(points[r[i + 1]] - points[r[0]]));
    let total = area(&left);
    let size = total.len();
    if size <= 0.0 || !size.is_finite() {
        return None;
    }
    let normal = total * (1.0 / size);
    let mut rest = size;
    while left.len() > 3 {
        let n = left.len();
        let mut best: Option<(f64, usize, f64)> = None;
        for i in 0..n {
            let [a, b, c] = [(i + n - 1) % n, i, (i + 1) % n].map(|j| points[left[j]]);
            let ear = (b - a).cross(c - a).dot(normal);
            // What remains must have area too, or its last corners would lie on one line.
            if ear <= 1e-14 * size || rest - ear <= 1e-14 * size {
                continue;
            }
            let quality = ear / ((b - a).len_sq() + (c - b).len_sq() + (a - c).len_sq());
            if best.is_none_or(|(q, ..)| quality > q) {
                best = Some((quality, i, ear));
            }
        }
        let (_, i, ear) = best?;
        out.push([left[(i + n - 1) % n], left[i], left[(i + 1) % n]]);
        left.remove(i);
        rest -= ear;
    }
    out.push([left[0], left[1], left[2]]);
    Some(out)
}
