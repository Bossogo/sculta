//! Draws 2D shapes onto curved surfaces, seen from a direction.
//!
//! The outline becomes a line of edges of the mesh, so an area has a crisp border however coarse
//! or fine the mesh is. Only faces the outline runs through are refined, until each one is crossed
//! by a nearly straight piece of it, and then cut along it. New corners follow the curve that the
//! shading normals describe, so that a coarse ball does not show flat spots around a drawing.
//!
//! Only what can be seen from the direction is drawn on: not the back, nor what is hidden.

use crate::bvh4::Bvh4;
use crate::fasthash::{FastMap, FastSet};
use crate::math::{Aabb, Vec3};
use crate::mesh::{Face, Material, PolyMesh};
use crate::ops::ImprintCurve;
use crate::refine::{edges_of, Edge, EdgeMap, Refiner};
use crate::selector::FaceSelector;
use crate::sorting::SharedSort as _;
use smallvec::SmallVec;

type P2 = (f64, f64);

/// How far the drawn border may lie off the outline, as a share of the size of a shape.
const TOL: f64 = 1.5e-3;
/// Corners this close to the outline, in lengths of their shortest edge, count as on it.
const SNAP: f64 = 0.02;
/// Faces steeper than this toward the viewer are not drawn on.
const GRAZING: f64 = 0.02;
const MAX_ROUNDS: usize = 40;
const MAX_FACES: usize = 400_000;

/// A closed outline in the plane of the drawing, looking at the part.
pub struct Outline {
    pub points: Vec<P2>,
    /// A brush stroke may run over itself. The loops of other shapes cut holes into each other.
    pub stroke: bool,
}

/// Where a drawing is seen from: the direction toward the viewer, and what is right and up there.
#[derive(Clone, Copy, Debug)]
pub struct View {
    pub toward: Vec3,
    right: Vec3,
    up: Vec3,
}

impl View {
    /// `None` for a direction without a length. From the front (0, -1, 0), X is right and Z is up.
    pub fn new(toward: Vec3) -> Option<Self> {
        if !toward.is_finite() || toward.len() < 1e-12 {
            return None;
        }
        let toward = toward.normalized();
        let right = if toward.z.abs() > 1.0 - 1e-9 { Vec3::X } else { Vec3::Z.cross(toward).normalized() };
        Some(Self { toward, right, up: toward.cross(right) })
    }

    pub fn flat(&self, p: Vec3) -> P2 {
        (p.dot(self.right), p.dot(self.up))
    }
}

fn dist(a: P2, b: P2) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// Twice the signed area of a triangle.
fn turn(a: P2, b: P2, c: P2) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

/// The outlines of curves that lie in the plane of the drawing around `at`, or in space. With
/// widths, they are brush strokes.
pub fn outlines(curves: &[ImprintCurve], widths: &[f64], view: &View, at: Vec3) -> Vec<Outline> {
    let o = view.flat(at);
    let place = |pts: &[P2]| pts.iter().map(|p| (p.0 + o.0, p.1 + o.1)).collect::<Vec<P2>>();
    let mut found = Vec::new();
    for curve in curves {
        let (points, closed) = match curve {
            ImprintCurve::Poly2D { pts, closed } => (place(pts), *closed),
            ImprintCurve::Poly3D { pts, closed } => (pts.iter().map(|&p| view.flat(p + at)).collect(), *closed),
            ImprintCurve::Segments2D(segs) => {
                // The pieces come in any order: join them end to end.
                let mut left = segs.clone();
                left.sort_shared_by(|p, q| p.partial_cmp(q).unwrap_or(std::cmp::Ordering::Equal));
                while let Some(first) = left.pop() {
                    let (mut points, mut end) = (vec![first.0], first.1);
                    while let Some(i) = left.iter().position(|s| s.0 == end) {
                        points.push(end);
                        end = left.remove(i).1;
                    }
                    found.push(Outline { points: place(&points), stroke: false });
                }
                continue;
            }
        };
        if widths.is_empty() {
            found.push(Outline { points, stroke: false });
        } else {
            found.extend(stroke(&points, widths, closed));
        }
    }
    found
}

/// The outline of a brush stroke along a line of points. The widths are spread evenly over its
/// length; where one is 0 at an end, the stroke runs out in a point.
/// A line that ends where it starts is closed.
fn stroke(line: &[P2], widths: &[f64], closed: bool) -> Vec<Outline> {
    let mut line = line.to_vec();
    line.dedup_by(|a, b| dist(*a, *b) < 1e-9);
    let ends_meet = line.len() > 3 && dist(line[0], line[line.len() - 1]) < 1e-9;
    if ends_meet {
        line.pop();
    }
    let n = line.len();
    if n < 2 {
        return Vec::new();
    }
    let closed = (closed || ends_meet) && n > 2;
    let mut along = vec![0.0];
    for w in line.windows(2) {
        along.push(along[along.len() - 1] + dist(w[0], w[1]));
    }
    let total = along[n - 1];
    let half = |i: usize| {
        let at = along[i] / total * (widths.len() - 1) as f64;
        let k = (at as usize).min(widths.len().saturating_sub(2));
        let next = widths.get(k + 1).copied().unwrap_or(widths[k]);
        0.5 * (widths[k] + (next - widths[k]) * (at - k as f64))
    };
    let dir = |i: usize, k: usize| {
        let d = dist(line[i], line[k]);
        ((line[k].0 - line[i].0) / d, (line[k].1 - line[i].1) / d)
    };
    // One side of the stroke. Corners are mitred, but no longer than twice the width.
    let side = |sign: f64| {
        let at = |i: usize| {
            let before = if i > 0 { Some(dir(i - 1, i)) } else { closed.then(|| dir(n - 1, 0)) };
            let after = if i + 1 < n { Some(dir(i, i + 1)) } else { closed.then(|| dir(n - 1, 0)) };
            let (a, b) = (before.or(after).unwrap_or((1.0, 0.0)), after.or(before).unwrap_or((1.0, 0.0)));
            let m = (-(a.1 + b.1), a.0 + b.0);
            let k = sign * half(i) * 2.0 / (m.0 * m.0 + m.1 * m.1).max(1.0);
            (line[i].0 + m.0 * k, line[i].1 + m.1 * k)
        };
        (0..n).map(at).collect::<Vec<P2>>()
    };
    let (left, right) = (side(1.0), side(-1.0));
    if closed {
        return [left, right].map(|points| Outline { points, stroke: false }).into();
    }
    // Half a turn around the end of the line, starting on its left when looking along `d`.
    let cap = |at: P2, r: f64, d: P2| {
        (1..8).filter(move |_| r > 1e-9).map(move |i| {
            let (s, c) = (f64::from(i) * std::f64::consts::PI / 8.0).sin_cos();
            (at.0 + r * (d.0 * s - d.1 * c), at.1 + r * (d.1 * s + d.0 * c))
        })
    };
    let back = dir(1, 0);
    let mut points = left;
    points.extend(cap(line[n - 1], half(n - 1), dir(n - 2, n - 1)));
    points.extend(right.into_iter().rev());
    points.extend(cap(line[0], half(0), back));
    vec![Outline { points, stroke: true }]
}

/// A piece of an outline, with how much it turns at its start.
struct Seg {
    a: P2,
    b: P2,
    turn: f64,
    tol: f64,
    stroke: bool,
}

struct Shape(Vec<Seg>);

impl Shape {
    fn new(outlines: &[Outline]) -> Self {
        let mut segs = Vec::new();
        for o in outlines {
            let mut pts = o.points.clone();
            pts.dedup_by(|a, b| dist(*a, *b) < 1e-9);
            if pts.len() > 1 && dist(pts[0], pts[pts.len() - 1]) < 1e-9 {
                pts.pop();
            }
            let n = pts.len();
            if n < 3 {
                continue;
            }
            let far = pts.iter().map(|&p| dist(p, pts[0])).fold(0.0, f64::max);
            for i in 0..n {
                let (z, a, b) = (pts[(i + n - 1) % n], pts[i], pts[(i + 1) % n]);
                let (p, q) = ((a.0 - z.0, a.1 - z.1), (b.0 - a.0, b.1 - a.1));
                let turn = (p.0 * q.1 - p.1 * q.0).atan2(p.0 * q.0 + p.1 * q.1).abs();
                segs.push(Seg { a, b, turn, tol: TOL * far, stroke: o.stroke });
            }
        }
        Self(segs)
    }

    fn holds(&self, p: P2) -> bool {
        let (mut odd, mut wind) = (false, 0);
        for s in &self.0 {
            if (s.a.1 > p.1) != (s.b.1 > p.1) && (turn(s.a, s.b, p) > 0.0) == (s.b.1 > s.a.1) {
                if s.stroke {
                    wind += if s.b.1 > s.a.1 { 1 } else { -1 };
                } else {
                    odd = !odd;
                }
            }
        }
        odd || wind != 0
    }

    fn distance(&self, p: P2) -> f64 {
        let to = |s: &Seg| {
            let d = (s.b.0 - s.a.0, s.b.1 - s.a.1);
            let t = ((p.0 - s.a.0) * d.0 + (p.1 - s.a.1) * d.1) / (d.0 * d.0 + d.1 * d.1);
            let t = t.clamp(0.0, 1.0);
            dist(p, (s.a.0 + d.0 * t, s.a.1 + d.1 * t))
        };
        self.0.iter().map(to).fold(f64::INFINITY, f64::min)
    }

    /// Whether the outline does more within a triangle than cross it once, almost straight.
    fn needs_detail(&self, t: [P2; 3]) -> bool {
        let (lo, hi) = bounds(&t);
        let lens = [0, 1, 2].map(|i| dist(t[i], t[(i + 1) % 3]));
        let (size, least) = (lens[0].max(lens[1]).max(lens[2]), lens[0].min(lens[1]).min(lens[2]));
        let (mut bend, mut crossings, mut tol) = (0.0, [0; 3], f64::INFINITY);
        // Edges crossed well away from their first corner, and from their second one.
        let mut apart = [[false; 2]; 3];
        for s in &self.0 {
            if s.a.0.max(s.b.0) < lo.0 || s.a.0.min(s.b.0) > hi.0 || s.a.1.max(s.b.1) < lo.1 || s.a.1.min(s.b.1) > hi.1 {
                continue;
            }
            let sides = [turn(t[0], t[1], s.a), turn(t[1], t[2], s.a), turn(t[2], t[0], s.a)];
            let inside = sides.iter().all(|&x| x >= 0.0) || sides.iter().all(|&x| x <= 0.0);
            let mut hit = inside;
            if inside {
                bend += s.turn;
            }
            for i in 0..3 {
                if let Some(at) = crossing(t[i], t[(i + 1) % 3], s) {
                    crossings[i] += 1;
                    apart[i] = [apart[i][0] || at > 0.2, apart[i][1] || at < 0.8];
                    hit = true;
                }
            }
            if hit {
                tol = tol.min(s.tol);
            }
        }
        let off = 0.25 * size * (0.5 * bend.min(std::f64::consts::PI)).sin();
        if off > tol || size <= tol || crossings == [0; 3] {
            return off > tol;
        }
        if crossings.iter().sum::<u32>() > 2 || crossings.iter().any(|&c| c > 1) {
            return true;
        }
        // An edge is not cut where one of its corners is on the outline already, so the outline
        // must not cross it a second time.
        let on = t.map(|p| self.distance(p) < SNAP * least);
        (0..3).any(|i| match (on[i], on[(i + 1) % 3]) {
            (true, false) => apart[i][0],
            (false, true) => apart[i][1],
            _ => false,
        })
    }
}

/// How far along `a -> b` a piece of the outline crosses it.
fn crossing(a: P2, b: P2, s: &Seg) -> Option<f64> {
    let (p, q) = (turn(s.a, s.b, a), turn(s.a, s.b, b));
    ((p > 0.0) != (q > 0.0) && (turn(a, b, s.a) > 0.0) != (turn(a, b, s.b) > 0.0)).then(|| p / (p - q))
}

fn bounds(pts: &[P2]) -> (P2, P2) {
    pts.iter().fold(((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY)), |(lo, hi), p| {
        ((lo.0.min(p.0), lo.1.min(p.1)), (hi.0.max(p.0), hi.1.max(p.1)))
    })
}

/// Tells what hides a point from the viewer.
struct Sight {
    tris: Vec<[Vec3; 3]>,
    tree: Bvh4,
    toward: Vec3,
    /// How far in front of a point something has to be to hide it.
    gap: f64,
}

impl Sight {
    fn new(mesh: &PolyMesh, toward: Vec3) -> Self {
        let tris: Vec<[Vec3; 3]> = (0..mesh.faces.len())
            .flat_map(|fi| mesh.triangulate_face_corners(fi).into_iter().map(move |t| t.map(|c| mesh.verts[mesh.faces[fi].verts[c]])))
            .collect();
        let tree = Bvh4::build(
            tris.len(),
            |i| {
                let [a, b, c] = tris[i];
                Aabb { min: a.min(b).min(c), max: a.max(b).max(c) }
            },
            |i| tris[i][0] + tris[i][1] + tris[i][2],
        );
        Self { tris, tree, toward, gap: 1e-4 * mesh.aabb().size().len() }
    }

    fn sees(&self, p: Vec3) -> bool {
        let mut nearest = f64::INFINITY;
        self.tree.traverse_ray_ordered(p, self.toward, self.gap, &mut nearest, |leaf, nearest| {
            for &ti in leaf {
                let [a, b, c] = self.tris[ti as usize];
                let (u, v) = (b - a, c - a);
                let q = self.toward.cross(v);
                let det = u.dot(q);
                if det.abs() < 1e-14 * u.len() * v.len() {
                    continue;
                }
                let s = (p - a) * (1.0 / det);
                let r = s.cross(u);
                let (x, y, t) = (s.dot(q), self.toward.dot(r), v.dot(r));
                if x >= 0.0 && y >= 0.0 && x + y <= 1.0 && t > self.gap && t < *nearest {
                    *nearest = t;
                }
            }
        });
        nearest.is_infinite()
    }
}

/// What to do with the drawn area.
pub struct Ink<'a> {
    /// Draws on these faces only.
    pub on: Option<&'a FaceSelector>,
    pub color: Option<[f32; 4]>,
    pub tags: &'a [&'a str],
}

/// Draws closed outlines onto the visible surface of a part. The surface keeps its shape, but for
/// new corners between the old ones where it is shaded smooth.
pub fn draw(mesh: &PolyMesh, outlines: &[Outline], view: &View, ink: &Ink<'_>) -> Result<PolyMesh, String> {
    let shape = Shape::new(outlines);
    if shape.0.is_empty() {
        return Err("the drawing has no area: give a closed shape, or a curve with width=".into());
    }
    if shape.0.iter().any(|s| !(s.a.0.is_finite() && s.a.1.is_finite())) {
        return Err("the drawing needs finite points".into());
    }
    let (lo, hi) = bounds(&shape.0.iter().map(|s| s.a).collect::<Vec<_>>());
    let mut verts = mesh.verts.clone();
    let mut flat: Vec<P2> = verts.iter().map(|&p| view.flat(p)).collect();
    let mut work = Refiner::new(mesh.faces.clone(), mesh.compute_corner_normals().into_iter().map(SmallVec::from_vec).collect());
    let sight = Sight::new(mesh, view.toward);

    // The faces that can take part of the drawing, and all pieces of them later on.
    let on_paper = |f: &Face, flat: &[P2]| {
        let (a, b) = f.verts.iter().fold(((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY)), |(a, b), &v| {
            let p = flat[v];
            ((a.0.min(p.0), a.1.min(p.1)), (b.0.max(p.0), b.1.max(p.1)))
        });
        a.0 <= hi.0 && b.0 >= lo.0 && a.1 <= hi.1 && b.1 >= lo.1
    };
    let wanted: Option<FastSet<usize>> = ink.on.map(|s| s.select(mesh).into_iter().collect());
    let open: Vec<bool> = (0..mesh.faces.len())
        .map(|fi| {
            let f = &mesh.faces[fi];
            if wanted.as_ref().is_some_and(|w| !w.contains(&fi)) || mesh.face_normal(fi).dot(view.toward) < GRAZING || !on_paper(f, &flat) {
                return false;
            }
            let c = mesh.face_centroid(fi);
            sight.sees(c) || f.verts.iter().any(|&v| sight.sees(c + (mesh.verts[v] - c) * 0.9))
        })
        .collect();
    if !open.contains(&true) {
        return Err("nothing of the part is visible under the drawing: check dir= and at=".into());
    }

    // The pieces of a face keep its lineage, so numbering the faces tells where a piece comes from.
    work.faces.iter_mut().zip(0..).for_each(|(f, i)| f.lineage = i);
    for fi in (0..mesh.faces.len()).filter(|&fi| open[fi]) {
        work.triangulate(fi, &verts);
    }
    let mut left: Vec<usize> = (0..work.faces.len()).collect();
    for _ in 0..MAX_ROUNDS {
        let mut wanted: Vec<Edge> = Vec::new();
        for fi in left {
            let f = &work.faces[fi];
            let [a, b, c] = f.verts[..] else { continue };
            if open[f.lineage as usize] && on_paper(f, &flat) && shape.needs_detail([flat[a], flat[b], flat[c]]) {
                let long = |&(a, b): &Edge| (verts[a] - verts[b]).len_sq();
                wanted.extend(edges_of(f).max_by(|p, q| long(p).total_cmp(&long(q)).then(p.cmp(q))));
            }
        }
        if wanted.is_empty() {
            break;
        }
        wanted.sort_unstable();
        wanted.dedup();
        let len = |(a, b): Edge, verts: &[Vec3]| (verts[a] - verts[b]).len_sq();
        let mut middle: EdgeMap<usize> = EdgeMap::default();
        for (e, bulge) in work.spread(wanted, &verts, |e| len(e, &verts)) {
            middle.insert(e, verts.len());
            verts.push((verts[e.0] + verts[e.1]) * 0.5 + bulge);
            flat.push(view.flat(verts[verts.len() - 1]));
        }
        left = work.split(&middle, |e| len(e, &verts));
        if work.faces.len() > MAX_FACES {
            return Err(format!("the drawing needs more than {MAX_FACES} faces: draw fewer or simpler shapes at once"));
        }
    }

    // Which side of the outline every corner is on: 1 inside, -1 outside, 0 on it.
    let mut reach: FastMap<usize, f64> = FastMap::default();
    let drawn_on = |f: &Face, flat: &[P2]| open[f.lineage as usize] && on_paper(f, flat);
    for f in work.faces.iter().filter(|f| drawn_on(f, &flat)) {
        for (a, b) in edges_of(f) {
            let d = dist(flat[a], flat[b]);
            for v in [a, b] {
                reach.entry(v).and_modify(|r| *r = r.min(d)).or_insert(d);
            }
        }
    }
    let side: FastMap<usize, i8> = reach
        .into_iter()
        .map(|(v, r)| {
            let on = shape.distance(flat[v]) < SNAP * r;
            (v, if on { 0 } else if shape.holds(flat[v]) { 1 } else { -1 })
        })
        .collect();
    let mut crossed: EdgeMap<(f32, usize)> = EdgeMap::default();
    for f in work.faces.iter().filter(|f| drawn_on(f, &flat)) {
        for (a, b) in edges_of(f) {
            if side[&a] * side[&b] >= 0 || crossed.contains_key(&(a, b)) {
                continue;
            }
            let t = shape.0.iter().find_map(|s| crossing(flat[a], flat[b], s)).unwrap_or(0.5).clamp(1e-3, 1.0 - 1e-3);
            crossed.insert((a, b), (t as f32, verts.len()));
            verts.push(verts[a] + (verts[b] - verts[a]) * t);
        }
    }
    work.divide(&crossed, &verts);
    let flat: Vec<P2> = verts.iter().map(|&p| view.flat(p)).collect();

    let mut out = mesh.clone();
    out.verts = verts;
    out.faces = work.faces;
    let mut inks: FastMap<u16, u16> = FastMap::default();
    let mut any = false;
    for fi in 0..out.faces.len() {
        let from = out.faces[fi].lineage as usize;
        out.faces[fi].lineage = mesh.faces[from].lineage;
        if !open[from] || out.faces[fi].verts.len() != 3 {
            continue;
        }
        // The middle of a face with a corner off the outline is on the same side as that corner.
        let c = out.face_centroid(fi);
        let inside = out.faces[fi].verts.iter().filter_map(|v| side.get(v)).find(|&&s| s != 0).map_or_else(|| shape.holds(view.flat(c)), |&s| s > 0);
        if !inside || !on_paper(&out.faces[fi], &flat) || !sight.sees(c + view.toward * sight.gap) {
            continue;
        }
        any = true;
        ink.tags.iter().for_each(|&t| out.faces[fi].add_tag(t));
        if let Some(color) = ink.color {
            // Paint multiplies the material, so the area gets a material of the wanted color.
            if out.materials.is_empty() {
                out.materials.push(Material::default());
            }
            let old = out.faces[fi].mat_id;
            let id = *inks.entry(old).or_insert_with(|| {
                let base = out.materials.get(old as usize).cloned().unwrap_or_default();
                let [r, g, b, _] = color.map(|c| (c * 255.0).round() as u8);
                let name = format!("{}-{r:02x}{g:02x}{b:02x}", base.name);
                out.add_material(Material { name, color, base_color_tex: None, ..base })
            });
            out.faces[fi].mat_id = id;
            out.faces[fi].colors.clear();
        }
    }
    if !any {
        return Err("nothing of the part is visible under the drawing: check dir= and at=".into());
    }
    out.add_certificates(false, mesh.manifold_certified());
    Ok(out)
}
