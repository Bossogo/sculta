//! Cloth made by rule, not by simulation: creases around a bent limb, and hanging panels.

use crate::curve::{even, random, smoothstep};
use sculta_core::boolean::{check_self_intersections_with_witness, OverlapCheck, SELF_INTERSECTION_BUDGET};
use sculta_core::deform::SurfaceQuery;
use sculta_core::math::Vec3;
use sculta_core::mesh::PolyMesh;
use sculta_core::primitives::make_sheet;
use sculta_core::refine::{edges_of, Edge, EdgeMap, Refiner};
use smallvec::SmallVec;
use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::f64::consts::{PI, TAU};

const MAX_FACES: usize = 400_000;
const MAX_ROUNDS: usize = 24;
/// How far the surface may lie off a crease, in depths of it.
const EXACT: f64 = 0.02;
/// Edges are not split any more below this length, in radii of the limb.
const FINEST: f64 = 0.03;
/// How round the bottom of a crease is.
const ROUND: f64 = 0.25;
/// The surface around a crease is shaded smooth up to this angle.
const SMOOTH_DEG: f64 = 60.0;
/// The longest edges, in distances between two creases.
const COARSEST: f64 = 0.3;
/// Creases end this far from the middle of the limb, in radii of it.
const WIDE: f64 = 2.4;
/// Creases are this much shallower at a time when they do not fit.
const EASE: f64 = 0.7;

/// A point where the surface runs through itself.
fn crossed(mesh: &PolyMesh) -> Option<Vec3> {
    match check_self_intersections_with_witness(mesh, SELF_INTERSECTION_BUDGET) {
        (OverlapCheck::Overlap, at) => Some(at.unwrap_or(Vec3::ZERO)),
        _ => None,
    }
}

pub struct Creases {
    pub count: usize,
    /// How deep the deepest crease is. By default by how far the limb is bent.
    pub depth: Option<f64>,
    /// How far from the joint the creases end. By default three times the radius of the limb.
    pub reach: Option<f64>,
    pub seed: u64,
}

impl Default for Creases {
    fn default() -> Self {
        Self { count: 6, depth: None, reach: None, seed: 0 }
    }
}

/// The creases of one bend. They spread like a fan from the inside of the bend around the limb.
struct Fan {
    limb: [Vec3; 3],
    /// Where the creases meet, the direction from there through the joint, and along the limb.
    from: Vec3,
    out: Vec3,
    along: Vec3,
    radius: f64,
    reach: f64,
    /// Creases for each radian.
    pace: f64,
    seed: u64,
}

impl Fan {
    /// How deep the surface goes in at a point, as a share of the full depth, the direction of it,
    /// and the distance between two creases there. A crease moves both sides of a thin sleeve alike,
    /// because only the direction from the limb's middle line counts.
    fn at(&self, p: Vec3) -> (f64, Vec3, f64) {
        // Away from the middle line of the limb. Both bones count, the nearer one much more.
        let (mut away, mut middle, mut sum) = (Vec3::ZERO, Vec3::ZERO, 0.0);
        for (a, b) in [(self.limb[0], self.limb[1]), (self.limb[1], self.limb[2])] {
            let d = b - a;
            let q = a + d * ((p - a).dot(d) / d.len_sq()).clamp(0.0, 1.0);
            let w = 1.0 / (p - q).len_sq().max(1e-12).powi(3);
            away += (p - q) * w;
            middle += q * w;
            sum += w;
        }
        let len = away.len();
        if len < 1e-9 * sum * self.radius {
            return (0.0, Vec3::ZERO, f64::INFINITY);
        }
        let (away, middle) = (away / len, middle / sum);
        let v = middle + away * self.radius - self.from;
        let far = v.len();
        // A sleeve can be wide, but what is even farther from the limb is not part of it.
        let wide = (p - middle).len() / self.radius;
        if far >= self.reach || wide >= WIDE {
            return (0.0, away, f64::INFINITY);
        }
        let (x, y) = (v.dot(self.out), v.dot(self.along));
        let side = v - self.out * x - self.along * y;
        // Creases wander a little on their way around the limb.
        let wander = |k: u64| TAU * random(self.seed, 0, k);
        let bend = 0.35 * ((side.len() * side.dot(self.out.cross(self.along)).signum() / self.radius) * 1.3 + wander(1)).sin() + 0.2 * (far / self.radius * 1.7 + wander(2)).sin();
        let phase = y.atan2(x) * self.pace + bend + random(self.seed, 0, 3);
        let which = phase.round();
        let wild = |what: u64| random(self.seed, (which as i64 + 1000) as usize, what);
        let end = self.reach * (0.6 + 0.4 * wild(4));
        let gap = x.hypot(y) / self.pace;
        // Shallow where the creases meet, where they end, and where the cloth is taut.
        let taut = 1.0 - 0.7 * smoothstep(0.1, 1.0, away.dot(self.out));
        let deep = (0.45 + 0.55 * wild(5)) * smoothstep(0.3, 1.3, x.hypot(y) / self.radius) * (1.0 - smoothstep(0.35 * end, end, far)) * (1.0 - smoothstep(0.7 * WIDE, WIDE, wide)) * taut;
        // Wide and round between two creases, narrow at the bottom of one.
        let s = (PI * (phase - which)).sin();
        let rim = 1.0_f64.hypot(ROUND);
        (deep * (rim - s.hypot(ROUND)) / (rim - ROUND), away, gap)
    }
}

/// How far every corner is from a bend when walking on the surface, as far as `most`. The trunk can
/// be right beside an elbow, but it is a long way from there.
fn walk(mesh: &PolyMesh, bend: Vec3, across: [Vec3; 2], most: f64) -> Vec<f64> {
    let mut far = vec![f64::INFINITY; mesh.verts.len()];
    let mut next: BinaryHeap<(Reverse<u64>, usize)> = BinaryHeap::new();
    // Distances are not negative, so their bits sort like the numbers.
    let come = |far: &mut [f64], next: &mut BinaryHeap<_>, v: usize, d: f64| {
        if d < far[v] && d <= most {
            far[v] = d;
            next.push((Reverse(d.to_bits()), v));
        }
    };
    // Start all around the limb, on both sides of a thin sleeve: at everything a ray from the
    // middle of the limb meets until it leaves the cloth.
    let tris: Vec<[usize; 3]> = (0..mesh.faces.len()).flat_map(|fi| mesh.triangulate_face(fi)).collect();
    for i in 0..8 {
        let (sin, cos) = (f64::from(i) * TAU / 8.0).sin_cos();
        let ray = across[0] * cos + across[1] * sin;
        let mut hits: Vec<(f64, bool, [usize; 3])> = Vec::new();
        for &t in &tris {
            let [a, b, c] = t.map(|v| mesh.verts[v] - bend);
            let sides = [a.cross(b).dot(ray), b.cross(c).dot(ray), c.cross(a).dot(ray)];
            let n = (b - a).cross(c - a);
            if sides.iter().all(|&x| x >= 0.0) || sides.iter().all(|&x| x <= 0.0) {
                let along = a.dot(n) / n.dot(ray);
                if along.is_finite() && along > 0.0 {
                    hits.push((along, n.dot(ray) > 0.0, t));
                }
            }
        }
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        let out = hits.iter().position(|h| h.1).map_or(0, |i| i + 1);
        for (along, _, t) in &hits[..out] {
            let at = bend + ray * *along;
            t.iter().for_each(|&v| come(&mut far, &mut next, v, (mesh.verts[v] - at).len()));
        }
    }
    let mut around: Vec<SmallVec<[usize; 8]>> = vec![SmallVec::new(); mesh.verts.len()];
    for t in &tris {
        (0..3).for_each(|i| around[t[i]].extend([t[(i + 1) % 3], t[(i + 2) % 3]]));
    }
    while let Some((Reverse(d), v)) = next.pop() {
        let d = f64::from_bits(d);
        if d <= far[v] {
            around[v].iter().for_each(|&w| come(&mut far, &mut next, w, d + (mesh.verts[w] - mesh.verts[v]).len()));
        }
    }
    far
}

/// Presses creases into a sleeve or a trouser leg around a bend. `limb` holds the middle of the
/// limb on one side of the bend, at it, and on the other side. Corners for which `fixed` is set
/// stay. Returns the new mesh, and the depth if it had to be less than wanted.
pub fn creases(mesh: &PolyMesh, limb: [Vec3; 3], c: &Creases, fixed: &[bool]) -> Result<(PolyMesh, Option<f64>), String> {
    let [a, at, b] = limb;
    let (to_a, to_b) = (a - at, b - at);
    if !(to_a.is_finite() && to_b.is_finite() && to_a.len() > 1e-9 && to_b.len() > 1e-9) {
        return Err("the bend needs three different points: above it, at it and below it".into());
    }
    let (to_a, to_b) = (to_a.normalized(), to_b.normalized());
    let bent = PI - to_a.dot(to_b).clamp(-1.0, 1.0).acos();
    if bent < 0.09 {
        return Err("the limb is straight there: creases need a bend of 5 degrees or more".into());
    }
    if c.count == 0 || !c.depth.is_none_or(|d| d.is_finite() && d > 0.0) || !c.reach.is_none_or(|d| d.is_finite() && d > 0.0) {
        return Err("count, depth and reach must be above 0".into());
    }
    let inside = (to_a + to_b).normalized();
    let along = (to_a - to_b).normalized();
    let hinge = inside.cross(along);
    let surface = SurfaceQuery::build(mesh)?;
    let hits: Vec<f64> = [hinge, -hinge].iter().filter_map(|&d| surface.raycast(at, d)).map(|h| h.0).collect();
    let radius = if hits.is_empty() { (surface.closest_point(at).0 - at).len() } else { hits.iter().sum::<f64>() / hits.len() as f64 };
    if radius < 1e-9 {
        return Err("the bend lies on the surface: give the middle of the limb".into());
    }
    let reach = c.reach.unwrap_or(3.0 * radius) + radius;
    let fan = Fan { limb, from: at + inside * radius, out: -inside, along, radius, reach, pace: c.count as f64 / (1.15 * PI), seed: c.seed };
    let depth = c.depth.unwrap_or(0.32 * radius * (bent / 1.6).min(1.0).sqrt());

    let mut verts = mesh.verts.clone();
    let mut fixed = fixed.to_vec();
    fixed.resize(verts.len(), false);
    let mut work = Refiner::new(mesh.faces.clone(), mesh.compute_corner_normals().into_iter().map(|n| n.into_iter().collect()).collect());
    // Creases fade where the way over the surface is much longer than the straight one: there, the
    // surface belongs to another part of the body.
    let straight = |p: Vec3| 1.2 * (p - at).len() + 1.5 * radius;
    let mut walked = walk(mesh, at, [hinge, inside], 1.25 * (reach + radius) + 3.0 * radius);
    let put = |p: Vec3, walked: f64| {
        let (deep, away, gap) = fan.at(p);
        let own = 1.0 - smoothstep(0.0, radius, walked - straight(p));
        (deep * own, away, if own > 0.0 { gap } else { f64::INFINITY })
    };
    let mut place: Vec<(f64, Vec3, f64)> = verts.iter().zip(&walked).map(|(&p, &d)| put(p, d)).collect();
    let near = |place: &[(f64, Vec3, f64)], v: &[usize]| v.iter().any(|&v| place[v].2.is_finite());
    for fi in 0..mesh.faces.len() {
        // A long face can span the bend with all of its corners outside.
        let far = mesh.face_centroid(fi) - fan.from;
        let own = mesh.faces[fi].verts.iter().any(|&v| walked[v] < straight(verts[v]) + radius);
        if near(&place, &mesh.faces[fi].verts) || (own && far.len() < reach) {
            work.triangulate(fi, &verts);
        }
    }
    for _ in 0..MAX_ROUNDS {
        let mut wanted: Vec<Edge> = Vec::new();
        for f in work.faces.iter().filter(|f| f.verts.len() == 3 && !f.verts.iter().all(|&v| fixed[v])) {
            for (a, b) in edges_of(f) {
                let len = (verts[a] - verts[b]).len();
                let (one, two, mid) = (&place[a], &place[b], put(verts[a].lerp(verts[b], 0.5), 0.5 * (walked[a] + walked[b])));
                // How far the middle is off when only the ends move, in full depths.
                let off = (mid.1 * mid.0 - (one.1 * one.0 + two.1 * two.0) * 0.5).len();
                let near = one.2.min(two.2).min(mid.2);
                let deep = one.0.max(two.0).max(mid.0);
                if (off > EXACT && len > FINEST * radius) || len > COARSEST * if deep > EXACT { near } else { near.max(0.4 * radius) } {
                    wanted.push((a, b));
                }
            }
        }
        if wanted.is_empty() {
            break;
        }
        wanted.sort_unstable();
        wanted.dedup();
        let len = |(a, b): Edge, verts: &[Vec3]| (verts[a] - verts[b]).len_sq();
        let mut middle: EdgeMap<usize> = EdgeMap::default();
        let mut split = work.along_strips(&wanted, &verts);
        if split.is_empty() {
            split = work.spread(wanted, &verts, |e| len(e, &verts));
        }
        for (e, bulge) in split {
            middle.insert(e, verts.len());
            let (mid, far) = (verts[e.0].lerp(verts[e.1], 0.5), 0.5 * (walked[e.0] + walked[e.1]));
            // Outside of the creases, the surface stays as it is.
            let p = if put(mid, far).2.is_finite() { mid + bulge } else { mid };
            verts.push(p);
            walked.push(far);
            place.push(put(p, far));
            fixed.push(fixed[e.0] && fixed[e.1]);
        }
        let changed = work.split(&middle, |e| len(e, &verts));
        work.even_out(&changed, &verts);
        if work.faces.len() > MAX_FACES {
            return Err(format!("the creases need more than {MAX_FACES} faces: use fewer, or a smaller reach"));
        }
    }

    let mut out = mesh.clone();
    out.surfaces = Vec::new();
    out.smooth_angle_deg = mesh.smooth_angle_deg.map(|deg| if deg > 0.0 { deg.max(SMOOTH_DEG) } else { deg });
    out.faces = work.faces;
    for i in 0..out.faces.len() {
        out.faces[i].surface = None;
        out.faces[i].lineage = out.alloc_lineage();
    }
    let was_crossed = crossed(mesh).is_some();
    let mut now = depth;
    loop {
        out.verts = verts.iter().zip(&place).zip(&fixed).map(|((&p, &(s, away, _)), &still)| if still { p } else { p - away * (now * s) }).collect();
        out.add_certificates(false, mesh.manifold_certified());
        let Some(at) = crossed(&out).filter(|_| !was_crossed) else { break };
        now *= EASE;
        if now < 0.1 * depth {
            return Err(format!("the creases do not fit: the surface almost touches itself near ({:.1}, {:.1}, {:.1})", at.x, at.y, at.z));
        }
    }
    Ok((out, (now < depth).then_some(now)))
}

pub struct Drape {
    pub length: f64,
    pub folds: usize,
    /// How far the folds stand out at the hem. By default by the space there is for each.
    pub depth: Option<f64>,
    /// Degrees by which the cloth leans outward.
    pub flare: f64,
    pub thickness: f64,
    /// The direction in which it hangs.
    pub dir: Vec3,
    /// Space between the cloth and what it hangs over.
    pub gap: f64,
    pub seed: u64,
    pub closed: bool,
}

/// How far the folds stand out at the share `u` around and `t` of the way down.
struct Folds {
    count: usize,
    seed: u64,
    closed: bool,
}

impl Folds {
    fn at(&self, u: f64, t: f64) -> (f64, f64) {
        let wild = |of: usize, what: u64| random(self.seed, of, what);
        // Folds are not all of the same width, and they wander a little on their way down.
        let mut x = u * self.count as f64;
        for k in 1..=3_usize {
            let turns = if self.closed { TAU * k as f64 * u } else { PI * k as f64 * u };
            let still = if self.closed { 0.0 } else { (TAU * wild(k, 1)).sin() };
            x += 0.16 / k as f64 * ((turns + TAU * wild(k, 1) + 0.8 * t * (wild(k, 2) - 0.5)).sin() - still) * (self.count as f64 / 6.0).min(1.5);
        }
        // Deep in the middle between two ridges. Every ridge has its own height and beginning.
        let ridge = |i: f64| {
            let of = if self.closed { i.rem_euclid(self.count as f64) } else { i + 100.0 } as usize;
            let start = 0.35 * wild(of, 3);
            (0.55 + 0.45 * wild(of, 4)) * smoothstep(start, 1.0 + 0.2 * wild(of, 5), t).powf(0.7)
        };
        let i = x.floor();
        let s = x - i;
        let high = { let (a, b) = (ridge(i), ridge(i + 1.0)); a + (b - a) * smoothstep(0.0, 1.0, s) };
        (high * (TAU * s).cos(), high * (2.0 * TAU * s).sin())
    }
}

/// Hangs a panel of cloth from a line of points. It keeps off all bodies in `over`. Returns the panel, and the depth of its folds if it had to be less than wanted.
pub fn drape(top: &[Vec3], over: &[&PolyMesh], d: &Drape) -> Result<(PolyMesh, Option<f64>), String> {
    let good = |v: f64| v.is_finite() && v > 0.0;
    if !good(d.length) || !good(d.thickness) || !d.depth.is_none_or(|v| v.is_finite() && v >= 0.0) || !d.gap.is_finite() || !(d.dir.is_finite() && d.dir.len() > 1e-9) {
        return Err("length and thickness must be above 0, and dir a direction".into());
    }
    if d.folds > 200 || !(-80.0..=80.0).contains(&d.flare) {
        return Err("folds must be at most 200 and flare between -80 and 80 degrees".into());
    }
    let cols = (14 * d.folds).clamp(48, 1400);
    let need = if d.closed { "a closed line needs at least 3 different points" } else { "the line it hangs from needs at least 2 different points" };
    let line = even(top, cols, d.closed).ok_or(need)?;
    let down = d.dir.normalized();
    let bodies = over.iter().map(|m| SurfaceQuery::build(m)).collect::<Result<Vec<_>, _>>()?;
    let center = line.iter().fold(Vec3::ZERO, |s, &p| s + p) / cols as f64;
    let whole: f64 = line.windows(2).map(|w| (w[1] - w[0]).len()).sum();

    // Which way is out: away from the middle of the line, or from the body if the line is straight.
    let next = |c: usize| if d.closed { (c + 1) % cols } else { (c + 1).min(cols - 1) };
    let prev = |c: usize| if d.closed { (c + cols - 1) % cols } else { c.saturating_sub(1) };
    let mut out: Vec<Vec3> = (0..cols).map(|c| (line[next(c)] - line[prev(c)]).cross(down).normalized()).collect();
    // Even out small corners of the line: flare would carry them on, larger and larger, to the hem.
    for _ in 0..cols / 4 {
        out = (0..cols).map(|c| (out[prev(c)] + out[c] * 2.0 + out[next(c)]).normalized()).collect();
    }
    let mut lean: f64 = (0..cols).map(|c| (line[c] - center).dot(out[c])).sum::<f64>() / cols as f64;
    if lean.abs() < 1e-3 * whole {
        lean = over.first().map_or(1.0, |b| (center - b.aabb().center()).dot(out.iter().fold(Vec3::ZERO, |s, &o| s + o)));
    }
    if lean < 0.0 {
        out.iter_mut().for_each(|o| *o = -*o);
    }

    let rows = ((d.length / whole * cols as f64 * 0.5) as usize).clamp(12, 60.min(65_000 / cols - 1)) + 1;
    let folds = Folds { count: d.folds.max(1), seed: d.seed, closed: d.closed };
    let space = whole / d.folds.max(1) as f64;
    let depth = if d.folds == 0 { 0.0 } else { d.depth.unwrap_or(0.35 * space) };
    let spread = d.flare.to_radians().tan();
    let down_by = d.length / (rows - 1) as f64;
    let gap = d.gap + 0.5 * d.thickness;

    let build = |depth: f64| -> Result<PolyMesh, String> {
        let mut grid: Vec<Vec<Vec3>> = (0..rows)
            .map(|r| {
                let t = r as f64 / (rows - 1) as f64;
                (0..cols)
                    .map(|c| {
                        let (o, along) = (out[c], down.cross(out[c]));
                        let (stand, side) = folds.at(c as f64 / if d.closed { cols } else { cols - 1 } as f64, t);
                        line[c] + down * (d.length * t) + o * (spread * d.length * t + depth * stand) + along * (0.18 * depth * side)
                    })
                    .collect()
            })
            .collect();
        if bodies.is_empty() {
            return make_sheet(&grid, d.thickness, d.closed, 0);
        }
        // How far each point has to go outward to clear the bodies, and all below it with it.
        let mut push = vec![vec![0.0_f64; cols]; rows];
        for r in 1..rows {
            for c in 0..cols {
                let mut by = push[r - 1][c];
                for _ in 0..12 {
                    let p = grid[r][c] + out[c] * by;
                    let missing = |body: &SurfaceQuery| {
                        let (foot, n) = body.closest_point(p);
                        let short = gap - (p - foot).dot(n);
                        if short > 1e-3 * d.thickness { short / n.dot(out[c]).max(0.35) } else { 0.0 }
                    };
                    let more = bodies.iter().map(missing).fold(0.0, f64::max);
                    if more == 0.0 {
                        break;
                    }
                    by += more;
                }
                push[r][c] = by;
            }
        }
        // Cloth is stiff: it starts to lean out above what pushes it, and beside it.
        for r in (1..rows - 1).rev() {
            for c in 0..cols {
                push[r][c] = push[r][c].max(push[r + 1][c] - 0.8 * down_by);
            }
        }
        // It spans hollows that are narrower than a fold, and does not show what lies under it.
        let half = (cols / (3 * d.folds.max(6))).max(2);
        let around = |c: usize| -> SmallVec<[usize; 32]> {
            (0..=2 * half).map(|i| if d.closed { (c + cols + i - half) % cols } else { (c + i).saturating_sub(half).min(cols - 1) }).collect()
        };
        let around: Vec<_> = (0..cols).map(around).collect();
        for row in &mut push {
            let wide: Vec<f64> = around.iter().map(|a| a.iter().map(|&c| row[c]).fold(0.0, f64::max)).collect();
            for (v, a) in row.iter_mut().zip(&around) {
                *v = a.iter().map(|&c| wide[c]).sum::<f64>() / a.len() as f64;
            }
        }
        for _ in 0..4 {
            for r in 1..rows - 1 {
                for c in 0..cols {
                    push[r][c] = push[r][c].max(0.5 * (push[r - 1][c] + push[r + 1][c]));
                }
            }
        }
        for (r, row) in grid.iter_mut().enumerate() {
            for (c, p) in row.iter_mut().enumerate() {
                *p += out[c] * push[r][c];
            }
        }
        make_sheet(&grid, d.thickness, d.closed, 0)
    };
    let mut now = depth;
    loop {
        let mut m = build(now)?;
        let Some(at) = crossed(&m) else {
            m.smooth_angle_deg = Some(50.0);
            return Ok((m, (now < depth).then_some(now)));
        };
        now *= EASE;
        if now <= 0.04 * depth {
            return Err(format!("the cloth runs into itself near ({:.1}, {:.1}, {:.1}): use fewer folds, thinner cloth, or a line with softer corners", at.x, at.y, at.z));
        }
    }
}
