//! Locks of hair that follow a few guide curves over a scalp.
//!
//! Every lock is a closed, tapered body with a ridge along its back. Where a guide runs over the
//! scalp, the lock lies on it across its whole width; where the guide leaves the scalp, the lock
//! follows it into the air. All locks are joined into one watertight part.

use crate::curve::{between, even, random, smoothstep};
use sculta_core::boolean::{boolean_op, check_self_intersections, with_tool_nudge_report, BoolOp, OverlapCheck, ToolNudge};
use sculta_core::deform::SurfaceQuery;
use sculta_core::invariants::MeshInvariants;
use sculta_core::math::Vec3;
use sculta_core::mesh::PolyMesh;
use smallvec::smallvec;

/// Outline of a lock, in half widths and thicknesses, against the clock from the right edge.
const OUTLINE: [(f64, f64); 10] =
    [(1.0, 0.0), (0.82, 0.42), (0.45, 0.8), (0.0, 1.0), (-0.45, 0.8), (-0.82, 0.42), (-1.0, 0.0), (-0.5, -0.4), (0.0, -0.5), (0.5, -0.4)];
const SIDES: usize = OUTLINE.len();
/// Neighboring faces that meet at less than this many degrees are shaded smooth.
const SMOOTH_DEG: f64 = 32.0;
const CHECKS: u64 = 4_000_000;

pub struct Hair {
    pub count: usize,
    /// Width of a lock at its widest. By default as wide as it takes to leave no gaps.
    pub width: Option<f64>,
    /// How far a lock stands out. By default a quarter of its width.
    pub thickness: Option<f64>,
    /// How far the tips of a clump run together, `0.0..=1.0`.
    pub clump: f64,
    /// How many clumps there are. By default one for every four locks.
    pub clumps: Option<usize>,
    /// Length in lengths of the guides.
    pub length: f64,
    /// How different the locks are in length, width and place, `0.0..=1.0`.
    pub vary: f64,
    pub seed: u64,
    /// The guides stand around the head: locks fill the gap from the last to the first as well.
    pub closed: bool,
    /// Pieces along a lock.
    pub segs: usize,
}

impl Default for Hair {
    fn default() -> Self {
        Self { count: 12, width: None, thickness: None, clump: 0.4, clumps: None, length: 1.0, vary: 0.2, seed: 0, closed: false, segs: 18 }
    }
}

/// All guides, each as points at equal distances from root to tip.
struct Guides {
    lines: Vec<Vec<Vec3>>,
    closed: bool,
}

impl Guides {
    /// How far the guides reach sideways, counted in guides.
    fn span(&self) -> f64 {
        (self.lines.len() - usize::from(!self.closed)) as f64
    }

    /// The point at `side`, counted in guides, and at the share `t` of the way to the tip. Beyond
    /// the tip a guide goes straight on.
    fn at(&self, side: f64, t: f64) -> Vec3 {
        let n = self.lines.len() as isize;
        let along = |line: &[Vec3]| {
            let last = line.len() - 1;
            let x = t.max(0.0) * last as f64;
            let i = (x as usize).min(last - 1);
            line[i].lerp(line[i + 1], x - i as f64)
        };
        let side = if self.closed { side.rem_euclid(n as f64) } else { side.clamp(0.0, self.span()) };
        let i = if self.closed { side as isize } else { (side as isize).min(n - 2) };
        let line = |i: isize| -> Vec3 {
            if self.closed {
                along(&self.lines[i.rem_euclid(n) as usize])
            } else if i < 0 {
                along(&self.lines[0]) * 2.0 - along(&self.lines[1])
            } else if i >= n {
                along(&self.lines[n as usize - 1]) * 2.0 - along(&self.lines[n as usize - 2])
            } else {
                along(&self.lines[i as usize])
            }
        };
        between([line(i - 1), line(i), line(i + 1), line(i + 2)], side - i as f64)
    }
}

/// One lock: its middle line above the scalp, and its size.
struct Lock {
    line: Vec<Vec3>,
    width: f64,
    thickness: f64,
    lift: f64,
}

/// Share of the full width at the share `t` of the way to the tip.
fn taper(t: f64) -> f64 {
    (0.6 + 0.4 * smoothstep(0.0, 0.35, t)) * (1.0 - t.powf(2.4)).max(0.0).powf(0.85)
}

impl Lock {
    /// Builds the lock. With `hug` its whole width lies on the scalp, otherwise only the middle.
    fn mesh(&self, scalp: &SurfaceQuery, hug: bool) -> PolyMesh {
        let last = self.line.len() - 1;
        // Where the middle line is: its foot on the scalp, how far above it, and how close to it.
        let mut middle = Vec::with_capacity(last + 1);
        for (i, &p) in self.line.iter().enumerate() {
            let t = i as f64 / last as f64;
            let (foot, n) = scalp.closest_point(p);
            let above = (p - foot).dot(n);
            // The root goes into the scalp.
            let least = self.thickness * (self.lift - 0.7 * (1.0 - smoothstep(0.0, 0.12, t)));
            let near = 1.0 - smoothstep(0.3, 1.5, above / self.width);
            let height = above.max(0.0) + least * near.max(1.0 - smoothstep(0.0, 0.12, t));
            middle.push(((p + n * least.max(0.0) * near).lerp(foot + n * height, near), n, height, near));
        }
        let mut m = PolyMesh::new();
        let mut up = middle[0].1;
        for (i, &(c, n, height, near)) in middle.iter().enumerate().take(last) {
            let size = taper(i as f64 / last as f64);
            let ahead = (middle[i + 1].0 - middle[i.saturating_sub(1)].0).normalized();
            let flat = |v: Vec3| v - ahead * v.dot(ahead);
            up = flat(up).lerp(flat(n), if i == 0 { 1.0 } else { 0.15 + 0.85 * near });
            up = if up.len() > 1e-9 { up.normalized() } else { ahead.cross(if ahead.z.abs() < 0.9 { Vec3::Z } else { Vec3::X }).normalized() };
            let right = ahead.cross(up);
            for (x, z) in OUTLINE {
                let (x, z) = (x * 0.5 * self.width * size, z * self.thickness * size.sqrt());
                let free = c + right * x + up * z;
                let lying = if hug && near > 0.0 {
                    let (foot, n) = scalp.closest_point(c + right * x);
                    foot + n * (height + z)
                } else {
                    free
                };
                m.add_vert(free.lerp(lying, near));
            }
        }
        let tip = m.add_vert(middle[last].0);
        let root = m.add_vert(middle[0].0);
        for k in 0..SIDES {
            let next = (k + 1) % SIDES;
            m.add_face(smallvec![root, next, k], 0, Some("root"));
            for i in 0..last - 1 {
                let (a, b) = (i * SIDES, (i + 1) * SIDES);
                m.add_face(smallvec![a + k, a + next, b + next], 0, Some("lock"));
                m.add_face(smallvec![a + k, b + next, b + k], 0, Some("lock"));
            }
            let a = (last - 1) * SIDES;
            m.add_face(smallvec![a + k, a + next, tip], 0, Some("lock"));
        }
        m.ensure_outward_winding();
        m
    }
}

/// Joins closed parts two by two, so that the large ones come last. `None` when that opens a gap or
/// shifts a part by more than `most`.
fn join(mut parts: Vec<PolyMesh>, most: f64) -> Result<Option<PolyMesh>, String> {
    let close = |s: &ToolNudge| !s.kind.perturbs_result() || s.displacement.is_some_and(|d| d <= most);
    while parts.len() > 1 {
        let mut half = Vec::with_capacity(parts.len().div_ceil(2));
        let mut rest = parts.into_iter();
        while let Some(a) = rest.next() {
            let Some(b) = rest.next() else {
                half.push(a);
                break;
            };
            let (both, shifts) = with_tool_nudge_report(|| boolean_op(&a, &b, BoolOp::Union, None, 0))?;
            if !shifts.iter().all(close) || !MeshInvariants::compute(&both).watertight {
                return Ok(None);
            }
            half.push(both);
        }
        parts = half;
    }
    Ok(parts.pop())
}

/// Grows locks over `scalp` along the guides, which are given from root to tip and side by side.
pub fn hair(scalp: &PolyMesh, guides: &[Vec<Vec3>], h: &Hair) -> Result<PolyMesh, String> {
    if h.count == 0 || h.segs < 3 {
        return Err("count must be at least 1 and segs at least 3".into());
    }
    let good = |v: f64| v.is_finite() && v > 0.0;
    if !good(h.length) || !h.width.is_none_or(good) || !h.thickness.is_none_or(good) {
        return Err("length, width and thickness must be above 0".into());
    }
    let surface = SurfaceQuery::build(scalp)?;
    let mut lines: Vec<Vec<Vec3>> = Vec::with_capacity(guides.len());
    for (i, g) in guides.iter().enumerate() {
        lines.push(even(g, 33, false).ok_or_else(|| format!("guide {} needs two different points or more", i + 1))?);
    }
    let long = |l: &[Vec3]| l.windows(2).map(|w| (w[1] - w[0]).len()).sum::<f64>();
    if let [line] = &lines[..] {
        // Locks along a single guide lie side by side.
        let half = 0.35 * h.width.unwrap_or(0.15 * long(line)) * (h.count - 1).max(1) as f64;
        let n = surface.closest_point(line[0]).1;
        let side = |by: f64| -> Vec<Vec3> {
            (0..line.len())
                .map(|i| {
                    let ahead = line[(i + 1).min(line.len() - 1)] - line[i.saturating_sub(1)];
                    let right = ahead.cross(n);
                    line[i] + if right.len() > 1e-9 * ahead.len() { right.normalized() * by } else { Vec3::ZERO }
                })
                .collect()
        };
        lines = vec![side(-half), side(half)];
    }
    if lines.is_empty() || (h.closed && lines.len() < 3) {
        return Err(if h.closed { "guides around a head: give 3 or more" } else { "give at least one guide" }.into());
    }
    let guides = Guides { lines, closed: h.closed };
    let span = guides.span();
    // Locks as wide as the space between them, where the guides are farthest apart, and some more.
    let steps = 8 * guides.lines.len();
    let across = (0..=8)
        .map(|k| (0..steps).map(|i| [i, i + 1].map(|i| guides.at(span * i as f64 / steps as f64, k as f64 / 8.0))).map(|[a, b]| (a - b).len()).sum::<f64>())
        .fold(0.0, f64::max);
    let width = h.width.unwrap_or(1.7 * across / h.count as f64);
    let thickness = h.thickness.unwrap_or(0.25 * width);
    if !good(width) {
        return Err("the guides lie on top of each other: give width=".into());
    }

    let (clump, vary) = (h.clump.clamp(0.0, 1.0), h.vary.clamp(0.0, 1.0));
    let clumps = h.clumps.unwrap_or(h.count.div_ceil(4)).clamp(1, h.count);
    let mut locks: Vec<PolyMesh> = Vec::with_capacity(h.count);
    for i in 0..h.count {
        // From -1 to 1, different for every use.
        let wild = |what: u64| 2.0 * random(h.seed, i, what) - 1.0;
        let slots = if h.closed || h.count == 1 { h.count } else { h.count - 1 } as f64;
        let middle = if h.count == 1 { 0.5 } else { 0.0 };
        let side = span * (i as f64 + middle + 0.35 * vary * wild(1)) / slots;
        let to = i * clumps / h.count;
        let members = |c: usize| (c * h.count).div_ceil(clumps);
        let center = span * (0.5 * (members(to) + members(to + 1) - 1) as f64 + middle) / slots;
        let length = h.length * (1.0 + 0.45 * vary * wild(2));
        let (sway, phase) = (0.12 * vary * wild(3) * width, 3.0 * wild(4));
        let line = (0..=h.segs)
            .map(|k| {
                let t = k as f64 / h.segs as f64;
                let to = side + (center - side) * clump * 0.92 * t.powf(1.4);
                let p = guides.at(to, t * length);
                let right = guides.at(to + 0.05, t * length) - guides.at(to - 0.05, t * length);
                p + if right.len() > 1e-12 { right.normalized() * (sway * t * (5.0 * t + phase).sin()) } else { Vec3::ZERO }
            })
            .collect();
        // Neighbors lie at different heights, so that one covers the other.
        let lift = 0.05 + 0.35 * f64::from(u8::from(i % 2 == 1)) + 0.25 * random(h.seed, i, 5);
        let mut lock = Lock { line, width: width * (1.0 + 0.3 * vary * wild(6)), thickness: thickness * (1.0 + 0.2 * vary * wild(7)), lift };
        // A tight curl or a hollow in the scalp can turn a wide lock inside out: try a slimmer one.
        let clean = |m: &PolyMesh| check_self_intersections(m, CHECKS) == OverlapCheck::Clear;
        let mut tries = 0;
        let mesh = loop {
            let mut m = lock.mesh(&surface, true);
            if !clean(&m) {
                m = lock.mesh(&surface, false);
            }
            if clean(&m) {
                break m;
            }
            lock.width *= 0.7;
            lock.thickness *= 0.7;
            tries += 1;
            if tries > 6 {
                let at = guides.at(side, 0.5);
                return Err(format!("the lock near ({:.1}, {:.1}, {:.1}) runs into itself: smooth out the guides there, or add one between them", at.x, at.y, at.z));
            }
        };
        locks.push(mesh);
    }
    // To join locks that graze each other, one of them may be shifted a little. Locks are placed at
    // random anyway, so a shift much smaller than that is as good a result as any. A larger one, or
    // a gap, goes away when the locks are joined in another order.
    for _ in 0..6 {
        if let Some(mut out) = join(locks.clone(), 0.05 * thickness)? {
            out.smooth_angle_deg = Some(SMOOTH_DEG);
            return Ok(out);
        }
        locks.rotate_left(1);
    }
    Err("some locks almost coincide and cannot be joined: try another seed, or a larger vary".into())
}
