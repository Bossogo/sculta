//! Bends a watertight body along a posed skeleton.
//!
//! Every joint turns the part of the body beyond it. How far a point turns along depends on where
//! it lies in the angle between the two bones at the joint, seen from the joint: not at all along
//! the parent, fully along the child, and part of the way in between. The point keeps its distance
//! from the joint, so the outside of an elbow is rounded with the radius of the arm and limbs keep
//! their thickness, which blending the two positions would not do.
//!
//! On the inside of a bend the flesh has less room the further the joint closes. There the change
//! is spread over an angle that is always wider than the bend, so that points crowd together at the
//! crease but never pass each other, and the skin does not run through itself.
//!
//! Edges are split where the bend needs it. The surface stays closed because the split only depends
//! on the edge, which both of its faces share.

use crate::relax::untangle;
use crate::rig::Rig;
use crate::rotation::Rotation;
use sculta_core::math::Vec3;
use sculta_core::mesh::{edge_key, Face, PolyMesh};
use smallvec::SmallVec;
use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;

/// Where the skin bends, edges are split down to this share of their distance to the joint, which
/// makes about 10 degrees of a rounded elbow.
const FINEST: f64 = 0.18;
/// A longer edge bends when its middle ends up farther from the straight line than this, in edge
/// lengths.
const FLATNESS: f64 = 1e-3;
/// Neighboring faces that meet at more than 20 degrees are worth another look.
const FOLD_COS: f64 = 0.94;
const MAX_ROUNDS: usize = 8;
const MAX_FACES: usize = 400_000;
/// Beyond this angle the inside of a bend has no room left.
pub const MAX_BEND_DEG: f64 = 150.0;

type Segment = (Vec3, Vec3);

/// A joint that is turned, with all it takes to tell how much a point turns along.
struct Joint {
    at: Vec3,
    /// The two parts of the turn, as axis and angle: about the bone, and away from it.
    twist: (Vec3, f64),
    swing: (Vec3, f64),
    /// Directions from the joint along its own bone, and back along the parent.
    own: SmallVec<[Vec3; 2]>,
    back: Vec3,
    /// The line through both bones, and the side toward which the bone swings.
    line: Vec3,
    inside: Vec3,
    /// The bones at the joint, those beyond, and all others.
    near: Vec<Segment>,
    beyond: Vec<Segment>,
    others: Vec<Segment>,
    /// The body has bones on one side of the joint only.
    whole: Option<f64>,
}

fn dist_to_segment(p: Vec3, (a, b): Segment) -> f64 {
    let d = b - a;
    let len2 = d.len_sq();
    let t = if len2 > 0.0 { ((p - a).dot(d) / len2).clamp(0.0, 1.0) } else { 0.0 };
    (p - a - d * t).len()
}

fn nearest(p: Vec3, segments: &[Segment]) -> f64 {
    segments.iter().map(|&s| dist_to_segment(p, s)).fold(f64::INFINITY, f64::min)
}

fn smoothstep(lo: f64, hi: f64, x: f64) -> f64 {
    let t = ((x - lo) / (hi - lo)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Rises from 0 to 1 at an even pace, eased in and out over `EASE` at the ends.
fn ramp(t: f64) -> f64 {
    const EASE: f64 = 0.15;
    let (t, pace) = (t.clamp(0.0, 1.0), 1.0 / (1.0 - EASE));
    if t < EASE {
        pace * t * t / (2.0 * EASE)
    } else if t > 1.0 - EASE {
        1.0 - pace * (1.0 - t) * (1.0 - t) / (2.0 * EASE)
    } else {
        pace * (t - 0.5 * EASE)
    }
}

/// `p` turned about an axis through the origin.
fn turn(p: Vec3, (axis, angle): (Vec3, f64)) -> Vec3 {
    let (s, c) = angle.sin_cos();
    p * c + axis.cross(p) * s + axis * (axis.dot(p) * (1.0 - c))
}

impl Joint {
    /// How much of the twist and of the swing a point of the rest pose follows.
    fn share(&self, p: Vec3) -> (f64, f64) {
        if let Some(w) = self.whole {
            return (w, w);
        }
        let d = p - self.at;
        let rho = d.len();
        if rho < 1e-12 {
            return (0.5, 0.5);
        }
        // Points that belong to another part of the body, such as the belly seen from an elbow, stay
        // with it. A hand next to the hip belongs to the arm.
        let (near, beyond, others) = (nearest(p, &self.near), nearest(p, &self.beyond), nearest(p, &self.others));
        let here = smoothstep(0.9, 1.5, others / near.min(beyond).max(1e-12));
        let there = 1.0 - smoothstep(0.9, 1.5, beyond / near.min(others).max(1e-12));
        let gate = |w: f64| w * here + (1.0 - w * here) * there;
        if here == 0.0 || there == 1.0 {
            return (gate(1.0), gate(1.0));
        }

        let angle = |u: Vec3| (d.dot(u) / rho).clamp(-1.0, 1.0).acos();
        let own = self.own.iter().map(|&u| angle(u)).fold(PI, f64::min);
        let back = angle(self.back);
        let total = (own + back).max(1e-9);
        let f = back / total;

        // A twist runs back into the parent, so that a turned head keeps its face. It comes first and
        // may carry the point to another side of the bend.
        let twist = gate(ramp((f - 0.12) / 0.55));
        let d = turn(d, (self.twist.0, self.twist.1 * twist));
        let side = d - self.line * d.dot(self.line);
        let inside = smoothstep(-1.0, 1.0, side.dot(self.inside) / side.len().max(1e-12));
        // The ramp may be at most 1 / angle steep on the inside.
        let room = (0.5 - 0.66 * self.swing.1 / total).clamp(0.02, 0.33);
        let edge = 0.4 + (room - 0.4) * inside;
        let swing = ramp((f - edge) / (1.0 - 2.0 * edge));
        (twist, gate(swing))
    }
}

/// A posed skeleton, ready to move the points of a body.
struct Skin {
    /// Joints that are turned, children before parents.
    joints: Vec<Joint>,
    /// The turn and the move of the whole body.
    root: (Vec3, Rotation, Vec3),
}

impl Skin {
    fn new(rig: &Rig, bones: Option<&[usize]>) -> Self {
        let list = rig.bones();
        let used = |i: usize| bones.is_none_or(|b| b.contains(&i));
        let children = |i: usize| list.iter().filter(move |b| b.parent == Some(i)).map(|b| b.head);
        // A bone runs to the joints of its children and to its tip. One that has neither goes on in
        // the direction of its parent.
        let ends = |i: usize| {
            let b = &list[i];
            let mut ends: SmallVec<[Vec3; 4]> = children(i).chain(b.tip).filter(|e| (*e - b.head).len() > 1e-9).collect();
            if ends.is_empty() {
                let along = b.parent.map_or(Vec3::ZERO, |p| b.head - list[p].head);
                ends.push(b.head + if along.len() > 1e-9 { along * 0.5 } else { Vec3::new(0.0, 0.0, 1.0) });
            }
            ends
        };
        let segments = |i: usize| ends(i).into_iter().map(move |e| (list[i].head, e));

        let mut joints = Vec::new();
        for (j, bone) in list.iter().enumerate().rev() {
            let Some(parent) = bone.parent.filter(|_| bone.turn.axis_angle().1 > 1e-9) else { continue };
            let own: SmallVec<[Vec3; 2]> = ends(j).iter().map(|&e| (e - bone.head).normalized()).collect();
            let mean = own.iter().fold(Vec3::ZERO, |s, &u| s + u);
            let mean = if mean.len() > 1e-6 { mean.normalized() } else { own[0] };
            let back = list[parent].head - bone.head;
            let back = if back.len() > 1e-9 { back.normalized() } else { -mean };
            let line = if (mean - back).len() > 1e-6 { (mean - back).normalized() } else { mean };
            let (swing, twist) = bone.turn.swing_twist(mean);
            let (swing, twist) = (swing.axis_angle(), twist.axis_angle());
            let inside = swing.0.cross(mean);
            let inside = inside - line * inside.dot(line);
            let is_beyond = |i: usize| rig.is_below(i, j);
            let whole = match (0..list.len()).filter(|&i| used(i)).map(is_beyond).fold((false, false), |(a, b), x| (a | x, b | !x)) {
                (true, true) => None,
                (some, _) => Some(f64::from(u8::from(some))),
            };
            joints.push(Joint {
                at: bone.head,
                twist,
                swing,
                own,
                back,
                line,
                inside: if inside.len() > 1e-9 { inside.normalized() } else { Vec3::ZERO },
                near: segments(j).chain([(list[parent].head, bone.head)]).collect(),
                beyond: (0..list.len()).filter(|&i| i != j && used(i) && is_beyond(i)).flat_map(segments).collect(),
                others: (0..list.len())
                    .filter(|&i| used(i) && !is_beyond(i))
                    .flat_map(segments)
                    .filter(|&(a, b)| (a, b) != (list[parent].head, bone.head))
                    .collect(),
                whole,
            });
        }
        let root = list.first().map_or((Vec3::ZERO, Rotation::IDENTITY), |b| (b.head, b.turn));
        Self { joints, root: (root.0, root.1, rig.shift) }
    }

    /// Where a point of the rest pose goes, and how far the nearest bend is.
    fn place(&self, p: Vec3) -> (Vec3, f64) {
        let mut q = p;
        let mut room = f64::INFINITY;
        for j in &self.joints {
            // Bones beyond this one have already moved the point, but not out of its share here.
            let (twist, swing) = j.share(p);
            if j.whole.is_none() {
                room = room.min((p - j.at).len());
            }
            let d = turn(q - j.at, (j.twist.0, j.twist.1 * twist));
            q = j.at + turn(d, (j.swing.0, j.swing.1 * swing));
        }
        let (at, turn, shift) = self.root;
        (at + turn.apply(q - at) + shift, room)
    }
}

/// Bends `mesh`, modelled around the rest pose of `rig`, into its pose.
///
/// `bones` limits which bones the body belongs to, by index. An arm that is a part of its own names
/// the bones of the arm, so that the ribs next to it do not hold on to it.
///
/// Colors, UVs, materials and tags stay with the faces. Faces are split near the bends only.
///
/// Also returns a point where parts of the body run through each other, if the pose makes them.
pub fn pose(mesh: &PolyMesh, rig: &Rig, bones: Option<&[usize]>) -> Result<(PolyMesh, Option<Vec3>), String> {
    if rig.bones().is_empty() {
        return Err("the skeleton has no bones".into());
    }
    if bones.is_some_and(<[usize]>::is_empty) {
        return Err("bones=[] leaves nothing to follow".into());
    }
    let skin = Skin::new(rig, bones);
    let mut body = Body::new(mesh, &skin);
    for _ in 0..MAX_ROUNDS {
        if !body.split(&skin)? {
            break;
        }
    }
    for _ in 0..MAX_ROUNDS {
        if !body.flatten() {
            break;
        }
    }
    let Body { faces, posed, room, .. } = body;
    let mut out = mesh.clone();
    out.verts = posed;
    out.surfaces = Vec::new();
    out.faces = faces;
    for i in 0..out.faces.len() {
        out.faces[i].lineage = out.alloc_lineage();
    }
    // Splitting and moving leaves every edge with its two faces.
    out.add_certificates(false, mesh.manifold_certified());
    let crossed = if skin.joints.iter().all(|j| j.whole.is_some()) { None } else { untangle(&mut out, mesh, &room) };
    Ok((out, crossed))
}

/// The body while it is bent: every vertex in the rest pose and in place.
struct Body {
    faces: Vec<Face>,
    rest: Vec<Vec3>,
    posed: Vec<Vec3>,
    /// Distance from each vertex to the nearest bend.
    room: Vec<f64>,
    /// Edges that are known to need no split.
    done: HashSet<(usize, usize)>,
    /// The edges of the rest pose.
    edges: HashSet<(usize, usize)>,
}

impl Body {
    fn new(mesh: &PolyMesh, skin: &Skin) -> Self {
        let rest = mesh.verts.clone();
        let (posed, room): (Vec<_>, Vec<_>) = rest.iter().map(|&p| skin.place(p)).unzip();
        let edges = mesh.faces.iter().flat_map(|f| (0..f.verts.len()).map(|i| edge_key(f.verts[i], f.verts[(i + 1) % f.verts.len()]))).collect();
        let mut faces = Vec::with_capacity(mesh.faces.len());
        for f in &mesh.faces {
            let n = f.verts.len();
            // A face that only moves stays whole; the others may no longer be flat.
            let same = |i: usize, k: usize| {
                let (a, b) = (f.verts[i], f.verts[k % n]);
                let len = (rest[a] - rest[b]).len();
                ((posed[a] - posed[b]).len() - len).abs() <= 1e-9 * (1.0 + len)
            };
            if n == 3 || (0..n).all(|i| same(i, i + 1) && same(0, i) && same(1, i)) {
                faces.push(Face { surface: None, ..f.clone() });
                continue;
            }
            faces.extend(triangles(f, &rest, &edges));
        }
        Self { faces, rest, posed, room, done: HashSet::new(), edges }
    }

    /// Splits every edge that is too long for its bend, once. Returns whether there were any.
    fn split(&mut self, skin: &Skin) -> Result<bool, String> {
        let mut middle: HashMap<(usize, usize), usize> = HashMap::new();
        for f in &self.faces {
            let n = f.verts.len();
            for i in 0..n {
                let key = edge_key(f.verts[i], f.verts[(i + 1) % n]);
                if middle.contains_key(&key) || self.done.contains(&key) {
                    continue;
                }
                let (a, b) = key;
                let len = (self.rest[a] - self.rest[b]).len();
                let room = self.room[a].min(self.room[b]);
                let moved = (self.posed[a] - self.posed[b]).len();
                // Both ends moving as one means that all in between does, unless the edge spans a bend.
                let stiff = (moved - len).abs() <= 1e-6 * len;
                if len.max(moved) > FINEST * room && !(stiff && len < 0.3 * room) {
                    let mid = (self.rest[a] + self.rest[b]) * 0.5;
                    let (to, room) = skin.place(mid);
                    if !stiff || (to - (self.posed[a] + self.posed[b]) * 0.5).len() > FLATNESS * len {
                        middle.insert(key, self.rest.len());
                        self.rest.push(mid);
                        self.posed.push(to);
                        self.room.push(room);
                        continue;
                    }
                }
                self.done.insert(key);
            }
        }
        if middle.is_empty() {
            return Ok(false);
        }
        // Splitting the longest edge of a face with any split keeps it from turning into needles. The
        // face behind that edge may then need a split of its own.
        while self.cut_to_triangles(&middle) {
            let mut behind: HashMap<(usize, usize), SmallVec<[usize; 2]>> = HashMap::new();
            for (fi, f) in self.faces.iter().enumerate().filter(|(_, f)| f.verts.len() == 3) {
                for i in 0..3 {
                    behind.entry(edge_key(f.verts[i], f.verts[(i + 1) % 3])).or_default().push(fi);
                }
            }
            let mut open: Vec<usize> = middle.keys().filter_map(|e| behind.get(e)).flatten().copied().collect();
            open.sort_unstable();
            while let Some(fi) = open.pop() {
                let key = self.longest(&self.faces[fi]);
                if middle.contains_key(&key) {
                    continue;
                }
                let mid = (self.rest[key.0] + self.rest[key.1]) * 0.5;
                let (to, room) = skin.place(mid);
                middle.insert(key, self.rest.len());
                self.rest.push(mid);
                self.posed.push(to);
                self.room.push(room);
                open.extend(behind.get(&key).into_iter().flatten().filter(|&&g| g != fi));
            }
        }
        let mut out = Vec::with_capacity(self.faces.len() + 3 * middle.len());
        for f in std::mem::take(&mut self.faces) {
            if f.verts.len() == 3 {
                self.cut(f, &middle, &mut out);
            } else {
                out.push(f);
            }
        }
        self.faces = out;
        if self.faces.len() > MAX_FACES {
            return Err(format!("the bends need more than {MAX_FACES} faces: pose a body with fewer faces, or its limbs one at a time"));
        }
        Ok(true)
    }

    /// The longest edge of a triangle, the same one for both of its faces when two are as long.
    fn longest(&self, f: &Face) -> (usize, usize) {
        let edge = |i: usize| edge_key(f.verts[i], f.verts[(i + 1) % 3]);
        let len = |(a, b): (usize, usize)| (self.posed[a] - self.posed[b]).len_sq().max((self.rest[a] - self.rest[b]).len_sq());
        (0..3).map(edge).max_by(|&a, &b| len(a).total_cmp(&len(b)).then(a.cmp(&b))).unwrap_or_default()
    }

    /// Turns larger faces with an edge that is about to be split into triangles. Returns whether any
    /// triangle has such an edge without its longest edge being one, or there were larger faces.
    fn cut_to_triangles(&mut self, middle: &HashMap<(usize, usize), usize>) -> bool {
        let split = |f: &Face| (0..f.verts.len()).any(|i| middle.contains_key(&edge_key(f.verts[i], f.verts[(i + 1) % f.verts.len()])));
        let mut more = Vec::new();
        for f in &mut self.faces {
            if f.verts.len() == 3 || !split(f) {
                continue;
            }
            let mut parts = triangles(f, &self.rest, &self.edges).into_iter();
            if let Some(first) = parts.next() {
                more.extend(parts);
                *f = first;
            }
        }
        let larger = !more.is_empty();
        self.faces.extend(more);
        larger || self.faces.iter().any(|f| f.verts.len() == 3 && split(f) && !middle.contains_key(&self.longest(f)))
    }

    /// Splits a triangle at the middles of its edges: from the longest edge to the corner across,
    /// then each half again where another edge is split. The longest edge is split if any is.
    fn cut(&self, f: Face, middle: &HashMap<(usize, usize), usize>, out: &mut Vec<Face>) {
        let edge = |i: usize| edge_key(f.verts[i % 3], f.verts[(i + 1) % 3]);
        let longest = self.longest(&f);
        let Some(&m) = middle.get(&longest) else {
            out.push(f);
            return;
        };
        let a = (0..3).find(|&i| edge(i) == longest).unwrap_or(0);
        let (b, c) = ((a + 1) % 3, (a + 2) % 3);
        // Corner `(i, k)` is halfway between the corners `i` and `k` of the face.
        let v = &f.verts;
        for (from, to) in [(b, c), (c, a)] {
            // The half with the edge `from -> to` and the new corner.
            match middle.get(&edge_key(v[from], v[to])) {
                Some(&h) => {
                    out.push(pick(&f, &[(a, b), (from, from), (from, to)], &[m, v[from], h]));
                    out.push(pick(&f, &[(a, b), (from, to), (to, to)], &[m, h, v[to]]));
                }
                None => out.push(pick(&f, &[(a, b), (from, from), (to, to)], &[m, v[from], v[to]])),
            }
        }
    }
}

impl Body {
    /// Swaps the diagonal of two neighboring triangles where that makes a fold between them flatter.
    /// Splitting in the rest pose leaves some of those where the skin stretches. Returns whether
    /// there were any.
    fn flatten(&mut self) -> bool {
        let mut sides: HashMap<(usize, usize), SmallVec<[usize; 2]>> = HashMap::new();
        for (fi, f) in self.faces.iter().enumerate() {
            let n = f.verts.len();
            for i in 0..n {
                sides.entry(edge_key(f.verts[i], f.verts[(i + 1) % n])).or_default().push(fi);
            }
        }
        let normal = |[a, b, c]: [usize; 3]| (self.posed[b] - self.posed[a]).cross(self.posed[c] - self.posed[a]);
        let fold = |m: Vec3, n: Vec3| m.dot(n) / (m.len() * n.len()).max(1e-300);
        let mut folds: Vec<(f64, (usize, usize))> = Vec::new();
        for (&edge, on) in &sides {
            let [f, g] = on.as_slice() else { continue };
            let (Some(f), Some(g)) = (corners(&self.faces[*f]), corners(&self.faces[*g])) else { continue };
            let flat = fold(normal(f), normal(g));
            if flat < FOLD_COS {
                folds.push((flat, edge));
            }
        }
        folds.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let mut touched: HashSet<usize> = HashSet::new();
        // Two swaps in one round must not both make the same edge, nor take a corner's last edges.
        let mut made: HashSet<(usize, usize)> = HashSet::new();
        let mut edges_at = vec![0_usize; self.posed.len()];
        for &(a, b) in sides.keys() {
            edges_at[a] += 1;
            edges_at[b] += 1;
        }
        let mut swaps: Vec<(usize, usize, [Face; 2])> = Vec::new();
        for (flat, (u, v)) in folds {
            let (f, g) = (sides[&(u, v)][0], sides[&(u, v)][1]);
            if touched.contains(&f) || touched.contains(&g) {
                continue;
            }
            // `f` runs a -> b along the edge with `c` across, `g` runs b -> a with `d` across.
            let across = |f: &Face| (0..3).find(|&i| f.verts[i] != u && f.verts[i] != v);
            let (Some(c), Some(d)) = (across(&self.faces[f]), across(&self.faces[g])) else { continue };
            let (one, two) = (&self.faces[f], &self.faces[g]);
            let (a, b) = ((c + 1) % 3, (c + 2) % 3);
            let same = one.mat_id == two.mat_id
                && one.tags == two.tags
                && one.verts[a] == two.verts[(d + 2) % 3]
                && [(a, (d + 2) % 3), (b, (d + 1) % 3)].iter().all(|&(i, k)| one.colors.get(i) == two.colors.get(k) && one.uvs.get(i) == two.uvs.get(k));
            let (vc, vd) = (one.verts[c], two.verts[d]);
            if !same || vc == vd || edges_at[u] < 4 || edges_at[v] < 4 || sides.contains_key(&edge_key(vc, vd)) || made.contains(&edge_key(vc, vd)) {
                continue;
            }
            let (left, right) = ([vc, one.verts[a], vd], [vc, vd, one.verts[b]]);
            let whole = normal([one.verts[a], one.verts[b], vc]) + normal([two.verts[0], two.verts[1], two.verts[2]]);
            let (l, r) = (normal(left), normal(right));
            if fold(l, r) <= flat + 0.05 || l.dot(whole) <= 0.0 || r.dot(whole) <= 0.0 {
                continue;
            }
            let part = |verts: [usize; 3], from: [(&Face, usize); 3]| Face {
                verts: SmallVec::from_slice(&verts),
                uvs: from.iter().filter_map(|(f, i)| f.uvs.get(*i).copied()).collect(),
                colors: from.iter().filter_map(|(f, i)| f.colors.get(*i).copied()).collect(),
                tags: one.tags.clone(),
                ..*one
            };
            swaps.push((f, g, [part(left, [(one, c), (one, a), (two, d)]), part(right, [(one, c), (two, d), (one, b)])]));
            touched.extend([f, g]);
            made.insert(edge_key(vc, vd));
            edges_at[u] -= 1;
            edges_at[v] -= 1;
        }
        let any = !swaps.is_empty();
        for (f, g, [left, right]) in swaps {
            self.faces[f] = left;
            self.faces[g] = right;
        }
        any
    }
}

fn corners(f: &Face) -> Option<[usize; 3]> {
    <[usize; 3]>::try_from(f.verts.as_slice()).ok()
}

/// Cuts a face into triangles. A quad is cut along the diagonal that is no edge yet.
fn triangles(f: &Face, rest: &[Vec3], edges: &HashSet<(usize, usize)>) -> Vec<Face> {
    let mut flat = PolyMesh::new();
    let ring: SmallVec<[usize; 4]> = f.verts.iter().map(|&v| flat.add_vert(rest[v])).collect();
    flat.faces.push(Face::new(ring, 0, 0));
    let mut cuts = flat.triangulate_face_corners(0);
    if f.verts.len() == 4 {
        let there = |i: usize, k: usize| edges.contains(&edge_key(f.verts[i], f.verts[k]));
        match (there(0, 2), there(1, 3)) {
            (true, false) => cuts = SmallVec::from_slice(&[[1, 2, 3], [3, 0, 1]]),
            (false, true) => cuts = SmallVec::from_slice(&[[0, 1, 2], [2, 3, 0]]),
            _ => {}
        }
    }
    cuts.into_iter().map(|t| pick(f, &t.map(|c| (c, c)), &t.map(|c| f.verts[c]))).collect()
}

/// A piece of a face with its look. Corner `(i, k)` takes the mean of the corners `i` and `k`.
fn pick(f: &Face, corners: &[(usize, usize)], verts: &[usize]) -> Face {
    fn mix<const N: usize>(from: &[[f32; N]], corners: &[(usize, usize)], n: usize) -> Vec<[f32; N]> {
        if from.len() != n {
            return Vec::new();
        }
        corners.iter().map(|&(i, k)| std::array::from_fn(|c| 0.5 * (from[i][c] + from[k][c]))).collect()
    }
    let n = f.verts.len();
    Face {
        verts: SmallVec::from_slice(verts),
        uvs: mix(&f.uvs, corners, n),
        colors: mix(&f.colors, corners, n),
        tags: f.tags.clone(),
        surface: None,
        ..*f
    }
}

/// Moves a rigid part, modelled around the rest pose, along with a bone. With `from_origin` the part
/// was modelled around the origin, which goes to the joint.
pub fn attach(mesh: &mut PolyMesh, rig: &Rig, bone: usize, from_origin: bool) {
    let (at, turn) = rig.posed()[bone];
    if !from_origin {
        mesh.translate(-rig.bones()[bone].head);
    }
    let r = turn.euler_deg();
    if r != Vec3::ZERO {
        mesh.rotate_deg(r.x, r.y, r.z);
    }
    mesh.translate(at);
}

/// The bone and the angle of the sharpest bend, when it leaves the inside no room.
pub fn too_sharp(rig: &Rig) -> Option<(&str, f64)> {
    let bend = |b: &crate::rig::Bone| {
        let ends = rig.bones().iter().filter(|c| c.parent.is_some_and(|p| std::ptr::eq(&rig.bones()[p], b))).map(|c| c.head).chain(b.tip);
        let along = ends.fold(Vec3::ZERO, |s, e| s + (e - b.head));
        if along.len() < 1e-9 { 0.0 } else { b.turn.swing_twist(along).0.axis_angle().1.to_degrees() }
    };
    let sharpest = rig.bones().iter().skip(1).map(|b| (b.name.as_str(), bend(b))).max_by(|a, b| a.1.total_cmp(&b.1))?;
    (sharpest.1 > MAX_BEND_DEG).then_some(sharpest)
}
