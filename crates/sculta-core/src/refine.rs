//! Splits edges of a mesh without opening it.
//!
//! A new corner belongs to an edge, and both faces of that edge get the same one. With any edge of
//! a triangle its longest edge is split as well: that keeps triangles from turning into needles.

use crate::fasthash::{FastMap, FastSet};
use crate::math::Vec3;
use crate::mesh::{edge_key, Face, PolyMesh};
use smallvec::SmallVec;

/// An edge, lower vertex first.
pub type Edge = (usize, usize);

/// A corner of a new face: a share of the way from one corner of the old face to another.
type From = (usize, usize, f32);

/// Something for each of some edges.
pub type EdgeMap<T> = FastMap<Edge, T>;

/// The faces of a mesh while their edges are being split.
pub struct Refiner {
    pub faces: Vec<Face>,
    /// Shading normals of the corners of each face. Without any, new corners do not bend.
    pub normals: Vec<SmallVec<[Vec3; 4]>>,
    /// The faces on both sides of every edge.
    on: EdgeMap<SmallVec<[usize; 2]>>,
}

/// The edges of a face, from each corner to the next one.
pub fn edges_of(f: &Face) -> impl Iterator<Item = Edge> + '_ {
    (0..f.verts.len()).map(|i| edge_key(f.verts[i], f.verts[(i + 1) % f.verts.len()]))
}

/// The longest edge of a face. Of two that are as long, both of their faces pick the same.
fn longest(f: &Face, len: &impl Fn(Edge) -> f64) -> Edge {
    edges_of(f).max_by(|&a, &b| len(a).total_cmp(&len(b)).then(a.cmp(&b))).unwrap_or_default()
}

/// How far the middle of an edge lies off the straight line on the curve its normals describe.
fn off_middle(d: Vec3, na: Vec3, nb: Vec3) -> Vec3 {
    (nb * d.dot(nb) - na * d.dot(na)) * 0.125
}

impl Refiner {
    pub fn new(faces: Vec<Face>, normals: Vec<SmallVec<[Vec3; 4]>>) -> Self {
        let mut on: EdgeMap<SmallVec<[usize; 2]>> = EdgeMap::default();
        for (fi, f) in faces.iter().enumerate() {
            edges_of(f).for_each(|e| on.entry(e).or_default().push(fi));
        }
        Self { faces, normals, on }
    }

    /// Cuts a face into triangles, and the first of them takes its place. A quad is cut along the
    /// diagonal that is no edge yet.
    pub fn triangulate(&mut self, fi: usize, verts: &[Vec3]) {
        let f = &self.faces[fi];
        let n = f.verts.len();
        if n <= 3 {
            return;
        }
        let mut flat = PolyMesh::new();
        let ring: SmallVec<[usize; 4]> = f.verts.iter().map(|&v| flat.add_vert(verts[v])).collect();
        flat.faces.push(Face::new(ring, 0, 0));
        let mut cuts = flat.triangulate_face_corners(0);
        if n == 4 {
            let there = |i: usize, k: usize| self.on.get(&edge_key(f.verts[i], f.verts[k])).is_some_and(|on| !on.is_empty());
            match (there(0, 2), there(1, 3)) {
                (true, false) => cuts = SmallVec::from_slice(&[[1, 2, 3], [3, 0, 1]]),
                (false, true) => cuts = SmallVec::from_slice(&[[0, 1, 2], [2, 3, 0]]),
                _ => {}
            }
        }
        let old = self.take(fi);
        let mut at = Some(fi);
        for t in cuts {
            self.put(&mut at, &old, t.map(|c| (c, c, 0.0)), t.map(|c| old.0.verts[c]));
        }
    }

    fn take(&mut self, fi: usize) -> (Face, SmallVec<[Vec3; 4]>) {
        (self.faces[fi].clone(), self.normals.get_mut(fi).map(std::mem::take).unwrap_or_default())
    }

    /// Adds a piece of a face with its look, in place of the face at `at` if there is one.
    fn put(&mut self, at: &mut Option<usize>, (f, normals): &(Face, SmallVec<[Vec3; 4]>), from: [From; 3], verts: [usize; 3]) {
        fn mix<const N: usize>(of: &[[f32; N]], from: &[From; 3], n: usize) -> Vec<[f32; N]> {
            if of.len() != n {
                return Vec::new();
            }
            from.iter().map(|&(i, k, t)| std::array::from_fn(|c| of[i][c] + (of[k][c] - of[i][c]) * t)).collect()
        }
        let n = f.verts.len();
        let face = Face {
            verts: SmallVec::from_slice(&verts),
            uvs: mix(&f.uvs, &from, n),
            colors: mix(&f.colors, &from, n),
            tags: f.tags.clone(),
            ..*f
        };
        let normals = if normals.len() == n {
            from.iter().map(|&(i, k, t)| (normals[i] * f64::from(1.0 - t) + normals[k] * f64::from(t)).normalized()).collect()
        } else {
            SmallVec::new()
        };
        let fi = at.take().unwrap_or(self.faces.len());
        if let Some(old) = self.faces.get(fi) {
            edges_of(old).for_each(|e| self.on.entry(e).or_default().retain(|&mut f| f != fi));
        }
        edges_of(&face).for_each(|e| self.on.entry(e).or_default().push(fi));
        if fi == self.faces.len() {
            self.faces.push(face);
        } else {
            self.faces[fi] = face;
        }
        if !self.normals.is_empty() {
            self.normals.resize(self.faces.len(), SmallVec::new());
            self.normals[fi] = normals;
        }
    }

    /// All edges to split along with the wanted ones, each with how far its middle bulges off the
    /// straight line. `len` is the length of an edge.
    pub fn spread(&mut self, wanted: impl IntoIterator<Item = Edge>, verts: &[Vec3], len: impl Fn(Edge) -> f64) -> Vec<(Edge, Vec3)> {
        let mut split: Vec<Edge> = wanted.into_iter().collect();
        let mut known: FastSet<Edge> = split.iter().copied().collect();
        let mut next = 0;
        while let Some(e) = split.get(next) {
            next += 1;
            for fi in self.on.get(e).cloned().unwrap_or_default() {
                let before = self.faces.len();
                self.triangulate(fi, verts);
                for gi in (before..self.faces.len()).chain([fi]) {
                    let f = &self.faces[gi];
                    let longest = longest(f, &len);
                    if edges_of(f).any(|x| known.contains(&x)) && known.insert(longest) {
                        split.push(longest);
                    }
                }
            }
        }
        split.into_iter().map(|e| (e, self.bulge(e, verts))).collect()
    }

    /// Splits edges at the given new corners, after [`Self::spread`] has found all of them. Returns
    /// the faces that came out of it.
    pub fn split(&mut self, middle: &EdgeMap<usize>, len: impl Fn(Edge) -> f64) -> Vec<usize> {
        let mut touched: Vec<usize> = middle.keys().filter_map(|e| self.on.get(e)).flatten().copied().collect();
        touched.sort_unstable();
        touched.dedup();
        let before = self.faces.len();
        for &fi in &touched {
            let f = &self.faces[fi];
            let first = longest(f, &len);
            let a = edges_of(f).position(|e| e == first).unwrap_or(0);
            self.halve(fi, a, middle);
        }
        touched.extend(before..self.faces.len());
        touched
    }

    /// How far an edge bulges off its middle. Where its faces see it differently, the least counts:
    /// a crease next to a flat face stays straight.
    fn bulge(&self, e: Edge, verts: &[Vec3]) -> Vec3 {
        let mut found: Option<Vec3> = None;
        let d = verts[e.1] - verts[e.0];
        for &fi in self.on.get(&e).into_iter().flatten() {
            let (Some(normals), Some(i)) = (self.normals.get(fi).filter(|n| !n.is_empty()), edges_of(&self.faces[fi]).position(|x| x == e)) else {
                continue;
            };
            let v = &self.faces[fi].verts;
            let k = (i + 1) % v.len();
            let (a, b) = if v[i] == e.0 { (i, k) } else { (k, i) };
            let by = off_middle(d, normals[a], normals[b]);
            // A needle of a face would tip over, so it only lets the edge out a little.
            let height = d.cross(verts[v[(i + 2) % v.len()]] - verts[e.0]).len() / d.len().max(1e-300);
            let by = by * (0.2 * height / by.len().max(1e-300)).min(1.0);
            found = Some(match found {
                Some(other) if other.dot(by) <= 0.0 => Vec3::ZERO,
                Some(other) if other.len_sq() < by.len_sq() => other,
                _ => by,
            });
        }
        found.unwrap_or(Vec3::ZERO)
    }

    /// Cuts a triangle from the middle of the edge that starts at corner `a` to the corner across,
    /// and each half again where another edge is split.
    fn halve(&mut self, fi: usize, a: usize, middle: &EdgeMap<usize>) {
        let (b, c) = ((a + 1) % 3, (a + 2) % 3);
        let old = self.take(fi);
        let v = &old.0.verts;
        let Some(&m) = middle.get(&edge_key(v[a], v[b])) else {
            if let Some(n) = self.normals.get_mut(fi) {
                *n = old.1;
            }
            return;
        };
        let mut at = Some(fi);
        for (p, q) in [(b, c), (c, a)] {
            if let Some(&h) = middle.get(&edge_key(v[p], v[q])) {
                self.put(&mut at, &old, [(a, b, 0.5), (p, p, 0.0), (p, q, 0.5)], [m, v[p], h]);
                self.put(&mut at, &old, [(a, b, 0.5), (p, q, 0.5), (q, q, 0.0)], [m, h, v[q]]);
            } else {
                self.put(&mut at, &old, [(a, b, 0.5), (p, p, 0.0), (q, q, 0.0)], [m, v[p], v[q]]);
            }
        }
    }

    /// Cuts triangles along a line that crosses some of their edges, at the given share of the way
    /// from the lower vertex to the higher one. No triangle may have all three of its edges crossed.
    pub fn divide(&mut self, crossed: &EdgeMap<(f32, usize)>, verts: &[Vec3]) {
        let mut all: Vec<usize> = crossed.keys().filter_map(|e| self.on.get(e)).flatten().copied().collect();
        all.sort_unstable();
        all.dedup();
        for i in 0..all.len() {
            let before = self.faces.len();
            self.triangulate(all[i], verts);
            all.extend(before..self.faces.len());
        }
        for fi in all {
            let f = &self.faces[fi];
            let cut: SmallVec<[usize; 3]> = (0..3).filter(|&i| crossed.contains_key(&edge_key(f.verts[i], f.verts[(i + 1) % 3]))).collect();
            // The corner at which the crossed edges meet, or that a single one starts from.
            let (a, both) = match cut[..] {
                [i] => (i, false),
                [0, 2] => (0, true),
                [_, k] => (k, true),
                _ => continue,
            };
            let old = self.take(fi);
            let v = &old.0.verts;
            let (b, c) = ((a + 1) % 3, (a + 2) % 3);
            let on = |i: usize, k: usize| {
                let (t, w) = crossed[&edge_key(v[i], v[k])];
                ((i, k, if v[i] < v[k] { t } else { 1.0 - t }), w)
            };
            let own = |i: usize| ((i, i, 0.0), v[i]);
            let m = on(a, b);
            let mut at = Some(fi);
            let parts: SmallVec<[[(From, usize); 3]; 3]> = if both {
                let h = on(a, c);
                let far = |p: usize, q: usize| (verts[p] - verts[q]).len_sq();
                let tip = [own(a), m, h];
                if far(m.1, v[c]) < far(h.1, v[b]) {
                    SmallVec::from_slice(&[tip, [m, own(b), own(c)], [m, own(c), h]])
                } else {
                    SmallVec::from_slice(&[tip, [m, own(b), h], [own(b), own(c), h]])
                }
            } else {
                SmallVec::from_slice(&[[own(a), m, own(c)], [m, own(b), own(c)]])
            };
            for p in parts {
                self.put(&mut at, &old, p.map(|x| x.0), p.map(|x| x.1));
            }
        }
    }
}
