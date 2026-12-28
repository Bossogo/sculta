//! Removes the slivers that clipping leaves along the seam of a blend.
//!
//! A border point can lie arbitrarily close to its neighbors. The thin triangles there are exact,
//! but their normals are not, and show up as short creases. So short edges are collapsed, and thin
//! triangles without a short edge are flipped into the face across their longest edge. Both keep
//! the mesh manifold, and neither moves a vertex of an input or turns a face noticeably.

use crate::fasthash::FastSet;
use crate::math::Vec3;
use crate::sorting::SharedSort as _;
use smallvec::SmallVec;

/// Edges below this many cells are collapsed.
const SHORT: f64 = 0.3;
/// Faces flatter than this many cells have no reliable normal.
const THIN: f64 = 0.1;
/// Cosine of the largest turn a face may make.
const TURN: f64 = 0.88;
/// Cosine of the angle from which on two faces look creased.
const BENT: f64 = 0.92;

/// How freely a vertex moves: a lower one moves onto a higher one.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum Rank {
    /// A point of the blended surface.
    Blend,
    /// A point inside a triangle of an input.
    Cut,
    /// A point on an edge of an input.
    EdgeCut,
    /// A vertex of an input. It stays.
    Input,
}

/// A face, and the triangle of an input (`a` is 0, `b` is 1) it is a piece of.
pub(super) struct Facet {
    pub ring: SmallVec<[u32; 4]>,
    pub from: Option<(u8, u32)>,
}

/// The blended surface and the clipped faces around it.
pub(super) struct Seam {
    pub verts: Vec<Vec3>,
    pub rank: Vec<Rank>,
    pub facets: Vec<Facet>,
    /// Edges between these vertices that whole faces of the inputs have, lower end first.
    pub outside: FastSet<(u32, u32)>,
    pub h: f64,
}

/// Twice the area vector of a face.
pub(super) fn normal(verts: &[Vec3], ring: &[u32]) -> Vec3 {
    let at = |i: usize| verts[ring[i] as usize];
    match ring.len() {
        4 => (at(2) - at(0)).cross(at(3) - at(1)),
        n => (1..n - 1).fold(Vec3::ZERO, |s, i| s + (at(i) - at(0)).cross(at(i + 1) - at(0))),
    }
}

/// How far a face extends across its longest edge, about.
pub(super) fn height(verts: &[Vec3], ring: &[u32], normal: Vec3) -> f64 {
    let n = ring.len();
    let longest = (0..n).map(|i| (verts[ring[i] as usize] - verts[ring[(i + 1) % n] as usize]).len_sq()).fold(0.0, f64::max);
    if longest > 0.0 { normal.len() / longest.sqrt() } else { 0.0 }
}

struct Tidy<'a> {
    seam: &'a mut Seam,
    /// The faces around each vertex.
    star: Vec<SmallVec<[u32; 8]>>,
    /// Vertices with faces that may turn far away from each other. Folds can only be there.
    sharp: Vec<bool>,
}

impl Seam {
    pub(super) fn tidy(&mut self) {
        let mut star: Vec<SmallVec<[u32; 8]>> = vec![SmallVec::new(); self.verts.len()];
        for (fi, f) in self.facets.iter().enumerate() {
            f.ring.iter().for_each(|&v| star[v as usize].push(fi as u32));
        }
        let sharp = vec![false; star.len()];
        let mut t = Tidy { seam: self, star, sharp };
        for _ in 0..3 {
            let collapsed = t.collapse_short();
            t.find_sharp();
            let flipped = t.flip_thin();
            if collapsed + flipped + t.unfold() == 0 {
                break;
            }
        }
        for _ in 0..3 {
            if t.straighten() == 0 {
                break;
            }
        }
        t.split_bridged();
        self.facets.retain(|f| !f.ring.is_empty());
    }
}

impl Tidy<'_> {
    fn find_sharp(&mut self) {
        let normals: Vec<Vec3> = self.seam.facets.iter().map(|f| if f.ring.is_empty() { Vec3::ZERO } else { normal(&self.seam.verts, &f.ring) }).collect();
        let mut around = vec![Vec3::ZERO; self.star.len()];
        let rings = || self.seam.facets.iter().zip(&normals).flat_map(|(f, &n)| f.ring.iter().map(move |&v| (v as usize, n)));
        rings().for_each(|(v, n)| around[v] += n);
        self.sharp.fill(false);
        for (v, n) in rings() {
            // Of two faces that turn away from each other by more than 120 degrees, one is more
            // than 60 degrees off any direction.
            if n.dot(around[v]) <= 0.51 * n.len() * around[v].len() {
                self.sharp[v] = true;
            }
        }
    }

    /// Notes that the faces around `u` change.
    fn touch(&mut self, u: usize) {
        for &f in &self.star[u] {
            self.seam.facets[f as usize].ring.iter().for_each(|&w| self.sharp[w as usize] = true);
        }
    }

    fn collapse_short(&mut self) -> usize {
        let limit = (SHORT * self.seam.h).powi(2);
        let mut done = 0;
        for fi in 0..self.seam.facets.len() {
            let mut i = 0;
            while i < self.seam.facets[fi].ring.len() {
                let ring = &self.seam.facets[fi].ring;
                let (u, v) = (ring[i], ring[(i + 1) % ring.len()]);
                if (self.seam.verts[u as usize] - self.seam.verts[v as usize]).len_sq() < limit && (self.collapse(u, v) || self.collapse(v, u)) {
                    done += 1;
                    i = 0;
                } else {
                    i += 1;
                }
            }
        }
        done
    }

    fn next_to(&self, f: u32, v: u32) -> [u32; 2] {
        let ring = &self.seam.facets[f as usize].ring;
        let n = ring.len();
        let i = ring.iter().position(|&x| x == v).unwrap_or(0);
        [ring[(i + n - 1) % n], ring[(i + 1) % n]]
    }

    fn connected(&self, u: u32, v: u32) -> bool {
        self.star[u as usize].iter().any(|&f| self.next_to(f, u).contains(&v)) || self.seam.outside.contains(&(u.min(v), u.max(v)))
    }

    /// Moves `u` onto `v`, its neighbor, unless that would break or bend the surface.
    fn collapse(&mut self, u: u32, v: u32) -> bool {
        let rank = &self.seam.rank;
        if rank[u as usize] == Rank::Input || rank[u as usize] > rank[v as usize] {
            return false;
        }
        let faces = self.star[u as usize].clone();
        let verts = &self.seam.verts;
        let ring_of = |f: u32| &self.seam.facets[f as usize].ring;

        // Only the two faces on the edge may connect `u` and `v`, and only through a triangle may
        // they share another neighbor.
        let mut on_edge = 0;
        let mut apexes: SmallVec<[u32; 2]> = SmallVec::new();
        for &f in &faces {
            if ring_of(f).contains(&v) {
                on_edge += 1;
                if !self.next_to(f, u).contains(&v) {
                    return false;
                }
                if let [a, b, c] = ring_of(f)[..] {
                    apexes.push(a ^ b ^ c ^ u ^ v);
                }
            }
        }
        // Two faces can only lie around `u` alone when one of them stays behind.
        if on_edge != 2 || (faces.len() < 3 && faces.iter().all(|&f| ring_of(f).len() == 3)) {
            return false;
        }
        let bad_link = |w: u32| w != v && !apexes.contains(&w) && self.connected(v, w);
        if faces.iter().any(|&f| self.next_to(f, u).into_iter().any(bad_link)) {
            return false;
        }

        // No face may get thinner than the thinnest one was, or turn.
        let worst = faces.iter().map(|&f| height(verts, ring_of(f), normal(verts, ring_of(f)))).fold(f64::INFINITY, f64::min);
        let around = faces.iter().fold(Vec3::ZERO, |s, &f| s + normal(verts, ring_of(f))).normalized();
        let thin = THIN * self.seam.h;
        for &f in &faces {
            let old = ring_of(f);
            let mut new: SmallVec<[u32; 4]> = SmallVec::new();
            for &w in old {
                let w = if w == u { v } else { w };
                if new.last() != Some(&w) && (new.len() < 2 || new[0] != w) {
                    new.push(w);
                }
            }
            if new.len() < 3 {
                continue;
            }
            // Two faces on the same corners would enclose nothing.
            let has = |g: u32, w: u32| ring_of(g).contains(&w) || (w == v && ring_of(g).contains(&u));
            if self.star[v as usize].iter().chain(&faces).any(|&g| g != f && new.iter().all(|&w| has(g, w))) {
                return false;
            }
            let (n0, n1) = (normal(verts, old), normal(verts, &new));
            let (h0, h1) = (height(verts, old, n0), height(verts, &new, n1));
            let base = if h0 > thin { n0.normalized() } else { around };
            if h1 < worst.min(thin) || n1.dot(base) < TURN * n1.len() {
                return false;
            }
        }

        self.touch(u as usize);
        for &f in &faces {
            let ring = &mut self.seam.facets[f as usize].ring;
            if ring.contains(&v) {
                ring.retain(|w| *w != u);
                if ring.len() < 3 {
                    for w in std::mem::take(ring) {
                        self.star[w as usize].retain(|g| *g != f);
                    }
                }
            } else {
                ring.iter_mut().filter(|w| **w == u).for_each(|w| *w = v);
                self.star[v as usize].push(f);
            }
        }
        self.star[u as usize].clear();
        true
    }

    /// Moves points of the blend that lie beyond their neighbors back between them. Around such a
    /// point some faces are upside down.
    fn unfold(&mut self) -> usize {
        let mut done = 0;
        for u in 0..self.star.len() {
            if !self.sharp[u] || self.star[u].is_empty() || self.seam.rank[u] != Rank::Blend {
                continue;
            }
            let ring_of = |f: u32| &self.seam.facets[f as usize].ring;
            // Whichever way the faces turn, their sum depends only on the outline around them.
            let around = self.star[u].iter().fold(Vec3::ZERO, |s, &f| s + normal(&self.seam.verts, ring_of(f))).normalized();
            let flattest = |t: &Self, verts: &[Vec3]| {
                let turn = |&f: &u32| normal(verts, &t.seam.facets[f as usize].ring).normalized().dot(around);
                t.star[u].iter().map(turn).fold(1.0, f64::min)
            };
            if flattest(self, &self.seam.verts) > 0.2 {
                continue;
            }
            // Where neighbors almost coincide, the right place is between those.
            let was = self.seam.verts[u];
            let mean = |power: i32| {
                let near = self.star[u].iter().map(|&f| self.seam.verts[self.next_to(f, u as u32)[1] as usize]);
                let (sum, all) = near.fold((Vec3::ZERO, 0.0), |(s, all), p| {
                    let w = (p - was).len().max(1e-6 * self.seam.h).powi(-power);
                    (s + p * w, all + w)
                });
                sum * (1.0 / all)
            };
            let places = [mean(0), mean(3)];
            let mut verts = std::mem::take(&mut self.seam.verts);
            let mut best = (0.7, was);
            for p in places {
                verts[u] = p;
                let flat = flattest(self, &verts);
                if flat > best.0 && (p - was).len() < self.seam.h {
                    best = (flat, p);
                }
            }
            verts[u] = best.1;
            self.seam.verts = verts;
            if best.1 != was {
                self.touch(u);
                done += 1;
            }
        }
        done
    }

    fn flip_thin(&mut self) -> usize {
        (0..self.seam.facets.len()).filter(|&fi| self.flip(fi as u32) || self.drop_thin(fi as u32)).count()
    }

    /// Collapses any edge of a thin triangle that lets it, the shortest first.
    fn drop_thin(&mut self, f: u32) -> bool {
        let verts = &self.seam.verts;
        let [x, y, z] = self.seam.facets[f as usize].ring[..] else { return false };
        if height(verts, &[x, y, z], normal(verts, &[x, y, z])) > THIN * self.seam.h {
            return false;
        }
        let len = |a: u32, b: u32| (verts[a as usize] - verts[b as usize]).len_sq();
        let mut edges = [(x, y), (y, z), (z, x)];
        edges.sort_shared_by(|p, q| len(p.0, p.1).total_cmp(&len(q.0, q.1)));
        let limit = self.seam.h * self.seam.h;
        edges.into_iter().filter(|&(a, b)| len(a, b) < limit).collect::<SmallVec<[_; 3]>>().into_iter().any(|(a, b)| self.collapse(a, b) || self.collapse(b, a))
    }

    /// Joins a triangle to a neighbor, and splits both the other way: a thin one across its longest
    /// edge, and one that is upside down where a corner of it lies inside the neighbor.
    fn flip(&mut self, f: u32) -> bool {
        let verts = &self.seam.verts;
        let [x, y, z] = self.seam.facets[f as usize].ring[..] else { return false };
        let n0 = normal(verts, &[x, y, z]);
        let h0 = height(verts, &[x, y, z], n0);
        let thin = h0 <= THIN * self.seam.h;
        if !thin && ![x, y, z].iter().any(|&v| self.sharp[v as usize]) {
            return false;
        }
        let len = |a: u32, b: u32| (verts[a as usize] - verts[b as usize]).len_sq();
        let mut sides = [(x, y, z), (y, z, x), (z, x, y)];
        sides.sort_shared_by(|p, q| len(q.0, q.1).total_cmp(&len(p.0, p.1)));
        for (i, (a, b, c)) in sides.into_iter().enumerate() {
            let Some(&g) = self.star[a as usize].iter().find(|&&g| g != f && self.next_to(g, b)[1] == a && self.seam.facets[g as usize].ring.contains(&b)) else {
                continue;
            };
            let across = &self.seam.facets[g as usize].ring;
            let from = self.seam.facets[g as usize].from;
            let n_g = normal(verts, across).normalized();
            let folded = n0.dot(n_g) < -0.5 * n0.len();
            if !folded && !(thin && i == 0) {
                continue;
            }
            let start = across.iter().position(|&w| w == a).unwrap_or(0);
            // The outline of both faces: c, a, the others of g, b.
            let outline: SmallVec<[u32; 5]> = std::iter::once(c).chain((0..across.len()).map(|i| across[(start + i) % across.len()])).collect();
            let mut best: Option<(f64, [SmallVec<[u32; 4]>; 2])> = None;
            for d in 2..outline.len() - 1 {
                if self.connected(c, outline[d]) {
                    continue;
                }
                let parts: [SmallVec<[u32; 4]>; 2] = [outline[..=d].into(), outline[d..].iter().copied().chain([c]).collect()];
                let worst = parts
                    .iter()
                    .map(|p| {
                        let n = normal(verts, p);
                        if n.dot(n_g) < TURN * n.len() { 0.0 } else { height(verts, p, n) }
                    })
                    .fold(f64::INFINITY, f64::min);
                if worst > if folded { 0.0 } else { 1.5 * h0 } && best.as_ref().is_none_or(|(w, _)| worst > *w) {
                    best = Some((worst, parts));
                }
            }
            if let Some((_, parts)) = best {
                self.replace([f, g], parts, from);
                return true;
            }
        }
        false
    }

    /// Puts two faces with the same outline in the place of two others.
    fn replace(&mut self, old: [u32; 2], new: [SmallVec<[u32; 4]>; 2], from: Option<(u8, u32)>) {
        for id in old {
            for w in std::mem::take(&mut self.seam.facets[id as usize].ring) {
                self.star[w as usize].retain(|x| *x != id);
            }
        }
        for (id, ring) in old.into_iter().zip(new) {
            for &w in &ring {
                self.star[w as usize].push(id);
                self.sharp[w as usize] = true;
            }
            self.seam.facets[id as usize] = Facet { ring, from };
        }
    }

    /// Cuts four-sided faces in two where an edge between opposite corners is already there. An
    /// export that splits faces into triangles could pick that diagonal and have the edge twice.
    fn split_bridged(&mut self) {
        for f in 0..self.seam.facets.len() {
            let from = self.seam.facets[f].from;
            let [a, b, c, d] = self.seam.facets[f].ring[..] else { continue };
            let parts = match (self.connected(a, c), self.connected(b, d)) {
                (true, false) => [[b, c, d], [d, a, b]],
                (false, true) => [[a, b, c], [c, d, a]],
                _ => continue,
            };
            let more = self.seam.facets.len() as u32;
            for &w in &[a, b, c, d] {
                self.star[w as usize].retain(|x| *x != f as u32);
            }
            for (id, ring) in [f as u32, more].into_iter().zip(parts) {
                ring.iter().for_each(|&w| self.star[w as usize].push(id));
                let facet = Facet { ring: SmallVec::from_slice(&ring), from };
                match self.seam.facets.get_mut(id as usize) {
                    Some(old) => *old = facet,
                    None => self.seam.facets.push(facet),
                }
            }
        }
    }

    /// The face on the other side of the edge from `a` to `b` of a face.
    fn across(&self, a: u32, b: u32) -> Option<u32> {
        self.star[a as usize].iter().copied().find(|&g| self.next_to(g, a)[0] == b)
    }

    /// Splits pairs of clipped triangles the other way where that makes the surface less bent.
    fn straighten(&mut self) -> usize {
        let is_clipped = |f: &Facet| f.ring.len() == 3 && f.from.is_some();
        let mut done = 0;
        for f in 0..self.seam.facets.len() as u32 {
            if !is_clipped(&self.seam.facets[f as usize]) {
                continue;
            }
            for i in 0..3 {
                let ring = &self.seam.facets[f as usize].ring;
                let (a, b, c) = (ring[i], ring[(i + 1) % 3], ring[(i + 2) % 3]);
                let Some(g) = self.across(a, b).filter(|&g| is_clipped(&self.seam.facets[g as usize])) else { continue };
                let d = self.next_to(g, a)[1];
                let unit = |ring: &[u32]| normal(&self.seam.verts, ring).normalized();
                let (nf, ng) = (unit(&[a, b, c]), unit(&[b, a, d]));
                if nf.dot(ng) > BENT || self.connected(c, d) {
                    continue;
                }
                let (n0, n1) = (unit(&[c, a, d]), unit(&[d, b, c]));
                // How bent the worst of the five edges is, before and after.
                let beside = |a: u32, b: u32| self.across(a, b).map(|g| unit(&self.seam.facets[g as usize].ring));
                let edges = [(beside(c, a), nf, n0), (beside(a, d), ng, n0), (beside(d, b), ng, n1), (beside(b, c), nf, n1)];
                let mut bend = [nf.dot(ng), n0.dot(n1)];
                for (n, old, new) in edges {
                    let Some(n) = n else { continue };
                    bend = [bend[0].min(n.dot(old)), bend[1].min(n.dot(new))];
                }
                if bend[1] > bend[0] + 0.02 {
                    let from = self.seam.facets[f as usize].from;
                    self.replace([f, g], [SmallVec::from_slice(&[c, a, d]), SmallVec::from_slice(&[d, b, c])], from);
                    done += 1;
                    break;
                }
            }
        }
        done
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use smallvec::smallvec;

    /// A flat strip of squares with one extra point `x` close to a shared corner.
    fn seam(x: Vec3, ranks: [Rank; 2]) -> Seam {
        // A closed fan around vertex 0 of six points, with x between 0 and its neighbor 1.
        let ring: Vec<Vec3> = (0..6).map(|i| f64::from(i) * std::f64::consts::FRAC_PI_3).map(|t| Vec3::new(t.cos(), t.sin(), 0.0)).collect();
        let mut verts = vec![Vec3::ZERO];
        verts.extend(ring);
        verts.push(x);
        let mut facets: Vec<Facet> = (1..5).map(|i| Facet { ring: smallvec![0, i + 1, i + 2], from: None }).collect();
        facets.push(Facet { ring: smallvec![0, 7, 2], from: None });
        facets.push(Facet { ring: smallvec![7, 1, 2], from: None });
        facets.push(Facet { ring: smallvec![0, 6, 7], from: None });
        facets.push(Facet { ring: smallvec![7, 6, 1], from: None });
        let mut rank = vec![Rank::Input; 8];
        rank[0] = ranks[0];
        rank[7] = ranks[1];
        Seam { verts, rank, facets, outside: FastSet::default(), h: 1.0 }
    }

    #[test]
    fn a_short_edge_collapses_onto_the_vertex_that_must_stay() {
        let mut s = seam(Vec3::new(0.05, 0.0, 0.0), [Rank::Input, Rank::Cut]);
        s.tidy();
        assert_eq!(s.facets.len(), 6);
        assert!(s.facets.iter().all(|f| f.ring.contains(&0) && !f.ring.contains(&7)));
        let area: f64 = s.facets.iter().map(|f| normal(&s.verts, &f.ring).z).sum();
        assert!((area - 6.0 * 0.75f64.sqrt()).abs() < 1e-12);
    }

    #[test]
    fn inputs_never_move_and_long_edges_stay() {
        let mut s = seam(Vec3::new(0.05, 0.0, 0.0), [Rank::Input, Rank::Input]);
        s.tidy();
        assert_eq!(s.facets.len(), 8);
        let mut s = seam(Vec3::new(0.5, 0.0, 0.0), [Rank::Blend, Rank::Blend]);
        s.tidy();
        assert_eq!(s.facets.len(), 8);
    }

    #[test]
    fn a_thin_triangle_without_a_short_edge_is_flipped() {
        // c lies almost on the edge a-b that the triangle shares with the one below.
        let verts = vec![Vec3::new(-1.0, 0.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.01, 0.0), Vec3::new(0.0, -1.0, 0.0)];
        let facets = vec![Facet { ring: smallvec![0, 1, 2], from: None }, Facet { ring: smallvec![1, 0, 3], from: Some((1, 7)) }];
        let mut s = Seam { verts, rank: vec![Rank::Input; 4], facets, outside: FastSet::default(), h: 1.0 };
        s.tidy();
        assert_eq!(s.facets.len(), 2);
        assert!(s.facets.iter().all(|f| f.ring.contains(&2) && f.ring.contains(&3) && f.from == Some((1, 7))));
        assert!(s.facets.iter().all(|f| normal(&s.verts, &f.ring).z > 0.9));
    }

    #[test]
    fn a_point_beyond_its_neighbors_moves_back_between_them() {
        let flat = |s: &Seam| s.facets.iter().map(|f| normal(&s.verts, &f.ring).normalized().z).fold(1.0, f64::min);
        for rank in [Rank::Blend, Rank::Input] {
            // The middle of a hexagon sits outside of it.
            let ring: Vec<Vec3> = (0..6).map(|i| f64::from(i) * std::f64::consts::FRAC_PI_3).map(|t| Vec3::new(t.cos(), t.sin(), 0.0)).collect();
            let mut verts = vec![Vec3::new(1.4, 0.7, 0.01)];
            verts.extend(ring);
            let facets = (0..6).map(|i| Facet { ring: smallvec![0, i + 1, (i + 1) % 6 + 1], from: None }).collect();
            let mut s = Seam { verts, rank: vec![Rank::Input; 7], facets, outside: FastSet::default(), h: 2.0 };
            s.rank[0] = rank;
            assert!(flat(&s) < 0.0);
            s.tidy();
            assert_eq!(flat(&s) > 0.99, rank == Rank::Blend, "an input stays as it is");
        }
    }

    #[test]
    fn a_point_with_two_faces_leaves_one_of_them() {
        // Vertex 0 lies on a quad and an upside-down triangle, close to vertex 1.
        let verts = vec![Vec3::new(0.05, -0.05, 0.0), Vec3::ZERO, Vec3::new(0.0, 1.0, 0.0), Vec3::new(-1.0, 1.0, 0.0), Vec3::new(-1.0, 0.0, 0.0)];
        let facets = vec![
            Facet { ring: smallvec![0, 2, 3, 4], from: None },
            Facet { ring: smallvec![0, 4, 1], from: None },
            Facet { ring: smallvec![0, 1, 2], from: None },
        ];
        let mut s = Seam { verts, rank: vec![Rank::Blend, Rank::Cut, Rank::Input, Rank::Input, Rank::Input], facets, outside: FastSet::default(), h: 1.0 };
        s.tidy();
        assert_eq!(s.facets.len(), 1);
        assert!(!s.facets[0].ring.contains(&0) && s.facets[0].ring.contains(&1));
    }

    #[test]
    fn a_quad_with_an_edge_between_its_opposite_corners_is_split_the_other_way() {
        // A pyramid whose first corner sits in the edge from 1 to 3 of a quad.
        let verts = vec![Vec3::new(0.0, 0.1, 0.0), Vec3::new(-1.0, 0.0, 0.0), Vec3::new(0.0, -1.0, 0.0), Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 0.0, -1.0)];
        let ring = |r: &[u32]| Facet { ring: SmallVec::from_slice(r), from: None };
        let facets = vec![ring(&[0, 1, 2, 3]), ring(&[1, 0, 3]), ring(&[1, 3, 4]), ring(&[2, 1, 4]), ring(&[3, 2, 4])];
        let mut s = Seam { verts, rank: vec![Rank::Input; 5], facets, outside: FastSet::default(), h: 0.1 };
        s.tidy();
        assert_eq!(s.facets.len(), 6);
        assert!(s.facets.iter().all(|f| f.ring.len() == 3));
        assert_eq!(s.facets.iter().filter(|f| f.ring.contains(&0) && f.ring.contains(&2)).count(), 2);
        assert_eq!(s.facets.iter().filter(|f| f.ring.contains(&1) && f.ring.contains(&3)).count(), 2);
    }
}
