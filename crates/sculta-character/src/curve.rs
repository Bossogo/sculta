//! Smooth curves through points, and random numbers that only depend on a seed.

use sculta_core::math::Vec3;

/// A number in `0.0..1.0` that is always the same for the same seed and place.
pub(crate) fn random(seed: u64, of: usize, what: u64) -> f64 {
    // SplitMix64.
    let mut z = seed.wrapping_mul(0x9e37_79b9_7f4a_7c15) ^ (of as u64).wrapping_mul(0xd1b5_4a32_d192_ed03) ^ what.wrapping_mul(0x8cb9_2ba7_2f3d_8dd7);
    z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
    ((z ^ (z >> 31)) >> 11) as f64 / (1_u64 << 53) as f64
}

pub(crate) fn smoothstep(lo: f64, hi: f64, x: f64) -> f64 {
    let t = ((x - lo) / (hi - lo)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// The point at `t` between `p[1]` and `p[2]` of a curve through all four.
pub(crate) fn between(p: [Vec3; 4], t: f64) -> Vec3 {
    let (t2, t3) = (t * t, t * t * t);
    p[0] * (-0.5 * t3 + t2 - 0.5 * t) + p[1] * (1.5 * t3 - 2.5 * t2 + 1.0) + p[2] * (-1.5 * t3 + 2.0 * t2 + 0.5 * t) + p[3] * (0.5 * t3 - 0.5 * t2)
}

/// `n` points at equal distances along a smooth curve through the given ones. A closed curve does
/// not repeat its first point. `None` when the points have no length.
pub(crate) fn even(points: &[Vec3], n: usize, closed: bool) -> Option<Vec<Vec3>> {
    const FINE: usize = 64;
    let mut p: Vec<Vec3> = Vec::with_capacity(points.len());
    for &q in points {
        if p.last().is_none_or(|&l| (l - q).len() > 1e-12) {
            p.push(q);
        }
    }
    if closed && p.len() > 1 && (p[0] - p[p.len() - 1]).len() < 1e-9 {
        p.pop();
    }
    if p.len() < if closed { 3 } else { 2 } {
        return None;
    }
    let count = p.len();
    let at = |i: isize| -> Vec3 {
        if closed {
            p[i.rem_euclid(count as isize) as usize]
        } else if i < 0 {
            p[0] * 2.0 - p[1]
        } else if i as usize >= count {
            p[count - 1] * 2.0 - p[count - 2]
        } else {
            p[i as usize]
        }
    };
    let pieces = if closed { count } else { count - 1 };
    let mut fine: Vec<(Vec3, f64)> = vec![(p[0], 0.0)];
    for i in 0..pieces as isize {
        for k in 1..=FINE {
            let q = between([at(i - 1), at(i), at(i + 1), at(i + 2)], k as f64 / FINE as f64);
            let (last, way) = fine[fine.len() - 1];
            fine.push((q, way + (q - last).len()));
        }
    }
    let whole = fine[fine.len() - 1].1;
    let steps = if closed { n } else { n - 1 } as f64;
    let mut i = 0;
    let out = (0..n).map(|k| {
        let want = whole * k as f64 / steps;
        while i + 2 < fine.len() && fine[i + 1].1 < want {
            i += 1;
        }
        let ((a, s), (b, e)) = (fine[i], fine[i + 1]);
        a.lerp(b, if e > s { ((want - s) / (e - s)).clamp(0.0, 1.0) } else { 0.0 })
    });
    Some(out.collect())
}
