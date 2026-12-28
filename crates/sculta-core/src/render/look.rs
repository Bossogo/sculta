//! The opt-in look of a preview: soft light, glow and a background color.
//!
//! Soft light comes from many directions at once: from a wide lamp and from a dome above the
//! viewer. A depth map from each direction tells which pixels its light reaches, so shadows have
//! soft borders, and folds and gaps get darker by themselves.

use super::{
    dot3, linear_to_srgb_u8, norm3, srgb_to_linear, v3_f32, DrawList, Framebuffer, OrthoCam, PbrMat, PreviewPart, StudioRig, TriGeom,
    TriShade,
};
use crate::math::Vec3;
use crate::mesh::PolyMesh;

/// What `studio(...)` sets. The default is the plain studio view.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Look {
    /// Soft light and shadows in place of the studio lights.
    pub soft: bool,
    /// How far materials with `emissive` glow into their surroundings.
    pub bloom: f32,
    /// Display sRGB, `0.0..=1.0`.
    pub background: Option<[f32; 3]>,
    /// Edge lines and silhouettes. By default soft light goes without them.
    pub lines: Option<bool>,
}

impl Look {
    pub(super) fn has_lines(&self) -> bool {
        self.lines.unwrap_or(!self.soft)
    }

    pub(super) fn label_color(&self) -> [u8; 3] {
        // Readable on a dark background too.
        if self.background.is_some_and(|c| dot3(c, [0.3, 0.6, 0.1]) < 0.45) {
            [170, 180, 196]
        } else {
            [70, 82, 102]
        }
    }
}

const LAMP: usize = 24;
const DOME: usize = 40;
/// Width of a depth map.
const MAP: usize = 512;

type Clip = (i32, i32, i32, i32);

/// Calls `f` with every pixel of a triangle and its depth there.
fn raster(p: [[f32; 3]; 3], clip: Clip, mut f: impl FnMut(usize, usize, f32)) {
    let q = p.map(|v| v.map(f64::from));
    let area = (q[1][0] - q[0][0]) * (q[2][1] - q[0][1]) - (q[2][0] - q[0][0]) * (q[1][1] - q[0][1]);
    if area.abs() < 1e-9 || !area.is_finite() {
        return;
    }
    // Each corner's share grows evenly over the plane: share = a * x + b * y + c.
    let share = [0, 1, 2].map(|i| {
        let (u, v) = (q[(i + 1) % 3], q[(i + 2) % 3]);
        let (a, b) = ((u[1] - v[1]) / area, (v[0] - u[0]) / area);
        (a, b, -a * u[0] - b * u[1])
    });
    let span = |k: usize| (p[0][k].min(p[1][k]).min(p[2][k]), p[0][k].max(p[1][k]).max(p[2][k]));
    let ((x0, x1), (y0, y1)) = (span(0), span(1));
    let dz: f64 = (0..3).map(|i| share[i].0 * q[i][2]).sum();
    for y in (y0.floor() as i32).max(clip.1)..(y1.ceil() as i32).min(clip.3) {
        let py = f64::from(y) + 0.5;
        let (mut lo, mut hi) = (f64::from(x0.floor().max(clip.0 as f32)), f64::from(x1.ceil().min(clip.2 as f32)) - 1.0);
        for (a, b, c) in share {
            // A little more than the triangle, so that no pixel between two of them is missed.
            let rest = b * py + c + 1e-7;
            if a > 0.0 {
                lo = lo.max((-rest / a - 0.5).ceil());
            } else if a < 0.0 {
                hi = hi.min((-rest / a - 0.5).floor());
            } else if rest < 0.0 {
                hi = -1.0;
            }
        }
        if lo > hi {
            continue;
        }
        let mut z: f64 = (0..3).map(|i| (share[i].0 * (lo + 0.5) + share[i].1 * py + share[i].2) * q[i][2]).sum();
        for x in lo as usize..=hi as usize {
            f(x, y as usize, z as f32);
            z += dz;
        }
    }
}

/// One of the many lights: where it comes from, and the depth of what it reaches.
struct Lamp {
    from: [f32; 3],
    side: [f32; 3],
    up: [f32; 3],
    map: Vec<u16>,
}

/// A triangle that light falls on or that throws a shadow.
#[derive(Clone, Copy)]
struct Lit<'a> {
    mesh: &'a PolyMesh,
    base: usize,
    geom: &'a TriGeom,
    shade: &'a TriShade,
}

/// How a view maps to pixels.
pub(super) struct Lens<'a> {
    pub cam: &'a OrthoCam,
    pub vp: Clip,
}

/// Splits a job for four threads, where there are threads.
fn four<T: Send>(parts: [T; 4], run: impl Fn(T) + Sync) {
    let [a, b, c, d] = parts;
    #[cfg(not(target_arch = "wasm32"))]
    crate::boolean::csg_worker::join4(|| run(a), || run(b), || run(c), || run(d));
    #[cfg(target_arch = "wasm32")]
    [a, b, c, d].into_iter().for_each(run);
}

fn in_four<T>(all: &mut [T], each: usize) -> [(usize, &mut [T]); 4] {
    let n = all.len();
    let mut parts = all.chunks_mut(each.max(1)).enumerate();
    debug_assert!(each * 4 >= n);
    [0; 4].map(|_| parts.next().map_or((0, &mut [][..]), |(i, p)| (i * each, p)))
}

/// Shades all opaque triangles into the frame, in place of the studio lights.
pub(super) fn soft_light(fb: &mut Framebuffer, parts: &[PreviewPart<'_>], batches: &[(usize, &DrawList)], seen: &[[f32; 3]], lens: &Lens<'_>, ss: usize) {
    let cam = lens.cam;
    let mut tris: Vec<Lit<'_>> = Vec::new();
    let mut bounds = crate::math::Aabb::empty();
    for (part, &(base, draws)) in parts.iter().zip(batches) {
        part.mesh.verts.iter().for_each(|&v| bounds.include(v));
        let lit = draws.geoms.iter().zip(&draws.shades).filter(|(g, _)| !g.is_translucent());
        tris.extend(lit.map(|(geom, shade)| Lit { mesh: part.mesh, base, geom, shade }));
    }

    // What the viewer sees: the nearest triangle at every pixel.
    let w = fb.w;
    let mut ids = vec![u32::MAX; fb.zbuf.len()];
    for (t, id) in tris.iter().zip(0u32..) {
        if t.geom.face_n.dot(cam.fwd) > 0.05 && !t.geom.double_sided() {
            continue;
        }
        let p = t.geom.verts.map(|v| seen[t.base + v as usize]);
        raster(p, lens.vp, |x, y, z| {
            let i = y * w + x;
            if z < fb.zbuf[i] {
                fb.zbuf[i] = z;
                ids[i] = id;
            }
        });
    }

    // The lights: a wide lamp above the viewer's right shoulder, and a dome over both.
    let center = bounds.center();
    let radius = (0.5 * bounds.size().len()).max(1e-9);
    let key = (cam.right * 0.55 + cam.up * 0.62 - cam.fwd * 0.70).normalized();
    let top = (Vec3::Z * 0.8 - cam.fwd * 0.6).normalized();
    let mut lamps: Vec<Lamp> = (0..LAMP + DOME)
        .map(|i| {
            // Evenly spread over a disk, and over a half sphere.
            let (axis, n, i) = if i < LAMP { (key, LAMP, i) } else { (top, DOME, i - LAMP) };
            let share = (i as f64 + 0.5) / n as f64;
            let r = if n == LAMP { 0.3 * share.sqrt() } else { (1.0 - share * share).sqrt() };
            let (s, c) = (i as f64 * 2.399_963_229_728_653).sin_cos();
            let side = if axis.z.abs() < 0.9 { Vec3::Z.cross(axis) } else { Vec3::X.cross(axis) }.normalized();
            let from = (axis * (1.0 - r * r).sqrt() + (side * c + axis.cross(side) * s) * r).normalized();
            let side = if from.z.abs() < 0.9 { Vec3::Z.cross(from) } else { Vec3::X.cross(from) }.normalized();
            Lamp { from: v3_f32(from), side: v3_f32(side), up: v3_f32(from.cross(side)), map: Vec::new() }
        })
        .collect();
    let to_map = (0.49 * MAP as f64 / radius) as f32;
    let local = |v: Vec3| v3_f32(v - center);
    let half = 0.5 * MAP as f32;
    let place = |l: &Lamp, p: [f32; 3]| [half + dot3(p, l.side) * to_map, half + dot3(p, l.up) * to_map, half - dot3(p, l.from) * to_map];
    let to_depth = 65_000.0 / MAP as f32;
    four(in_four(&mut lamps, (LAMP + DOME) / 4), |(_, lamps)| {
        for l in lamps {
            let mut map = vec![u16::MAX; MAP * MAP];
            for t in &tris {
                if dot3(v3_f32(t.geom.face_n), l.from) > 0.0 || t.geom.double_sided() {
                    let p = t.geom.verts.map(|v| place(l, local(t.mesh.verts[v as usize])));
                    raster(p, (0, 0, MAP as i32, MAP as i32), |x, y, z| {
                        let to = &mut map[y * MAP + x];
                        *to = (*to).min((z * to_depth) as u16);
                    });
                }
            }
            l.map = map;
        }
    });

    let rig = StudioRig::from_cam(*cam);
    let v = v3_f32(-cam.fwd);
    let lamp_from = v3_f32(key);
    let texel = 1.0 / to_map;
    let rows = fb.h.div_ceil(4);
    let lamps = &lamps;
    four(in_four(&mut fb.rgb, rows * w * 3), |(start, rgb)| {
        for (i, px) in rgb.chunks_exact_mut(3).enumerate() {
            let i = i + start / 3;
            let Some(t) = tris.get(ids[i] as usize) else { continue };
            let (x, y) = (i % w, i / w);
            let (px_x, px_y) = (x as f32 + 0.5, y as f32 + 0.5);
            // The share of each corner in this pixel.
            let [a, b, c] = t.geom.verts.map(|v| seen[t.base + v as usize]);
            let area = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
            let wb = ((px_x - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (px_y - a[1])) / area;
            let wc = ((b[0] - a[0]) * (px_y - a[1]) - (px_x - a[0]) * (b[1] - a[1])) / area;
            let (wb, wc) = (wb.clamp(0.0, 1.0), wc.clamp(0.0, 1.0));
            let mix = |q: [[f32; 3]; 3]| -> [f32; 3] { std::array::from_fn(|k| q[0][k] + (q[1][k] - q[0][k]) * wb + (q[2][k] - q[0][k]) * wc) };
            let s = t.shade;
            let flat = v3_f32(t.geom.face_n);
            let mut n = if t.geom.is_smooth() { norm3(mix(s.corner_n.map(v3_f32))) } else { flat };
            if dot3(flat, v) < -0.05 {
                n = n.map(|x| -x);
            }
            let p = mix(t.geom.verts.map(|v| local(t.mesh.verts[v as usize])));
            // Off the surface, or it would shade itself; and a little to the side, so that the
            // borders of the single shadows blur into each other.
            let noise = (0.067_110_56 * px_x + 0.005_837_15 * px_y).fract() * 52.982_918;
            let (jy, jx) = (noise.fract() * std::f32::consts::TAU).sin_cos();
            let p: [f32; 3] = std::array::from_fn(|k| p[k] + n[k] * 2.0 * texel);

            // With 2x2 samples for a pixel, each takes a quarter of the lights.
            let step = ss * ss;
            let mut sum = [0.0f32; 4];
            for (k, l) in lamps.iter().enumerate().skip((x % ss) + ss * (y % ss)).step_by(step) {
                let toward = dot3(n, l.from);
                let [mx, my, mz] = place(l, p);
                let (mx, my) = ((mx + 1.2 * jx) as usize, (my + 1.2 * jy) as usize);
                let free = toward > 0.0 && l.map.get(my.min(MAP - 1) * MAP + mx.min(MAP - 1)).is_none_or(|&d| (mz - 1.0) * to_depth <= f32::from(d));
                let to = if k < LAMP { 0 } else { 2 };
                sum[to] += toward.max(0.0) * f32::from(u8::from(free));
                sum[to + 1] += toward.max(0.0);
            }
            let share = step as f32;
            let lamp = sum[0] * share / LAMP as f32;
            let dome = sum[2] * share * 2.0 / DOME as f32;
            let open = |i: usize| if sum[i + 1] > 1e-6 { sum[i] / sum[i + 1] } else { 0.0 };

            let m = PbrMat::new(mix(s.base), s.emissive, s.metallic, s.roughness);
            let ndotv = dot3(n, v).max(0.001);
            let h = norm3(std::array::from_fn(|k| lamp_from[k] + v[k]));
            // A wide lamp has a wide highlight.
            let a2 = (m.a2.sqrt() + 0.12).powi(2).min(1.0);
            let ndoth = dot3(n, h).max(0.0);
            let denom = ndoth * ndoth * (a2 - 1.0) + 1.0;
            let shine = 0.35 * lamp * a2 / (denom * denom) / (4.0 * ndotv.max(0.2));
            let rim = 0.30 * dot3(n, rig.rim_dir).max(0.0) * (0.3 + 0.7 * open(2));
            let mirrored = std::array::from_fn(|k| 2.0 * ndotv * n[k] - v[k]);
            let env = rig.env_radiance(mirrored, m.roughness) * (0.25 + 0.75 * open(2)) * 0.6;
            let mut lit = [0.0f32; 3];
            let below = 0.12 + 0.06 * (1.0 - dot3(n, rig.up));
            let edge = (1.0 - ndotv).powi(5);
            for k in 0..3 {
                let light = lamp * [1.12, 1.04, 0.95][k] + (0.50 * dome + rim) * [0.90, 0.97, 1.08][k] + below * [1.0, 0.96, 0.92][k];
                let f = m.f0[k] + (m.f_env_cap[k] - m.f0[k]) * edge;
                lit[k] = m.diffuse_col[k] * (1.0 - m.f0[k]) * light + m.f0[k] * shine + f * env + m.emissive_lin[k];
            }
            let on_screen = tone(lit);
            (0..3).for_each(|k| px[k] = linear_to_srgb_u8(on_screen[k]));
        }
    });
}

/// Keeps colors as they are. What is brighter than the screen keeps its hue and fades to white.
fn tone(c: [f32; 3]) -> [f32; 3] {
    let top = c[0].max(c[1]).max(c[2]);
    if top < 0.7 {
        return c;
    }
    let to = 0.7 + 0.3 * (1.0 - (-(top - 0.7) / 0.3).exp());
    let white = 0.7 * (1.0 - 1.0 / top.max(1.0)).powi(2);
    c.map(|c| (c / top + (1.0 - c / top) * white) * to)
}

/// A box blur, three times, which is close to a round one.
fn blur(grid: &mut Vec<[f32; 3]>, w: usize, h: usize, r: usize) {
    for _ in 0..3 {
        // Along the rows, writing columns: twice gives both directions and the old order.
        for (w, h) in [(w, h), (h, w)] {
            let mut out = vec![[0.0f32; 3]; grid.len()];
            for y in 0..h {
                let row = &grid[y * w..(y + 1) * w];
                let mut sum = [0.0f32; 3];
                for x in 0..w + r {
                    for k in 0..3 {
                        sum[k] += row.get(x).map_or(0.0, |p| p[k]);
                        if x > 2 * r {
                            sum[k] -= row[x - 2 * r - 1][k];
                        }
                        if x >= r {
                            out[(x - r) * h + y][k] = sum[k] / (2 * r + 1) as f32;
                        }
                    }
                }
            }
            *grid = out;
        }
    }
}

/// Lets materials with `emissive` glow over the picture, in proportion to their strength.
pub(super) fn bloom(fb: &mut Framebuffer, parts: &[PreviewPart<'_>], seen: &[[f32; 3]], amount: f32, lens: &Lens<'_>) {
    let (x0, y0, x1, y1) = lens.vp;
    let (w, h) = ((x1 - x0) as usize, (y1 - y0) as usize);
    // The glow has no detail, so a coarse grid will do.
    let cell = w.div_ceil(256).max(1);
    let (gw, gh) = (w.div_ceil(cell), h.div_ceil(cell));
    let mut grid = vec![[0.0f32; 3]; gw * gh];
    let mut any = false;
    let mut base = 0;
    for part in parts {
        let mesh = part.mesh;
        for (fi, f) in mesh.faces.iter().enumerate() {
            let Some(m) = mesh.materials.get(f.mat_id as usize) else { continue };
            let light = m.emissive.map(|c| srgb_to_linear(c) * m.emissive_strength.max(0.0) * m.color[3] / (cell * cell) as f32);
            if light == [0.0; 3] || (mesh.face_normal(fi).dot(lens.cam.fwd) > 0.05 && !m.double_sided) {
                continue;
            }
            any = true;
            for t in mesh.triangulate_face_corners(fi) {
                raster(t.map(|c| seen[base + f.verts[c]]), lens.vp, |x, y, z| {
                    if z <= fb.zbuf[y * fb.w + x] + 2e-3 {
                        let to = &mut grid[(y - y0 as usize) / cell * gw + (x - x0 as usize) / cell];
                        (0..3).for_each(|k| to[k] += light[k]);
                    }
                });
            }
        }
        base += mesh.verts.len();
    }
    if !any {
        return;
    }
    let mut glow = vec![[0.0f32; 3]; gw * gh];
    // A bright halo around the source, and a faint one that reaches far.
    for (radius, share) in [(0.006, 0.45), (0.018, 0.40), (0.05, 0.35)] {
        blur(&mut grid, gw, gh, ((gw as f64 * radius).round() as usize).max(1));
        for (to, from) in glow.iter_mut().zip(&grid) {
            (0..3).for_each(|k| to[k] += from[k] * share * amount);
        }
    }
    for y in 0..h {
        for x in 0..w {
            let (u, v) = ((x as f32 + 0.5) / cell as f32 - 0.5, (y as f32 + 0.5) / cell as f32 - 0.5);
            let (u, v) = (u.clamp(0.0, (gw - 1) as f32), v.clamp(0.0, (gh - 1) as f32));
            let (cx, cy) = (u as usize, v as usize);
            let (tx, ty) = (u - cx as f32, v - cy as f32);
            let at = |dx: usize, dy: usize, k: usize| glow[(cy + dy).min(gh - 1) * gw + (cx + dx).min(gw - 1)][k];
            let g: [f32; 3] = std::array::from_fn(|k| {
                (at(0, 0, k) * (1.0 - tx) + at(1, 0, k) * tx) * (1.0 - ty) + (at(0, 1, k) * (1.0 - tx) + at(1, 1, k) * tx) * ty
            });
            if g.iter().all(|&g| g < 5e-4) {
                continue;
            }
            let i = (y + y0 as usize) * fb.w + x + x0 as usize;
            let alpha = fb.alpha.get(i).map_or(1.0, |&a| f32::from(a) / 255.0);
            let lit: [f32; 3] = std::array::from_fn(|k| 1.0 - (1.0 - srgb_to_linear(f32::from(fb.rgb[i * 3 + k]) / 255.0) * alpha) * (-g[k]).exp());
            // On a transparent background, the glow brings its own opacity.
            let cover = lit.iter().fold(alpha, |a, &b| a.max(b));
            (0..3).for_each(|k| fb.rgb[i * 3 + k] = linear_to_srgb_u8(lit[k] / cover));
            if let Some(a) = fb.alpha.get_mut(i) {
                *a = (cover * 255.0).round() as u8;
            }
        }
    }
}

/// Fills the frame with a color, a little lighter toward the top.
pub(super) fn backdrop(fb: &mut Framebuffer, color: [f32; 3]) {
    let h = fb.h.max(1) as f32;
    for (y, row) in fb.rgb.chunks_exact_mut(fb.w * 3).enumerate() {
        let shade = 1.08 - 0.20 * y as f32 / h;
        let c = color.map(|c| (c * shade * 255.0).clamp(0.0, 255.0).round() as u8);
        row.chunks_exact_mut(3).for_each(|px| px.copy_from_slice(&c));
    }
}
