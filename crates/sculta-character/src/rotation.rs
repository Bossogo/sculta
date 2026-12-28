//! Rotations about the origin, as unit quaternions.

use sculta_core::math::Vec3;

/// A rotation, as a unit quaternion.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rotation {
    pub w: f64,
    pub v: Vec3,
}

impl Rotation {
    pub const IDENTITY: Self = Self { w: 1.0, v: Vec3::ZERO };

    /// The quaternion `w + v`, scaled to unit length. `None` when it has no direction.
    pub fn from_parts(w: f64, v: Vec3) -> Option<Self> {
        let len = (w * w + v.len_sq()).sqrt();
        (len.is_finite() && len > 1e-12).then(|| Self { w: w / len, v: v * (1.0 / len) })
    }

    /// A turn of `angle` radians about `axis`, counterclockwise when the axis points at the viewer.
    pub fn about(axis: Vec3, angle: f64) -> Self {
        let (s, w) = (angle * 0.5).sin_cos();
        Self { w, v: axis.normalized() * s }
    }

    /// Turns about X, then Y, then Z, in degrees: the convention of the `rot` operation.
    pub fn from_euler_deg(r: Vec3) -> Self {
        let turn = |axis, deg: f64| Self::about(axis, deg.to_radians());
        turn(Vec3::new(1.0, 0.0, 0.0), r.x).then(turn(Vec3::new(0.0, 1.0, 0.0), r.y)).then(turn(Vec3::new(0.0, 0.0, 1.0), r.z))
    }

    /// The shortest turn that takes the direction `from` to the direction `to`.
    pub fn between(from: Vec3, to: Vec3) -> Self {
        let (a, b) = (from.normalized(), to.normalized());
        // Opposite directions leave the axis open: any one across will do.
        let across = || {
            let side = if a.x.abs() < 0.9 { Vec3::new(1.0, 0.0, 0.0) } else { Vec3::new(0.0, 1.0, 0.0) };
            Self::about(a.cross(side), std::f64::consts::PI)
        };
        if a.dot(b) < -1.0 + 1e-12 {
            return across();
        }
        Self::from_parts(1.0 + a.dot(b), a.cross(b)).unwrap_or_else(across)
    }

    pub fn apply(self, p: Vec3) -> Vec3 {
        let t = self.v.cross(p) * 2.0;
        p + t * self.w + self.v.cross(t)
    }

    /// This rotation followed by `next`.
    #[must_use]
    pub fn then(self, next: Self) -> Self {
        Self { w: next.w * self.w - next.v.dot(self.v), v: self.v * next.w + next.v * self.w + next.v.cross(self.v) }
    }

    #[must_use]
    pub fn inverse(self) -> Self {
        Self { w: self.w, v: -self.v }
    }

    /// The axis and the angle in radians, from 0 to pi.
    pub fn axis_angle(self) -> (Vec3, f64) {
        let (w, v) = if self.w < 0.0 { (-self.w, -self.v) } else { (self.w, self.v) };
        let s = v.len();
        if s < 1e-12 {
            return (Vec3::new(0.0, 0.0, 1.0), 0.0);
        }
        (v * (1.0 / s), 2.0 * s.atan2(w))
    }

    /// Splits the rotation into a twist about `axis` followed by a swing that has no twist.
    pub fn swing_twist(self, axis: Vec3) -> (Self, Self) {
        let u = axis.normalized();
        let twist = Self::from_parts(self.w, u * self.v.dot(u)).unwrap_or(Self::IDENTITY);
        (twist.inverse().then(self), twist)
    }

    /// The angles in degrees that [`Self::from_euler_deg`] turns back into this rotation.
    pub fn euler_deg(self) -> Vec3 {
        let [x, y, z] = [Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(0.0, 0.0, 1.0)].map(|e| self.apply(e));
        let ry = (-x.z).clamp(-1.0, 1.0).asin();
        let (rx, rz) = if x.z.abs() < 1.0 - 1e-12 { (y.z.atan2(z.z), x.y.atan2(x.x)) } else { (0.0, (-y.x).atan2(y.y)) };
        Vec3::new(rx.to_degrees(), ry.to_degrees(), rz.to_degrees())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Vec3, b: Vec3) -> bool {
        (a - b).len() < 1e-9
    }

    #[test]
    fn euler_angles_follow_the_rot_operation_and_come_back() {
        let p = Vec3::new(0.3, -1.2, 2.0);
        for r in [(20.0, 0.0, 0.0), (0.0, 35.0, 0.0), (15.0, -70.0, 130.0), (200.0, 10.0, -95.0), (30.0, 90.0, 0.0), (25.0, -90.0, 40.0)] {
            let q = Rotation::from_euler_deg(Vec3::new(r.0, r.1, r.2));
            assert!(close(q.apply(p), p.rotate_euler_xyz_deg(r.0, r.1, r.2)), "{r:?}");
            assert!(close(Rotation::from_euler_deg(q.euler_deg()).apply(p), q.apply(p)), "{r:?} -> {:?}", q.euler_deg());
        }
    }

    #[test]
    fn the_shortest_turn_reaches_its_target_even_when_it_is_opposite() {
        let from = Vec3::new(1.0, 2.0, -0.5);
        for to in [Vec3::new(0.0, 0.0, 3.0), from, -from, Vec3::new(-1.0, -2.0, 0.5001)] {
            let q = Rotation::between(from, to);
            assert!(close(q.apply(from.normalized()), to.normalized()), "{to:?}");
        }
    }

    #[test]
    fn swing_and_twist_add_up_and_the_swing_leaves_no_twist() {
        let axis = Vec3::new(0.2, 1.0, -0.4);
        let q = Rotation::from_euler_deg(Vec3::new(40.0, -65.0, 110.0));
        let (swing, twist) = q.swing_twist(axis);
        let p = Vec3::new(1.0, -2.0, 0.7);
        assert!(close(twist.then(swing).apply(p), q.apply(p)));
        assert!(close(twist.apply(axis), axis));
        assert!(swing.axis_angle().0.dot(axis).abs() < 1e-9);
    }
}
