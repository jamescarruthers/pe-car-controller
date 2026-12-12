//! Math toolbox: three-number vectors, quaternions and the scalar helpers
//! every part of the controller uses.
//!
//! The scalar helpers behave like their Unity namesakes: [`lerp`] and
//! [`inverse_lerp`] clamp to 0…1, and there are two signs – [`sign`] gives 0 at
//! zero, [`sign_pos`] gives +1 at zero. They are not interchangeable.

use core::ops::{Add, AddAssign, Mul, Neg, Sub, SubAssign};

/// The floating-point type of the whole library: `f32`, or `f64` with the
/// `f64` feature.
#[cfg(not(feature = "f64"))]
pub type Real = f32;
/// The floating-point type of the whole library: `f32`, or `f64` with the
/// `f64` feature.
#[cfg(feature = "f64")]
pub type Real = f64;

/// π in the library's float type.
#[cfg(not(feature = "f64"))]
pub const PI: Real = core::f32::consts::PI;
/// π in the library's float type.
#[cfg(feature = "f64")]
pub const PI: Real = core::f64::consts::PI;

/// rad/s → rpm.
pub const RAD_PER_SEC_TO_RPM: Real = 60.0 / (2.0 * PI);
/// rpm → rad/s.
pub const RPM_TO_RAD_PER_SEC: Real = (2.0 * PI) / 60.0;
/// Degrees → radians.
pub const DEG_TO_RAD: Real = PI / 180.0;
/// Radians → degrees.
pub const RAD_TO_DEG: Real = 180.0 / PI;
/// Standard gravity, m/s².
pub const GRAVITY: Real = 9.81;
/// m/s → km/h.
pub const MS_TO_KMH: Real = 3.6;

/// A vector of three numbers. Local frame of the vehicle: x right, y up, z forward.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Vec3 {
    pub x: Real,
    pub y: Real,
    pub z: Real,
}

/// Shorthand for [`Vec3::new`].
#[inline]
pub const fn vec3(x: Real, y: Real, z: Real) -> Vec3 {
    Vec3 { x, y, z }
}

impl Vec3 {
    pub const ZERO: Vec3 = vec3(0.0, 0.0, 0.0);
    pub const UP: Vec3 = vec3(0.0, 1.0, 0.0);
    pub const FORWARD: Vec3 = vec3(0.0, 0.0, 1.0);
    pub const RIGHT: Vec3 = vec3(1.0, 0.0, 0.0);

    #[inline]
    pub const fn new(x: Real, y: Real, z: Real) -> Self {
        Vec3 { x, y, z }
    }
    #[inline]
    pub fn dot(self, b: Vec3) -> Real {
        self.x * b.x + self.y * b.y + self.z * b.z
    }
    #[inline]
    pub fn cross(self, b: Vec3) -> Vec3 {
        vec3(
            self.y * b.z - self.z * b.y,
            self.z * b.x - self.x * b.z,
            self.x * b.y - self.y * b.x,
        )
    }
    #[inline]
    pub fn length(self) -> Real {
        self.dot(self).sqrt()
    }
    /// Length 1, or zero for a vector too short to have a direction.
    #[inline]
    pub fn normalize(self) -> Vec3 {
        let l = self.length();
        if l > 1e-9 {
            self * (1.0 / l)
        } else {
            Vec3::ZERO
        }
    }
    /// The part of `self` that lies in the plane with normal `n` (`n` has length 1).
    #[inline]
    pub fn project_on_plane(self, n: Vec3) -> Vec3 {
        self - n * self.dot(n)
    }
    /// Unclamped blend of two vectors.
    #[inline]
    pub fn lerp(self, b: Vec3, t: Real) -> Vec3 {
        self + (b - self) * t
    }
}

impl Add for Vec3 {
    type Output = Vec3;
    #[inline]
    fn add(self, b: Vec3) -> Vec3 {
        vec3(self.x + b.x, self.y + b.y, self.z + b.z)
    }
}
impl Sub for Vec3 {
    type Output = Vec3;
    #[inline]
    fn sub(self, b: Vec3) -> Vec3 {
        vec3(self.x - b.x, self.y - b.y, self.z - b.z)
    }
}
impl Mul<Real> for Vec3 {
    type Output = Vec3;
    #[inline]
    fn mul(self, s: Real) -> Vec3 {
        vec3(self.x * s, self.y * s, self.z * s)
    }
}
impl Neg for Vec3 {
    type Output = Vec3;
    #[inline]
    fn neg(self) -> Vec3 {
        vec3(-self.x, -self.y, -self.z)
    }
}
impl AddAssign for Vec3 {
    #[inline]
    fn add_assign(&mut self, b: Vec3) {
        *self = *self + b;
    }
}
impl SubAssign for Vec3 {
    #[inline]
    fn sub_assign(&mut self, b: Vec3) {
        *self = *self - b;
    }
}

/// A unit quaternion: a rotation.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Quat {
    pub x: Real,
    pub y: Real,
    pub z: Real,
    pub w: Real,
}

impl Default for Quat {
    fn default() -> Self {
        Quat::IDENTITY
    }
}

impl Quat {
    pub const IDENTITY: Quat = Quat { x: 0.0, y: 0.0, z: 0.0, w: 1.0 };

    #[inline]
    pub const fn new(x: Real, y: Real, z: Real, w: Real) -> Self {
        Quat { x, y, z, w }
    }

    /// Rotates `v` by this unit quaternion.
    #[inline]
    pub fn rotate(self, v: Vec3) -> Vec3 {
        let u = vec3(self.x, self.y, self.z);
        let t = u.cross(v) * 2.0;
        v + t * self.w + u.cross(t)
    }

    /// The opposite rotation (the conjugate; the inverse of a unit quaternion).
    #[inline]
    pub fn inverse(self) -> Quat {
        Quat { x: -self.x, y: -self.y, z: -self.z, w: self.w }
    }

    /// Rotation by `angle_deg` about the vehicle's local up axis, then by this quaternion.
    #[inline]
    pub fn rotate_about_up(self, angle_deg: Real, v: Vec3) -> Vec3 {
        let h = 0.5 * angle_deg * DEG_TO_RAD;
        let yaw = Quat { x: 0.0, y: h.sin(), z: 0.0, w: h.cos() };
        self.rotate(yaw.rotate(v))
    }

    /// `angle_deg` about the unit vector `axis`.
    #[inline]
    pub fn axis_angle(axis: Vec3, angle_deg: Real) -> Quat {
        let h = 0.5 * angle_deg * DEG_TO_RAD;
        let s = h.sin();
        Quat { x: axis.x * s, y: axis.y * s, z: axis.z * s, w: h.cos() }
    }

    /// The shortest turn from the unit vector `from` to the unit vector `to`.
    pub fn from_to_rotation(from: Vec3, to: Vec3) -> Quat {
        let d = from.dot(to);
        if d < -0.999999 {
            // opposite: half a turn about any axis across `from`
            let a = if from.x.abs() < 0.9 { from.cross(Vec3::RIGHT) } else { from.cross(Vec3::UP) }
                .normalize();
            return Quat { x: a.x, y: a.y, z: a.z, w: 0.0 };
        }
        let c = from.cross(to);
        let l = (c.x * c.x + c.y * c.y + c.z * c.z + (1.0 + d) * (1.0 + d)).sqrt();
        Quat { x: c.x / l, y: c.y / l, z: c.z / l, w: (1.0 + d) / l }
    }

    /// The rotation whose local x, y, z axes are the given orthonormal vectors.
    pub fn from_axes(x: Vec3, y: Vec3, z: Vec3) -> Quat {
        let (m00, m01, m02) = (x.x, y.x, z.x);
        let (m10, m11, m12) = (x.y, y.y, z.y);
        let (m20, m21, m22) = (x.z, y.z, z.z);
        let trace = m00 + m11 + m22;
        let q = if trace > 0.0 {
            let s = (trace + 1.0).sqrt() * 2.0;
            Quat { w: 0.25 * s, x: (m21 - m12) / s, y: (m02 - m20) / s, z: (m10 - m01) / s }
        } else if m00 > m11 && m00 > m22 {
            let s = (1.0 + m00 - m11 - m22).sqrt() * 2.0;
            Quat { w: (m21 - m12) / s, x: 0.25 * s, y: (m01 + m10) / s, z: (m02 + m20) / s }
        } else if m11 > m22 {
            let s = (1.0 + m11 - m00 - m22).sqrt() * 2.0;
            Quat { w: (m02 - m20) / s, x: (m01 + m10) / s, y: 0.25 * s, z: (m12 + m21) / s }
        } else {
            let s = (1.0 + m22 - m00 - m11).sqrt() * 2.0;
            Quat { w: (m10 - m01) / s, x: (m02 + m20) / s, y: (m12 + m21) / s, z: 0.25 * s }
        };
        q.normalize()
    }

    /// The rotation that looks along `forward` with `up` as the upward hint
    /// (z = forward, y = up, x = right), like Unity's `Quaternion.LookRotation`.
    pub fn look_rotation(forward: Vec3, up: Vec3) -> Quat {
        let f = forward.normalize();
        if f == Vec3::ZERO {
            return Quat::IDENTITY;
        }
        let mut r = up.cross(f).normalize();
        if r == Vec3::ZERO {
            // forward and up are parallel: any axis across forward will do
            let other = if f.x.abs() < 0.9 { Vec3::RIGHT } else { Vec3::UP };
            r = other.cross(f).normalize();
        }
        Quat::from_axes(r, f.cross(r), f)
    }

    /// Scales the quaternion back to length 1.
    #[inline]
    pub fn normalize(self) -> Quat {
        let l = (self.x * self.x + self.y * self.y + self.z * self.z + self.w * self.w).sqrt();
        if l > 1e-9 {
            Quat { x: self.x / l, y: self.y / l, z: self.z / l, w: self.w / l }
        } else {
            Quat::IDENTITY
        }
    }
}

/// `a * b` turns by `b` first and then by `a`, like in Unity and most game engines.
impl Mul for Quat {
    type Output = Quat;
    #[inline]
    fn mul(self, b: Quat) -> Quat {
        let a = self;
        Quat {
            x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
            w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        }
    }
}

#[inline]
pub fn clamp(v: Real, min: Real, max: Real) -> Real {
    v.max(min).min(max)
}

#[inline]
pub fn clamp01(v: Real) -> Real {
    clamp(v, 0.0, 1.0)
}

/// `a` at `t = 0`, `b` at `t = 1`; `t` is clamped to 0…1.
#[inline]
pub fn lerp(a: Real, b: Real, t: Real) -> Real {
    a + (b - a) * clamp01(t)
}

/// Where `v` lies between `a` and `b`, 0…1, clamped. Works with `a > b` too.
#[inline]
pub fn inverse_lerp(a: Real, b: Real, v: Real) -> Real {
    if a != b {
        clamp01((v - a) / (b - a))
    } else {
        0.0
    }
}

/// Moves `current` towards `target` by at most `max_delta`, never past it.
#[inline]
pub fn move_towards(current: Real, target: Real, max_delta: Real) -> Real {
    if (target - current).abs() <= max_delta {
        return target;
    }
    current + sign(target - current) * max_delta
}

/// Sign that is **0 at zero** (JavaScript `Math.sign`, C# `Math.Sign`).
///
/// Rust's `signum` gives +1 at zero – use this wherever a sign multiplies a
/// force or a torque.
#[inline]
pub fn sign(v: Real) -> Real {
    if v > 0.0 {
        1.0
    } else if v < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// Sign that is **+1 at zero**, like Unity's `Mathf.Sign`.
#[inline]
pub fn sign_pos(v: Real) -> Real {
    if v >= 0.0 {
        1.0
    } else {
        -1.0
    }
}

/// From the value without an assist to the one with it; exactly `with_assist` at strength 1.
#[inline]
pub fn fade(without: Real, with_assist: Real, strength: Real) -> Real {
    if strength >= 1.0 {
        with_assist
    } else {
        lerp(without, with_assist, strength)
    }
}

/// √(a² + b²).
#[inline]
pub fn hypot(a: Real, b: Real) -> Real {
    a.hypot(b)
}

/// The per-second form of "× factor per step": `v · e^(−rate·dt)`.
///
/// `speed *= 0.9` every step is bolted to one step rate; this fades the same
/// at any rate.
#[inline]
pub fn fade_per_second(v: Real, rate: Real, dt: Real) -> Real {
    v * (-rate * dt).exp()
}

/// km/h → m/s.
#[inline]
pub fn kmh_to_ms(kmh: Real) -> Real {
    kmh / MS_TO_KMH
}

/// m/s → km/h.
#[inline]
pub fn ms_to_kmh(ms: Real) -> Real {
    ms * MS_TO_KMH
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signs_differ_at_zero() {
        assert_eq!(sign(0.0), 0.0);
        assert_eq!(sign_pos(0.0), 1.0);
        assert_eq!(sign(-2.0), -1.0);
        assert_eq!(sign_pos(-2.0), -1.0);
    }

    #[test]
    fn lerp_clamps() {
        assert_eq!(lerp(2.0, 4.0, 2.0), 4.0);
        assert_eq!(lerp(2.0, 4.0, -1.0), 2.0);
        assert_eq!(inverse_lerp(4.0, 2.0, 3.0), 0.5);
        assert_eq!(inverse_lerp(4.0, 2.0, 0.0), 1.0);
        assert_eq!(inverse_lerp(1.0, 1.0, 1.0), 0.0);
    }

    #[test]
    fn move_towards_never_overshoots() {
        assert_eq!(move_towards(0.0, 1.0, 0.3), 0.3);
        assert_eq!(move_towards(0.9, 1.0, 0.3), 1.0);
        assert_eq!(move_towards(0.0, -1.0, 0.25), -0.25);
    }

    #[test]
    fn quaternion_rotation() {
        let q = Quat::axis_angle(Vec3::UP, 90.0);
        let v = q.rotate(Vec3::FORWARD);
        assert!((v - Vec3::RIGHT).length() < 1e-5, "positive yaw turns right: {v:?}");
        assert!((q.inverse().rotate(v) - Vec3::FORWARD).length() < 1e-5);
        assert!(((q * q).rotate(Vec3::FORWARD) + Vec3::FORWARD).length() < 1e-5);
        let f = Quat::from_to_rotation(Vec3::UP, Vec3::RIGHT);
        assert!((f.rotate(Vec3::UP) - Vec3::RIGHT).length() < 1e-5);
        let o = Quat::from_to_rotation(Vec3::UP, -Vec3::UP);
        assert!((o.rotate(Vec3::UP) + Vec3::UP).length() < 1e-5);
        let l = Quat::look_rotation(Vec3::RIGHT, Vec3::UP);
        assert!((l.rotate(Vec3::FORWARD) - Vec3::RIGHT).length() < 1e-5);
        assert!((l.rotate(Vec3::UP) - Vec3::UP).length() < 1e-5);
    }
}
