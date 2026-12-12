//! The physics calls: the few things the controller has to ask the physics
//! engine itself.
//!
//! Almost all of the controller is plain math. Only these need the engine:
//! read the body, cast a ray down, read how fast a body moves at a point, push
//! a body at a point, and gravity. Implement [`Physics`] for your engine
//! (Rapier, Bevy, Godot, your own) and hand it to
//! [`Vehicle::simulate`](crate::Vehicle::simulate). [`crate::sim`] holds a
//! small built-in implementation for tests and headless runs.
//!
//! What needs care in a port:
//! - **Units**: metres, kilograms, newtons, radians per second.
//! - **World points**: [`Physics::add_force_at_position`] and
//!   [`Physics::point_velocity`] take points in world space, not offsets from
//!   the body.
//! - **Forces act for one step**: an engine that keeps forces until they are
//!   reset (Rapier) must reset them every step.
//! - **Simulation pose**: return the body's pose of the physics step, not an
//!   interpolated render transform.

use crate::math::{Real, Vec3, Quat};

/// An opaque handle for a rigid body in the physics engine.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct BodyHandle(pub u64);

/// What the ground under a wheel is like.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Surface {
    /// Surface grip factor: 1 on dry asphalt, less on anything else. Keep it above zero.
    pub grip: Real,
    /// Rolling resistance the ground adds to the tire's: 0 on a hard road.
    pub rolling_resistance: Real,
}

impl Default for Surface {
    fn default() -> Self {
        Surface::DRY_ASPHALT
    }
}

impl Surface {
    /// The lowest grip factor a surface may have; the slip search divides by it.
    pub const MIN_GRIP: Real = 0.01;

    pub const DRY_ASPHALT: Surface = Surface { grip: 1.0, rolling_resistance: 0.0 };
    pub const WET_CONCRETE: Surface = Surface { grip: 0.95, rolling_resistance: 0.0 };
    pub const WET_ASPHALT: Surface = Surface { grip: 0.7, rolling_resistance: 0.0 };
    pub const DRY_EARTH: Surface = Surface { grip: 0.8, rolling_resistance: 0.0 };
    pub const GRAVEL: Surface = Surface { grip: 0.7, rolling_resistance: 0.015 };
    pub const WET_EARTH: Surface = Surface { grip: 0.65, rolling_resistance: 0.0 };
    pub const SNOW: Surface = Surface { grip: 0.24, rolling_resistance: 0.015 };
    pub const ICE: Surface = Surface { grip: 0.12, rolling_resistance: 0.0 };

    pub const fn new(grip: Real, rolling_resistance: Real) -> Self {
        Surface { grip, rolling_resistance }
    }

    /// The factor a measured peak friction coefficient gives against dry asphalt (0.85).
    pub fn from_peak_friction(peak_mu: Real) -> Self {
        Surface { grip: (peak_mu / 0.85).max(Self::MIN_GRIP), rolling_resistance: 0.0 }
    }
}

/// What a wheel's ray found.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RayHit {
    /// Distance from the ray's origin to the hit, m.
    pub distance: Real,
    /// The hit in world space.
    pub point: Vec3,
    /// The ground normal at the hit, length 1.
    pub normal: Vec3,
    /// The body that was hit, if the ground is a body (a platform, a ferry, another car).
    pub body: Option<BodyHandle>,
    /// Grip and rolling resistance of the ground at the hit.
    pub surface: Surface,
}

/// The physics engine as the controller sees it.
pub trait Physics {
    /// World position of the body's origin (the vehicle's local frame), simulation pose.
    fn position(&self, body: BodyHandle) -> Vec3;
    /// World rotation of the body, simulation pose.
    fn rotation(&self, body: BodyHandle) -> Quat;
    /// Linear velocity of the body's centre of mass, m/s, world space.
    fn velocity(&self, body: BodyHandle) -> Vec3;
    /// Angular velocity of the body, rad/s, world space.
    fn angular_velocity(&self, body: BodyHandle) -> Vec3;
    /// The body's centre of mass in its local frame.
    fn center_of_mass(&self, body: BodyHandle) -> Vec3;
    /// Velocity of the body at a world point, m/s.
    fn point_velocity(&self, body: BodyHandle, world_point: Vec3) -> Vec3;
    /// Adds a force (N, world space) at a world point for this step.
    fn add_force_at_position(&mut self, body: BodyHandle, force: Vec3, world_point: Vec3);
    /// The nearest ground hit along the ray, skipping `ignore` (the vehicle's
    /// own body), triggers and anything that is not ground. `direction` has length 1.
    fn raycast(&self, origin: Vec3, direction: Vec3, max_distance: Real, ignore: BodyHandle) -> Option<RayHit>;
    /// True for a body that forces do not move (static or kinematic).
    fn is_kinematic(&self, body: BodyHandle) -> bool;
    /// Gravity, m/s². The vehicle adds no gravity of its own; it only reads this.
    fn gravity(&self) -> Vec3;
}

/// The nearest hit that is not the vehicle's own body, for an engine whose
/// raycast returns every hit along the ray.
pub fn find_ground(hits: &[RayHit], vehicle_body: BodyHandle) -> Option<RayHit> {
    let mut ground: Option<RayHit> = None;
    for hit in hits {
        // Distance first: looking up the body of a hit costs more in most physics engines.
        if ground.is_some_and(|g| hit.distance >= g.distance) {
            continue;
        }
        if hit.body == Some(vehicle_body) {
            continue; // the car's own colliders
        }
        ground = Some(*hit);
    }
    ground
}
