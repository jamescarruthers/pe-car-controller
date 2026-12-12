//! Help at the border to a physics engine: units, axes and handedness.
//!
//! The controller's frame is x right, y up, z forward, in metres, left-handed
//! as Unity's. The math does not care about handedness; only these few
//! conversions do.

use crate::math::*;

/// Unreal lengths are centimetres.
pub const UNREAL_UNITS_PER_METRE: Real = 100.0;

/// A position or velocity from Unreal (+X forward, +Y right, +Z up, cm) into the controller's frame (m).
pub fn from_unreal(v: Vec3) -> Vec3 {
    vec3(v.y, v.z, v.x) * (1.0 / UNREAL_UNITS_PER_METRE)
}

/// A position or velocity from the controller's frame into Unreal's.
pub fn to_unreal(v: Vec3) -> Vec3 {
    vec3(v.z, v.x, v.y) * UNREAL_UNITS_PER_METRE
}

/// A force (N) from the controller into Unreal's kg·cm/s². Same axes and factor as a length.
pub fn force_to_unreal(force: Vec3) -> Vec3 {
    to_unreal(force)
}

/// A direction (a normal, an axis) from Unreal: axes only, no scale.
pub fn direction_from_unreal(v: Vec3) -> Vec3 {
    vec3(v.y, v.z, v.x)
}

/// In a right-handed engine with +z as the vehicle's forward, +x is the car's
/// left: negate the steer input so that +1 still turns right.
pub fn right_handed_steer(steer: Real) -> Real {
    -steer
}

/// In a right-handed engine the wheel the code calls left (side −1) is on the
/// car's right. The side of the car a wheel is drawn on: −1 left, +1 right.
pub fn right_handed_visual_side(side: Real) -> Real {
    -side
}

/// Godot's `apply_force` takes the offset from the body's origin, not a world point.
pub fn offset_from_origin(world_point: Vec3, body_position: Vec3) -> Vec3 {
    world_point - body_position
}

/// Velocity of a body at a world point: v + ω × (p − c), with c the world centre of mass.
pub fn point_velocity(velocity: Vec3, angular_velocity: Vec3, world_center_of_mass: Vec3, point: Vec3) -> Vec3 {
    velocity + angular_velocity.cross(point - world_center_of_mass)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unreal_round_trip() {
        let forward_one_metre = vec3(100.0, 0.0, 0.0);
        assert_eq!(from_unreal(forward_one_metre), Vec3::FORWARD);
        assert_eq!(to_unreal(from_unreal(vec3(100.0, 200.0, 300.0))), vec3(100.0, 200.0, 300.0));
    }
}
