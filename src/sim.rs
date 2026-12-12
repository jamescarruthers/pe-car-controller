//! A small physics world, enough to drive the vehicle without a game engine:
//! rigid bodies, gravity, flat or tilted ground, and boxes that can move.
//!
//! It answers the physics calls and integrates the bodies. It is here for
//! tests, measurements and headless simulation; in a game, implement
//! [`Physics`] for your physics engine instead.
//!
//! Limits: bodies do not collide with each other or with the ground. A car
//! stands on its springs only; rolled on its roof it falls through.

use crate::math::*;
use crate::physics::{BodyHandle, Physics, RayHit, Surface};

/// One rigid body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RigidBody {
    /// World position of the body's origin.
    pub position: Vec3,
    pub rotation: Quat,
    /// m/s of the centre of mass, world space.
    pub velocity: Vec3,
    /// rad/s, world space.
    pub angular_velocity: Vec3,
    /// kg
    pub mass: Real,
    /// kg·m² about the centre of mass, along the body's local axes.
    pub inertia: Vec3,
    /// Local.
    pub center_of_mass: Vec3,
    /// A kinematic body moves with its velocities; forces and gravity do not move it.
    pub is_kinematic: bool,
    force: Vec3,
    torque: Vec3,
}

impl RigidBody {
    /// A body with the inertia of a solid box of this size (x, y, z in m) about its centre of mass.
    pub fn box_shaped(mass: Real, size: Vec3, center_of_mass: Vec3) -> Self {
        let k = mass / 12.0;
        RigidBody {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            mass,
            inertia: vec3(
                k * (size.y * size.y + size.z * size.z),
                k * (size.x * size.x + size.z * size.z),
                k * (size.x * size.x + size.y * size.y),
            ),
            center_of_mass,
            is_kinematic: false,
            force: Vec3::ZERO,
            torque: Vec3::ZERO,
        }
    }

    /// A body that moves on its own and takes no forces: a platform, a ferry, a lift.
    pub fn kinematic() -> Self {
        RigidBody { is_kinematic: true, ..RigidBody::box_shaped(1.0, vec3(1.0, 1.0, 1.0), Vec3::ZERO) }
    }

    pub fn at(mut self, position: Vec3, rotation: Quat) -> Self {
        self.position = position;
        self.rotation = rotation;
        self
    }

    pub fn world_center_of_mass(&self) -> Vec3 {
        self.position + self.rotation.rotate(self.center_of_mass)
    }

    /// Velocity at a world point: v + ω × (p − c).
    pub fn point_velocity(&self, world_point: Vec3) -> Vec3 {
        self.velocity + self.angular_velocity.cross(world_point - self.world_center_of_mass())
    }

    /// The forces added since the last step, N. For tests.
    pub fn pending_force(&self) -> Vec3 {
        self.force
    }
}

/// Ground a wheel's ray can hit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Ground {
    /// An endless plane through `point` with the unit `normal`.
    Plane { point: Vec3, normal: Vec3, surface: Surface },
    /// A box fixed to a body, centred at `center` in the body's space.
    Box { body: BodyHandle, center: Vec3, half_extents: Vec3, surface: Surface },
    /// A patch of another surface lying on a plane: a circle of `radius`
    /// about `center`, checked before the planes under it.
    Patch { center: Vec3, radius: Real, surface: Surface },
}

/// The world: bodies, ground and gravity.
#[derive(Clone, Debug)]
pub struct World {
    pub gravity: Vec3,
    pub bodies: Vec<RigidBody>,
    pub ground: Vec<Ground>,
}

impl Default for World {
    fn default() -> Self {
        World { gravity: vec3(0.0, -GRAVITY, 0.0), bodies: Vec::new(), ground: Vec::new() }
    }
}

impl World {
    /// An empty world with gravity.
    pub fn new() -> Self {
        World::default()
    }

    /// A world with flat ground at height 0.
    pub fn flat(surface: Surface) -> Self {
        let mut world = World::new();
        world.add_plane(Vec3::ZERO, Vec3::UP, surface);
        world
    }

    /// A world whose ground climbs towards +z by `slope_deg`.
    pub fn slope(slope_deg: Real, surface: Surface) -> Self {
        let mut world = World::new();
        let normal = Quat::axis_angle(Vec3::RIGHT, -slope_deg).rotate(Vec3::UP);
        world.add_plane(Vec3::ZERO, normal, surface);
        world
    }

    pub fn add_body(&mut self, body: RigidBody) -> BodyHandle {
        self.bodies.push(body);
        BodyHandle(self.bodies.len() as u64 - 1)
    }

    pub fn add_plane(&mut self, point: Vec3, normal: Vec3, surface: Surface) {
        self.ground.push(Ground::Plane { point, normal: normal.normalize(), surface });
    }

    /// A circle of another surface on the ground: ice, gravel, a wet patch.
    pub fn add_patch(&mut self, center: Vec3, radius: Real, surface: Surface) {
        self.ground.push(Ground::Patch { center, radius, surface });
    }

    /// A kinematic box to drive on. `center` is the box's centre; its top is `half_extents.y` above it.
    pub fn add_platform(&mut self, center: Vec3, half_extents: Vec3, surface: Surface) -> BodyHandle {
        let body = self.add_body(RigidBody::kinematic().at(center, Quat::IDENTITY));
        self.ground.push(Ground::Box { body, center: Vec3::ZERO, half_extents, surface });
        body
    }

    pub fn body(&self, handle: BodyHandle) -> &RigidBody {
        &self.bodies[handle.0 as usize]
    }

    pub fn body_mut(&mut self, handle: BodyHandle) -> &mut RigidBody {
        &mut self.bodies[handle.0 as usize]
    }

    /// Puts a body at a pose with no velocity and no pending forces. Reset the vehicle as well.
    pub fn teleport(&mut self, handle: BodyHandle, position: Vec3, rotation: Quat) {
        let body = self.body_mut(handle);
        body.position = position;
        body.rotation = rotation;
        body.velocity = Vec3::ZERO;
        body.angular_velocity = Vec3::ZERO;
        body.force = Vec3::ZERO;
        body.torque = Vec3::ZERO;
    }

    /// One fixed step: forces and gravity change the velocities, the
    /// velocities move the bodies, and the forces are cleared.
    pub fn step(&mut self, dt: Real) {
        let gravity = self.gravity;
        for body in &mut self.bodies {
            let center = body.world_center_of_mass();
            if !body.is_kinematic {
                body.velocity += (body.force * (1.0 / body.mass) + gravity) * dt;
                // Torque into the body's frame, where the inertia is three numbers. Gyroscopic
                // torque is left out, as PhysX does by default.
                let local_torque = body.rotation.inverse().rotate(body.torque);
                let local_acceleration = vec3(
                    local_torque.x / body.inertia.x,
                    local_torque.y / body.inertia.y,
                    local_torque.z / body.inertia.z,
                );
                body.angular_velocity += body.rotation.rotate(local_acceleration) * dt;
            }
            body.force = Vec3::ZERO;
            body.torque = Vec3::ZERO;

            let w = body.angular_velocity;
            let angle = w.length() * dt;
            if angle > 0.0 {
                let turn = Quat::axis_angle(w.normalize(), angle * RAD_TO_DEG);
                body.rotation = (turn * body.rotation).normalize();
            }
            // The centre of mass moves in a straight line; the origin swings about it.
            let new_center = center + body.velocity * dt;
            body.position = new_center - body.rotation.rotate(body.center_of_mass);
        }
    }

    fn surface_at(&self, point: Vec3, surface: Surface) -> Surface {
        for ground in &self.ground {
            if let Ground::Patch { center, radius, surface } = ground {
                if (point - *center).length() <= *radius {
                    return *surface;
                }
            }
        }
        surface
    }
}

fn ray_box(origin: Vec3, direction: Vec3, half: Vec3, max_distance: Real) -> Option<(Real, Vec3)> {
    let (o, d, h) = ([origin.x, origin.y, origin.z], [direction.x, direction.y, direction.z], [half.x, half.y, half.z]);
    let mut near = 0.0;
    let mut far = max_distance;
    let mut normal = [0.0; 3];
    for i in 0..3 {
        if d[i].abs() < 1e-9 {
            if o[i].abs() > h[i] {
                return None;
            }
            continue;
        }
        let mut t0 = (-h[i] - o[i]) / d[i];
        let mut t1 = (h[i] - o[i]) / d[i];
        let mut side = -1.0;
        if t0 > t1 {
            core::mem::swap(&mut t0, &mut t1);
            side = 1.0;
        }
        if t0 > near {
            near = t0;
            normal = [0.0; 3];
            normal[i] = side;
        }
        far = far.min(t1);
        if near > far {
            return None;
        }
    }
    if normal == [0.0; 3] {
        return None; // the ray starts inside the box
    }
    Some((near, vec3(normal[0], normal[1], normal[2])))
}

impl Physics for World {
    fn position(&self, body: BodyHandle) -> Vec3 {
        self.body(body).position
    }

    fn rotation(&self, body: BodyHandle) -> Quat {
        self.body(body).rotation
    }

    fn velocity(&self, body: BodyHandle) -> Vec3 {
        self.body(body).velocity
    }

    fn angular_velocity(&self, body: BodyHandle) -> Vec3 {
        self.body(body).angular_velocity
    }

    fn center_of_mass(&self, body: BodyHandle) -> Vec3 {
        self.body(body).center_of_mass
    }

    fn point_velocity(&self, body: BodyHandle, world_point: Vec3) -> Vec3 {
        self.body(body).point_velocity(world_point)
    }

    fn add_force_at_position(&mut self, body: BodyHandle, force: Vec3, world_point: Vec3) {
        let b = self.body_mut(body);
        if b.is_kinematic {
            return;
        }
        let arm = world_point - b.world_center_of_mass();
        b.force += force;
        b.torque += arm.cross(force);
    }

    fn raycast(&self, origin: Vec3, direction: Vec3, max_distance: Real, ignore: BodyHandle) -> Option<RayHit> {
        let mut nearest: Option<RayHit> = None;
        for ground in &self.ground {
            let hit = match *ground {
                Ground::Plane { point, normal, surface } => {
                    let closing = direction.dot(normal);
                    if closing >= -1e-6 {
                        continue; // parallel, or from below
                    }
                    let distance = (point - origin).dot(normal) / closing;
                    if distance < 0.0 || distance > max_distance {
                        continue;
                    }
                    let at = origin + direction * distance;
                    RayHit { distance, point: at, normal, body: None, surface: self.surface_at(at, surface) }
                }
                Ground::Box { body, center, half_extents, surface } => {
                    if body == ignore {
                        continue;
                    }
                    let b = self.body(body);
                    let to_local = b.rotation.inverse();
                    let local_origin = to_local.rotate(origin - b.position) - center;
                    let Some((distance, normal)) =
                        ray_box(local_origin, to_local.rotate(direction), half_extents, max_distance)
                    else {
                        continue;
                    };
                    RayHit {
                        distance,
                        point: origin + direction * distance,
                        normal: b.rotation.rotate(normal),
                        body: Some(body),
                        surface,
                    }
                }
                Ground::Patch { .. } => continue,
            };
            if nearest.is_none_or(|n| hit.distance < n.distance) {
                nearest = Some(hit);
            }
        }
        nearest
    }

    fn is_kinematic(&self, body: BodyHandle) -> bool {
        self.body(body).is_kinematic
    }

    fn gravity(&self) -> Vec3 {
        self.gravity
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_body_falls_and_a_push_off_centre_turns_it() {
        let mut world = World::new();
        let body = world.add_body(RigidBody::box_shaped(10.0, vec3(1.0, 1.0, 1.0), Vec3::ZERO));
        world.add_force_at_position(body, vec3(0.0, 0.0, 10.0), vec3(1.0, 0.0, 0.0));
        world.step(0.1);
        let b = world.body(body);
        assert!((b.velocity.y + 0.981).abs() < 1e-4);
        assert!((b.velocity.z - 0.1).abs() < 1e-5);
        assert!(b.angular_velocity.y < 0.0); // a push forwards on the right side turns it left
        assert_eq!(b.pending_force(), Vec3::ZERO);
    }

    #[test]
    fn rays_find_plane_box_and_patch() {
        let mut world = World::flat(Surface::DRY_ASPHALT);
        world.add_patch(vec3(10.0, 0.0, 0.0), 2.0, Surface::ICE);
        let platform = world.add_platform(vec3(0.0, 0.5, 20.0), vec3(2.0, 0.5, 2.0), Surface::GRAVEL);
        let down = vec3(0.0, -1.0, 0.0);
        let car = BodyHandle(99);
        let road = world.raycast(vec3(0.0, 2.0, 0.0), down, 5.0, car).unwrap();
        assert!((road.distance - 2.0).abs() < 1e-5 && road.body.is_none());
        assert_eq!(world.raycast(vec3(10.5, 2.0, 0.0), down, 5.0, car).unwrap().surface, Surface::ICE);
        let top = world.raycast(vec3(0.0, 2.0, 20.0), down, 5.0, car).unwrap();
        assert!((top.distance - 1.0).abs() < 1e-5);
        assert_eq!(top.body, Some(platform));
        assert!(world.raycast(vec3(0.0, 2.0, 0.0), down, 1.0, car).is_none());
    }
}
