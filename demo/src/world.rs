//! Rapier behind the controller's `Physics` trait.
//!
//! These are the only lines that know about Rapier: a ray down, a force at a
//! point, the velocity at a point, gravity, and the body's state.

use pe_car_controller::prelude::*;
use rapier3d::prelude as rp;

/// m/s², down.
pub const GRAVITY: f32 = 9.81;

pub fn to_rp(v: Vec3) -> rp::Vector {
    rp::Vector::new(v.x, v.y, v.z)
}

pub fn from_rp(v: rp::Vector) -> Vec3 {
    vec3(v.x, v.y, v.z)
}

pub fn quat_from_rp(q: &rp::Rotation) -> Quat {
    Quat::new(q.x, q.y, q.z, q.w)
}

/// The controller's handle is a plain number; Rapier's is an index and a generation.
pub fn handle_of(body: rp::RigidBodyHandle) -> BodyHandle {
    let (index, generation) = body.into_raw_parts();
    BodyHandle((generation as u64) << 32 | index as u64)
}

pub fn rapier_handle(body: BodyHandle) -> rp::RigidBodyHandle {
    rp::RigidBodyHandle::from_raw_parts(body.0 as u32, (body.0 >> 32) as u32)
}

/// A Rapier world, with a surface per collider.
pub struct RapierWorld {
    pub bodies: rp::RigidBodySet,
    pub colliders: rp::ColliderSet,
    /// Indexed by a collider's `user_data`.
    pub surfaces: Vec<Surface>,
    gravity: rp::Vector,
    parameters: rp::IntegrationParameters,
    pipeline: rp::PhysicsPipeline,
    islands: rp::IslandManager,
    broad_phase: rp::BroadPhaseBvh,
    narrow_phase: rp::NarrowPhase,
    impulse_joints: rp::ImpulseJointSet,
    multibody_joints: rp::MultibodyJointSet,
    soft_bodies: rp::SoftBodySet,
    ccd: rp::CCDSolver,
}

impl RapierWorld {
    pub fn new(dt: f32) -> Self {
        let parameters = rp::IntegrationParameters { dt, ..Default::default() };
        RapierWorld {
            bodies: rp::RigidBodySet::new(),
            colliders: rp::ColliderSet::new(),
            surfaces: vec![Surface::DRY_ASPHALT],
            gravity: rp::Vector::new(0.0, -GRAVITY, 0.0),
            parameters,
            pipeline: rp::PhysicsPipeline::new(),
            islands: rp::IslandManager::new(),
            broad_phase: rp::BroadPhaseBvh::new(),
            narrow_phase: rp::NarrowPhase::new(),
            impulse_joints: rp::ImpulseJointSet::new(),
            multibody_joints: rp::MultibodyJointSet::new(),
            soft_bodies: rp::SoftBodySet::new(),
            ccd: rp::CCDSolver::new(),
        }
    }

    /// Registers a surface and returns the `user_data` for its colliders.
    pub fn surface_id(&mut self, surface: Surface) -> u128 {
        if let Some(i) = self.surfaces.iter().position(|s| *s == surface) {
            return i as u128;
        }
        self.surfaces.push(surface);
        self.surfaces.len() as u128 - 1
    }

    pub fn add(&mut self, body: rp::RigidBodyBuilder, collider: rp::ColliderBuilder) -> rp::RigidBodyHandle {
        let handle = self.bodies.insert(body);
        self.colliders.insert_with_parent(collider, handle, &mut self.bodies);
        handle
    }

    /// Rapier keeps every force and torque until it is reset, so they would add
    /// up step by step. Call this at the start of each step, before the vehicle.
    pub fn reset_forces(&mut self) {
        for (_, body) in self.bodies.iter_mut() {
            if body.is_dynamic() {
                body.reset_forces(false);
                body.reset_torques(false);
            }
        }
    }

    /// One fixed step of the physics engine.
    pub fn step(&mut self) {
        self.pipeline.step(
            self.gravity,
            &self.parameters,
            &mut self.islands,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.bodies,
            &mut self.colliders,
            &mut self.impulse_joints,
            &mut self.multibody_joints,
            &mut self.soft_bodies,
            &mut self.ccd,
            &(),
            &(),
        );
    }

    pub fn pose(&self, body: rp::RigidBodyHandle) -> Pose {
        let b = &self.bodies[body];
        Pose::new(from_rp(b.translation()), quat_from_rp(b.rotation()))
    }
}

impl Physics for RapierWorld {
    fn position(&self, body: BodyHandle) -> Vec3 {
        from_rp(self.bodies[rapier_handle(body)].translation())
    }

    fn rotation(&self, body: BodyHandle) -> Quat {
        quat_from_rp(self.bodies[rapier_handle(body)].rotation())
    }

    fn velocity(&self, body: BodyHandle) -> Vec3 {
        from_rp(self.bodies[rapier_handle(body)].linvel())
    }

    fn angular_velocity(&self, body: BodyHandle) -> Vec3 {
        from_rp(self.bodies[rapier_handle(body)].angvel())
    }

    fn center_of_mass(&self, body: BodyHandle) -> Vec3 {
        from_rp(self.bodies[rapier_handle(body)].local_center_of_mass())
    }

    fn point_velocity(&self, body: BodyHandle, world_point: Vec3) -> Vec3 {
        from_rp(self.bodies[rapier_handle(body)].velocity_at_point(to_rp(world_point)))
    }

    fn add_force_at_position(&mut self, body: BodyHandle, force: Vec3, world_point: Vec3) {
        self.bodies[rapier_handle(body)].add_force_at_point(to_rp(force), to_rp(world_point), true);
    }

    fn raycast(&self, origin: Vec3, direction: Vec3, max_distance: Real, ignore: BodyHandle) -> Option<RayHit> {
        // Skip the vehicle's own colliders, and sensors: a trigger is not ground.
        let filter = rp::QueryFilter::default().exclude_rigid_body(rapier_handle(ignore)).exclude_sensors();
        let query = self.broad_phase.as_query_pipeline(
            self.narrow_phase.query_dispatcher(),
            &self.bodies,
            &self.colliders,
            filter,
        );
        let ray = rp::Ray::new(to_rp(origin), to_rp(direction));
        let (handle, hit) = query.cast_ray_and_get_normal(&ray, max_distance, true)?;
        let collider = &self.colliders[handle];
        // Fixed ground has no velocity to read; anything else is moving ground.
        let body = collider.parent().filter(|b| !self.bodies[*b].is_fixed()).map(handle_of);
        Some(RayHit {
            distance: hit.time_of_impact,
            point: origin + direction * hit.time_of_impact,
            normal: from_rp(hit.normal),
            body,
            surface: self.surfaces.get(collider.user_data as usize).copied().unwrap_or_default(),
        })
    }

    fn is_kinematic(&self, body: BodyHandle) -> bool {
        !self.bodies[rapier_handle(body)].is_dynamic()
    }

    fn gravity(&self) -> Vec3 {
        from_rp(self.gravity)
    }
}
