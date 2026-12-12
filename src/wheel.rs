//! One wheel: the ray that finds the ground, spring and damper, the tire and
//! the wheel's spin.

use crate::assists::AssistState;
use crate::curve::Curve;
use crate::math::*;
use crate::physics::{BodyHandle, Physics, Surface};
use crate::settings::{AxleSettings, TireSettings};

/// Least share of the ground normal along the strut that the exact compression speed divides by.
pub const MIN_STRUT_ALIGNMENT: Real = 0.25;
/// Up component of the ground normal: level up to 3°.
pub const LEVEL_GROUND_NORMAL: Real = 0.9986;
/// Up component of the ground normal: tilted from 10°.
pub const TILTED_GROUND_NORMAL: Real = 0.985;
/// Up component of the ground normal: steeper than 60° the upright part blends to the road's normal.
pub const STEEP_GROUND_NORMAL: Real = 0.5;
/// rad; keeps tan finite near 90° in combined slip.
pub const MAX_COMBINED_SLIP_ANGLE: Real = 1.5;
/// m/s; below it a braked wheel holds with static grip.
pub const HOLD_SPEED: Real = 0.4;
/// Share of the peak a wheel may still brake with while cornering takes all.
pub const MIN_CORNERING_BRAKE_SHARE: Real = 0.2;
/// m/s over which rolling resistance fades in.
pub const ROLLING_RESISTANCE_SPEED: Real = 0.1;
/// N·m, bearings and brake pads on a wheel in the air.
pub const AIRBORNE_DRAG_TORQUE: Real = 5.0;
/// Share of the peak torque above which a driven wheel breaks loose.
pub const SPIN_OVERLOAD: Real = 1.25;
/// m/s of slip speed below which a loose wheel grips again, also at standstill.
pub const MIN_SPIN_SPEED: Real = 1.0;
/// deg/s the visible wheel follows the steer angle with, display only.
pub const VISUAL_STEER_SPEED: Real = 200.0;

/// The slip at which a curve gives a grip on its rise to the peak; above the
/// peak grip, the peak slip.
///
/// The curve is evaluated once, at the middle of every interval ten halvings
/// can reach, stored as a binary tree; the search then only compares numbers.
#[derive(Clone, Debug)]
pub struct SlipSearch {
    peak_slip: Real,
    /// Node i halves its interval into child 2i + 1 below the middle and 2i + 2 above it.
    grips: Vec<Real>,
}

impl SlipSearch {
    /// Halvings: the peak slip / 1024 is close enough.
    pub const STEPS: usize = 10;

    pub fn new(curve: &Curve) -> Self {
        let mut search = SlipSearch { peak_slip: curve.peak_time(), grips: vec![0.0; (1 << Self::STEPS) - 1] };
        search.fill(curve, 0, 0.0, search.peak_slip);
        search
    }

    pub fn slip_at_grip(&self, grip: Real) -> Real {
        let (mut low, mut high, mut node) = (0.0, self.peak_slip, 0usize);
        for _ in 0..Self::STEPS {
            let middle = (low + high) * 0.5;
            if self.grips[node] < grip {
                low = middle;
                node = 2 * node + 2;
            } else {
                high = middle;
                node = 2 * node + 1;
            }
        }
        high
    }

    fn fill(&mut self, curve: &Curve, node: usize, low: Real, high: Real) {
        if node >= self.grips.len() {
            return;
        }
        let middle = (low + high) * 0.5;
        self.grips[node] = curve.evaluate(middle);
        self.fill(curve, 2 * node + 1, low, middle);
        self.fill(curve, 2 * node + 2, middle, high);
    }
}

/// What is worked out once per tire: where its curves peak, and the slip search.
/// The two wheels of an axle share one.
#[derive(Clone, Debug)]
pub struct TireModel {
    /// Slip ratio of the longitudinal peak, at least 0.01.
    pub longitudinal_peak_slip: Real,
    /// tan of the peak slip angle (at least 0.5°).
    pub lateral_peak_slip: Real,
    /// Peak slip angle, deg.
    pub peak_slip_angle: Real,
    /// Peak longitudinal grip on dry asphalt.
    pub longitudinal_peak_grip: Real,
    /// Peak lateral grip on dry asphalt.
    pub lateral_peak_grip: Real,
    pub slip_search: SlipSearch,
}

impl TireModel {
    pub fn new(tire: &TireSettings) -> Self {
        let peak_slip_angle = tire.lateral.peak_time() * 90.0;
        TireModel {
            longitudinal_peak_slip: tire.longitudinal.peak_time().max(0.01),
            lateral_peak_slip: (peak_slip_angle.max(0.5) * DEG_TO_RAD).tan(),
            peak_slip_angle,
            longitudinal_peak_grip: tire.longitudinal.peak_value(),
            lateral_peak_grip: tire.lateral.peak_value(),
            slip_search: SlipSearch::new(&tire.longitudinal),
        }
    }
}

/// One wheel of an axle. The fields are the wheel's state after the last step; read them freely.
#[derive(Clone, Debug)]
pub struct Wheel {
    /// −1 for the left wheel, +1 for the right.
    pub side: Real,
    /// Suspension mount in the vehicle's local frame.
    pub local_mount: Vec3,
    pub is_grounded: bool,
    /// m, from the mount down to the wheel centre.
    pub spring_length: Real,
    pub contact_point: Vec3,
    pub contact_normal: Vec3,
    pub ground_body: Option<BodyHandle>,
    /// m/s of the ground under the wheel.
    pub ground_velocity: Vec3,
    /// deg, set by the axle before the contact. The physics uses it as it is.
    pub steer_angle: Real,
    /// The body's up axis in the world.
    pub up: Vec3,
    /// Where the wheel points, in the ground plane.
    pub forward: Vec3,
    /// Across the wheel, in the ground plane.
    pub right: Vec3,
    /// m/s against the ground, along the wheel.
    pub forward_speed: Real,
    /// m/s against the ground, across the wheel.
    pub side_speed: Real,
    /// N along the strut: spring, damper and anti-roll bar.
    pub suspension_force: Real,
    /// N pressing the tire onto the road.
    pub load: Real,
    /// rad/s, the physics spin. While a wheel rolls under drive it is ahead of
    /// the road by one step's torque; that is not slip.
    pub angular_velocity: Real,
    /// rad/s, the spin to show on screen and to read slip or tire marks from.
    pub shown_angular_velocity: Real,
    /// The wheel turns on its own: broken loose or in the air.
    pub has_own_spin: bool,
    /// The drive has broken the wheel loose.
    pub is_spinning: bool,
    /// Neither holding, locked nor spinning.
    pub is_rolling: bool,
    /// The brake holds the wheel still while the vehicle moves: the tire slides.
    pub is_locked: bool,
    /// The anti-lock brakes keep this wheel within its peak in this step.
    pub is_anti_locked: bool,
    /// The anti-lock brakes took brake torque away in this step.
    pub is_anti_lock_active: bool,
    /// −1…1; for a rolling wheel read back from its force.
    pub slip_ratio: Real,
    /// 0…90°.
    pub slip_angle_deg: Real,
    /// Share of the load pushed along the wheel, positive forwards.
    pub longitudinal_grip: Real,
    /// Share of the load pushed across the wheel, positive to the right.
    pub lateral_grip: Real,
    /// The lateral grip before the friction circle; the anti-lock brakes read it in the next step.
    pub cornering_grip: Real,
    /// Friction circle share of a driven rolling wheel; traction control reads it in the next step.
    pub drive_overload: Real,
    /// N·m of drive on this wheel in this step.
    pub drive_torque: Real,
    /// kg·m² of engine and gearbox as this wheel feels them.
    pub driveline_inertia: Real,
    /// N·m, the larger of brake and handbrake after the anti-lock brakes.
    pub brake_torque: Real,
    /// The ground's grip factor under this wheel.
    pub surface_grip: Real,
    /// The rolling resistance the ground adds.
    pub surface_rolling_resistance: Real,
    /// Peak longitudinal grip on the ground under this wheel.
    pub longitudinal_peak_grip: Real,
    /// Peak lateral grip on the ground under this wheel.
    pub lateral_peak_grip: Real,
    /// N, everything the wheel pushed onto the body in this step, world space.
    pub force: Vec3,
    /// m
    pub radius: Real,
    /// kg·m², the wheel alone.
    pub inertia: Real,
    /// deg, 0…360, advanced in the render frame.
    pub spin_angle: Real,
    /// deg, follows `steer_angle` at 200°/s in the render frame.
    pub visual_steer_angle: Real,
    is_driven: bool,
}

impl Wheel {
    pub fn new(side: Real, s: &AxleSettings) -> Self {
        Wheel {
            side,
            local_mount: vec3(side * s.track_width * 0.5, s.mount_height, s.position),
            is_grounded: false,
            spring_length: s.suspension_travel,
            contact_point: Vec3::ZERO,
            contact_normal: Vec3::UP,
            ground_body: None,
            ground_velocity: Vec3::ZERO,
            steer_angle: 0.0,
            up: Vec3::UP,
            forward: Vec3::FORWARD,
            right: Vec3::RIGHT,
            forward_speed: 0.0,
            side_speed: 0.0,
            suspension_force: 0.0,
            load: 0.0,
            angular_velocity: 0.0,
            shown_angular_velocity: 0.0,
            has_own_spin: false,
            is_spinning: false,
            is_rolling: false,
            is_locked: false,
            is_anti_locked: false,
            is_anti_lock_active: false,
            slip_ratio: 0.0,
            slip_angle_deg: 0.0,
            longitudinal_grip: 0.0,
            lateral_grip: 0.0,
            cornering_grip: 0.0,
            drive_overload: 0.0,
            drive_torque: 0.0,
            driveline_inertia: 0.0,
            brake_torque: 0.0,
            surface_grip: 1.0,
            surface_rolling_resistance: 0.0,
            longitudinal_peak_grip: s.tire.longitudinal.peak_value(),
            lateral_peak_grip: s.tire.lateral.peak_value(),
            force: Vec3::ZERO,
            radius: s.wheel_radius,
            inertia: 0.5 * s.wheel_mass * s.wheel_radius * s.wheel_radius,
            spin_angle: 0.0,
            visual_steer_angle: 0.0,
            is_driven: s.drive_share > 0.0,
        }
    }

    /// Takes over settings that may change while driving: mount, radius, mass, drive.
    /// A new radius keeps the tread at the same speed.
    pub fn apply_settings(&mut self, s: &AxleSettings) {
        self.local_mount = vec3(self.side * s.track_width * 0.5, s.mount_height, s.position);
        if s.wheel_radius != self.radius && s.wheel_radius > 0.0 {
            let scale = self.radius / s.wheel_radius;
            self.angular_velocity *= scale;
            self.shown_angular_velocity *= scale;
            self.radius = s.wheel_radius;
        }
        self.inertia = 0.5 * s.wheel_mass * self.radius * self.radius;
        self.is_driven = s.drive_share > 0.0;
    }

    /// m the spring is compressed by; zero for a wheel hanging at full travel.
    pub fn compression(&self, s: &AxleSettings) -> Real {
        s.suspension_travel - self.spring_length
    }

    /// Adds to the strut force (the anti-roll bar); never below zero.
    pub fn add_suspension_force(&mut self, force: Real) {
        self.suspension_force = (self.suspension_force + force).max(0.0);
    }

    /// The most torque the tire can pass on to the road in this step: peak grip × load × radius.
    pub fn peak_torque(&self) -> Real {
        self.longitudinal_peak_grip * self.suspension_force * self.radius
    }

    /// rad/s of a part that turns with the road, such as an electric motor or
    /// a closed clutch: the road speed while the wheel rolls, its own spin once
    /// it has broken loose or left the ground.
    pub fn turning_angular_velocity(&self) -> Real {
        if self.has_own_spin {
            self.angular_velocity
        } else {
            self.forward_speed / self.radius
        }
    }

    /// m/s the tread moves over the road, as shown: positive spinning, negative braking.
    pub fn shown_slip_speed(&self) -> Real {
        if self.is_grounded {
            self.shown_angular_velocity * self.radius - self.forward_speed
        } else {
            0.0
        }
    }

    /// The share of its peak torque this wheel's drive torque asks for; 0 for a wheel without load.
    pub fn drive_torque_share(&self) -> Real {
        let peak = self.peak_torque();
        if peak > 0.0 {
            self.drive_torque.abs() / peak
        } else {
            0.0
        }
    }

    /// World position of the wheel's centre for a body pose.
    pub fn center(&self, position: Vec3, rotation: Quat) -> Vec3 {
        position + rotation.rotate(self.local_mount - Vec3::UP * self.spring_length)
    }

    /// The ray, then spring and damper, then the wheel's frame on the ground.
    pub fn update_contact(
        &mut self,
        physics: &dyn Physics,
        body: BodyHandle,
        position: Vec3,
        rotation: Quat,
        s: &AxleSettings,
    ) {
        self.apply_settings(s);
        self.up = rotation.rotate(Vec3::UP);
        let mount = position + rotation.rotate(self.local_mount);
        let ray_length = s.suspension_travel + self.radius;

        let hit = physics.raycast(mount, -self.up, ray_length, body);
        self.is_grounded = hit.is_some();
        let Some(hit) = hit else {
            self.spring_length = s.suspension_travel; // hangs fully extended
            self.suspension_force = 0.0;
            self.ground_body = None;
            self.ground_velocity = Vec3::ZERO;
            self.forward_speed = 0.0;
            self.side_speed = 0.0;
            return;
        };

        self.spring_length = hit.distance - self.radius;
        self.contact_point = hit.point;
        self.contact_normal = hit.normal;
        self.ground_body = hit.body;
        self.ground_velocity = hit.body.map_or(Vec3::ZERO, |b| physics.point_velocity(b, hit.point));
        self.set_surface(hit.surface, &s.tire);

        // Everything the tire and the damper see is relative to the ground.
        let relative_velocity = physics.point_velocity(body, hit.point) - self.ground_velocity;

        self.update_suspension(relative_velocity, hit.normal, s);

        let heading = rotation.rotate_about_up(self.steer_angle, Vec3::FORWARD);
        self.forward = heading.project_on_plane(hit.normal).normalize();
        self.right = hit.normal.cross(self.forward);
        self.forward_speed = relative_velocity.dot(self.forward);
        self.side_speed = relative_velocity.dot(self.right);
    }

    /// The ground under the wheel: its factor goes into every reader of the curves.
    fn set_surface(&mut self, surface: Surface, tire: &TireSettings) {
        self.surface_grip = surface.grip.max(Surface::MIN_GRIP);
        self.surface_rolling_resistance = surface.rolling_resistance.max(0.0);
        self.longitudinal_peak_grip = tire.longitudinal.peak_value() * self.surface_grip;
        self.lateral_peak_grip = tire.lateral.peak_value() * self.surface_grip;
    }

    /// F = max(0, k·x + c·ẋ). The compression speed is the body's velocity
    /// against the ground along the strut, not the change of spring length.
    fn update_suspension(&mut self, relative_velocity: Vec3, normal: Vec3, s: &AxleSettings) {
        let mut compression_speed = -relative_velocity.dot(self.up);
        if normal.y < LEVEL_GROUND_NORMAL {
            let exact = -relative_velocity.dot(normal) / self.up.dot(normal).max(MIN_STRUT_ALIGNMENT);
            compression_speed = lerp(
                exact,
                compression_speed,
                inverse_lerp(TILTED_GROUND_NORMAL, LEVEL_GROUND_NORMAL, normal.y),
            );
        }
        let compression = s.suspension_travel - self.spring_length;
        let spring = s.spring_rate * compression + s.damper_rate * compression_speed;
        self.suspension_force = spring.max(0.0);
    }

    /// The share of the strut force that pushes along the ground normal.
    pub fn upright_part(&self) -> Real {
        let mut upright = self.up.y;
        if self.contact_normal.y < STEEP_GROUND_NORMAL {
            upright = lerp(
                self.up.dot(self.contact_normal),
                self.up.y,
                self.contact_normal.y.max(0.0) / STEEP_GROUND_NORMAL,
            );
        }
        upright
    }

    /// The whole wheel step: anti-lock brakes, tire force, wheel spin, brake last.
    #[allow(clippy::too_many_arguments)]
    pub fn simulate(
        &mut self,
        physics: &mut dyn Physics,
        body: BodyHandle,
        mut drive_torque: Real,
        driveline_inertia: Real,
        mut brake_torque: Real,
        handbrake_torque: Real,
        spin_brake: Real,
        assists: &AssistState,
        s: &AxleSettings,
        tire: &TireModel,
        dt: Real,
    ) {
        // Anti-lock brakes: no more brake torque than the tire passes on at its peak.
        self.is_anti_lock_active = false;
        let mut is_within_peak = false;
        if assists.anti_lock > 0.0 && self.is_grounded {
            let lateral = if self.lateral_peak_grip > 0.0 {
                (self.cornering_grip.abs() / self.lateral_peak_grip).min(1.0)
            } else {
                1.0
            };
            let share = (1.0 - lateral * lateral).sqrt().max(MIN_CORNERING_BRAKE_SHARE);
            let peak = self.peak_torque() * lerp(1.0, share, assists.cornering_brakes);
            let limited = fade(brake_torque, brake_torque.min(peak), assists.anti_lock);
            // Holding a vehicle that stands is not anti-lock braking, even where the limit applies.
            self.is_anti_lock_active = limited < brake_torque && self.forward_speed.abs() >= HOLD_SPEED;
            is_within_peak = limited <= peak;
            brake_torque = limited;

            if self.is_anti_lock_active && drive_torque * self.forward_speed < 0.0 {
                // Engine braking on top would take the wheel past its peak again.
                drive_torque = fade(drive_torque, 0.0, assists.anti_lock);
            }
        }

        self.drive_torque = drive_torque;
        self.driveline_inertia = driveline_inertia;
        // The tire reads this in this step only.
        self.is_anti_locked = is_within_peak && brake_torque > 0.0 && brake_torque >= handbrake_torque;
        self.brake_torque = brake_torque.max(handbrake_torque);

        if self.is_grounded {
            let is_braking = self.brake_torque > 0.0;
            self.apply_tire_force(physics, body, is_braking, assists.drift_grip, assists.drift_intent, s, tire, dt);
        } else {
            self.reset_tire(); // no load, no force, no slip
        }

        let inertia = self.inertia + driveline_inertia;
        if self.is_grounded && !self.is_spinning {
            // Rolls with the ground; only this step's drive torque turns it faster.
            self.angular_velocity = self.forward_speed / self.radius + (drive_torque / self.inertia) * dt;
        } else {
            // Own spin, from where it was last seen turning.
            let mut spin = if self.has_own_spin { self.angular_velocity } else { self.shown_angular_velocity };
            spin += ((drive_torque - self.longitudinal_grip * self.load * self.radius) / inertia) * dt;
            self.angular_velocity = if self.is_grounded {
                move_towards(spin, self.forward_speed / self.radius, (spin_brake / inertia) * dt)
            } else {
                move_towards(spin, 0.0, (AIRBORNE_DRAG_TORQUE / inertia) * dt)
            };
        }

        self.has_own_spin = !self.is_grounded || self.is_spinning;

        // Brake last: it can stop the wheel but never spin it backwards.
        let braked_inertia = if self.has_own_spin { inertia } else { self.inertia };
        self.angular_velocity = move_towards(self.angular_velocity, 0.0, (self.brake_torque / braked_inertia) * dt);

        // On screen a rolling wheel turns with the slip it shows, not with one step's drive torque.
        self.shown_angular_velocity = if self.is_rolling {
            (self.forward_speed + self.slip_ratio * self.forward_speed.abs()) / self.radius
        } else {
            self.angular_velocity
        };
    }

    fn reset_tire(&mut self) {
        self.load = 0.0;
        self.force = Vec3::ZERO;
        self.slip_ratio = 0.0;
        self.slip_angle_deg = 0.0;
        self.longitudinal_grip = 0.0;
        self.lateral_grip = 0.0;
        self.cornering_grip = 0.0;
        self.drive_overload = 0.0;
        self.is_spinning = false;
        self.is_rolling = false;
        self.is_locked = false;
    }

    #[allow(clippy::too_many_arguments)]
    fn apply_tire_force(
        &mut self,
        physics: &mut dyn Physics,
        body: BodyHandle,
        is_braking: bool,
        drift_grip: Real,
        drift_intent: Real,
        s: &AxleSettings,
        tire: &TireModel,
        dt: Real,
    ) {
        self.load = self.suspension_force;
        let normal_force = self.suspension_force * self.upright_part();
        self.update_grip(is_braking, drift_grip, &s.tire, tire, dt);
        self.limit_by_wheel_torque(is_braking, dt);
        self.apply_friction_circle(drift_intent, tire);

        let longitudinal_force = self.longitudinal_grip * self.load;
        let rolling_coefficient = s.tire.rolling_resistance + self.surface_rolling_resistance;
        let rolling_resistance =
            -rolling_coefficient * self.load * clamp(self.forward_speed / ROLLING_RESISTANCE_SPEED, -1.0, 1.0);
        self.force = self.contact_normal * normal_force
            + self.forward * (longitudinal_force + rolling_resistance)
            + self.right * (self.lateral_grip * self.load);

        physics.add_force_at_position(body, self.force, self.contact_point);
        if let Some(ground) = self.ground_body {
            if !physics.is_kinematic(ground) {
                // Action and reaction: the same force the other way onto the ground.
                physics.add_force_at_position(ground, -self.force, self.contact_point);
            }
        }
    }

    /// The four states of a wheel, then the grip curves and relaxation.
    fn update_grip(&mut self, is_braking: bool, drift_grip: Real, settings: &TireSettings, tire: &TireModel, dt: Real) {
        // angular_velocity still holds the previous step's drive torque.
        let slip_speed = self.angular_velocity * self.radius - self.forward_speed;
        let forward_speed = self.forward_speed.abs();
        // At an exact standstill a wheel that turns slips fully: zero speed must not mean zero force.
        self.slip_ratio =
            if forward_speed > 0.0 { clamp(slip_speed / forward_speed, -1.0, 1.0) } else { sign(slip_speed) };
        let slip_angle = self.side_speed.abs().atan2(forward_speed); // rad
        self.slip_angle_deg = slip_angle * RAD_TO_DEG;

        let is_holding = is_braking && forward_speed < HOLD_SPEED;
        // Only a wheel the brake holds still really slides – unless the anti-lock brakes keep it at the peak.
        let is_locked = is_braking && self.angular_velocity == 0.0 && !self.is_anti_locked;
        self.update_spinning(slip_speed, forward_speed, tire);
        self.is_rolling = !is_holding && !is_locked && !self.is_spinning;
        self.is_locked = is_locked && !is_holding;

        // A rolling wheel is never past its peak; the anti-lock brakes hold theirs right at it.
        let grip_slip = if self.is_rolling {
            if self.is_anti_lock_active {
                tire.longitudinal_peak_slip
            } else {
                self.slip_ratio.abs().min(tire.longitudinal_peak_slip)
            }
        } else {
            self.slip_ratio.abs()
        };
        let mut longitudinal_target = settings.longitudinal.evaluate(grip_slip);
        let mut lateral_target = settings.lateral.evaluate(slip_angle / (0.5 * PI));

        if !is_holding && (is_locked || self.is_spinning) {
            // A spinning wheel's slip is not cut off at 1: rubbing far faster than it rolls, it has little side grip.
            let longitudinal_slip = if self.is_spinning && forward_speed > 0.0 {
                slip_speed.abs() / forward_speed
            } else {
                self.slip_ratio.abs()
            };
            let rolling_lateral = lateral_target;
            (longitudinal_target, lateral_target) = Self::combine_slip(
                slip_angle,
                longitudinal_slip,
                longitudinal_target,
                lateral_target,
                settings,
                tire,
            );
            if self.is_spinning && !is_locked {
                lateral_target = lerp(lateral_target, rolling_lateral, drift_grip); // drift assist
            }
        }

        longitudinal_target *= sign(self.slip_ratio); // pushes the way the wheel slips
        lateral_target *= -sign(self.side_speed); // pushes against the sideways motion
        if is_holding {
            longitudinal_target = -sign(self.forward_speed); // static friction
        }
        longitudinal_target *= self.surface_grip; // the ground under the wheel, 1 on dry asphalt
        lateral_target *= self.surface_grip;

        // Relaxation: the force follows its target over the distance the tire slips.
        self.longitudinal_grip = lerp(
            self.longitudinal_grip,
            longitudinal_target,
            relaxation_share(slip_speed.abs() * dt, settings.longitudinal_relaxation_length),
        );
        self.lateral_grip = lerp(
            self.lateral_grip,
            lateral_target,
            relaxation_share(self.side_speed.abs() * dt, settings.lateral_relaxation_length),
        );
    }

    /// Combined slip for locked and spinning wheels: both slips against their
    /// peaks, one normalised slip, the force along the slip vector.
    fn combine_slip(
        slip_angle: Real,
        longitudinal_slip: Real,
        longitudinal_grip: Real,
        lateral_grip: Real,
        settings: &TireSettings,
        tire: &TireModel,
    ) -> (Real, Real) {
        let lateral_slip = slip_angle.min(MAX_COMBINED_SLIP_ANGLE).tan();
        let slip = (longitudinal_slip * longitudinal_slip + lateral_slip * lateral_slip).sqrt();
        if slip == 0.0 {
            return (longitudinal_grip, lateral_grip);
        }

        let longitudinal = longitudinal_slip / tire.longitudinal_peak_slip;
        let lateral = lateral_slip / tire.lateral_peak_slip;
        let combined = (longitudinal * longitudinal + lateral * lateral).sqrt();

        let combined_slip_angle = (combined * tire.lateral_peak_slip).atan(); // rad
        (
            settings.longitudinal.evaluate(combined * tire.longitudinal_peak_slip) * (longitudinal_slip / slip),
            settings.lateral.evaluate(combined_slip_angle / (0.5 * PI)) * (lateral_slip / slip),
        )
    }

    /// A driven wheel that gets clearly more than its peak torque breaks loose;
    /// once loose it stays loose until the tire has slowed it back to its peak slip.
    fn update_spinning(&mut self, slip_speed: Real, forward_speed: Real, tire: &TireModel) {
        let torque = self.drive_torque.abs();
        let peak_torque = self.longitudinal_peak_grip * self.load * self.radius;
        let is_overloaded = torque > SPIN_OVERLOAD * peak_torque;
        let is_loose = self.has_own_spin
            && self.is_driven
            && (torque > peak_torque
                || slip_speed.abs() > (tire.longitudinal_peak_slip * forward_speed).max(MIN_SPIN_SPEED));
        self.is_spinning = is_overloaded || is_loose;
    }

    /// The tire cannot pass on more torque than the wheel got in this step.
    /// Holding wheels keep their static friction.
    fn limit_by_wheel_torque(&mut self, is_braking: bool, dt: Real) {
        if is_braking && self.forward_speed.abs() < HOLD_SPEED {
            return;
        }
        let inertia = if self.is_spinning { self.inertia + self.driveline_inertia } else { self.inertia };
        let wheel_torque = (inertia * (self.angular_velocity - self.forward_speed / self.radius).abs() / dt)
            .max(self.brake_torque);
        let max_grip = if self.load > 0.0 { wheel_torque / self.radius / self.load } else { 0.0 };
        self.longitudinal_grip = clamp(self.longitudinal_grip, -max_grip, max_grip);
    }

    /// Rolling wheels share their grip on the circle; then their slip is read back from the force.
    fn apply_friction_circle(&mut self, drift_intent: Real, tire: &TireModel) {
        self.cornering_grip = self.lateral_grip; // before the circle: the anti-lock brakes read it in the next step
        self.drive_overload = 0.0;
        if !self.is_rolling {
            return;
        }
        if self.longitudinal_peak_grip > 0.0 && self.lateral_peak_grip > 0.0 {
            let longitudinal = self.longitudinal_grip / self.longitudinal_peak_grip;
            let lateral = self.lateral_grip / self.lateral_peak_grip;
            let combined = (longitudinal * longitudinal + lateral * lateral).sqrt();
            // Stored while the drive torque points the way the wheel rolls; traction control reads it in the next step.
            if self.drive_torque * self.forward_speed > 0.0 {
                self.drive_overload = combined;
            }
            if combined > 1.0 {
                // In a slide the driver asks for, the circle steps back by the drift intent, but not under the anti-lock brakes.
                let share = if self.is_anti_locked { 1.0 / combined } else { lerp(1.0 / combined, 1.0, drift_intent) };
                self.longitudinal_grip *= share;
                self.lateral_grip *= share;
            }
        }
        // The slip a real tire would have for this force. The search holds the
        // curve on dry asphalt, so the grip goes in without the surface factor.
        self.slip_ratio = tire.slip_search.slip_at_grip(self.longitudinal_grip.abs() / self.surface_grip)
            * sign(self.longitudinal_grip);
    }

    /// Forgets spin, grip and forces, as after a teleport.
    pub fn reset(&mut self, s: &AxleSettings) {
        let side = self.side;
        *self = Wheel::new(side, s);
    }

    /// Once per rendered frame: advances the shown spin and steers the visible wheel by hand.
    pub fn update_visual(&mut self, frame_time: Real) {
        self.spin_angle = (self.spin_angle + self.shown_angular_velocity * RAD_TO_DEG * frame_time) % 360.0;
        self.visual_steer_angle =
            move_towards(self.visual_steer_angle, self.steer_angle, VISUAL_STEER_SPEED * frame_time);
    }
}

/// How far a grip moves to its target for a slip distance; a zero relaxation length follows at once.
#[inline]
fn relaxation_share(slip_distance: Real, relaxation_length: Real) -> Real {
    if relaxation_length > 0.0 {
        slip_distance / relaxation_length
    } else {
        1.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::settings::TireSettings;

    #[test]
    fn slip_search_inverts_the_rise() {
        let tire = TireSettings::sport();
        let search = SlipSearch::new(&tire.longitudinal);
        for slip in [0.01, 0.05, 0.1, 0.14] {
            let grip = tire.longitudinal.evaluate(slip);
            assert!((search.slip_at_grip(grip) - slip).abs() < 0.001, "slip {slip}");
        }
        assert!((search.slip_at_grip(5.0) - 0.15).abs() < 1e-6, "above the peak grip: the peak slip");
        assert!(search.slip_at_grip(0.0) < 0.001);
    }

    #[test]
    fn tire_model_peaks() {
        let model = TireModel::new(&TireSettings::sport());
        assert!((model.longitudinal_peak_slip - 0.15).abs() < 1e-6);
        assert!((model.peak_slip_angle - 6.003).abs() < 0.01);
        assert!((model.lateral_peak_grip - 1.05).abs() < 1e-6);
    }
}
