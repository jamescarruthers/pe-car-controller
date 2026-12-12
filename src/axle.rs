//! One axle: Ackermann steering, the wheel limit, wheel contacts with the
//! anti-roll bar, traction control, the differential and the traction brake.

use crate::assists::{limited_steer_angle, AssistState};
use crate::math::*;
use crate::physics::{BodyHandle, Physics};
use crate::settings::AxleSettings;
use crate::wheel::{TireModel, Wheel, SPIN_OVERLOAD};

/// Slip ratio where traction control starts cutting …
pub const TRACTION_SLIP_START: Real = 0.2;
/// … and where the cut is at its maximum.
pub const TRACTION_SLIP_FULL: Real = 0.6;
/// Friction circle share where cutting starts …
pub const TRACTION_OVERLOAD_START: Real = 1.1;
/// … and where it is at its maximum.
pub const TRACTION_OVERLOAD_FULL: Real = 1.6;
/// 1/s, cut fast …
pub const TRACTION_CUT_RATE: Real = 8.0;
/// 1/s, … give back slowly.
pub const TRACTION_RECOVER_RATE: Real = 3.0;
/// 1/s, as brake pressure builds.
pub const TRACTION_BRAKE_BUILD_RATE: Real = 5.0;
/// 1/s
pub const TRACTION_BRAKE_RELEASE_RATE: Real = 3.0;
/// Share of the weak wheel's peak from which the traction brake is ready.
pub const TRACTION_BRAKE_READY_SHARE: Real = 0.9;
/// s to bring a spinning weak wheel back to road speed.
pub const SPIN_STOP_TIME: Real = 0.2;
/// rad/s at which the limited-slip clutches pass their full torque.
pub const LIMITED_SLIP_FULL_DIFFERENCE: Real = 2.0;

/// The steer angles of an axle's left and right wheel (deg, positive to the
/// right) for a steer input, by Ackermann geometry around the turn centre line.
///
/// `offset` is the axle's position minus the turn centre: zero on the line
/// (straight), negative behind it (counter-steers).
pub fn ackermann_angles(steer: Real, min_turn_radius: Real, offset: Real, track_width: Real) -> (Real, Real) {
    if offset == 0.0 || steer == 0.0 {
        return (0.0, 0.0);
    }

    // Steer maps to curvature, so half steer drives a circle of twice the minimum radius.
    let turn_radius = min_turn_radius / steer.abs();
    let half_track = track_width * 0.5;
    let inner = offset.atan2(turn_radius - half_track) * RAD_TO_DEG;
    let outer = offset.atan2(turn_radius + half_track) * RAD_TO_DEG;

    if steer > 0.0 {
        // Turning right: the right wheel is on the inside.
        (outer, inner)
    } else {
        (-inner, -outer)
    }
}

/// Slip ratio in the direction the drive pushes, from the previous step. Also at a standstill: a launch spins most.
fn wheel_spin(wheel: &Wheel, drive_torque: Real) -> Real {
    if wheel.is_grounded {
        (wheel.slip_ratio * sign(drive_torque)).max(0.0)
    } else {
        0.0
    }
}

/// An axle with its two wheels.
#[derive(Clone, Debug)]
pub struct Axle {
    pub left: Wheel,
    pub right: Wheel,
    /// Behind the centre of mass, or the rearmost axle if all are ahead of it.
    pub is_rear: bool,
    /// What is worked out once for this axle's tire.
    pub tire: TireModel,
    /// Share of drive torque traction control lets through, 0…1.
    pub traction_scale: Real,
    /// The traction brake's level, 0…1, like brake pressure.
    pub traction_brake_level: Real,
    /// N·m the traction brake took from the weak wheel in this step.
    pub traction_brake_torque: Real,
}

impl Axle {
    pub fn new(s: &AxleSettings, is_rear: bool) -> Self {
        Axle {
            left: Wheel::new(-1.0, s),
            right: Wheel::new(1.0, s),
            is_rear,
            tire: TireModel::new(&s.tire),
            traction_scale: 1.0,
            traction_brake_level: 0.0,
            traction_brake_torque: 0.0,
        }
    }

    pub fn wheels(&self) -> [&Wheel; 2] {
        [&self.left, &self.right]
    }

    pub fn wheels_mut(&mut self) -> [&mut Wheel; 2] {
        [&mut self.left, &mut self.right]
    }

    /// Takes over changed settings: the tire's peaks and slip search, the wheels' mounts and sizes.
    pub fn apply_settings(&mut self, s: &AxleSettings, is_rear: bool) {
        self.is_rear = is_rear;
        self.tire = TireModel::new(&s.tire);
        self.left.apply_settings(s);
        self.right.apply_settings(s);
    }

    /// Forgets spin, grip and assist states, as after a teleport.
    pub fn reset(&mut self, s: &AxleSettings) {
        self.left.reset(s);
        self.right.reset(s);
        self.traction_scale = 1.0;
        self.traction_brake_level = 0.0;
        self.traction_brake_torque = 0.0;
    }

    /// Ackermann angles for both wheels. Runs first in the step, for every axle.
    pub fn steer(&mut self, steer: Real, min_turn_radius: Real, turn_center: Real, s: &AxleSettings) {
        let (left, right) = ackermann_angles(steer, min_turn_radius, s.position - turn_center, s.track_width);
        self.left.steer_angle = left;
        self.right.steer_angle = right;
    }

    /// The wheel limit of the steering assist, on both wheels, after the Ackermann angles are set.
    pub fn limit_steer(
        &mut self,
        velocity: Vec3,
        angular_velocity: Vec3,
        center_of_mass: Vec3,
        strength: Real,
        counter_steer_strength: Real,
        counter_steer_closing: Real,
    ) {
        let max_slip_angle = self.tire.peak_slip_angle;
        for wheel in [&mut self.left, &mut self.right] {
            wheel.steer_angle = limited_steer_angle(
                wheel.steer_angle,
                wheel.local_mount,
                max_slip_angle,
                velocity,
                angular_velocity,
                center_of_mass,
                strength,
                counter_steer_strength,
                counter_steer_closing,
            );
        }
    }

    /// Rays, springs and dampers of both wheels, then the anti-roll bar.
    pub fn update_contacts(
        &mut self,
        physics: &dyn Physics,
        body: BodyHandle,
        position: Vec3,
        rotation: Quat,
        s: &AxleSettings,
    ) {
        self.left.update_contact(physics, body, position, rotation, s);
        self.right.update_contact(physics, body, position, rotation, s);
        self.apply_anti_roll(s);
    }

    /// The bar sees only the difference between the two springs: it adds load
    /// to the more compressed wheel and takes the same from the other.
    fn apply_anti_roll(&mut self, s: &AxleSettings) {
        let anti_roll = (self.left.compression(s) - self.right.compression(s)) * s.anti_roll_rate;
        if self.left.is_grounded {
            self.left.add_suspension_force(anti_roll);
        }
        if self.right.is_grounded {
            self.right.add_suspension_force(-anti_roll);
        }
    }

    /// Torque cut: the share of drive torque let through while the driven
    /// wheels spin or ask for more than their friction circle allows.
    fn update_traction_control(&mut self, drive_torque: Real, assists: &AssistState, dt: Real) -> Real {
        let spin = wheel_spin(&self.left, drive_torque).max(wheel_spin(&self.right, drive_torque));
        let overload = self.left.drive_overload.max(self.right.drive_overload);
        let grip = (1.0 - inverse_lerp(TRACTION_SLIP_START, TRACTION_SLIP_FULL, spin))
            .min(1.0 - inverse_lerp(TRACTION_OVERLOAD_START, TRACTION_OVERLOAD_FULL, overload));
        // A driver who asks to slide wants the wheels to spin: by the drift intent the control turns
        // from holding the wheels' grip to holding the drift angle.
        let target = lerp(grip, assists.drift_drive, assists.drift_intent);
        let rate = if target < self.traction_scale { TRACTION_CUT_RATE } else { TRACTION_RECOVER_RATE };
        self.traction_scale = move_towards(self.traction_scale, target, rate * dt);
        self.traction_scale
    }

    /// Limited-slip clutches: move torque from the faster wheel to the slower one.
    fn limit_slip(&self, left: &mut Real, right: &mut Real, drive_torque: Real, limited_slip: Real) {
        let direction = sign_pos(drive_torque);
        let difference =
            (self.left.turning_angular_velocity() - self.right.turning_angular_velocity()) * direction;
        let transfer = limited_slip
            * drive_torque.abs()
            * 0.5
            * clamp(difference / LIMITED_SLIP_FULL_DIFFERENCE, -1.0, 1.0);
        *left -= transfer * direction;
        *right += transfer * direction;
    }

    /// Traction brake: takes from the weak wheel the torque it cannot pass on,
    /// and returns the spin brakes for the left and the right wheel.
    fn apply_traction_brake(
        &mut self,
        left: &mut Real,
        right: &mut Real,
        wheel_inertia: Real,
        release: Real,
        traction: Real,
        dt: Real,
    ) -> (Real, Real) {
        let left_peak = self.left.peak_torque();
        let right_peak = self.right.peak_torque();
        let is_left_weak = left_peak < right_peak;
        let weak = if is_left_weak { &self.left } else { &self.right };
        let weak_torque = if is_left_weak { *left } else { *right }.abs();
        let strong_torque = if is_left_weak { *right } else { *left }.abs();
        let weak_peak = left_peak.min(right_peak);
        let strong_peak = left_peak.max(right_peak);

        let excess = (weak_torque - weak_peak).max(0.0);
        let strong_overload = if strong_peak > 0.0 { strong_torque / strong_peak } else { Real::INFINITY };
        // A strong wheel that breaks loose as well leaves nothing to gain by braking the weak one.
        let strength = (1.0 - inverse_lerp(1.0, SPIN_OVERLOAD, strong_overload)) * (1.0 - release) * traction;
        let is_ready = (weak_torque >= TRACTION_BRAKE_READY_SHARE * weak_peak || weak.has_own_spin) && strength > 0.0;
        let target = if is_ready { 1.0 } else { 0.0 };
        let rate =
            if target > self.traction_brake_level { TRACTION_BRAKE_BUILD_RATE } else { TRACTION_BRAKE_RELEASE_RATE };
        let level = move_towards(self.traction_brake_level, target, rate * dt);

        let mut spin_brakes = (0.0, 0.0);
        if weak.has_own_spin && weak.is_grounded {
            let spin = (weak.angular_velocity - weak.forward_speed / weak.radius).abs(); // rad/s
            let spin_brake = (weak.inertia + wheel_inertia) * spin / SPIN_STOP_TIME * strength * level;
            if is_left_weak {
                spin_brakes.0 = spin_brake;
            } else {
                spin_brakes.1 = spin_brake;
            }
        }

        self.traction_brake_level = level;
        self.traction_brake_torque = excess * strength * level;
        if self.traction_brake_torque > 0.0 {
            // Towards zero: it can take away the drive, never turn it into a push the other way.
            if is_left_weak {
                *left = move_towards(*left, 0.0, self.traction_brake_torque);
            } else {
                *right = move_towards(*right, 0.0, self.traction_brake_torque);
            }
        }
        spin_brakes
    }

    /// The axle's step: traction control, differential, traction brake, then both wheels.
    #[allow(clippy::too_many_arguments)]
    pub fn simulate(
        &mut self,
        physics: &mut dyn Physics,
        body: BodyHandle,
        mut drive_torque: Real,
        driveline_inertia: Real,
        brake_torque: Real,
        handbrake_torque: Real,
        assists: &AssistState,
        s: &AxleSettings,
        dt: Real,
    ) {
        if assists.traction > 0.0 {
            // Traction control: cut drive while wheels spin.
            drive_torque *= fade(1.0, self.update_traction_control(drive_torque, assists, dt), assists.traction);
        } else {
            self.traction_scale = 1.0;
        }

        // Open differential: equal torque on both wheels, a lifted wheel spins freely.
        let (mut left, mut right) = (drive_torque * 0.5, drive_torque * 0.5);
        let left_spins = self.left.has_own_spin;
        let right_spins = self.right.has_own_spin;
        if s.limited_slip > 0.0 && (left_spins || right_spins) {
            self.limit_slip(&mut left, &mut right, drive_torque, s.limited_slip);
        }

        // Behind an open differential the engine turns with the average of both wheels.
        let wheel_inertia = driveline_inertia * if left_spins && right_spins { 0.5 } else { 0.25 };

        self.traction_brake_torque = 0.0;
        let (mut left_spin_brake, mut right_spin_brake) = (0.0, 0.0);
        if assists.traction > 0.0 {
            (left_spin_brake, right_spin_brake) = self.apply_traction_brake(
                &mut left,
                &mut right,
                wheel_inertia,
                assists.traction_brake_release,
                assists.traction,
                dt,
            );
        } else {
            self.traction_brake_level = 0.0;
        }

        self.left.simulate(
            physics, body, left, wheel_inertia, brake_torque, handbrake_torque, left_spin_brake, assists, s,
            &self.tire, dt,
        );
        self.right.simulate(
            physics, body, right, wheel_inertia, brake_torque, handbrake_torque, right_spin_brake, assists, s,
            &self.tire, dt,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ackermann_of_the_default_coupe() {
        let (left, right) = ackermann_angles(1.0, 5.2, 2.77, 1.48);
        assert!((right - 31.8).abs() < 0.1, "inner {right}");
        assert!((left - 25.0).abs() < 0.1, "outer {left}");
        let (left, right) = ackermann_angles(0.5, 5.2, 2.77, 1.48);
        assert!((right - 16.0).abs() < 0.1 && (left - 14.0).abs() < 0.1);
        let (left, right) = ackermann_angles(-1.0, 5.2, 2.77, 1.48);
        assert!((left + 31.8).abs() < 0.1 && (right + 25.0).abs() < 0.1);
        assert_eq!(ackermann_angles(1.0, 5.2, 0.0, 1.48), (0.0, 0.0));
    }

    #[test]
    fn four_wheel_steering_counter_steers_the_rear() {
        // Turn centre at +0.125 m, between the axles.
        let (_, front_inner) = ackermann_angles(1.0, 5.2, 1.51 - 0.125, 1.48);
        let (rear_outer, rear_inner) = ackermann_angles(1.0, 5.2, -1.26 - 0.125, 1.48);
        assert!((front_inner - 17.3).abs() < 0.1);
        assert!((rear_inner + 17.3).abs() < 0.1 && (rear_outer + 13.1).abs() < 0.1);
    }
}
