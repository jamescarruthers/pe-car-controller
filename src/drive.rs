//! The drive: a combustion engine with clutch and automatic gearbox, or an
//! electric motor with one reduction gear.
//!
//! Two streams: the velocity stream goes up from the wheels to the engine, the
//! torque stream comes down. The vehicle hands its drive the wheel speeds of
//! the previous step and gets one torque back.

use core::any::Any;
use core::fmt::Debug;

use crate::input::VehicleInput;
use crate::math::*;
use crate::settings::{EngineSettings, GearboxSettings, MotorSettings};

/// What a drive may read of its vehicle, worked out before the drive's step.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DriveContext {
    /// m/s the driver reads the direction of travel from; a slide with the tail swung round counts as forwards.
    pub travel_speed: Real,
    /// m/s along the car's forward axis relative to the ground, from the end of the previous step.
    pub speed_forward: Real,
    /// km/h, 0 = no limit.
    pub speed_limit: Real,
    /// A driven wheel touches the ground.
    pub has_driven_ground_contact: bool,
    /// rad/s: how fast the driven wheels actually turn. For gearbox speed and the clutch target.
    pub driven_wheel_speed: Real,
    /// rad/s: road speed while the wheels grip, their own spin while they spin or fly.
    /// For the engine speed with the clutch closed, and an electric motor.
    pub driven_turning_speed: Real,
    /// rad/s: how fast they would turn without slip, from the ground speed. For shifting.
    pub driven_rolling_speed: Real,
    /// 0…1: the driver asks to slide.
    pub drift_intent: Real,
    /// The smallest slip ratio at which a driven tire grips most.
    pub driven_peak_slip: Real,
}

/// What every drive provides. The vehicle calls `simulate` once per step,
/// after the wheel contacts and before the tire forces.
pub trait VehicleDrive: Debug + Any {
    /// Total drive torque at the driven wheels, N·m. Negative drives backwards.
    fn simulate(&mut self, vehicle: &DriveContext, input: &VehicleInput, dt: Real) -> Real;
    /// kg·m², engine and gearbox as the driven wheels feel them together in the current gear.
    fn inertia(&self) -> Real;
    /// Forget gear and engine speed, for a reset to standstill.
    fn reset_to_standstill(&mut self);
    /// Engine or motor speed, rpm, for a rev counter.
    fn rpm(&self) -> Real;
    /// −1 reverse, 1 first gear; 0 for a drive without gears.
    fn gear(&self) -> i32 {
        0
    }
    /// For reading a concrete drive back out of the vehicle.
    fn as_any(&self) -> &dyn Any;
    fn as_any_mut(&mut self) -> &mut dyn Any;
}

/// Throttle at which the clutch is fully closed.
pub const CLUTCH_CLOSED_THROTTLE: Real = 0.25;
/// rpm/s per N·m: the engine's own torque against a slipping clutch.
pub const REV_UP_RATE: Real = 11.0;
/// rpm/s towards gearbox speed under throttle.
pub const CLUTCH_PULL_RATE: Real = 900.0;
/// rpm/s: a rolling gearbox drags the engine along.
pub const COAST_RATE: Real = 2600.0;
/// rpm/s back to idle once the clutch opens.
pub const IDLE_RETURN_RATE: Real = 1800.0;
/// × idle: off throttle the clutch stays closed above this.
pub const CLUTCH_RELEASE_FACTOR: Real = 1.25;
/// × max rpm: engine braking reaches its full torque here.
pub const FULL_ENGINE_BRAKE_SHARE: Real = 0.9;
/// rpm below max rpm over which the limiter takes the torque back.
pub const LIMITER_BAND: Real = 250.0;
/// s between two automatic shifts, so the gearbox cannot hunt.
pub const SHIFT_DELAY: Real = 0.4;
/// m/s of travel speed below which the throttle may change direction.
pub const DIRECTION_CHANGE_SPEED: Real = 1.0;
/// km/h over the speed limit at which an electric motor brakes with all it has.
pub const LIMIT_HOLD_BAND: Real = 1.0;

/// How far the automatic clutch passes the engine's torque on, 0…1: closed from a quarter throttle.
pub fn clutch_share(throttle: Real) -> Real {
    clamp01(throttle / CLUTCH_CLOSED_THROTTLE)
}

/// A combustion engine with an automatic clutch and an automatic gearbox.
#[derive(Clone, Debug)]
pub struct CombustionDrive {
    engine: EngineSettings,
    gearbox: GearboxSettings,
    /// −1 for reverse, 1 for first gear. There is no neutral; the clutch takes that role.
    pub gear: i32,
    /// Engine speed, rpm.
    pub rpm: Real,
    /// The limiter is taking torque back; also tells the gearbox to shift up.
    pub is_at_limiter: bool,
    /// How far the clutch passed the torque on in the last step, 0…1.
    pub clutch: Real,
    /// N·m the engine gave at the crankshaft in the last step, after the limiter.
    pub engine_torque: Real,
    shift_timer: Real,
    picks_gear: bool,
}

impl Default for CombustionDrive {
    fn default() -> Self {
        Self::new(EngineSettings::default(), GearboxSettings::default())
    }
}

impl CombustionDrive {
    pub fn new(mut engine: EngineSettings, mut gearbox: GearboxSettings) -> Self {
        engine.validate();
        gearbox.validate();
        let rpm = engine.idle_rpm;
        CombustionDrive {
            engine,
            gearbox,
            gear: 1,
            rpm,
            is_at_limiter: false,
            clutch: 0.0,
            engine_torque: 0.0,
            shift_timer: 0.0,
            picks_gear: false,
        }
    }

    pub fn engine(&self) -> &EngineSettings {
        &self.engine
    }

    pub fn gearbox(&self) -> &GearboxSettings {
        &self.gearbox
    }

    /// Swaps the engine while driving. In the next step on the ground the gearbox picks the gear for the speed.
    pub fn set_engine(&mut self, mut engine: EngineSettings) {
        engine.validate();
        self.engine = engine;
        self.picks_gear = true;
    }

    /// Swaps the gearbox while driving, keeping the gear within the new number of gears.
    pub fn set_gearbox(&mut self, mut gearbox: GearboxSettings) {
        gearbox.validate();
        self.gearbox = gearbox;
        self.gear = self.gear.min(self.gearbox.gear_ratios.len() as i32);
        self.picks_gear = true;
    }

    /// Gear × final drive, negative in reverse.
    pub fn gear_ratio(&self) -> Real {
        self.gearbox.total_ratio(self.gear)
    }

    /// The rpm at the highest key of the torque curve, where the engine pulls hardest.
    pub fn launch_rpm(&self) -> Real {
        self.engine.peak_torque_rpm()
    }

    /// Negative throttle near a standstill selects reverse; positive throttle in reverse selects first gear again.
    pub fn select_direction(&mut self, travel_speed: Real, throttle: Real) {
        if throttle < 0.0 && self.gear > 0 && travel_speed < DIRECTION_CHANGE_SPEED {
            self.gear = -1;
        } else if throttle > 0.0 && self.gear < 0 && travel_speed > -DIRECTION_CHANGE_SPEED {
            self.gear = 1;
        }
    }

    /// The gear an automatic would be in after accelerating to this speed:
    /// the lowest gear that stays below the shift-up point.
    pub fn gear_for_speed(&self, rolling_speed: Real) -> i32 {
        let shift_up_rpm = self.gearbox.shift_up_rpm.min(self.engine.max_rpm);
        let wheel_rpm = rolling_speed.abs() * RAD_PER_SEC_TO_RPM;
        let g = &self.gearbox;
        let mut gear = 1;
        while (gear as usize) < g.gear_ratios.len()
            && wheel_rpm * g.gear_ratios[gear as usize - 1] * g.final_drive_ratio > shift_up_rpm
        {
            gear += 1;
        }
        gear
    }

    /// Shifts by the road speed of the driven wheels, not by how fast they actually turn.
    fn shift_automatically(&mut self, vehicle: &DriveContext, dt: Real) {
        self.shift_timer -= dt;
        if self.shift_timer > 0.0 || self.gear < 0 {
            return; // reverse has one gear
        }

        let road_rpm = (vehicle.driven_rolling_speed * self.gear_ratio()).abs() * RAD_PER_SEC_TO_RPM;
        let max_rpm = self.engine.max_rpm;

        // Slipping at the top of a gear, the wheels take the engine into the limiter before the road
        // reaches the shift-up point. Shift up there too – unless the driver asked for a slide.
        let is_held_by_limiter = self.is_at_limiter
            && vehicle.drift_intent <= 0.0
            && road_rpm * (1.0 + vehicle.driven_peak_slip) > max_rpm - LIMITER_BAND;

        let gear_count = self.gearbox.gear_ratios.len() as i32;
        if self.gear < gear_count && (road_rpm > self.gearbox.shift_up_rpm.min(max_rpm) || is_held_by_limiter) {
            self.gear += 1;
            self.shift_timer = SHIFT_DELAY;
        } else if road_rpm < self.gearbox.shift_down_rpm && self.gear > 1 {
            self.gear -= 1;
            self.shift_timer = SHIFT_DELAY;
        }
    }
}

impl VehicleDrive for CombustionDrive {
    fn simulate(&mut self, vehicle: &DriveContext, input: &VehicleInput, dt: Real) -> Real {
        self.select_direction(vehicle.travel_speed, input.throttle);
        if self.picks_gear && vehicle.has_driven_ground_contact {
            self.picks_gear = false;
            if self.gear > 0 {
                self.gear = self.gear_for_speed(vehicle.driven_rolling_speed);
            }
        }
        if vehicle.has_driven_ground_contact {
            self.shift_automatically(vehicle, dt); // never in the air
        }

        let ratio = self.gear_ratio(); // gear × final drive, negative in reverse
        let gearbox_rpm = vehicle.driven_wheel_speed * ratio * RAD_PER_SEC_TO_RPM;
        let gearbox_speed = gearbox_rpm.abs();
        let throttle = clamp01(input.throttle * sign(ratio));
        let (idle_rpm, max_rpm) = (self.engine.idle_rpm, self.engine.max_rpm);
        let clutch_release_rpm = idle_rpm * CLUTCH_RELEASE_FACTOR;

        self.rpm = clamp(self.rpm, idle_rpm, max_rpm);
        self.is_at_limiter = false;
        let mut throttle_torque = self.engine.torque_at(self.rpm) * throttle;
        let clutch = clutch_share(throttle);
        // Against the turning direction, so it also slows a car rolling backwards in a forward gear.
        let engine_brake = self.engine.engine_brake_torque
            * inverse_lerp(clutch_release_rpm, max_rpm * FULL_ENGINE_BRAKE_SHARE, gearbox_speed)
            * sign(gearbox_rpm);

        if throttle > 0.0 && clutch >= 1.0 {
            // Closed: slips at peak-torque rpm when moving off, then turns with the driven wheels.
            let wheel_rpm = (vehicle.driven_turning_speed * ratio * RAD_PER_SEC_TO_RPM).abs();
            self.rpm = wheel_rpm.max(self.launch_rpm());
            self.is_at_limiter = wheel_rpm > max_rpm - LIMITER_BAND;
            if self.is_at_limiter {
                throttle_torque *= inverse_lerp(max_rpm, max_rpm - LIMITER_BAND, wheel_rpm);
            }
        } else if throttle > 0.0 {
            self.rpm += throttle_torque * REV_UP_RATE * dt;
            self.rpm = move_towards(self.rpm, gearbox_speed.max(idle_rpm), clutch * CLUTCH_PULL_RATE * dt);
        } else if gearbox_speed > clutch_release_rpm {
            self.rpm = move_towards(self.rpm, gearbox_speed, COAST_RATE * dt);
        } else {
            self.rpm = move_towards(self.rpm, idle_rpm, IDLE_RETURN_RATE * dt);
        }

        self.rpm = clamp(self.rpm, idle_rpm, max_rpm);
        self.clutch = clutch;
        self.engine_torque = throttle_torque;
        (throttle_torque * clutch - engine_brake) * ratio
    }

    fn inertia(&self) -> Real {
        let ratio = self.gear_ratio();
        self.engine.inertia * ratio * ratio
    }

    fn reset_to_standstill(&mut self) {
        self.gear = 1;
        self.rpm = self.engine.idle_rpm;
        self.shift_timer = 0.0;
        self.is_at_limiter = false;
        self.clutch = 0.0;
        self.engine_torque = 0.0;
    }

    fn rpm(&self) -> Real {
        self.rpm
    }

    fn gear(&self) -> i32 {
        self.gear
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

/// An electric motor with one reduction gear: full torque from standstill,
/// constant power above the base speed, nothing above max rpm.
#[derive(Clone, Debug, Default)]
pub struct ElectricDrive {
    pub motor: MotorSettings,
    /// Motor speed, rpm.
    pub rpm: Real,
}

impl ElectricDrive {
    pub fn new(motor: MotorSettings) -> Self {
        ElectricDrive { motor, rpm: 0.0 }
    }

    /// Over the speed limit the motor brakes, from nothing at the limit to all it has 1 km/h over it.
    fn hold_speed_limit(&self, vehicle: &DriveContext, pull: Real, available: Real) -> Real {
        let limit = vehicle.speed_limit;
        let kmh = vehicle.speed_forward.abs() * 3.6;
        if limit <= 0.0 || kmh <= limit {
            return pull;
        }

        let along = sign(vehicle.speed_forward);
        let hold = -clamp01((kmh - limit) / LIMIT_HOLD_BAND) * available;
        along * (pull * along).min(hold) // a driver braking harder with the motor keeps that
    }
}

impl VehicleDrive for ElectricDrive {
    fn simulate(&mut self, vehicle: &DriveContext, input: &VehicleInput, _dt: Real) -> Real {
        let motor_speed = vehicle.driven_turning_speed.abs() * self.motor.gear_ratio; // rad/s
        self.rpm = motor_speed * RAD_PER_SEC_TO_RPM;

        // T = P / ω, capped by the max torque at low speed. The floor of 1 rad/s avoids dividing by zero at a standstill.
        let torque = self.motor.torque_at(motor_speed);
        let pull =
            if self.rpm >= self.motor.max_rpm { 0.0 } else { input.throttle * torque * self.motor.gear_ratio };
        self.hold_speed_limit(vehicle, pull, torque * self.motor.gear_ratio)
    }

    fn inertia(&self) -> Real {
        self.motor.inertia * self.motor.gear_ratio * self.motor.gear_ratio
    }

    fn reset_to_standstill(&mut self) {
        self.rpm = 0.0;
    }

    fn rpm(&self) -> Real {
        self.rpm
    }

    fn as_any(&self) -> &dyn Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
}

/// Drive force of all driven wheels together, N: F = T · i / r.
pub fn drive_force(engine_torque: Real, total_ratio: Real, wheel_radius: Real) -> Real {
    engine_torque * total_ratio / wheel_radius
}

/// Road speed without slip, m/s: v = ω_engine · r / i.
pub fn road_speed(engine_rpm: Real, total_ratio: Real, wheel_radius: Real) -> Real {
    engine_rpm * RPM_TO_RAD_PER_SEC * wheel_radius / total_ratio
}

#[cfg(test)]
mod tests {
    use super::*;

    fn context(wheel_speed: Real) -> DriveContext {
        DriveContext {
            travel_speed: wheel_speed * 0.35,
            speed_forward: wheel_speed * 0.35,
            has_driven_ground_contact: true,
            driven_wheel_speed: wheel_speed,
            driven_turning_speed: wheel_speed,
            driven_rolling_speed: wheel_speed,
            driven_peak_slip: 0.15,
            ..DriveContext::default()
        }
    }

    #[test]
    fn launch_slips_at_peak_torque() {
        let mut drive = CombustionDrive::default();
        let input = VehicleInput { throttle: 1.0, ..Default::default() };
        let mut torque = 0.0;
        for _ in 0..5 {
            torque = drive.simulate(&context(0.0), &input, 0.02);
        }
        assert!((drive.rpm - 3604.0).abs() < 1.0);
        assert!((torque - 320.0 * 14.935).abs() < 5.0, "{torque}");
        assert!((drive.inertia() - 44.6).abs() < 0.5);
    }

    #[test]
    fn table_of_speeds_per_gear() {
        let g = GearboxSettings::default();
        let kmh = |gear| road_speed(6500.0, g.total_ratio(gear), 0.35) * 3.6;
        assert!((kmh(1) - 57.0).abs() < 1.0);
        assert!((kmh(5) - 241.0).abs() < 1.5);
        assert!((drive_force(320.0, g.total_ratio(1), 0.35) - 13_700.0).abs() < 100.0);
    }

    #[test]
    fn shifts_by_road_speed_and_not_in_a_burnout() {
        let mut drive = CombustionDrive::default();
        let input = VehicleInput { throttle: 1.0, ..Default::default() };
        // Wheels spinning at 60 m/s tread speed over a standing road: no shift.
        let mut burnout = context(0.0);
        burnout.driven_wheel_speed = 170.0;
        burnout.driven_turning_speed = 170.0;
        burnout.drift_intent = 1.0;
        for _ in 0..100 {
            drive.simulate(&burnout, &input, 0.02);
        }
        assert_eq!(drive.gear, 1);
        assert!(drive.is_at_limiter);
        // Rolling at 30 m/s: up through the gears to third.
        for _ in 0..200 {
            drive.simulate(&context(30.0 / 0.35), &input, 0.02);
        }
        assert_eq!(drive.gear, 3);
        assert_eq!(drive.gear_for_speed(30.0 / 0.35), 3);
    }

    #[test]
    fn reverse_and_engine_braking_carry_the_sign() {
        let mut drive = CombustionDrive::default();
        let back = VehicleInput { throttle: -1.0, ..Default::default() };
        let torque = drive.simulate(&context(0.0), &back, 0.02);
        assert_eq!(drive.gear, -1);
        assert!(torque < 0.0);
        // Off throttle at 80 km/h in second gear: about 418 N·m against the motion.
        let mut drive = CombustionDrive { gear: 2, ..Default::default() };
        let mut ctx = context(22.22 / 0.35);
        ctx.has_driven_ground_contact = false; // keep the gear
        let torque = drive.simulate(&ctx, &VehicleInput::default(), 0.02);
        assert!((torque + 418.0).abs() < 8.0, "{torque}");
        // Rolling backwards in a forward gear, it still brakes.
        let mut ctx = context(-22.22 / 0.35);
        ctx.has_driven_ground_contact = false;
        assert!(drive.simulate(&ctx, &VehicleInput::default(), 0.02) > 0.0);
    }

    #[test]
    fn electric_motor_is_power_limited_above_base_speed() {
        let mut drive = ElectricDrive::default();
        let input = VehicleInput { throttle: 1.0, ..Default::default() };
        assert!((drive.simulate(&context(0.0), &input, 0.02) - 2700.0).abs() < 1e-2);
        let fast = drive.simulate(&context(1000.0 / 9.0), &input, 0.02);
        assert!((fast - 150.0 * 9.0).abs() < 1.0);
        assert_eq!(drive.simulate(&context(16100.0 * RPM_TO_RAD_PER_SEC / 9.0), &input, 0.02), 0.0);
        assert!((drive.inertia() - 4.05).abs() < 1e-3);
        // Over the limit it brakes, also with the throttle down.
        let mut ctx = context(25.0 / 0.35);
        ctx.speed_limit = 60.0;
        assert!(drive.simulate(&ctx, &input, 0.02) < 0.0);
    }
}
