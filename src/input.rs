//! What the driver – a player, a replay, an AI – asks of the vehicle, and the
//! input layer for keys: pedal ramps and the burnout combination.

use crate::math::*;
use crate::vehicle::Vehicle;

/// The input of one step. The vehicle clamps it first, so no assist has to check ranges.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct VehicleInput {
    /// −1…1, negative pushes backwards (reverse).
    pub throttle: Real,
    /// 0…1
    pub brake: Real,
    /// 0…1
    pub handbrake: Real,
    /// 0…1, asks the driven wheels to spin, as a line lock does.
    pub burnout: Real,
    /// −1 (full left) … 1 (full right), the curvature of the turn, not a wheel angle.
    pub steer: Real,
}

impl VehicleInput {
    pub fn clamped(self) -> VehicleInput {
        VehicleInput {
            throttle: clamp(self.throttle, -1.0, 1.0),
            brake: clamp01(self.brake),
            handbrake: clamp01(self.handbrake),
            burnout: clamp01(self.burnout),
            steer: clamp(self.steer, -1.0, 1.0),
        }
    }
}

/// 1/s until the vehicle pulls.
pub const CATCH_UP_RATE: Real = 5.0;
/// m/s²: from here the vehicle counts as pulling.
pub const PULLING_ACCELERATION: Real = 0.2;
/// s on top of where it pulls, up to 30 km/h …
pub const BUILD_UP_TIME: Real = 0.6;
/// … and at 80 km/h and above.
pub const BUILD_UP_TIME_FAST: Real = 1.6;
/// km/h up to which the throttle builds up in `BUILD_UP_TIME`.
pub const BUILD_UP_SLOW_SPEED: Real = 30.0;
/// km/h from which it takes `BUILD_UP_TIME_FAST`.
pub const BUILD_UP_FAST_SPEED: Real = 80.0;
/// s until the brake uses the tires' peak, at any speed.
pub const BRAKE_BUILD_UP_TIME: Real = 0.3;
/// m/s below which the brake is full at once, so the car holds on a slope.
pub const FULL_BRAKE_SPEED: Real = 2.0;
/// The throttle limit never backs off below this.
pub const MIN_THROTTLE_LIMIT: Real = 0.15;
/// The throttle limit grows back by this share per step at 50 Hz while the driven wheels grip.
pub const THROTTLE_LIMIT_RECOVERY: Real = 0.1;
/// m/s below which both pedals together ask for a burnout.
pub const BURNOUT_SPEED: Real = 10.0 / 3.6;
/// m/s of travel speed below which the brake key becomes reverse, and the accelerator the brake going backwards.
pub const REVERSE_SPEED: Real = 1.0;

/// What a keyboard or a pad's buttons give: switches, not pedals.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct DriverControls {
    /// 0…1; a key is 0 or 1, a trigger anything between.
    pub accelerator: Real,
    /// 0…1; brakes while travelling forwards, reverses from a standstill.
    pub brake: Real,
    /// 0…1
    pub handbrake: Real,
    /// −1…1. No ramp: steering reacts to the key directly.
    pub steer: Real,
}

/// The largest share of its peak torque – peak grip × load × radius – that a
/// driven wheel carried in the previous step.
pub fn drive_overload(vehicle: &Vehicle) -> Real {
    let mut overload: Real = 0.0;
    for (axle, s) in vehicle.axles.iter().zip(&vehicle.settings().axles) {
        if s.drive_share <= 0.0 {
            continue;
        }
        for wheel in axle.wheels() {
            if wheel.is_grounded {
                overload = overload.max(wheel.drive_torque_share());
            }
        }
    }
    overload
}

/// The pedal at which the braked wheels together get their peak torque.
pub fn brake_at_total_peak(vehicle: &Vehicle) -> Real {
    let settings = vehicle.settings();
    let (mut peak, mut full) = (0.0, 0.0);
    for (axle, s) in vehicle.axles.iter().zip(&settings.axles) {
        for wheel in axle.wheels() {
            peak += wheel.peak_torque();
            full += settings.max_brake_torque * s.brake_share;
        }
    }
    if full > 0.0 {
        clamp01(peak / full)
    } else {
        1.0
    }
}

/// The input layer in front of the vehicle for a keyboard driver: pedal ramps
/// that build up to what the tires pass on, the burnout combination, and the
/// brake key that reverses from a standstill.
///
/// An AI or a replay sets [`VehicleInput`] directly; a gamepad trigger is
/// passed through unchanged with [`KeyboardDriver::ramps`] off.
#[derive(Clone, Debug)]
pub struct KeyboardDriver {
    /// Pedal ramps on. Off, the pedals pass through as they are.
    pub ramps: bool,
    /// The brake key reverses near a standstill, and the accelerator brakes while rolling backwards.
    pub auto_reverse: bool,
    /// A burnout is on: asked for with both pedals near a standstill, lasts while the throttle stays down.
    pub is_burnout: bool,
    throttle: Real,
    pulling_throttle: Real,
    on_top_held: Real,
    throttle_limit: Real,
    brake_held: Real,
    previous_speed: Real,
    is_reversing: bool,
}

impl Default for KeyboardDriver {
    fn default() -> Self {
        KeyboardDriver {
            ramps: true,
            auto_reverse: true,
            is_burnout: false,
            throttle: 0.0,
            pulling_throttle: -1.0,
            on_top_held: 0.0,
            throttle_limit: 1.0,
            brake_held: 0.0,
            previous_speed: 0.0,
            is_reversing: false,
        }
    }
}

impl KeyboardDriver {
    pub fn new() -> Self {
        Self::default()
    }

    /// Forgets every ramp, as after a respawn.
    pub fn reset(&mut self) {
        *self = KeyboardDriver { ramps: self.ramps, auto_reverse: self.auto_reverse, ..Self::default() };
    }

    /// The throttle after the ramp and the limit, 0…1.
    pub fn throttle(&self) -> Real {
        self.throttle.min(self.throttle_limit)
    }

    /// Call once per physics step, before `vehicle.simulate`. Reads the
    /// vehicle's state of the previous step and returns the input for this one.
    pub fn update(&mut self, controls: DriverControls, vehicle: &Vehicle, dt: Real) -> VehicleInput {
        let accelerator = clamp01(controls.accelerator);
        let brake_pedal = clamp01(controls.brake);
        let travel_speed = vehicle.travel_speed;
        let speed = travel_speed.abs();
        let acceleration = if dt > 0.0 { (speed - self.previous_speed) / dt } else { 0.0 };
        self.previous_speed = speed;

        // Both pedals together near a standstill ask for a burnout. Then the driver may let go of
        // the brake: it lasts as long as the throttle stays down. Pressed again, the brake ends it.
        let was_burnout = self.is_burnout;
        if accelerator > 0.0 && brake_pedal > 0.0 && speed < BURNOUT_SPEED && !self.is_reversing {
            self.is_burnout = true;
        } else if accelerator <= 0.0 || (brake_pedal > 0.0 && was_burnout && speed >= BURNOUT_SPEED) {
            self.is_burnout = false;
        }

        // Which pedal drives and which brakes follows the direction of travel.
        if self.auto_reverse && !self.is_burnout {
            if self.is_reversing {
                if brake_pedal <= 0.0 && (accelerator > 0.0 || travel_speed > -REVERSE_SPEED) && travel_speed > -REVERSE_SPEED {
                    self.is_reversing = false;
                }
            } else if brake_pedal > 0.0 && accelerator <= 0.0 && travel_speed < REVERSE_SPEED {
                self.is_reversing = true;
            }
        } else {
            self.is_reversing = false;
        }
        let (drive_key, brake_key, direction) =
            if self.is_reversing { (brake_pedal, accelerator, -1.0) } else { (accelerator, brake_pedal, 1.0) };

        let mut input = VehicleInput {
            throttle: drive_key * direction,
            brake: brake_key,
            handbrake: clamp01(controls.handbrake),
            burnout: if self.is_burnout { 1.0 } else { 0.0 },
            steer: clamp(controls.steer, -1.0, 1.0),
        };
        if !self.ramps {
            return input;
        }

        // Throttle: catch up to where the vehicle pulls, then grow with the square of the time held.
        if drive_key > 0.0 {
            if self.pulling_throttle < 0.0 {
                self.throttle = move_towards(self.throttle, drive_key, CATCH_UP_RATE * dt);
                if acceleration >= PULLING_ACCELERATION || self.throttle >= drive_key {
                    self.pulling_throttle = self.throttle;
                }
            } else {
                self.on_top_held += dt;
                let build_up_time = lerp(
                    BUILD_UP_TIME,
                    BUILD_UP_TIME_FAST,
                    inverse_lerp(BUILD_UP_SLOW_SPEED, BUILD_UP_FAST_SPEED, ms_to_kmh(speed)),
                );
                let share = clamp01(self.on_top_held / build_up_time);
                self.throttle = lerp(self.pulling_throttle, drive_key, share * share); // gently at first
            }
            // The limit backs off past the driven tires' peak and grows back while they grip.
            let overload = drive_overload(vehicle);
            self.throttle_limit = if overload > 1.0 {
                (self.throttle_limit / overload).max(MIN_THROTTLE_LIMIT)
            } else {
                (self.throttle_limit * (1.0 + THROTTLE_LIMIT_RECOVERY).powf(dt * 50.0)).min(1.0)
            };
            // In a drift the driver asks for, the key is passed through: then spinning wheels are wanted.
            input.throttle =
                lerp(self.throttle.min(self.throttle_limit), drive_key, vehicle.drift_intent()) * direction;
        } else {
            // Released, it drops at once.
            self.throttle = 0.0;
            self.pulling_throttle = -1.0;
            self.on_top_held = 0.0;
            self.throttle_limit = 1.0;
        }

        // Brake: builds up to the pedal at which all braked wheels together grip with their peak.
        if brake_key > 0.0 && !self.is_burnout {
            self.brake_held += dt;
            let brake_share = clamp01(self.brake_held / BRAKE_BUILD_UP_TIME);
            input.brake = if speed < FULL_BRAKE_SPEED {
                brake_key
            } else if brake_share < 1.0 || vehicle.assists.brakes <= 0.0 {
                // Without anti-lock brakes nothing holds each wheel at its peak, so the ramp stays there.
                (brake_at_total_peak(vehicle) * brake_share).min(brake_key)
            } else {
                brake_key // then the anti-lock brakes hold each wheel
            };
        } else {
            self.brake_held = 0.0;
        }
        input
    }
}
