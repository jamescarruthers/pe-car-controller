//! The driving assists: steering, traction, drift and brakes, each with a
//! strength from 0 (off) to 1 (full).
//!
//! Every assist only takes away or lets go. It never steers, accelerates or
//! brakes by itself.

use crate::input::VehicleInput;
use crate::math::*;

/// How much the driving assists help, each 0 (off) … 1 (full).
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AssistSettings {
    /// Steer asks for no more than the tires can hold (or a tall vehicle before it tips); counter-steer stays free.
    pub steering: Real,
    /// Cuts drive torque while the driven wheels spin; brakes a single spinning wheel.
    pub traction: Real,
    /// Handbrake asks for a drift, not a spin; helps hold a drift the driver holds on purpose.
    pub drift: Real,
    /// Anti-lock: no wheel gets more brake torque than its tire passes on; the rear leaves grip for cornering.
    pub brakes: Real,
}

impl Default for AssistSettings {
    fn default() -> Self {
        Self::FULL
    }
}

impl AssistSettings {
    /// Full help: a keyboard driver.
    pub const FULL: AssistSettings = AssistSettings { steering: 1.0, traction: 1.0, drift: 1.0, brakes: 1.0 };
    /// No help: a driver with a wheel and pedals.
    pub const OFF: AssistSettings = AssistSettings { steering: 0.0, traction: 0.0, drift: 0.0, brakes: 0.0 };

    pub fn validate(&mut self) {
        self.steering = clamp01(self.steering);
        self.traction = clamp01(self.traction);
        self.drift = clamp01(self.drift);
        self.brakes = clamp01(self.brakes);
    }
}

/// What the driving assists ask of the axles in one step, worked out once by the vehicle.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct AssistState {
    /// 0…1, the driver asks to slide.
    pub drift_intent: Real,
    /// 0…1, how far the traction brake lets go for a slide.
    pub traction_brake_release: Real,
    /// 0…1, strength of traction control and traction brake.
    pub traction: Real,
    /// 0…1, strength of the anti-lock brakes.
    pub anti_lock: Real,
    /// 0…1, how far the brakes give way to cornering (rear only).
    pub cornering_brakes: Real,
    /// 0…1, share of drive torque the drift allows.
    pub drift_drive: Real,
    /// 0…1, how much side grip a spinning wheel keeps (rear only).
    pub drift_grip: Real,
}

impl AssistState {
    /// No assist does anything.
    pub const OFF: AssistState = AssistState {
        drift_intent: 0.0,
        traction_brake_release: 0.0,
        traction: 0.0,
        anti_lock: 0.0,
        cornering_brakes: 0.0,
        drift_drive: 1.0,
        drift_grip: 0.0,
    };
}

/// deg, 0…90, between the vehicle's axis and a local velocity, forwards or backwards.
pub fn slide_angle_of(v: Vec3) -> Real {
    v.x.abs().atan2(v.z.abs()) * RAD_TO_DEG
}

// --- Steering assist: the steer limit --------------------------------------

/// What a quick correction asks for; higher spun the car under full throttle.
pub const BASE_REACH: Real = 0.7;
pub const MAX_REACH: Real = 1.2;
/// Per second, while steer is held beyond the limit.
pub const REACH_GROWTH: Real = 1.5;
/// Per second, back to the base when it is not.
pub const REACH_DECAY: Real = 0.5;
/// Per second, following a rear that starts to slide.
pub const REACH_BACK: Real = 1.5;
/// Rear slip as a share of the peak: grip to spare up to here …
pub const REAR_GRIP: Real = 0.5;
/// … and no room left from here.
pub const REAR_SLIDING: Real = 1.1;
/// How strongly the wheels lead into the turn.
pub const LEAD: Real = 2.0;
/// m²/s²
pub const MIN_SPEED_SQUARED: Real = 1.0;
/// m/s, forwards: the lead only works above it.
pub const MIN_LEAD_SPEED: Real = 3.0;
/// Share of the static rollover threshold a tall vehicle's turn may ask for.
pub const ROLL_MARGIN: Real = 0.8;
/// The share of the steering assist that stays going backwards.
pub const REVERSE_STEERING_HELP: Real = 0.0;
/// m/s of travel speed backwards where the steering assist starts to fade …
pub const REVERSE_FADE_START: Real = 1.0;
/// … and where it is gone.
pub const REVERSE_FADE_END: Real = 3.0;

/// 1 forwards, `REVERSE_STEERING_HELP` backwards.
pub fn forward_share(travel_speed: Real) -> Real {
    lerp(1.0, REVERSE_STEERING_HELP, inverse_lerp(-REVERSE_FADE_START, -REVERSE_FADE_END, travel_speed))
}

/// The roll grip of a vehicle: 0.8 × the static rollover threshold if that is
/// below the tires' peak lateral grip, otherwise no limit (infinity).
pub fn roll_grip(narrowest_track: Real, center_of_mass_height: Real, lateral_peak_grip: Real) -> Real {
    let rollover_threshold = narrowest_track / (2.0 * center_of_mass_height.max(0.01));
    if rollover_threshold < lateral_peak_grip {
        ROLL_MARGIN * rollover_threshold
    } else {
        Real::INFINITY
    }
}

/// The steer that matches the grip limit: μ·g·R_min / v².
pub fn grip_steer(peak_grip: Real, gravity: Real, min_turn_radius: Real, speed: Real) -> Real {
    peak_grip * gravity * min_turn_radius / (speed * speed).max(MIN_SPEED_SQUARED)
}

/// The steer limit of the steering assist, at vehicle level: steer asks for no
/// more turn than the tires can hold, leads the wheels into the turn and eases
/// them off as the car yaws as fast as asked.
#[derive(Clone, Debug)]
pub struct SteerLimit {
    /// The share of the grip steer that steer may ask for, 0.7…1.2.
    pub reach: Real,
    /// Peak lateral grip of the weakest axle's tire, times the lowest surface grip under the wheels.
    pub peak_grip: Real,
    /// deg, the tires' peak slip angle.
    pub peak_slip_angle: Real,
    /// m, half the turning circle.
    pub min_turn_radius: Real,
    /// Lateral acceleration in g a tall vehicle's turn may ask for; infinity for a car.
    pub roll_grip: Real,
}

impl Default for SteerLimit {
    fn default() -> Self {
        SteerLimit { reach: BASE_REACH, peak_grip: 1.0, peak_slip_angle: 6.0, min_turn_radius: 5.2, roll_grip: Real::INFINITY }
    }
}

impl SteerLimit {
    pub fn reset(&mut self) {
        self.reach = BASE_REACH;
    }

    fn update_reach(&mut self, steer: Real, grip_steer: Real, rear_slip: Real, dt: Real) {
        let room = lerp(MAX_REACH, BASE_REACH, inverse_lerp(REAR_GRIP, REAR_SLIDING, rear_slip));
        let asks_more = steer.abs() > self.reach * grip_steer;

        let target = if asks_more { room } else { BASE_REACH };
        let rate = if target > self.reach {
            REACH_GROWTH
        } else if room < self.reach {
            REACH_BACK
        } else {
            REACH_DECAY
        };
        self.reach = clamp(move_towards(self.reach, target, rate * dt), BASE_REACH, MAX_REACH);
    }

    /// `velocity`: m/s, local, relative to the ground. `yaw_rate`: rad/s, positive turning right.
    /// `rear_slip_angle`: deg, the larger of the rear wheels in the previous step.
    /// `drift_intent`, `counter_steer`: 0…1, the assist lets go by these shares.
    /// `gravity`: m/s², the length of the physics engine's gravity.
    #[allow(clippy::too_many_arguments)]
    pub fn limit(
        &mut self,
        steer: Real,
        velocity: Vec3,
        yaw_rate: Real,
        rear_slip_angle: Real,
        drift_intent: Real,
        counter_steer: Real,
        gravity: Real,
        dt: Real,
    ) -> Real {
        let speed_squared = (velocity.x * velocity.x + velocity.z * velocity.z).max(MIN_SPEED_SQUARED);
        let grip_steer = self.peak_grip * gravity * self.min_turn_radius / speed_squared;
        let rear_slip = if self.peak_slip_angle > 0.0 { rear_slip_angle / self.peak_slip_angle } else { 0.0 };
        self.update_reach(steer, grip_steer, rear_slip, dt);

        let max_steer = self.reach * grip_steer;
        let mut limited = clamp(steer, -max_steer, max_steer);

        if velocity.z > MIN_LEAD_SPEED {
            let yawing_steer = yaw_rate * self.min_turn_radius / velocity.z;
            let led = limited + LEAD * (limited - yawing_steer);
            limited = if steer > 0.0 { clamp(led, 0.0, steer) } else { clamp(led, steer, 0.0) };
        }

        // Counter-steering and a slide the driver asks for stay free.
        limited = lerp(limited, steer, counter_steer);
        limited = lerp(limited, steer, drift_intent);

        // A tall vehicle tips over before its tires slide: no reach or lead past that, also in a slide.
        if self.roll_grip.is_finite() {
            let roll_steer = self.roll_grip * gravity * self.min_turn_radius / speed_squared;
            limited = clamp(limited, -roll_steer, roll_steer);
        }
        limited
    }
}

// --- Steering assist: the wheel limit --------------------------------------

/// m/s at the mount where the wheel limit starts to fade in …
pub const STEER_LIMIT_START_SPEED: Real = 1.0;
/// … and where it is full.
pub const STEER_LIMIT_FULL_SPEED: Real = 3.0;
/// deg across the car where the wheel limit starts to fade out …
pub const SIDEWAYS_START_ANGLE: Real = 75.0;
/// … and where it is gone.
pub const SIDEWAYS_ANGLE: Real = 90.0;

/// The wheel limit: holds a wheel's steer angle inside a window of the peak
/// slip angle around the line its mount travels along, and only towards straight.
///
/// `strength`: 0…1, the whole limit. `counter_steer_strength`: 0…1, the part
/// that holds back a wheel counter-steered past its line. `counter_steer_closing`:
/// deg the window closes ahead of a returning slide.
#[allow(clippy::too_many_arguments)]
pub fn limited_steer_angle(
    steer_angle: Real,
    local_mount: Vec3,
    max_slip_angle: Real,
    velocity: Vec3,
    angular_velocity: Vec3,
    center_of_mass: Vec3,
    strength: Real,
    counter_steer_strength: Real,
    counter_steer_closing: Real,
) -> Real {
    if steer_angle == 0.0 {
        return steer_angle;
    }

    let mount_velocity = velocity + angular_velocity.cross(local_mount - center_of_mass);
    let speed = hypot(mount_velocity.x, mount_velocity.z);

    // The line the mount travels along, forwards or backwards. In a slide it points out of the turn.
    let travel_angle = (mount_velocity.x * sign_pos(mount_velocity.z)).atan2(mount_velocity.z.abs()) * RAD_TO_DEG;

    let mut f = strength.max(counter_steer_strength);
    f *= inverse_lerp(STEER_LIMIT_START_SPEED, STEER_LIMIT_FULL_SPEED, speed)
        * inverse_lerp(SIDEWAYS_ANGLE, SIDEWAYS_START_ANGLE, travel_angle.abs());
    if f == 0.0 {
        return steer_angle;
    }

    // Coming back, the rear swings on past straight; the window closes ahead of it.
    let closing = counter_steer_closing * sign_pos(steer_angle);
    let low = travel_angle - max_slip_angle - closing;
    let high = travel_angle + max_slip_angle - closing;
    let mut limited = steer_angle.max(low).min(high);
    limited = if steer_angle > 0.0 { clamp(limited, 0.0, steer_angle) } else { clamp(limited, steer_angle, 0.0) };
    lerp(steer_angle, limited, f)
}

// --- Driver intent: drift intent, drift control, counter-steer ---------------

/// deg of rear slide over which the counter-steer share fades in.
pub const COUNTER_STEER_FADE_ANGLE: Real = 1.0;
/// s the counter-steer share lasts after the rear stops sliding.
pub const COUNTER_STEER_MEMORY: Real = 1.5;
/// deg between heading and travel where the counter-steer share fades out …
pub const SPINNING_ANGLE: Real = 75.0;
/// … gone here: the car goes backwards.
pub const BACKWARDS_ANGLE: Real = 90.0;

/// Per second: full after 0.3 s, a tap is a third.
pub const DRIFT_INTENT_RISE: Real = 3.3;
/// Per second, once the vehicle has stopped sliding.
pub const DRIFT_INTENT_FALL: Real = 1.0;
/// m²/s²; slower, the direction of travel is mostly noise.
pub const MIN_SLIDE_SPEED_SQUARED: Real = 1.0;

/// deg; below it the slide is being caught, not held.
pub const CONTROL_MIN_SLIDE: Real = 20.0;
/// deg, after the handbrake.
pub const HOLD_MIN_SLIDE: Real = 8.0;
/// Per second, after a handbrake pull or burnout.
pub const CONTROL_RISE_TRIGGERED: Real = 3.3;
/// Per second, without.
pub const CONTROL_RISE_UNTRIGGERED: Real = 1.0;
/// Per second.
pub const CONTROL_DROP: Real = 4.0;
/// On the throttle from here …
pub const CONTROL_THROTTLE: Real = 0.3;
/// … off it below here.
pub const LIFT_THROTTLE: Real = 0.15;

/// deg, hold angle without drift control …
pub const DRIFT_HOLD_ANGLE: Real = 45.0;
pub const DRIFT_MAX_ANGLE: Real = 60.0;
pub const DRIFT_DRIVE_FLOOR: Real = 0.2;
/// … and with it.
pub const CONTROLLED_HOLD_ANGLE: Real = 50.0;
pub const CONTROLLED_MAX_ANGLE: Real = 70.0;
pub const CONTROLLED_DRIVE_FLOOR: Real = 0.35;
/// s
pub const DRIFT_LOOK_AHEAD: Real = 0.15;

/// s the counter-steer window closes ahead of a returning slide.
pub const COUNTER_STEER_LEAD: Real = 0.1;
/// deg
pub const HOLD_SLIDE_ANGLE: Real = 40.0;
/// deg of closing per deg the slide is below the hold angle.
pub const HOLD_GAIN: Real = 1.5;
/// s
pub const HOLD_LOOK_AHEAD: Real = 0.1;

/// m/s where the handbrake limit starts.
pub const HANDBRAKE_LIMIT_START_SPEED: Real = 50.0 / 3.6;
/// m/s where it is full.
pub const HANDBRAKE_LIMIT_FULL_SPEED: Real = 80.0 / 3.6;
/// deg
pub const HANDBRAKE_CATCH_ANGLE: Real = 30.0;
/// deg below the catch angle where it starts letting go.
pub const HANDBRAKE_LET_GO_BAND: Real = 10.0;
/// s
pub const HANDBRAKE_LOOK_AHEAD: Real = 0.2;
/// s
pub const HANDBRAKE_LIMIT_HOLD_START: Real = 0.8;
/// s
pub const HANDBRAKE_LIMIT_HOLD_END: Real = 1.5;
/// Share of the roll grip from which a tall vehicle's handbrake goes back.
pub const ROLL_HANDBRAKE_FROM: Real = 0.6;

/// m/s up to which a burnout asks fully to slide.
pub const BURNOUT_SLIDE_SPEED: Real = 10.0 / 3.6;
/// m/s where that has faded out.
pub const BURNOUT_SLIDE_END_SPEED: Real = 20.0 / 3.6;
/// Share of the drive at the rear in an all-wheel-drive burnout.
pub const BURNOUT_REAR_SHARE: Real = 0.7;

/// How far a burnout asks to slide: fully while the brake holds the car, and
/// launched out of it fully up to 10 km/h, fading out at 20 km/h.
pub fn burnout_slide(input: &VehicleInput, speed: Real) -> Real {
    input.burnout * input.brake.max(inverse_lerp(BURNOUT_SLIDE_END_SPEED, BURNOUT_SLIDE_SPEED, speed))
}

/// The states read from the driver, from step to step: how far they ask to
/// slide, how much they show they hold the slide on purpose, whether they
/// counter-steer, and how long they hold the handbrake.
#[derive(Clone, Debug, PartialEq)]
pub struct DriverIntent {
    /// 0…1: how far the driver asks to slide.
    pub drift_intent: Real,
    /// 0…1: how much the driver shows they hold the slide on purpose.
    pub drift_control: Real,
    /// deg, the slide angle at the centre of mass.
    pub slide_angle: Real,
    /// deg, the slide angle of the step before.
    pub previous_slide_angle: Real,
    /// +1 or −1: the side the driver steered to while the rear slid that way.
    pub counter_steer_side: Real,
    /// 0…1: the rear counter-steer share with its memory.
    pub rear_counter_steered: Real,
    /// s the handbrake has been held.
    pub handbrake_held: Real,
    /// m/s when the handbrake was pulled.
    pub handbrake_speed: Real,
}

impl Default for DriverIntent {
    fn default() -> Self {
        DriverIntent {
            drift_intent: 0.0,
            drift_control: 0.0,
            slide_angle: 0.0,
            previous_slide_angle: 0.0,
            counter_steer_side: 1.0,
            rear_counter_steered: 0.0,
            handbrake_held: 0.0,
            handbrake_speed: 0.0,
        }
    }
}

impl DriverIntent {
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Stores the slide angle and returns the slide rate, deg/s, positive while the slide grows.
    pub fn update_slide(&mut self, local_velocity: Vec3, dt: Real) -> Real {
        self.slide_angle = slide_angle_of(local_velocity);
        let slide_rate = if dt > 0.0 { (self.slide_angle - self.previous_slide_angle) / dt } else { 0.0 };
        self.previous_slide_angle = self.slide_angle;
        slide_rate
    }

    /// Rises with the request, stays while the rear slides, falls once it has stopped.
    pub fn update_drift_intent(
        &mut self,
        slide_request: Real,
        local_velocity: Vec3,
        rear_slide_angle: Real,
        peak_slip_angle: Real,
        dt: Real,
    ) {
        if slide_request > 0.0 {
            self.drift_intent = move_towards(self.drift_intent, 1.0, DRIFT_INTENT_RISE * slide_request * dt);
            return;
        }

        let is_sliding = planar_speed_squared(local_velocity) > MIN_SLIDE_SPEED_SQUARED
            && rear_slide_angle >= peak_slip_angle;
        if !is_sliding {
            self.drift_intent = move_towards(self.drift_intent, 0.0, DRIFT_INTENT_FALL * dt);
        }
    }

    /// Builds while the car slides, the driver counter-steers and the throttle
    /// is on; drops at once on a brake, a lift or steering into a growing slide.
    #[allow(clippy::too_many_arguments)]
    pub fn update_drift_control(
        &mut self,
        input: &VehicleInput,
        local_velocity: Vec3,
        rear_velocity: Vec3,
        rear_slide_angle: Real,
        slide_rate: Real,
        drift_assist: Real,
        dt: Real,
    ) {
        let min_slide = lerp(CONTROL_MIN_SLIDE, HOLD_MIN_SLIDE, self.drift_intent * drift_assist);
        let is_sliding =
            planar_speed_squared(local_velocity) > MIN_SLIDE_SPEED_SQUARED && rear_slide_angle >= min_slide;
        // > 0: steering the way the rear slides (counter-steer), forwards or backwards.
        let towards_slide = input.steer * sign_pos(rear_velocity.x) * sign_pos(rear_velocity.z);
        let backs_off =
            input.brake > 0.1 || input.throttle < LIFT_THROTTLE || (towards_slide < -0.5 && slide_rate > 0.0);
        if !is_sliding || backs_off {
            self.drift_control = move_towards(self.drift_control, 0.0, CONTROL_DROP * dt);
            return;
        }

        if towards_slide > 0.5 && input.throttle >= CONTROL_THROTTLE {
            let rise = if self.drift_intent > 0.5 { CONTROL_RISE_TRIGGERED } else { CONTROL_RISE_UNTRIGGERED };
            self.drift_control = move_towards(self.drift_control, 1.0, rise * dt);
        }
    }

    /// The share 0…1 by which the driver counter-steers.
    /// `rear_counter_slide`: deg, the rear axle's slide angle towards the side steered to; 0 the other way.
    pub fn counter_steer_share(&mut self, steer: Real, rear_counter_slide: Real, local_velocity: Vec3, dt: Real) -> Real {
        let rear_share = inverse_lerp(0.0, COUNTER_STEER_FADE_ANGLE, rear_counter_slide);
        if rear_share > 0.0 {
            self.counter_steer_side = sign_pos(steer);
        }

        self.rear_counter_steered =
            rear_share.max(move_towards(self.rear_counter_steered, 0.0, dt / COUNTER_STEER_MEMORY));
        // 0 forwards, 180 backwards
        let heading = local_velocity.x.abs().atan2(local_velocity.z) * RAD_TO_DEG;
        let share = if steer * self.counter_steer_side > 0.0 { self.rear_counter_steered } else { 0.0 };
        share * inverse_lerp(BACKWARDS_ANGLE, SPINNING_ANGLE, heading)
    }

    /// The share of drive torque a drift leaves. `counter_steer`: 0…1, how far the driver counter-steers.
    pub fn drift_drive(&self, counter_steer: Real, local_velocity: Vec3, slide_rate: Real, drift_assist: Real) -> Real {
        if planar_speed_squared(local_velocity) < MIN_SLIDE_SPEED_SQUARED {
            return 1.0;
        }

        let slide = self.slide_angle + DRIFT_LOOK_AHEAD * slide_rate.max(0.0);
        let control = self.drift_control * drift_assist;
        let hold_angle = lerp(DRIFT_HOLD_ANGLE, CONTROLLED_HOLD_ANGLE, control);
        let max_angle = lerp(DRIFT_MAX_ANGLE, CONTROLLED_MAX_ANGLE, control);
        let floor = lerp(DRIFT_DRIVE_FLOOR, CONTROLLED_DRIVE_FLOOR, control);
        let share = lerp(1.0, floor, inverse_lerp(hold_angle, max_angle, slide));
        lerp(1.0, share, counter_steer)
    }

    /// deg the counter-steer window of the wheel limit closes: ahead of a
    /// returning slide, plus the drift hold that keeps a held drift sideways.
    #[allow(clippy::too_many_arguments)]
    pub fn counter_steer_closing(
        &self,
        counter_steer: Real,
        throttle: Real,
        rear_slide_angle: Real,
        slide_rate: Real,
        peak_slip_angle: Real,
        drift_assist: Real,
    ) -> Real {
        let mut closing = counter_steer * (-slide_rate).max(0.0) * COUNTER_STEER_LEAD;
        if counter_steer > 0.0 && drift_assist > 0.0 {
            let hold = self.drift_control
                * inverse_lerp(LIFT_THROTTLE, CONTROL_THROTTLE, throttle)
                * drift_assist
                * inverse_lerp(0.0, peak_slip_angle, rear_slide_angle);
            let slide_ahead = self.slide_angle + HOLD_LOOK_AHEAD * slide_rate.max(0.0);
            closing += counter_steer * hold * HOLD_GAIN * (HOLD_SLIDE_ANGLE - slide_ahead).max(0.0);
        }
        closing
    }

    /// The handbrake limit: at speed the handbrake lets go as the slide nears
    /// what counter-steering can still catch; on a tall vehicle also as the
    /// turn nears its rollover limit.
    #[allow(clippy::too_many_arguments)]
    pub fn limit_handbrake(
        &mut self,
        mut handbrake: Real,
        local_velocity: Vec3,
        yaw_rate: Real,
        slide_rate: Real,
        assists: &AssistSettings,
        roll_grip: Real,
        gravity: Real,
        dt: Real,
    ) -> Real {
        if handbrake <= 0.0 {
            self.handbrake_held = 0.0;
            return handbrake;
        }

        let speed = hypot(local_velocity.x, local_velocity.z);
        if self.handbrake_held == 0.0 {
            self.handbrake_speed = speed; // the speed of the pull
        }
        self.handbrake_held += dt;

        if assists.drift > 0.0 {
            let strength =
                inverse_lerp(HANDBRAKE_LIMIT_START_SPEED, HANDBRAKE_LIMIT_FULL_SPEED, self.handbrake_speed)
                    * (1.0 - inverse_lerp(HANDBRAKE_LIMIT_HOLD_START, HANDBRAKE_LIMIT_HOLD_END, self.handbrake_held))
                    * assists.drift;
            let slide = self.slide_angle + HANDBRAKE_LOOK_AHEAD * slide_rate.max(0.0);
            let share =
                1.0 - inverse_lerp(HANDBRAKE_CATCH_ANGLE - HANDBRAKE_LET_GO_BAND, HANDBRAKE_CATCH_ANGLE, slide);
            handbrake *= lerp(1.0, share, strength);
        }

        if assists.steering > 0.0 && roll_grip.is_finite() && gravity > 0.0 {
            let lateral = yaw_rate.abs() * speed / (roll_grip * gravity);
            handbrake *= lerp(1.0, 1.0 - inverse_lerp(ROLL_HANDBRAKE_FROM, 1.0, lateral), assists.steering);
        }

        handbrake
    }
}

#[inline]
fn planar_speed_squared(v: Vec3) -> Real {
    v.x * v.x + v.z * v.z
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grip_steer_of_the_default_coupe() {
        let at = |kmh: Real| grip_steer(1.05, 9.81, 5.2, kmh / 3.6);
        assert!((at(26.3) - 1.0).abs() < 0.02);
        assert!((at(50.0) - 0.28).abs() < 0.01);
        assert!((at(160.0) - 0.03).abs() < 0.005);
    }

    #[test]
    fn steer_limit_never_steers_further_or_across() {
        let mut limit = SteerLimit::default();
        let v = vec3(0.0, 0.0, 30.0);
        let out = limit.limit(1.0, v, 0.0, 0.0, 0.0, 0.0, 9.81, 0.02);
        assert!(out > 0.0 && out < 0.3, "{out}");
        // Yawing much faster than asked: eased off, but never to the other side.
        assert_eq!(limit.limit(1.0, v, 5.0, 0.0, 0.0, 0.0, 9.81, 0.02), 0.0);
        // Counter-steer and drift intent set it free.
        assert_eq!(limit.limit(1.0, v, 0.0, 0.0, 0.0, 1.0, 9.81, 0.02), 1.0);
        assert_eq!(limit.limit(-1.0, v, 0.0, 0.0, 1.0, 0.0, 9.81, 0.02), -1.0);
    }

    #[test]
    fn roll_grip_only_for_tall_vehicles() {
        assert!(roll_grip(1.48, 0.45, 1.05).is_infinite());
        assert!((roll_grip(1.8, 1.4, 0.89) - 0.8 * 1.8 / 2.8).abs() < 1e-5);
    }

    #[test]
    fn wheel_limit_window() {
        let com = vec3(0.0, 0.45, 0.125);
        let mount = vec3(0.74, 0.67, 1.51);
        // Straight at 20 m/s: 30° asked, 6° of slip angle allowed.
        let a = limited_steer_angle(30.0, mount, 6.0, vec3(0.0, 0.0, 20.0), Vec3::ZERO, com, 1.0, 0.0, 0.0);
        assert!((a - 6.0).abs() < 1e-3);
        // Standing: untouched.
        let b = limited_steer_angle(30.0, mount, 6.0, Vec3::ZERO, Vec3::ZERO, com, 1.0, 0.0, 0.0);
        assert_eq!(b, 30.0);
        // Sliding to the right at 20°: steering right (into the slide) is free up to 26°.
        let v = vec3(20.0 * (20.0 * DEG_TO_RAD).sin(), 0.0, 20.0 * (20.0 * DEG_TO_RAD).cos());
        let c = limited_steer_angle(25.0, mount, 6.0, v, Vec3::ZERO, com, 1.0, 0.0, 0.0);
        assert_eq!(c, 25.0);
    }

    #[test]
    fn drift_intent_rises_and_falls() {
        let mut d = DriverIntent::default();
        for _ in 0..15 {
            d.update_drift_intent(1.0, vec3(0.0, 0.0, 20.0), 0.0, 6.0, 0.02);
        }
        assert!((d.drift_intent - 0.99).abs() < 0.02);
        // Still sliding: it stays.
        d.update_drift_intent(0.0, vec3(5.0, 0.0, 20.0), 14.0, 6.0, 0.02);
        assert!(d.drift_intent > 0.98);
        for _ in 0..60 {
            d.update_drift_intent(0.0, vec3(0.0, 0.0, 20.0), 0.0, 6.0, 0.02);
        }
        assert_eq!(d.drift_intent, 0.0);
    }

    #[test]
    fn handbrake_lets_go_in_a_slide() {
        let mut d = DriverIntent { slide_angle: 30.0, ..Default::default() };
        let v = vec3(0.0, 0.0, 25.0);
        let out = d.limit_handbrake(1.0, v, 0.0, 0.0, &AssistSettings::FULL, Real::INFINITY, 9.81, 0.02);
        assert_eq!(out, 0.0);
        d.slide_angle = 10.0;
        let out = d.limit_handbrake(1.0, v, 0.0, 0.0, &AssistSettings::FULL, Real::INFINITY, 9.81, 0.02);
        assert_eq!(out, 1.0);
    }
}
