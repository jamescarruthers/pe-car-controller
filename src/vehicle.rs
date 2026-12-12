//! The vehicle: the one function that runs every physics step, with every
//! part in the order it runs.

use crate::assists::*;
use crate::axle::Axle;
use crate::drive::{DriveContext, VehicleDrive};
use crate::input::VehicleInput;
use crate::math::*;
use crate::physics::{BodyHandle, Physics};
use crate::settings::VehicleSettings;
use crate::wheel::Wheel;

/// Density of air, kg/m³.
pub const AIR_DENSITY: Real = 1.225;
/// km/h below the limit where the drive starts to fade.
pub const SPEED_LIMIT_BAND: Real = 2.0;
/// m/s: slower, moving backwards is a reverse or a roll.
pub const SLIDE_SPEED: Real = 2.0;
/// tan 30°: further off the axis than this, moving backwards is a slide.
pub const BACKWARDS_TOLERANCE: Real = 0.577;

/// Air drag on a body: F = −½·ρ·CdA·|v|·v, against the motion in any direction.
pub fn air_drag(velocity: Vec3, drag_area: Real) -> Vec3 {
    velocity * (-0.5 * AIR_DENSITY * drag_area * velocity.length())
}

/// What one step worked out, for gauges, tests and debugging.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct StepReport {
    /// The clamped input the step used.
    pub input: VehicleInput,
    /// The steer after the steer limit, −1…1.
    pub steer: Real,
    /// The handbrake after the handbrake limit, 0…1.
    pub handbrake: Real,
    /// N·m at the driven wheels, after the speed limit.
    pub drive_torque: Real,
    /// 0…1: how far the driver counter-steers.
    pub counter_steer: Real,
    /// deg, the slide angle at the rear axle.
    pub rear_slide_angle: Real,
    /// deg/s, positive while the slide grows.
    pub slide_rate: Real,
    /// m/s, local, relative to the ground.
    pub local_velocity: Vec3,
    /// rad/s, local.
    pub local_angular_velocity: Vec3,
    /// What the assists asked of the rear axles.
    pub rear_assists: AssistState,
    /// What the assists asked of the front axles.
    pub front_assists: AssistState,
}

/// A raycast vehicle on one rigid body.
///
/// Set [`Vehicle::input`], call [`Vehicle::simulate`] in the physics engine's
/// fixed step, then let the engine take its step. Call
/// [`Vehicle::update_visuals`] once per rendered frame.
#[derive(Debug)]
pub struct Vehicle {
    /// The rigid body the vehicle pushes.
    pub body: BodyHandle,
    /// How much the driving assists help.
    pub assists: AssistSettings,
    /// What the driver asks for; set before each step.
    pub input: VehicleInput,
    /// One per entry of `settings().axles`, in the same order.
    pub axles: Vec<Axle>,
    /// A combustion engine, an electric motor, or none: a cart, a trailer, a soapbox.
    pub drive: Option<Box<dyn VehicleDrive>>,
    /// The states read from the driver.
    pub intent: DriverIntent,
    /// The steer limit of the steering assist.
    pub steer_limit: SteerLimit,
    /// m/s of the ground under the wheels, averaged, from the end of the previous step.
    pub ground_velocity: Vec3,
    /// m/s along the car's axis relative to the ground.
    pub speed_forward: Real,
    /// m/s the driver reads the direction of travel from: the same, except
    /// that a car sliding with its tail swung round counts as going forwards.
    pub travel_speed: Real,
    /// 0…1: how far an all-wheel drive moves its split to the rear in a burnout.
    pub burnout_to_rear: Real,
    /// What the last step worked out.
    pub report: StepReport,
    settings: VehicleSettings,
    drive_share_total: Real,
    rear_drive_share_total: Real,
    has_driven_front_axle: bool,
    has_driven_rear_axle: bool,
    rear_axle_position: Real,
    peak_slip_angle: Real,
    lateral_peak_grip: Real,
    roll_grip: Real,
}

impl Vehicle {
    /// The vehicle simulates on its own copy of the settings.
    pub fn new(body: BodyHandle, settings: VehicleSettings, drive: Option<Box<dyn VehicleDrive>>) -> Self {
        let mut vehicle = Vehicle {
            body,
            assists: AssistSettings::default(),
            input: VehicleInput::default(),
            axles: Vec::new(),
            drive,
            intent: DriverIntent::default(),
            steer_limit: SteerLimit::default(),
            ground_velocity: Vec3::ZERO,
            speed_forward: 0.0,
            travel_speed: 0.0,
            burnout_to_rear: 0.0,
            report: StepReport::default(),
            settings,
            drive_share_total: 0.0,
            rear_drive_share_total: 0.0,
            has_driven_front_axle: false,
            has_driven_rear_axle: false,
            rear_axle_position: 0.0,
            peak_slip_angle: 6.0,
            lateral_peak_grip: 1.0,
            roll_grip: Real::INFINITY,
        };
        vehicle.rebuild();
        vehicle
    }

    pub fn settings(&self) -> &VehicleSettings {
        &self.settings
    }

    /// Changes settings while driving – a tune, a wheel size, a tire – and
    /// takes them over. Wheels keep their spin; a new radius keeps the tread speed.
    pub fn update_settings(&mut self, change: impl FnOnce(&mut VehicleSettings)) {
        change(&mut self.settings);
        self.rebuild();
    }

    /// Replaces all settings.
    pub fn set_settings(&mut self, settings: VehicleSettings) {
        self.settings = settings;
        self.rebuild();
    }

    /// Everything that follows from the settings alone, worked out once.
    fn rebuild(&mut self) {
        self.settings.validate();
        self.assists.validate();
        let s = &self.settings;

        // Which axle is the rear? Every axle behind the centre of mass. If all are ahead of it, the rearmost one.
        let rearmost = s.axles.iter().map(|a| a.position).fold(Real::INFINITY, Real::min);
        let any_behind = s.axles.iter().any(|a| a.position < s.center_of_mass.z);
        let is_rear =
            |position: Real| if any_behind { position < s.center_of_mass.z } else { position == rearmost };

        self.axles.truncate(s.axles.len());
        for (i, axle_settings) in s.axles.iter().enumerate() {
            let rear = is_rear(axle_settings.position);
            match self.axles.get_mut(i) {
                Some(axle) => axle.apply_settings(axle_settings, rear),
                None => self.axles.push(Axle::new(axle_settings, rear)),
            }
        }

        self.drive_share_total = 0.0;
        self.rear_drive_share_total = 0.0;
        self.has_driven_front_axle = false;
        self.has_driven_rear_axle = false;
        self.lateral_peak_grip = Real::INFINITY;
        self.peak_slip_angle = Real::INFINITY;
        let mut rear_peak_slip_angle = Real::INFINITY;
        for (axle, a) in self.axles.iter().zip(&s.axles) {
            self.drive_share_total += a.drive_share;
            if a.drive_share > 0.0 {
                if axle.is_rear {
                    self.rear_drive_share_total += a.drive_share;
                    self.has_driven_rear_axle = true;
                } else {
                    self.has_driven_front_axle = true;
                }
            }
            self.lateral_peak_grip = self.lateral_peak_grip.min(axle.tire.lateral_peak_grip);
            self.peak_slip_angle = self.peak_slip_angle.min(axle.tire.peak_slip_angle);
            if axle.is_rear {
                rear_peak_slip_angle = rear_peak_slip_angle.min(axle.tire.peak_slip_angle);
            }
        }
        if rear_peak_slip_angle.is_finite() {
            self.peak_slip_angle = rear_peak_slip_angle; // slides are read at the rear axle
        }
        if s.axles.is_empty() {
            self.lateral_peak_grip = 1.0;
            self.peak_slip_angle = 6.0;
        }
        self.rear_axle_position = if s.axles.is_empty() { 0.0 } else { rearmost };

        let narrowest_track = s.axles.iter().map(|a| a.track_width).fold(Real::INFINITY, Real::min);
        self.roll_grip = if s.axles.is_empty() {
            Real::INFINITY
        } else {
            roll_grip(narrowest_track, s.center_of_mass.y, self.lateral_peak_grip)
        };

        self.steer_limit.peak_grip = self.lateral_peak_grip;
        self.steer_limit.peak_slip_angle = self.peak_slip_angle;
        self.steer_limit.min_turn_radius = s.min_turn_radius();
        self.steer_limit.roll_grip = self.roll_grip;
    }

    /// All wheels, axle by axle, left before right.
    pub fn wheels(&self) -> impl Iterator<Item = &Wheel> {
        self.axles.iter().flat_map(|axle| [&axle.left, &axle.right])
    }

    /// 0…1: how far the driver asks to slide.
    pub fn drift_intent(&self) -> Real {
        self.intent.drift_intent
    }

    /// 0…1: how much the driver shows they hold the slide on purpose.
    pub fn drift_control(&self) -> Real {
        self.intent.drift_control
    }

    /// deg, 0…90: the angle between where the car points and where it travels.
    pub fn slide_angle(&self) -> Real {
        self.intent.slide_angle
    }

    /// deg, the tires' peak slip angle, at the rear axle.
    pub fn peak_slip_angle(&self) -> Real {
        self.peak_slip_angle
    }

    /// Lateral acceleration in g a tall vehicle's turn may ask for; infinity for a vehicle that slides first.
    pub fn roll_grip(&self) -> Real {
        self.roll_grip
    }

    /// km/h along the car's axis, negative in reverse.
    pub fn speed_kmh(&self) -> Real {
        self.speed_forward * MS_TO_KMH
    }

    /// Engine or motor speed, rpm; 0 without a drive.
    pub fn rpm(&self) -> Real {
        self.drive.as_ref().map_or(0.0, |d| d.rpm())
    }

    /// −1 reverse, 1 first gear; 0 without gears.
    pub fn gear(&self) -> i32 {
        self.drive.as_ref().map_or(0, |d| d.gear())
    }

    /// The drive as its concrete type, e.g. `vehicle.drive_as::<CombustionDrive>()`.
    pub fn drive_as<T: VehicleDrive>(&self) -> Option<&T> {
        self.drive.as_ref().and_then(|d| d.as_any().downcast_ref())
    }

    /// The drive as its concrete type, mutable – to swap an engine or a gearbox while driving.
    pub fn drive_as_mut<T: VehicleDrive>(&mut self) -> Option<&mut T> {
        self.drive.as_mut().and_then(|d| d.as_any_mut().downcast_mut())
    }

    /// A driven wheel touches the ground.
    pub fn has_driven_ground_contact(&self) -> bool {
        self.axles
            .iter()
            .zip(&self.settings.axles)
            .any(|(axle, s)| s.drive_share > 0.0 && (axle.left.is_grounded || axle.right.is_grounded))
    }

    /// Average over the driven wheels, weighted by each axle's drive share.
    fn driven_average(&self, of: impl Fn(&Wheel) -> Real) -> Real {
        if self.drive_share_total <= 0.0 {
            return 0.0;
        }
        let mut sum = 0.0;
        for (axle, s) in self.axles.iter().zip(&self.settings.axles) {
            if s.drive_share > 0.0 {
                sum += s.drive_share * 0.5 * (of(&axle.left) + of(&axle.right));
            }
        }
        sum / self.drive_share_total
    }

    /// rad/s: how fast the driven wheels actually turn.
    pub fn driven_wheel_speed(&self) -> Real {
        self.driven_average(|w| w.angular_velocity)
    }

    /// rad/s: road speed while the driven wheels grip, their own spin while they spin or fly.
    pub fn driven_turning_speed(&self) -> Real {
        self.driven_average(Wheel::turning_angular_velocity)
    }

    /// rad/s: how fast the driven wheels would turn without slip, from the ground speed.
    pub fn driven_rolling_speed(&self) -> Real {
        self.driven_average(|w| w.forward_speed / w.radius)
    }

    /// The smallest slip ratio at which a driven tire grips most.
    pub fn driven_peak_slip(&self) -> Real {
        let mut peak_slip: Real = 1.0;
        for s in &self.settings.axles {
            if s.drive_share > 0.0 {
                peak_slip = peak_slip.min(s.tire.longitudinal.peak_time());
            }
        }
        peak_slip
    }

    /// deg, the larger slip angle of the rear wheels in the previous step.
    pub fn rear_slip_angle(&self) -> Real {
        let mut angle: Real = 0.0;
        for axle in self.axles.iter().filter(|a| a.is_rear) {
            for wheel in axle.wheels() {
                if wheel.is_grounded {
                    angle = angle.max(wheel.slip_angle_deg);
                }
            }
        }
        angle
    }

    /// The lowest surface grip under the wheels on the ground; 1 with every wheel in the air.
    pub fn lowest_surface_grip(&self) -> Real {
        self.wheels().filter(|w| w.is_grounded).map(|w| w.surface_grip).reduce(Real::min).unwrap_or(1.0)
    }

    /// An axle's drive share; in an all-wheel-drive burnout shifted towards the burnout split, keeping the total.
    fn drive_weight(&self, share: Real, is_rear: bool) -> Real {
        if self.burnout_to_rear <= 0.0 {
            return share;
        }
        let axles_share =
            if is_rear { self.rear_drive_share_total } else { self.drive_share_total - self.rear_drive_share_total };
        if axles_share <= 0.0 {
            return share;
        }
        let burnout_share = share / axles_share
            * self.drive_share_total
            * if is_rear { BURNOUT_REAR_SHARE } else { 1.0 - BURNOUT_REAR_SHARE };
        lerp(share, burnout_share, self.burnout_to_rear)
    }

    /// The whole physics step. Call it once per fixed step, before the physics engine integrates.
    pub fn simulate(&mut self, physics: &mut dyn Physics, dt: Real) {
        if dt <= 0.0 {
            return;
        }
        self.assists.validate();
        let body = self.body;

        // 1. Input and a snapshot of the body. Forces added below act only after this step.
        let input = self.input.clamped();
        let position = physics.position(body);
        let rotation = physics.rotation(body);
        let velocity = physics.velocity(body);
        let center_of_mass = physics.center_of_mass(body);
        let gravity = physics.gravity().length();

        // 2. Velocities in the vehicle's frame, relative to the ground of the previous step, as the tires see it.
        let to_local = rotation.inverse();
        let local_velocity = to_local.rotate(velocity - self.ground_velocity);
        let local_angular_velocity = to_local.rotate(physics.angular_velocity(body));
        let rear_velocity = local_velocity
            + local_angular_velocity.cross(vec3(0.0, 0.0, self.rear_axle_position) - center_of_mass);
        let slide_rate = self.intent.update_slide(local_velocity, dt); // deg/s
        let slide_angle = self.intent.slide_angle;
        let rear_slide_angle = slide_angle_of(rear_velocity);

        // 3. What the driver wants (drift assist, burnout, counter-steer).
        let speed = hypot(local_velocity.x, local_velocity.z);
        let slide_request = input.handbrake.max(burnout_slide(&input, speed));
        let peak_slip_angle = self.peak_slip_angle;
        let drift_assist = self.assists.drift;
        self.intent.update_drift_intent(slide_request, local_velocity, rear_slide_angle, peak_slip_angle, dt);
        self.intent.update_drift_control(
            &input, local_velocity, rear_velocity, rear_slide_angle, slide_rate, drift_assist, dt,
        );
        let rear_counter_slide =
            if input.steer * rear_velocity.x * rear_velocity.z > 0.0 { rear_slide_angle } else { 0.0 };
        let counter_steer = self.intent.counter_steer_share(input.steer, rear_counter_slide, local_velocity, dt);
        let drift_intent = self.intent.drift_intent;

        // 4a. Steering assist on the input: 1 forwards, fading out going backwards.
        let steering = self.assists.steering * forward_share(self.travel_speed);
        let mut steer = input.steer;
        if steering > 0.0 {
            // Counter-steering stays free once the car slides as far as the tires grip.
            let free_counter_steer = counter_steer
                * inverse_lerp(0.5 * peak_slip_angle, peak_slip_angle, rear_counter_slide.max(slide_angle));
            self.steer_limit.peak_grip = self.lateral_peak_grip * self.lowest_surface_grip();
            let rear_slip_angle = self.rear_slip_angle();
            let limited = self.steer_limit.limit(
                steer, local_velocity, local_angular_velocity.y, rear_slip_angle, drift_intent,
                free_counter_steer, gravity, dt,
            );
            steer = fade(steer, limited, steering);
        }

        let min_turn_radius = self.settings.min_turn_radius();
        let turn_center = self.settings.turn_center;
        let closing = if steering > 0.0 {
            self.intent.counter_steer_closing(
                counter_steer, input.throttle, rear_slide_angle, slide_rate, peak_slip_angle, drift_assist,
            )
        } else {
            0.0
        };
        for (axle, s) in self.axles.iter_mut().zip(&self.settings.axles) {
            // 4b. Ackermann angles, then the per-wheel limit.
            axle.steer(steer, min_turn_radius, turn_center, s);
            if steering > 0.0 {
                axle.limit_steer(
                    local_velocity, local_angular_velocity, center_of_mass,
                    (1.0 - drift_intent) * steering, counter_steer * steering, closing,
                );
            }
            // 4c. Rays, springs, dampers, anti-roll bar – with the steer angles just set.
            axle.update_contacts(physics, body, position, rotation, s);
        }

        // 5. Handbrake limit.
        let handbrake = self.intent.limit_handbrake(
            input.handbrake, local_velocity, local_angular_velocity.y, slide_rate, &self.assists,
            self.roll_grip, gravity, dt,
        );

        // 6. Drive torque. The drive sees the wheel speeds of the previous step.
        self.burnout_to_rear =
            if self.has_driven_front_axle && self.has_driven_rear_axle { input.burnout * drift_intent } else { 0.0 };
        let context = DriveContext {
            travel_speed: self.travel_speed,
            speed_forward: self.speed_forward,
            speed_limit: self.settings.speed_limit,
            has_driven_ground_contact: self.has_driven_ground_contact(),
            driven_wheel_speed: self.driven_wheel_speed(),
            driven_turning_speed: self.driven_turning_speed(),
            driven_rolling_speed: self.driven_rolling_speed(),
            drift_intent,
            driven_peak_slip: self.driven_peak_slip(),
        };
        let mut drive_torque = match self.drive.as_mut() {
            Some(drive) => drive.simulate(&context, &input, dt),
            None => 0.0,
        };
        let speed_limit = self.settings.speed_limit;
        if speed_limit > 0.0 && drive_torque * self.speed_forward > 0.0 {
            // As an engine control unit cuts fuel: only the push the way the car travels, engine braking stays.
            let kmh = self.speed_forward.abs() * 3.6;
            drive_torque *= inverse_lerp(speed_limit, speed_limit - SPEED_LIMIT_BAND, kmh);
        }
        let driveline_inertia = self.drive.as_ref().map_or(0.0, |d| d.inertia());

        // 7. What the assists ask of the axles in this step.
        let assists = self.assists;
        let cornering_brakes = (1.0 - drift_intent) * assists.brakes;
        let drift_drive = if drift_assist > 0.0 && !self.has_driven_front_axle && input.throttle != 0.0 {
            let share =
                self.intent.drift_drive(input.steer.abs() * counter_steer, local_velocity, slide_rate, drift_assist);
            fade(1.0, share, drift_assist)
        } else {
            1.0
        };
        let drift_grip = self.intent.drift_control * drift_assist;
        // In the burnout of an all-wheel drive the front keeps its traction brake.
        let front_release = drift_intent * (1.0 - self.burnout_to_rear);
        let rear_assists = AssistState {
            drift_intent,
            traction_brake_release: drift_intent,
            traction: assists.traction,
            anti_lock: assists.brakes,
            cornering_brakes,
            drift_drive,
            drift_grip,
        };
        let front_assists = AssistState {
            drift_intent,
            traction_brake_release: front_release,
            traction: assists.traction,
            anti_lock: assists.brakes,
            cornering_brakes: 0.0,
            drift_drive,
            drift_grip: 0.0,
        };

        // 8. Per axle: torque split, brakes, then traction control, differential and every wheel's tire.
        let max_brake_torque = self.settings.max_brake_torque;
        let max_handbrake_torque = self.settings.max_handbrake_torque;
        for i in 0..self.axles.len() {
            let s = &self.settings.axles[i];
            let is_rear = self.axles[i].is_rear;
            let mut drive_share = if self.drive_share_total > 0.0 { s.drive_share / self.drive_share_total } else { 0.0 };
            if self.burnout_to_rear > 0.0 {
                drive_share = self.drive_weight(s.drive_share, is_rear) / self.drive_share_total;
            }
            let axle_torque = drive_torque * drive_share;

            // A burnout spins the driven rear – or with front-wheel drive the front – and the brakes hold the rest.
            let spins_in_burnout = s.drive_share > 0.0 && (is_rear || !self.has_driven_rear_axle);
            let brake = if spins_in_burnout { input.brake * (1.0 - input.burnout) } else { input.brake };
            let brake_torque = max_brake_torque * brake * s.brake_share;
            let handbrake_torque = max_handbrake_torque * handbrake * s.handbrake_share;

            let axle_assists = if is_rear { &rear_assists } else { &front_assists };
            self.axles[i].simulate(
                physics, body, axle_torque, driveline_inertia * drive_share, brake_torque, handbrake_torque,
                axle_assists, s, dt,
            );
        }

        // 9. Air drag on the body, at the centre of mass, against the world: the air does not move with a ferry.
        if self.settings.drag_area > 0.0 {
            let world_center_of_mass = position + rotation.rotate(center_of_mass);
            physics.add_force_at_position(body, air_drag(velocity, self.settings.drag_area), world_center_of_mass);
        }

        // 10. For the next step: the ground's velocity and the speed over it.
        self.update_speed(rotation, velocity);

        self.report = StepReport {
            input,
            steer,
            handbrake,
            drive_torque,
            counter_steer,
            rear_slide_angle,
            slide_rate,
            local_velocity,
            local_angular_velocity,
            rear_assists,
            front_assists,
        };
    }

    fn update_speed(&mut self, rotation: Quat, velocity: Vec3) {
        let mut sum = Vec3::ZERO;
        let mut grounded = 0;
        for wheel in self.axles.iter().flat_map(|axle| [&axle.left, &axle.right]) {
            if wheel.is_grounded {
                sum += wheel.ground_velocity;
                grounded += 1;
            }
        }
        self.ground_velocity = if grounded > 0 { sum * (1.0 / grounded as Real) } else { Vec3::ZERO };
        let relative = velocity - self.ground_velocity;
        self.speed_forward = relative.dot(rotation.rotate(Vec3::FORWARD));
        self.travel_speed = self.speed_forward;
        if self.speed_forward < 0.0 {
            let sideways = relative.dot(rotation.rotate(Vec3::RIGHT));
            let planar = hypot(self.speed_forward, sideways);
            // Backwards fast and well off the axis: a slide with the tail swung round, not a reverse.
            if planar >= SLIDE_SPEED && sideways.abs() > -self.speed_forward * BACKWARDS_TOLERANCE {
                self.travel_speed = planar;
            }
        }
    }

    /// For a teleport or respawn: resets the assist states, the vehicle's
    /// speeds, the wheels and the drive. Put the body at its pose with zero
    /// velocity yourself, and move the rendered transform too, so
    /// interpolation does not smear the jump.
    pub fn reset(&mut self) {
        self.intent.reset();
        self.steer_limit.reset();
        self.ground_velocity = Vec3::ZERO;
        self.speed_forward = 0.0;
        self.travel_speed = 0.0;
        self.burnout_to_rear = 0.0;
        self.report = StepReport::default();
        for (axle, s) in self.axles.iter_mut().zip(&self.settings.axles) {
            axle.reset(s);
        }
        if let Some(drive) = self.drive.as_mut() {
            drive.reset_to_standstill();
        }
    }

    /// Once per rendered frame, with the frame's time: advances every wheel's
    /// shown spin and steers the visible wheels. Nothing here changes the physics.
    pub fn update_visuals(&mut self, frame_time: Real) {
        for axle in &mut self.axles {
            axle.left.update_visual(frame_time);
            axle.right.update_visual(frame_time);
        }
    }
}
