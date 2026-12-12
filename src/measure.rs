//! Measuring a vehicle: what physics predicts for the test drives, scripted
//! drivers that give the same input every time, and a log to compare before
//! and after a change.

use crate::drive::{road_speed, CLUTCH_RELEASE_FACTOR, FULL_ENGINE_BRAKE_SHARE};
use crate::input::VehicleInput;
use crate::math::*;
use crate::physics::Physics;
use crate::settings::{EngineSettings, GearboxSettings};
use crate::vehicle::{Vehicle, AIR_DENSITY};

/// Braking distance, m, with every tire at its peak grip from the first moment: d = v² / (2·μ·g).
pub fn braking_distance(speed: Real, grip: Real, gravity: Real) -> Real {
    speed * speed / (2.0 * grip * gravity)
}

/// The highest speed, m/s, the tires hold on a circle of this radius: v²/R ≤ μ·g.
pub fn max_circle_speed(radius: Real, grip: Real, gravity: Real) -> Real {
    (grip * gravity * radius).max(0.0).sqrt()
}

/// Lateral acceleration on a circle, in g: v² / (R·g).
pub fn lateral_acceleration_g(speed: Real, radius: Real, gravity: Real) -> Real {
    speed * speed / (radius * gravity)
}

/// Lower bound for the time from standstill to a speed, s, with
/// `driven_weight_share` of the weight on the driven axles: t ≥ v / (μ·g·share).
pub fn acceleration_time_lower_bound(speed: Real, grip: Real, gravity: Real, driven_weight_share: Real) -> Real {
    speed / (grip * gravity * driven_weight_share)
}

/// Load moved from one axle to the other, N, under a longitudinal acceleration: ΔF = m·a·h / L.
pub fn longitudinal_load_transfer(mass: Real, acceleration: Real, com_height: Real, wheelbase: Real) -> Real {
    mass * acceleration * com_height / wheelbase
}

/// Load moved from the inner to the outer wheels, N, under a lateral acceleration: ΔF = m·a·h / w.
pub fn lateral_load_transfer(mass: Real, acceleration: Real, com_height: Real, track_width: Real) -> Real {
    mass * acceleration * com_height / track_width
}

/// Tread speed, m/s, a free wheel gains or loses from a torque in one step: v = T·dt·r / I.
/// A wheel rolling slower than this under the brake locks within the step.
pub fn lock_speed(torque: Real, dt: Real, radius: Real, inertia: Real) -> Real {
    torque * dt * radius / inertia
}

/// Air drag, N: ½·ρ·CdA·v².
pub fn drag_force(speed: Real, drag_area: Real) -> Real {
    0.5 * AIR_DENSITY * drag_area * speed * speed
}

/// Rolling resistance, N: Crr·m·g.
pub fn rolling_resistance_force(rolling_resistance: Real, mass: Real, gravity: Real) -> Real {
    rolling_resistance * mass * gravity
}

/// What limits the top speed.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TopSpeed {
    /// m/s
    pub speed: Real,
    /// The gear it is reached in, from 1.
    pub gear: i32,
    /// Engine speed there.
    pub rpm: Real,
    /// True when the engine hits its limiter before drag catches up: v = ω_max·r / i.
    pub is_gear_limited: bool,
}

/// Top speed from the balance of drive force against air drag plus rolling
/// resistance: T(ω)·i / r = ½·ρ·CdA·v² + Crr·m·g, over every gear. T is the
/// torque the controller's engine gives at full throttle: the curve less engine braking.
pub fn top_speed(
    engine: &EngineSettings,
    gearbox: &GearboxSettings,
    wheel_radius: Real,
    drag_area: Real,
    rolling_resistance: Real,
    mass: Real,
    gravity: Real,
) -> TopSpeed {
    let mut best = TopSpeed { speed: 0.0, gear: 1, rpm: engine.idle_rpm, is_gear_limited: false };
    let resistance = |v: Real| drag_force(v, drag_area) + rolling_resistance_force(rolling_resistance, mass, gravity);
    for gear in 1..=gearbox.gear_ratios.len() as i32 {
        let ratio = gearbox.total_ratio(gear);
        let surplus = |rpm: Real| {
            let v = road_speed(rpm, ratio, wheel_radius);
            // Engine braking works in gear, also under throttle.
            let engine_brake = engine.engine_brake_torque
                * inverse_lerp(
                    engine.idle_rpm * CLUTCH_RELEASE_FACTOR,
                    engine.max_rpm * FULL_ENGINE_BRAKE_SHARE,
                    rpm,
                );
            (engine.torque_at(rpm) - engine_brake) * ratio / wheel_radius - resistance(v)
        };
        // The highest rpm in this gear at which the engine still out-pulls the resistance.
        const STEPS: i32 = 2000;
        let mut found: Option<Real> = None;
        for i in (0..=STEPS).rev() {
            let rpm = engine.idle_rpm + (engine.max_rpm - engine.idle_rpm) * i as Real / STEPS as Real;
            if surplus(rpm) >= 0.0 {
                found = Some(rpm);
                break;
            }
        }
        if let Some(rpm) = found {
            let speed = road_speed(rpm, ratio, wheel_radius);
            if speed > best.speed {
                best = TopSpeed { speed, gear, rpm, is_gear_limited: rpm >= engine.max_rpm };
            }
        }
    }
    best
}

/// A scripted driver: inputs as a function of time and state. Same script, same result.
pub trait ScriptedDriver {
    fn input(&mut self, time: Real, vehicle: &Vehicle) -> VehicleInput;
    fn done(&self, time: Real, vehicle: &Vehicle) -> bool;
}

fn pedals(throttle: Real, brake: Real) -> VehicleInput {
    VehicleInput { throttle, brake, ..VehicleInput::default() }
}

/// Full throttle, straight, until the target speed.
#[derive(Clone, Copy, Debug)]
pub struct Acceleration {
    /// km/h
    pub target: Real,
}

impl Default for Acceleration {
    fn default() -> Self {
        Acceleration { target: 100.0 }
    }
}

impl ScriptedDriver for Acceleration {
    fn input(&mut self, _time: Real, _vehicle: &Vehicle) -> VehicleInput {
        pedals(1.0, 0.0)
    }

    fn done(&self, _time: Real, vehicle: &Vehicle) -> bool {
        vehicle.speed_forward >= kmh_to_ms(self.target)
    }
}

/// Full throttle until the speed stops rising.
#[derive(Clone, Copy, Debug, Default)]
pub struct TopSpeedRun {
    best: Real,
    best_time: Real,
}

impl TopSpeedRun {
    /// s without a new best speed after which the run ends.
    pub const SETTLE_TIME: Real = 5.0;
}

impl ScriptedDriver for TopSpeedRun {
    fn input(&mut self, time: Real, vehicle: &Vehicle) -> VehicleInput {
        if vehicle.speed_forward > self.best + 0.02 {
            self.best = vehicle.speed_forward;
            self.best_time = time;
        }
        pedals(1.0, 0.0)
    }

    fn done(&self, time: Real, _vehicle: &Vehicle) -> bool {
        time - self.best_time > Self::SETTLE_TIME
    }
}

/// Accelerate to a speed, then throttle off and full brake to a stop.
#[derive(Clone, Copy, Debug)]
pub struct Braking {
    /// km/h at which the brake goes on.
    pub from: Real,
    pub braking: bool,
}

impl Default for Braking {
    fn default() -> Self {
        Braking { from: 100.0, braking: false }
    }
}

impl ScriptedDriver for Braking {
    fn input(&mut self, _time: Real, vehicle: &Vehicle) -> VehicleInput {
        if vehicle.speed_forward >= kmh_to_ms(self.from) {
            self.braking = true;
        }
        if self.braking {
            pedals(0.0, 1.0)
        } else {
            pedals(1.0, 0.0)
        }
    }

    fn done(&self, _time: Real, vehicle: &Vehicle) -> bool {
        self.braking && vehicle.speed_forward < 0.1
    }
}

/// Hold a speed and steer slowly up until the car no longer holds the line.
#[derive(Clone, Copy, Debug)]
pub struct SteadyCircle {
    /// km/h
    pub speed: Real,
    /// Steer per second.
    pub steer_rate: Real,
}

impl Default for SteadyCircle {
    fn default() -> Self {
        SteadyCircle { speed: 70.0, steer_rate: 0.05 }
    }
}

impl ScriptedDriver for SteadyCircle {
    fn input(&mut self, time: Real, vehicle: &Vehicle) -> VehicleInput {
        let target = kmh_to_ms(self.speed);
        let throttle = clamp01((target - vehicle.speed_forward) * 0.5 + 0.15);
        let reached = vehicle.speed_forward > target * 0.95;
        VehicleInput {
            throttle,
            steer: if reached || time > 15.0 { clamp01((time - 8.0) * self.steer_rate) } else { 0.0 },
            ..VehicleInput::default()
        }
    }

    fn done(&self, time: Real, _vehicle: &Vehicle) -> bool {
        time > 8.0 + 1.0 / self.steer_rate
    }
}

/// At speed: steer in, pull the handbrake for half a second, then counter-steer with throttle.
#[derive(Clone, Copy, Debug)]
pub struct Drift {
    /// km/h at which the drift starts.
    pub entry: Real,
    /// s the drift is held after the handbrake.
    pub hold: Real,
    started_at: Option<Real>,
}

impl Default for Drift {
    fn default() -> Self {
        Drift { entry: 70.0, hold: 6.0, started_at: None }
    }
}

impl Drift {
    /// s on the handbrake.
    pub const HANDBRAKE_TIME: Real = 0.5;
}

impl ScriptedDriver for Drift {
    fn input(&mut self, time: Real, vehicle: &Vehicle) -> VehicleInput {
        if self.started_at.is_none() && vehicle.speed_forward >= kmh_to_ms(self.entry) {
            self.started_at = Some(time);
        }
        let Some(start) = self.started_at else {
            return pedals(1.0, 0.0);
        };
        if time - start < Self::HANDBRAKE_TIME {
            VehicleInput { steer: 1.0, handbrake: 1.0, ..VehicleInput::default() }
        } else {
            // Steer against the slide: the tail is out to the side the car's local velocity points away from.
            let sideways = vehicle.report.local_velocity.x;
            VehicleInput { steer: sign(sideways), throttle: 0.7, ..VehicleInput::default() }
        }
    }

    fn done(&self, time: Real, _vehicle: &Vehicle) -> bool {
        self.started_at.is_some_and(|start| time - start > Self::HANDBRAKE_TIME + self.hold)
    }
}

/// One line of the log, taken after each step.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct Sample {
    pub time: Real,
    pub position: Vec3,
    /// m/s along the car's axis.
    pub speed: Real,
    /// rad/s about the car's up axis.
    pub yaw_rate: Real,
    /// g, towards the inside of the turn: yaw rate × speed.
    pub lateral_g: Real,
    /// deg
    pub slide_angle: Real,
    pub gear: i32,
    pub rpm: Real,
    /// The largest slip ratio of any wheel on the ground, with sign.
    pub slip_ratio: Real,
    /// deg, the largest slip angle at the front and at the rear.
    pub front_slip_angle: Real,
    pub rear_slip_angle: Real,
    /// The brake held a wheel still while the car moved.
    pub any_wheel_locked: bool,
    /// A wheel on the ground spun on its own.
    pub any_wheel_spinning: bool,
    pub input: VehicleInput,
}

impl Sample {
    /// Reads the vehicle after a step.
    pub fn take(time: Real, vehicle: &Vehicle, physics: &dyn Physics) -> Sample {
        let mut sample = Sample {
            time,
            position: physics.position(vehicle.body),
            speed: vehicle.speed_forward,
            yaw_rate: vehicle.report.local_angular_velocity.y,
            slide_angle: vehicle.slide_angle(),
            gear: vehicle.gear(),
            rpm: vehicle.rpm(),
            input: vehicle.report.input,
            ..Sample::default()
        };
        sample.lateral_g = sample.yaw_rate * sample.speed / physics.gravity().length().max(1e-6);
        for axle in &vehicle.axles {
            for wheel in axle.wheels() {
                if !wheel.is_grounded {
                    continue;
                }
                if wheel.slip_ratio.abs() > sample.slip_ratio.abs() {
                    sample.slip_ratio = wheel.slip_ratio;
                }
                let slip_angle =
                    if axle.is_rear { &mut sample.rear_slip_angle } else { &mut sample.front_slip_angle };
                *slip_angle = slip_angle.max(wheel.slip_angle_deg);
                sample.any_wheel_locked |= wheel.is_locked;
                sample.any_wheel_spinning |= wheel.is_spinning;
            }
        }
        sample
    }
}

/// The log of one drive.
#[derive(Clone, Debug, Default)]
pub struct DriveLog {
    pub samples: Vec<Sample>,
    /// The driver finished before the time ran out.
    pub finished: bool,
}

impl DriveLog {
    /// s until the car first reached this speed (m/s).
    pub fn time_to_speed(&self, speed: Real) -> Option<Real> {
        self.samples.iter().find(|s| s.speed >= speed).map(|s| s.time)
    }

    /// m/s
    pub fn top_speed(&self) -> Real {
        self.samples.iter().map(|s| s.speed).fold(0.0, Real::max)
    }

    /// The highest lateral acceleration, g.
    pub fn peak_lateral_g(&self) -> Real {
        self.samples.iter().map(|s| s.lateral_g.abs()).fold(0.0, Real::max)
    }

    /// deg
    pub fn largest_slide_angle(&self) -> Real {
        self.samples.iter().map(|s| s.slide_angle).fold(0.0, Real::max)
    }

    /// Path length, m, from the first sample that matches `from` to the end.
    pub fn distance_from(&self, from: impl Fn(&Sample) -> bool) -> Option<Real> {
        let start = self.samples.iter().position(from)?;
        Some(self.samples[start..].windows(2).map(|w| (w[1].position - w[0].position).length()).sum())
    }

    /// s from the first sample that matches `from` to the end.
    pub fn time_from(&self, from: impl Fn(&Sample) -> bool) -> Option<Real> {
        let start = self.samples.iter().find(|s| from(s))?;
        Some(self.samples.last()?.time - start.time)
    }

    /// Braking distance and time: from the first step with the brake on to the end of the log.
    pub fn braking(&self) -> Option<(Real, Real)> {
        let braking = |s: &Sample| s.input.brake > 0.0;
        // The sample before holds the position where the brake went on.
        let first = self.samples.iter().position(braking)?.saturating_sub(1);
        let from = self.samples[first].time;
        Some((self.distance_from(|s| s.time >= from)?, self.time_from(|s| s.time >= from)?))
    }

    pub fn any_wheel_locked(&self) -> bool {
        self.samples.iter().any(|s| s.any_wheel_locked)
    }

    /// s the slide stayed above this angle (deg), added up.
    pub fn time_sliding(&self, min_angle: Real) -> Real {
        self.samples.windows(2).filter(|w| w[1].slide_angle >= min_angle).map(|w| w[1].time - w[0].time).sum()
    }

    /// The log as CSV, to compare two runs or two ports in a table.
    pub fn to_csv(&self) -> String {
        let mut csv = String::from(
            "time,x,y,z,speed,yaw_rate,lateral_g,slide_angle,gear,rpm,slip_ratio,front_slip_angle,rear_slip_angle,locked,spinning\n",
        );
        for s in &self.samples {
            csv.push_str(&format!(
                "{:.3},{:.3},{:.3},{:.3},{:.3},{:.4},{:.3},{:.2},{},{:.0},{:.3},{:.2},{:.2},{},{}\n",
                s.time, s.position.x, s.position.y, s.position.z, s.speed, s.yaw_rate, s.lateral_g,
                s.slide_angle, s.gear, s.rpm, s.slip_ratio, s.front_slip_angle, s.rear_slip_angle,
                s.any_wheel_locked as u8, s.any_wheel_spinning as u8,
            ));
        }
        csv
    }
}

/// Runs a scripted drive at a fixed step and logs every step.
///
/// `step_world` advances your physics engine by one step after the vehicle
/// has added its forces; for the built-in world pass `|w, dt| w.step(dt)`.
pub fn run_drive<P: Physics>(
    world: &mut P,
    vehicle: &mut Vehicle,
    driver: &mut dyn ScriptedDriver,
    dt: Real,
    max_time: Real,
    mut step_world: impl FnMut(&mut P, Real),
) -> DriveLog {
    let mut log = DriveLog::default();
    let mut step = 0u32;
    loop {
        let time = step as Real * dt;
        if driver.done(time, vehicle) {
            log.finished = true;
            break;
        }
        if time >= max_time {
            break;
        }
        vehicle.input = driver.input(time, vehicle);
        vehicle.simulate(world, dt);
        step_world(world, dt);
        step += 1;
        log.samples.push(Sample::take(step as Real * dt, vehicle, world));
    }
    log
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn predictions_match_the_book() {
        assert!((braking_distance(27.78, 1.0, 9.81) - 39.3).abs() < 0.1);
        assert!((acceleration_time_lower_bound(27.78, 1.0, 9.81, 0.5) - 5.66).abs() < 0.05);
        assert!((lateral_acceleration_g(max_circle_speed(50.0, 1.05, 9.81), 50.0, 9.81) - 1.05).abs() < 1e-3);
    }

    #[test]
    fn top_speed_balances_drive_and_drag() {
        let (engine, gearbox) = (EngineSettings::default(), GearboxSettings::default());
        let top = top_speed(&engine, &gearbox, 0.35, 0.6, 0.012, 1500.0, 9.81);
        let ratio = gearbox.total_ratio(top.gear);
        let push = (engine.torque_at(top.rpm) - engine.engine_brake_torque) * ratio / 0.35;
        let drag = drag_force(top.speed, 0.6) + rolling_resistance_force(0.012, 1500.0, 9.81);
        assert!(top.is_gear_limited || (push - drag).abs() < 0.02 * drag, "{top:?} {push} {drag}");
        assert!(top.speed > 50.0 && top.speed < 90.0, "{top:?}");
    }
}
