//! Every setting of the vehicle, axle, tire, engine, gearbox and electric
//! motor, as plain data, with the parts and the seven ready vehicles.
//!
//! The defaults describe one car, the default coupé: rear-wheel drive,
//! 1420 kg, with a 3.0 litre straight six and a five-speed automatic.
//! With the `serde` feature a vehicle definition loads from and saves to JSON.

use crate::curve::{key, key_slope, Curve};
use crate::math::*;

/// The tire of an axle: two grip curves, relaxation lengths, rolling resistance.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct TireSettings {
    /// Grip over slip ratio 0…1.
    pub longitudinal: Curve,
    /// Grip over slip angle, 0…1 = 0…90°.
    pub lateral: Curve,
    /// m the tire slips before its longitudinal force follows a change.
    pub longitudinal_relaxation_length: Real,
    /// The same, sideways.
    pub lateral_relaxation_length: Real,
    /// Coefficient; car tires on asphalt 0.01–0.015.
    pub rolling_resistance: Real,
}

impl Default for TireSettings {
    fn default() -> Self {
        Self::sport()
    }
}

impl TireSettings {
    /// The default tire: peaks 1.00 along at slip 0.15, 1.05 across at 6°.
    pub fn sport() -> Self {
        TireSettings {
            longitudinal: Curve::new([key_slope(0.0, 0.0, 6.6666665), key(0.15, 1.0), key_slope(1.0, 0.7, 0.005827481)]),
            lateral: Curve::new([key_slope(0.0, 0.0, 15.75), key(0.0667, 1.05), key(0.2, 1.0), key(1.0, 0.75)]),
            longitudinal_relaxation_length: 0.01,
            lateral_relaxation_length: 0.007,
            rolling_resistance: 0.012,
        }
    }

    /// The default shapes scaled to a peak lateral grip; the longitudinal peak is that ÷ 1.05.
    pub fn with_peak_grip(peak_lateral_grip: Real, rolling_resistance: Real) -> Self {
        let sport = Self::sport();
        let factor = peak_lateral_grip / 1.05;
        TireSettings {
            longitudinal: sport.longitudinal.scaled(factor),
            lateral: sport.lateral.scaled(factor),
            rolling_resistance,
            ..sport
        }
    }

    /// Peak grip 0.85 / 0.89, rolling resistance 0.007.
    pub fn truck() -> Self {
        Self::with_peak_grip(0.89, 0.007)
    }
    /// Peak grip 0.90 / 0.95.
    pub fn eco() -> Self {
        Self::with_peak_grip(0.95, 0.012)
    }
    /// Peak grip 0.95 / 1.00.
    pub fn touring() -> Self {
        Self::with_peak_grip(1.0, 0.012)
    }
    /// Peak grip 1.10 / 1.16.
    pub fn ultra_high_performance() -> Self {
        Self::with_peak_grip(1.16, 0.012)
    }
    /// Peak grip 1.20 / 1.26.
    pub fn semi_slick() -> Self {
        Self::with_peak_grip(1.26, 0.012)
    }
}

/// One axle: where it sits, its wheels, suspension, shares of drive and brakes, and its tire.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct AxleSettings {
    pub label: String,
    /// m (local z): where the axle sits.
    pub position: Real,
    /// m between the wheel centres.
    pub track_width: Real,
    /// m (local y): suspension mount; the wheel hangs up to the travel below it.
    pub mount_height: Real,
    /// m
    pub wheel_radius: Real,
    /// kg; sets how quickly the wheel spins up and locks: I = ½·m·r².
    pub wheel_mass: Real,
    /// m
    pub suspension_travel: Real,
    /// N/m
    pub spring_rate: Real,
    /// N·s/m
    pub damper_rate: Real,
    /// N/m; moves load from the compressed to the extended wheel; 0 = off.
    pub anti_roll_rate: Real,
    /// 0…1 share of the drive torque; normalised over all axles.
    pub drive_share: Real,
    /// 0…1 share of the drive torque the limited-slip clutches can move to the slower wheel; 0 = open.
    pub limited_slip: Real,
    /// 0…1 share of `max_brake_torque`.
    pub brake_share: Real,
    /// 0…1 share of `max_handbrake_torque`.
    pub handbrake_share: Real,
    /// deg, camber of the visible wheel fully compressed; negative tilts the top of the wheel in. Display only.
    pub bump_camber: Real,
    /// deg, camber of the visible wheel fully extended; positive tilts the top of the wheel out. Display only.
    pub droop_camber: Real,
    pub tire: TireSettings,
}

impl AxleSettings {
    /// The default coupé's front axle.
    pub fn front() -> Self {
        AxleSettings {
            label: "Front".into(),
            position: 1.51,
            track_width: 1.48,
            mount_height: 0.67,
            wheel_radius: 0.35,
            wheel_mass: 20.0,
            suspension_travel: 0.4,
            spring_rate: 30672.0,
            damper_rate: 3067.0,
            anti_roll_rate: 0.0,
            drive_share: 0.0,
            limited_slip: 0.0,
            brake_share: 1.0,
            handbrake_share: 0.0,
            bump_camber: -4.0,
            droop_camber: 2.0,
            tire: TireSettings::sport(),
        }
    }

    /// The default coupé's rear axle.
    pub fn rear() -> Self {
        AxleSettings {
            label: "Rear".into(),
            position: -1.26,
            drive_share: 1.0,
            limited_slip: 0.5,
            brake_share: 0.5,
            handbrake_share: 1.0,
            ..Self::front()
        }
    }

    /// I = ½·m·r², kg·m².
    pub fn wheel_inertia(&self) -> Real {
        0.5 * self.wheel_mass * self.wheel_radius * self.wheel_radius
    }

    /// m, the wheel's ray: suspension travel plus radius.
    pub fn ray_length(&self) -> Real {
        self.suspension_travel + self.wheel_radius
    }

    /// Keeps every value in a range the step can work with.
    pub fn validate(&mut self) {
        self.track_width = self.track_width.max(0.0);
        self.wheel_radius = self.wheel_radius.max(0.01);
        self.wheel_mass = self.wheel_mass.max(0.01);
        self.suspension_travel = self.suspension_travel.max(0.0);
        self.spring_rate = self.spring_rate.max(0.0);
        self.damper_rate = self.damper_rate.max(0.0);
        self.anti_roll_rate = self.anti_roll_rate.max(0.0);
        self.drive_share = clamp01(self.drive_share);
        self.limited_slip = clamp01(self.limited_slip);
        self.brake_share = clamp01(self.brake_share);
        self.handbrake_share = clamp01(self.handbrake_share);
    }
}

/// The body and its axles.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct VehicleSettings {
    /// kg, mass of the rigid body. The physics engine's body must have it; the controller only reads it for measurements.
    pub mass: Real,
    /// m (local). The origin is on the ground under the standing car. Axles
    /// behind it are the rear; its height sets where a tall vehicle tips.
    pub center_of_mass: Vec3,
    /// m, diameter of the tightest circle, at the centre of the axle on the turn centre line.
    pub turning_circle: Real,
    /// m (local z): the line the car turns around, usually the rear axle.
    /// Axles in front steer, axles behind counter-steer.
    pub turn_center: Real,
    /// N·m per wheel at full brake, before the axle's brake share.
    pub max_brake_torque: Real,
    /// N·m per wheel at full handbrake, before the axle's handbrake share.
    pub max_handbrake_torque: Real,
    /// km/h; the drive pushes no further above it; an electric motor brakes above it; 0 = no limit.
    pub speed_limit: Real,
    /// m², drag coefficient × frontal area; 0 = no air drag.
    pub drag_area: Real,
    pub axles: Vec<AxleSettings>,
}

impl Default for VehicleSettings {
    fn default() -> Self {
        Self::sports_coupe()
    }
}

impl VehicleSettings {
    /// The tightest turn radius: half the turning circle.
    pub fn min_turn_radius(&self) -> Real {
        self.turning_circle * 0.5
    }

    pub fn wheel_count(&self) -> usize {
        self.axles.len() * 2
    }

    /// Keeps every value in a range the step can work with.
    pub fn validate(&mut self) {
        self.mass = self.mass.max(0.01);
        self.turning_circle = self.turning_circle.max(0.01);
        self.max_brake_torque = self.max_brake_torque.max(0.0);
        self.max_handbrake_torque = self.max_handbrake_torque.max(0.0);
        self.speed_limit = self.speed_limit.max(0.0);
        self.drag_area = self.drag_area.max(0.0);
        for axle in &mut self.axles {
            axle.validate();
        }
    }

    /// Share of the weight on the frontmost axle of a two-axle vehicle, 0…1:
    /// (z_cm − z_rear) / (z_front − z_rear).
    pub fn front_weight_share(&self) -> Real {
        let front = self.axles.iter().map(|a| a.position).fold(Real::NEG_INFINITY, Real::max);
        let rear = self.axles.iter().map(|a| a.position).fold(Real::INFINITY, Real::min);
        if front > rear {
            (self.center_of_mass.z - rear) / (front - rear)
        } else {
            0.5
        }
    }

    /// Static load on the front and the rear axle of a two-axle vehicle, N.
    pub fn static_axle_loads(&self, gravity: Real) -> (Real, Real) {
        let share = self.front_weight_share();
        let weight = self.mass * gravity;
        (weight * share, weight * (1.0 - share))
    }

    /// The static rollover threshold in g: narrowest track / (2 · height of the centre of mass).
    pub fn rollover_threshold(&self) -> Real {
        let narrowest = self.axles.iter().map(|a| a.track_width).fold(Real::INFINITY, Real::min);
        narrowest / (2.0 * self.center_of_mass.y.max(0.01))
    }

    /// The controller's turning circle from a data-sheet one (measured at the
    /// outer front wheel): 2·(√((D/2)² − d²) − b/2), with `d` the distance from
    /// the turn centre line to the front axle and `b` the track.
    pub fn turning_circle_from_data_sheet(diameter: Real, front_axle_offset: Real, track_width: Real) -> Real {
        let half = diameter * 0.5;
        2.0 * ((half * half - front_axle_offset * front_axle_offset).max(0.0).sqrt() - track_width * 0.5)
    }

    /// Sports coupé (default): 1420 kg, rear-wheel drive with a limited-slip differential, sport tires.
    pub fn sports_coupe() -> Self {
        VehicleSettings {
            mass: 1420.0,
            center_of_mass: vec3(0.0, 0.45, 0.125),
            turning_circle: 10.4,
            turn_center: -1.26,
            max_brake_torque: 4000.0,
            max_handbrake_torque: 8000.0,
            speed_limit: 0.0,
            drag_area: 0.64,
            axles: vec![AxleSettings::front(), AxleSettings::rear()],
        }
    }

    /// City car: 990 kg, front-wheel drive, eco tires.
    pub fn city_car() -> Self {
        two_axle(Layout {
            mass: 990.0,
            com_height: 0.55,
            front_weight: 0.61,
            wheelbase: 2.42,
            turning_circle: 9.8,
            track: 1.42,
            wheel_radius: 0.29,
            wheel_mass: 14.0,
            travel: 0.3,
            mount_height: 0.5,
            springs: (18000.0, 13000.0),
            anti_roll: (0.0, 0.0),
            drive: (1.0, 0.0),
            limited_slip: (0.0, 0.0),
            tire: TireSettings::eco(),
            max_brake_torque: 2500.0,
            max_handbrake_torque: 5000.0,
            speed_limit: 0.0,
            drag_area: 0.68,
        })
    }

    /// Compact: 1330 kg, front-wheel drive, touring tires.
    pub fn compact() -> Self {
        two_axle(Layout {
            mass: 1330.0,
            com_height: 0.53,
            front_weight: 0.61,
            wheelbase: 2.64,
            turning_circle: 10.9,
            track: 1.54,
            wheel_radius: 0.32,
            wheel_mass: 18.0,
            travel: 0.32,
            mount_height: 0.55,
            springs: (30000.0, 22000.0),
            anti_roll: (0.0, 0.0),
            drive: (1.0, 0.0),
            limited_slip: (0.0, 0.0),
            tire: TireSettings::touring(),
            max_brake_torque: 3500.0,
            max_handbrake_torque: 7000.0,
            speed_limit: 0.0,
            drag_area: 0.66,
        })
    }

    /// AWD hatch: 1625 kg, all-wheel drive 50/50 with a rear limited-slip differential, limited to 250 km/h.
    pub fn awd_hatch() -> Self {
        two_axle(Layout {
            mass: 1625.0,
            com_height: 0.50,
            front_weight: 0.61,
            wheelbase: 2.63,
            turning_circle: 10.9,
            track: 1.54,
            wheel_radius: 0.33,
            wheel_mass: 21.0,
            travel: 0.3,
            mount_height: 0.55,
            springs: (52000.0, 35000.0),
            anti_roll: (0.0, 0.0),
            drive: (0.5, 0.5),
            limited_slip: (0.0, 0.5),
            tire: TireSettings::ultra_high_performance(),
            max_brake_torque: 4500.0,
            max_handbrake_torque: 9000.0,
            speed_limit: 250.0,
            drag_area: 0.70,
        })
    }

    /// Supercar: 1510 kg, rear-wheel drive with a limited-slip differential, semi-slick tires.
    pub fn supercar() -> Self {
        two_axle(Layout {
            mass: 1510.0,
            com_height: 0.41,
            front_weight: 0.42,
            wheelbase: 2.65,
            turning_circle: 11.5,
            track: 1.64,
            wheel_radius: 0.34,
            wheel_mass: 22.0,
            travel: 0.25,
            mount_height: 0.5,
            springs: (42000.0, 63000.0),
            anti_roll: (0.0, 0.0),
            drive: (0.0, 1.0),
            limited_slip: (0.0, 0.5),
            tire: TireSettings::semi_slick(),
            max_brake_torque: 5000.0,
            max_handbrake_torque: 9000.0,
            speed_limit: 0.0,
            drag_area: 0.68,
        })
    }

    /// Minibus: 4000 kg, rear-wheel drive, touring tires, anti-roll bars, limited to 100 km/h.
    pub fn minibus() -> Self {
        two_axle(Layout {
            mass: 4000.0,
            com_height: 1.0,
            front_weight: 0.45,
            wheelbase: 4.33,
            turning_circle: 15.7,
            track: 1.7,
            wheel_radius: 0.37,
            wheel_mass: 35.0,
            travel: 0.4,
            mount_height: 0.75,
            springs: (65000.0, 102000.0),
            anti_roll: (70000.0, 90000.0),
            drive: (0.0, 1.0),
            limited_slip: (0.0, 0.0),
            tire: TireSettings::touring(),
            max_brake_torque: 9000.0,
            max_handbrake_torque: 14000.0,
            speed_limit: 100.0,
            drag_area: 2.6,
        })
    }

    /// Box truck: 10 000 kg, rear-wheel drive, truck tires, anti-roll bars, limited to 90 km/h.
    pub fn box_truck() -> Self {
        two_axle(Layout {
            mass: 10000.0,
            com_height: 1.4,
            front_weight: 0.40,
            wheelbase: 4.77,
            turning_circle: 16.5,
            track: 1.8,
            wheel_radius: 0.47,
            wheel_mass: 80.0,
            travel: 0.4,
            mount_height: 0.9,
            springs: (187000.0, 351800.0),
            anti_roll: (150000.0, 200000.0),
            drive: (0.0, 1.0),
            limited_slip: (0.0, 0.0),
            tire: TireSettings::truck(),
            max_brake_torque: 20000.0,
            max_handbrake_torque: 30000.0,
            speed_limit: 90.0,
            drag_area: 5.0,
        })
    }
}

struct Layout {
    mass: Real,
    com_height: Real,
    front_weight: Real,
    wheelbase: Real,
    turning_circle: Real,
    track: Real,
    wheel_radius: Real,
    wheel_mass: Real,
    travel: Real,
    mount_height: Real,
    springs: (Real, Real),
    anti_roll: (Real, Real),
    drive: (Real, Real),
    limited_slip: (Real, Real),
    tire: TireSettings,
    max_brake_torque: Real,
    max_handbrake_torque: Real,
    speed_limit: Real,
    drag_area: Real,
}

/// A two-axle vehicle with the origin midway between the axles and the turn
/// centre on the rear axle. Dampers are spring rate / 10.
fn two_axle(l: Layout) -> VehicleSettings {
    let front_z = l.wheelbase * 0.5;
    let rear_z = -front_z;
    let axle = |label: &str, position, spring: Real, anti_roll, drive, limited_slip, brake, handbrake| AxleSettings {
        label: label.into(),
        position,
        track_width: l.track,
        mount_height: l.mount_height,
        wheel_radius: l.wheel_radius,
        wheel_mass: l.wheel_mass,
        suspension_travel: l.travel,
        spring_rate: spring,
        damper_rate: spring / 10.0,
        anti_roll_rate: anti_roll,
        drive_share: drive,
        limited_slip,
        brake_share: brake,
        handbrake_share: handbrake,
        bump_camber: -4.0,
        droop_camber: 2.0,
        tire: l.tire.clone(),
    };
    VehicleSettings {
        mass: l.mass,
        center_of_mass: vec3(0.0, l.com_height, rear_z + l.front_weight * l.wheelbase),
        turning_circle: l.turning_circle,
        turn_center: rear_z,
        max_brake_torque: l.max_brake_torque,
        max_handbrake_torque: l.max_handbrake_torque,
        speed_limit: l.speed_limit,
        drag_area: l.drag_area,
        axles: vec![
            axle("Front", front_z, l.springs.0, l.anti_roll.0, l.drive.0, l.limited_slip.0, 1.0, 0.0),
            axle("Rear", rear_z, l.springs.1, l.anti_roll.1, l.drive.1, l.limited_slip.1, 0.5, 1.0),
        ],
    }
}

/// Spring and damper rates for one wheel.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SuspensionRates {
    /// N/m
    pub spring_rate: Real,
    /// N·s/m
    pub damper_rate: Real,
}

/// Start values for the suspension: k = (m / n) · 2g / travel, c = k / 20.
/// With this spring each wheel's share of the weight compresses it by half its travel.
pub fn start_suspension(mass: Real, wheel_count: usize, travel: Real, gravity: Real) -> SuspensionRates {
    let spring_rate = (mass / wheel_count as Real) * 2.0 * gravity / travel;
    SuspensionRates { spring_rate, damper_rate: spring_rate / 20.0 }
}

/// The damping ratio of one corner: ζ = c / (2·√(k · m_corner)). Below about
/// 0.2 the body keeps bouncing; 0.3–0.5 settles after one swing; 1 has no overshoot.
pub fn damping_ratio(spring_rate: Real, damper_rate: Real, corner_mass: Real) -> Real {
    damper_rate / (2.0 * (spring_rate * corner_mass).sqrt())
}

/// A combustion engine: a torque curve over rpm.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct EngineSettings {
    /// N·m at the peak of the torque curve, at the crankshaft.
    pub max_torque: Real,
    /// Torque share over rpm, 0 = idle, 1 = max rpm.
    pub torque_curve: Curve,
    pub idle_rpm: Real,
    pub max_rpm: Real,
    /// N·m near max rpm; works in gear, also under throttle.
    pub engine_brake_torque: Real,
    /// kg·m² of crankshaft, flywheel and gearbox, at the crankshaft.
    pub inertia: Real,
}

impl Default for EngineSettings {
    fn default() -> Self {
        Self::straight_six()
    }
}

impl EngineSettings {
    /// The default curve's shape: peak at 42 % of the rev range, 90 % near the top, then the limiter.
    pub fn default_torque_curve() -> Curve {
        Curve::new([
            key_slope(0.0, 0.6, 1.5),
            key(0.42, 1.0),
            key_slope(0.81, 0.95, -0.3),
            key_slope(0.97, 0.9, -0.5),
            key_slope(1.0, 0.0, -30.0),
        ])
    }

    /// A diesel's shape: an early, wide peak that falls off towards max rpm.
    pub fn diesel_torque_curve() -> Curve {
        Curve::new([
            key_slope(0.0, 0.55, 2.5),
            key(0.3, 1.0),
            key_slope(0.6, 0.95, -0.5),
            key_slope(0.95, 0.65, -1.0),
            key_slope(1.0, 0.0, -30.0),
        ])
    }

    /// A turbo petrol's shape: a plateau from low revs.
    pub fn turbo_torque_curve() -> Curve {
        Curve::new([
            key_slope(0.0, 0.5, 3.0),
            key(0.25, 1.0),
            key_slope(0.65, 0.97, -0.3),
            key_slope(0.95, 0.72, -1.0),
            key_slope(1.0, 0.0, -30.0),
        ])
    }

    fn of(max_torque: Real, idle_rpm: Real, max_rpm: Real, engine_brake_torque: Real, inertia: Real, torque_curve: Curve) -> Self {
        EngineSettings { max_torque, torque_curve, idle_rpm, max_rpm, engine_brake_torque, inertia }
    }

    /// Three-cylinder, 48 kW: 91 N·m, 800–6300 rpm.
    pub fn three_cylinder() -> Self {
        Self::of(91.0, 800.0, 6300.0, 11.0, 0.08, Self::default_torque_curve())
    }
    /// Turbo four, 96 kW: 200 N·m, 750–6500 rpm.
    pub fn turbo_four_96kw() -> Self {
        Self::of(200.0, 750.0, 6500.0, 15.0, 0.12, Self::turbo_torque_curve())
    }
    /// Van diesel, 120 kW: 360 N·m, 750–4400 rpm.
    pub fn van_diesel() -> Self {
        Self::of(360.0, 750.0, 4400.0, 30.0, 0.25, Self::diesel_torque_curve())
    }
    /// Straight six, 210 kW (default): 320 N·m at 3600 rpm, 1000–7200 rpm.
    pub fn straight_six() -> Self {
        Self::of(320.0, 1000.0, 7200.0, 60.0, 0.2, Self::default_torque_curve())
    }
    /// Turbo four, 235 kW: 420 N·m, 750–6700 rpm.
    pub fn turbo_four_235kw() -> Self {
        Self::of(420.0, 750.0, 6700.0, 50.0, 0.15, Self::turbo_torque_curve())
    }
    /// Truck diesel, 175 kW: 1000 N·m, 600–2500 rpm.
    pub fn truck_diesel() -> Self {
        Self::of(1000.0, 600.0, 2500.0, 80.0, 1.0, Self::diesel_torque_curve())
    }
    /// Twin-turbo V8, 530 kW: 770 N·m, 1000–8200 rpm.
    pub fn twin_turbo_v8() -> Self {
        Self::of(770.0, 1000.0, 8200.0, 60.0, 0.2, Self::default_torque_curve())
    }

    /// N·m at full throttle at an engine speed.
    pub fn torque_at(&self, rpm: Real) -> Real {
        self.torque_curve.evaluate(inverse_lerp(self.idle_rpm, self.max_rpm, rpm)) * self.max_torque
    }

    /// W at full throttle at an engine speed: P = T · n · 2π / 60.
    pub fn power_at(&self, rpm: Real) -> Real {
        self.torque_at(rpm) * rpm * RPM_TO_RAD_PER_SEC
    }

    /// The rpm at the highest key of the torque curve, where the engine pulls hardest.
    pub fn peak_torque_rpm(&self) -> Real {
        lerp(self.idle_rpm, self.max_rpm, self.torque_curve.peak_time())
    }

    pub fn validate(&mut self) {
        self.max_torque = self.max_torque.max(0.0);
        self.idle_rpm = self.idle_rpm.max(1.0);
        self.max_rpm = self.max_rpm.max(self.idle_rpm + 1.0);
        self.engine_brake_torque = self.engine_brake_torque.max(0.0);
        self.inertia = self.inertia.max(0.0);
    }
}

/// An automatic gearbox.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct GearboxSettings {
    /// Forward gears from first.
    pub gear_ratios: Vec<Real>,
    pub reverse_ratio: Real,
    pub final_drive_ratio: Real,
    /// rpm at road speed; no higher than max rpm counts.
    pub shift_up_rpm: Real,
    /// rpm at road speed.
    pub shift_down_rpm: Real,
}

impl Default for GearboxSettings {
    fn default() -> Self {
        Self::five_speed_automatic()
    }
}

impl GearboxSettings {
    fn of(gear_ratios: &[Real], reverse_ratio: Real, final_drive_ratio: Real, shift_up_rpm: Real, shift_down_rpm: Real) -> Self {
        GearboxSettings { gear_ratios: gear_ratios.to_vec(), reverse_ratio, final_drive_ratio, shift_up_rpm, shift_down_rpm }
    }

    /// Five-speed automatic (default). Final drive 3.15 on 0.31 m wheels, scaled to the 0.35 m default wheel.
    pub fn five_speed_automatic() -> Self {
        Self::of(&[4.20, 2.49, 1.66, 1.24, 1.00], 3.8, 3.556, 6500.0, 3000.0)
    }
    /// Five-speed economy, final drive 4.20.
    pub fn five_speed_economy() -> Self {
        Self::of(&[3.64, 1.96, 1.28, 0.97, 0.80], 3.4, 4.20, 5800.0, 2400.0)
    }
    /// Five-speed van, final drive 4.18.
    pub fn five_speed_van() -> Self {
        Self::of(&[3.59, 2.19, 1.41, 1.00, 0.83], 3.4, 4.18, 4000.0, 1900.0)
    }
    /// Six-speed automatic, final drive 4.00.
    pub fn six_speed_automatic() -> Self {
        Self::of(&[3.77, 2.09, 1.39, 1.03, 0.84, 0.69], 3.5, 4.00, 6000.0, 2800.0)
    }
    /// Six-speed truck, final drive 3.91.
    pub fn six_speed_truck() -> Self {
        Self::of(&[6.70, 3.83, 2.32, 1.42, 1.00, 0.73], 6.0, 3.91, 2300.0, 1150.0)
    }
    /// Seven-speed racing. The documentation gives no final drive; 3.6 here.
    pub fn seven_speed_racing() -> Self {
        Self::of(&[3.08, 2.19, 1.63, 1.29, 1.03, 0.84, 0.69], 2.9, 3.6, 7700.0, 5000.0)
    }
    /// Seven-speed dual clutch. The documentation gives no final drive; 4.4 here.
    pub fn seven_speed_dual_clutch() -> Self {
        Self::of(&[2.92, 1.79, 1.14, 0.78, 0.585, 0.468, 0.38], 2.7, 4.4, 6200.0, 3200.0)
    }

    /// Scales a final drive so road speed per rpm stays the same on another wheel radius.
    pub fn scale_final_drive(final_drive: Real, real_wheel_radius: Real, wheel_radius: Real) -> Real {
        final_drive * wheel_radius / real_wheel_radius
    }

    /// Gear × final drive for a gear: −1 reverse (negative), 1 first.
    pub fn total_ratio(&self, gear: i32) -> Real {
        let ratio = if gear < 0 {
            -self.reverse_ratio
        } else {
            let index = (gear.max(1) as usize - 1).min(self.gear_ratios.len().saturating_sub(1));
            self.gear_ratios.get(index).copied().unwrap_or(1.0)
        };
        ratio * self.final_drive_ratio
    }

    pub fn validate(&mut self) {
        if self.gear_ratios.is_empty() {
            self.gear_ratios.push(1.0);
        }
        self.shift_down_rpm = self.shift_down_rpm.min(self.shift_up_rpm);
    }
}

/// An electric motor with one reduction gear.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct MotorSettings {
    /// N·m at the motor shaft.
    pub max_torque: Real,
    /// kW
    pub max_power: Real,
    /// Motor turns per wheel turn.
    pub gear_ratio: Real,
    /// No torque above it; sets the top speed.
    pub max_rpm: Real,
    /// kg·m² of the rotor.
    pub inertia: Real,
}

impl Default for MotorSettings {
    fn default() -> Self {
        MotorSettings { max_torque: 300.0, max_power: 150.0, gear_ratio: 9.0, max_rpm: 16000.0, inertia: 0.05 }
    }
}

impl MotorSettings {
    /// rad/s where full torque meets full power: P / T.
    pub fn base_speed(&self) -> Real {
        if self.max_torque > 0.0 {
            self.max_power * 1000.0 / self.max_torque
        } else {
            0.0
        }
    }

    /// N·m at the motor shaft at a motor speed (rad/s): min(T_max, P / ω).
    pub fn torque_at(&self, motor_speed: Real) -> Real {
        self.max_torque.min(self.max_power * 1000.0 / motor_speed.abs().max(1.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_coupe_numbers() {
        let s = VehicleSettings::sports_coupe();
        assert!((s.front_weight_share() - 0.5).abs() < 0.001);
        assert!((s.rollover_threshold() - 1.644).abs() < 0.01);
        assert!((s.axles[0].wheel_inertia() - 1.225).abs() < 1e-4);
        assert!((s.axles[0].ray_length() - 0.75).abs() < 1e-6);
        let sheet = VehicleSettings::turning_circle_from_data_sheet(13.1, 2.77, 1.48);
        assert!((sheet - 10.4).abs() < 0.05, "{sheet}");
    }

    #[test]
    fn ready_vehicles_match_the_table() {
        let table = [
            (VehicleSettings::city_car(), 0.61, 2.42, false),
            (VehicleSettings::compact(), 0.61, 2.64, false),
            (VehicleSettings::awd_hatch(), 0.61, 2.63, false),
            (VehicleSettings::supercar(), 0.42, 2.65, false),
            (VehicleSettings::minibus(), 0.45, 4.33, true),
            (VehicleSettings::box_truck(), 0.40, 4.77, true),
        ];
        for (s, front, wheelbase, tips) in table {
            assert!((s.front_weight_share() - front).abs() < 0.001);
            assert!((s.axles[0].position - s.axles[1].position - wheelbase).abs() < 0.001);
            let grip = s.axles[0].tire.lateral.peak_value();
            assert_eq!(s.rollover_threshold() < grip, tips);
        }
    }

    #[test]
    fn suspension_start_values() {
        let rates = start_suspension(1420.0, 4, 0.4, 9.81);
        assert!((rates.spring_rate - 17413.0).abs() < 2.0);
        let zeta = damping_ratio(30672.0, 3067.0, 1420.0 / 4.0);
        assert!((zeta - 0.46).abs() < 0.01);
    }

    #[test]
    fn engine_and_gearbox_numbers() {
        let e = EngineSettings::straight_six();
        assert!((e.peak_torque_rpm() - 3604.0).abs() < 1.0);
        assert!((e.power_at(7000.0) / 1000.0 - 211.0).abs() < 3.0);
        let g = GearboxSettings::five_speed_automatic();
        assert!((g.total_ratio(1) - 14.94).abs() < 0.01);
        assert!(g.total_ratio(-1) < 0.0);
        let m = MotorSettings::default();
        assert!((m.base_speed() - 500.0).abs() < 1e-3);
    }
}
