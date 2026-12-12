//! A raycast car controller: one rigid body, one ray per wheel, and the math
//! that makes the box a car – suspension, tires, drivetrain, steering and
//! driving assists.
//!
//! It follows [Vehicle Fundamentals](https://vehicle-fundamentals.prototypeeverything.com)
//! (version 1.6.3) part by part. The controller has no physics engine inside;
//! it asks yours a handful of things through the [`Physics`] trait. A small
//! built-in [`sim::World`] answers them too, for tests and headless runs.
//!
//! Frame and units: x right, y up, z forward; metres, kilograms, seconds,
//! newtons; angles in settings in degrees; steer +1 turns right.
//!
//! ```
//! use pe_car_controller::prelude::*;
//!
//! let settings = VehicleSettings::sports_coupe();
//! let mut world = World::flat(Surface::DRY_ASPHALT);
//! let body = world.add_body(
//!     RigidBody::box_shaped(settings.mass, vec3(1.8, 1.2, 4.4), settings.center_of_mass)
//!         .at(vec3(0.0, 0.25, 0.0), Quat::IDENTITY),
//! );
//! let mut car = Vehicle::new(body, settings, Some(Box::new(CombustionDrive::default())));
//!
//! let dt = 1.0 / 50.0;
//! for _ in 0..250 {
//!     car.input = VehicleInput { throttle: 1.0, ..Default::default() };
//!     car.simulate(&mut world, dt); // adds this step's forces
//!     world.step(dt);               // the physics engine moves the body
//! }
//! assert!(car.speed_kmh() > 50.0);
//! ```

pub mod assists;
pub mod axle;
pub mod curve;
pub mod drive;
pub mod fixed_step;
pub mod input;
pub mod math;
pub mod measure;
pub mod physics;
pub mod porting;
pub mod settings;
pub mod sim;
pub mod vehicle;
pub mod visuals;
pub mod wheel;

pub use assists::{AssistSettings, AssistState};
pub use axle::Axle;
pub use curve::{Curve, Key};
pub use drive::{CombustionDrive, DriveContext, ElectricDrive, VehicleDrive};
pub use input::{DriverControls, KeyboardDriver, VehicleInput};
pub use math::{Quat, Real, Vec3};
pub use physics::{BodyHandle, Physics, RayHit, Surface};
pub use settings::{AxleSettings, EngineSettings, GearboxSettings, MotorSettings, TireSettings, VehicleSettings};
pub use vehicle::Vehicle;
pub use wheel::Wheel;

/// Everything a game usually needs, in one import.
pub mod prelude {
    pub use crate::assists::AssistSettings;
    pub use crate::curve::{key, Curve};
    pub use crate::drive::{CombustionDrive, ElectricDrive, VehicleDrive};
    pub use crate::fixed_step::FixedStep;
    pub use crate::input::{DriverControls, KeyboardDriver, VehicleInput};
    pub use crate::math::{vec3, Quat, Real, Vec3};
    pub use crate::physics::{BodyHandle, Physics, RayHit, Surface};
    pub use crate::settings::{
        AxleSettings, EngineSettings, GearboxSettings, MotorSettings, TireSettings, VehicleSettings,
    };
    pub use crate::sim::{RigidBody, World};
    pub use crate::vehicle::Vehicle;
    pub use crate::visuals::Pose;
}

/// Compiles the code in the guides, so they cannot drift from the crate.
#[cfg(doctest)]
#[doc = include_str!("../docs/usage.md")]
#[doc = include_str!("../docs/testing.md")]
pub struct GuideDoctests;
