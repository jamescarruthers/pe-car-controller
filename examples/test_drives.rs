//! The five test drives on the default coupé, with what physics predicts for each.
//!
//! ```text
//! cargo run --release --example test_drives
//! ```

use pe_car_controller::measure::*;
use pe_car_controller::prelude::*;

const DT: Real = 1.0 / 50.0;

fn spawn() -> (World, Vehicle) {
    let settings = VehicleSettings::sports_coupe();
    let mut world = World::flat(Surface::DRY_ASPHALT);
    let body = world.add_body(
        RigidBody::box_shaped(settings.mass, vec3(1.8, 1.2, 4.4), settings.center_of_mass)
            .at(vec3(0.0, 0.2, 0.0), Quat::IDENTITY),
    );
    let mut car = Vehicle::new(body, settings, Some(Box::new(CombustionDrive::default())));
    // Let the car settle on its springs before the drive starts.
    for _ in 0..100 {
        car.simulate(&mut world, DT);
        world.step(DT);
    }
    (world, car)
}

fn drive(driver: &mut dyn ScriptedDriver, max_time: Real) -> DriveLog {
    let (mut world, mut car) = spawn();
    run_drive(&mut world, &mut car, driver, DT, max_time, |w, dt| w.step(dt))
}

fn main() {
    let settings = VehicleSettings::sports_coupe();
    let g = 9.81;

    let log = drive(&mut Acceleration::default(), 30.0);
    println!(
        "0-100 km/h     {:5.2} s   (lower bound without load transfer {:.2} s)",
        log.time_to_speed(100.0 / 3.6).unwrap_or(Real::NAN),
        acceleration_time_lower_bound(100.0 / 3.6, 1.0, g, 1.0 - settings.front_weight_share()),
    );

    let log = drive(&mut TopSpeedRun::default(), 180.0);
    let rear = &settings.axles[1];
    let predicted = top_speed(
        &EngineSettings::default(),
        &GearboxSettings::default(),
        rear.wheel_radius,
        settings.drag_area,
        rear.tire.rolling_resistance,
        settings.mass,
        g,
    );
    let last = log.samples.last().unwrap();
    println!(
        "Top speed      {:5.1} km/h in gear {} at {:.0} rpm   (predicted {:.1} km/h in gear {})",
        log.top_speed() * 3.6,
        last.gear,
        last.rpm,
        predicted.speed * 3.6,
        predicted.gear,
    );

    let log = drive(&mut Braking::default(), 60.0);
    let (distance, time) = log.braking().unwrap();
    println!(
        "Braking 100-0  {:5.1} m in {:.2} s, wheels locked: {}   (predicted {:.1} m)",
        distance,
        time,
        log.any_wheel_locked(),
        braking_distance(100.0 / 3.6, 1.0, g),
    );

    let log = drive(&mut SteadyCircle::default(), 60.0);
    println!("Steady circle  {:5.2} g   (peak lateral grip of the tire 1.05)", log.peak_lateral_g());

    let log = drive(&mut Drift::default(), 60.0);
    println!(
        "Drift          largest slide angle {:.0} deg, {:.1} s above 10 deg",
        log.largest_slide_angle(),
        log.time_sliding(10.0),
    );
}
