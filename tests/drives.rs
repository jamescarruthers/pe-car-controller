//! Whole-vehicle tests on the built-in physics world: the test drives from
//! "Measuring a vehicle" and the cases where classic raycast cars break.

use pe_car_controller::measure::*;
use pe_car_controller::prelude::*;

const DT: Real = 1.0 / 50.0;
const G: Real = 9.81;

fn spawn_in(mut world: World, settings: VehicleSettings, drive: Option<Box<dyn VehicleDrive>>) -> (World, Vehicle) {
    let body = world.add_body(
        RigidBody::box_shaped(settings.mass, vec3(1.8, 1.2, 4.4), settings.center_of_mass)
            .at(vec3(0.0, 0.2, 0.0), Quat::IDENTITY),
    );
    let mut car = Vehicle::new(body, settings, drive);
    run(&mut world, &mut car, 2.0, VehicleInput::default());
    (world, car)
}

fn coupe() -> (World, Vehicle) {
    spawn_in(
        World::flat(Surface::DRY_ASPHALT),
        VehicleSettings::sports_coupe(),
        Some(Box::new(CombustionDrive::default())),
    )
}

fn run(world: &mut World, car: &mut Vehicle, seconds: Real, input: VehicleInput) {
    for _ in 0..(seconds / DT).round() as usize {
        car.input = input;
        car.simulate(world, DT);
        world.step(DT);
    }
}

fn drive(world: &mut World, car: &mut Vehicle, driver: &mut dyn ScriptedDriver, max_time: Real) -> DriveLog {
    run_drive(world, car, driver, DT, max_time, |w, dt| w.step(dt))
}

#[test]
fn settles_on_its_springs() {
    let (world, car) = coupe();
    let body = world.body(car.body);
    assert!(body.velocity.length() < 0.01, "still moving: {:?}", body.velocity);
    assert!(car.wheels().all(|w| w.is_grounded));
    let load: Real = car.wheels().map(|w| w.load).sum();
    let weight = car.settings().mass * G;
    assert!((load - weight).abs() < 0.01 * weight, "load {load}");
    // More weight on the axle nearer the centre of mass.
    let (front, rear) = car.settings().static_axle_loads(G);
    assert!((car.axles[0].left.load * 2.0 - front).abs() < 0.03 * front);
    assert!((car.axles[1].left.load * 2.0 - rear).abs() < 0.03 * rear);
}

#[test]
fn parked_car_neither_jitters_nor_creeps() {
    let (mut world, mut car) = coupe();
    let start = world.body(car.body).position;
    run(&mut world, &mut car, 10.0, VehicleInput::default());
    let body = world.body(car.body);
    assert!((body.position - start).length() < 0.005);
    assert!(body.velocity.length() < 0.005 && body.angular_velocity.length() < 0.005);
}

#[test]
fn brake_holds_on_a_slope() {
    let world = World::slope(15.0, Surface::DRY_ASPHALT);
    let (mut world, mut car) =
        spawn_in(world, VehicleSettings::sports_coupe(), Some(Box::new(CombustionDrive::default())));
    let brake = VehicleInput { brake: 1.0, ..Default::default() };
    run(&mut world, &mut car, 3.0, brake);
    let start = world.body(car.body).position;
    run(&mut world, &mut car, 10.0, brake);
    assert!((world.body(car.body).position - start).length() < 0.02, "slid down the slope");
    // Without a brake it rolls away.
    run(&mut world, &mut car, 3.0, VehicleInput::default());
    assert!((world.body(car.body).position - start).length() > 1.0);
}

#[test]
fn zero_to_hundred() {
    let (mut world, mut car) = coupe();
    let log = drive(&mut world, &mut car, &mut Acceleration::default(), 30.0);
    let time = log.time_to_speed(100.0 / 3.6).expect("never reached 100 km/h");
    let bound = acceleration_time_lower_bound(100.0 / 3.6, 1.0, G, 1.0 - car.settings().front_weight_share());
    // Load transfer to the driven rear helps, shift pauses cost.
    assert!(time > 0.8 * bound && time < 1.4 * bound, "0-100 in {time} s, bound {bound} s");
    assert!(log.samples.iter().any(|s| s.gear == 2), "never shifted");
    assert!(world.body(car.body).position.x.abs() < 0.5, "did not run straight");
}

#[test]
fn braking_distance_matches_the_prediction() {
    let (mut world, mut car) = coupe();
    let log = drive(&mut world, &mut car, &mut Braking::default(), 60.0);
    assert!(log.finished);
    let (distance, _) = log.braking().unwrap();
    let predicted = braking_distance(100.0 / 3.6, 1.0, G);
    assert!((distance - predicted).abs() < 0.05 * predicted, "{distance} m, predicted {predicted} m");
    assert!(!log.any_wheel_locked(), "a wheel locked under the anti-lock brakes");
}

#[test]
fn without_anti_lock_the_wheels_lock_and_the_car_stops_later() {
    let (mut world, mut car) = coupe();
    car.assists = AssistSettings::OFF;
    let log = drive(&mut world, &mut car, &mut Braking::default(), 60.0);
    let (distance, _) = log.braking().unwrap();
    assert!(log.any_wheel_locked());
    assert!(distance > 1.05 * braking_distance(100.0 / 3.6, 1.0, G), "{distance} m");
}

#[test]
fn ice_takes_many_times_the_distance() {
    let (mut world, mut car) = spawn_in(
        World::flat(Surface::ICE),
        VehicleSettings::sports_coupe(),
        Some(Box::new(CombustionDrive::default())),
    );
    // Rolling at 50 km/h from the start: this test is about the brakes, not the launch.
    world.body_mut(car.body).velocity = vec3(0.0, 0.0, 50.0 / 3.6);
    run(&mut world, &mut car, 0.5, VehicleInput::default());
    let log = drive(&mut world, &mut car, &mut Braking { from: 0.0, braking: false }, 120.0);
    assert!(log.finished);
    let (distance, _) = log.braking().unwrap();
    let predicted = braking_distance(50.0 / 3.6, Surface::ICE.grip, G);
    // Rolling resistance, engine braking and air drag count for more where the tires hold so little.
    assert!(distance > 0.8 * predicted && distance < 1.02 * predicted, "{distance} m, predicted {predicted} m");
    assert!(distance > 5.0 * braking_distance(50.0 / 3.6, 1.0, G));
}

#[test]
fn top_speed_comes_out_of_the_physics() {
    let (mut world, mut car) = coupe();
    let log = drive(&mut world, &mut car, &mut TopSpeedRun::default(), 240.0);
    assert!(log.finished);
    let s = car.settings();
    let predicted = top_speed(
        &EngineSettings::default(),
        &GearboxSettings::default(),
        s.axles[1].wheel_radius,
        s.drag_area,
        s.axles[1].tire.rolling_resistance,
        s.mass,
        G,
    );
    let measured = log.top_speed();
    assert!(measured < predicted.speed * 1.01, "{measured} over {predicted:?}");
    assert!(measured > predicted.speed * 0.9, "{measured} far under {predicted:?}");
    assert_eq!(car.gear(), 5);
}

#[test]
fn speed_limit_cuts_only_the_push() {
    let (mut world, mut car) = coupe();
    car.update_settings(|s| s.speed_limit = 80.0);
    run(&mut world, &mut car, 30.0, VehicleInput { throttle: 1.0, ..Default::default() });
    let kmh = car.speed_kmh();
    assert!(kmh > 77.0 && kmh <= 80.5, "{kmh} km/h");
}

#[test]
fn electric_drive_pulls_and_holds_its_limit() {
    let mut settings = VehicleSettings::sports_coupe();
    settings.speed_limit = 60.0;
    let (mut world, mut car) =
        spawn_in(World::flat(Surface::DRY_ASPHALT), settings, Some(Box::new(ElectricDrive::default())));
    run(&mut world, &mut car, 20.0, VehicleInput { throttle: 1.0, ..Default::default() });
    let kmh = car.speed_kmh();
    assert!(kmh > 56.0 && kmh < 61.5, "{kmh} km/h");
    assert_eq!(car.gear(), 0);
    assert!(car.rpm() > 1000.0);
}

#[test]
fn steady_circle_reaches_the_tires_grip() {
    let (mut world, mut car) = coupe();
    let log = drive(&mut world, &mut car, &mut SteadyCircle::default(), 60.0);
    let peak = log.peak_lateral_g();
    // A little below the peak lateral grip of 1.05: load transfer costs some.
    assert!(peak > 0.85 && peak < 1.08, "{peak} g");
    assert!(log.largest_slide_angle() < 20.0, "spun on the circle");
}

#[test]
fn handbrake_starts_a_drift_and_the_car_does_not_spin() {
    let (mut world, mut car) = coupe();
    let log = drive(&mut world, &mut car, &mut Drift::default(), 60.0);
    assert!(log.finished);
    let angle = log.largest_slide_angle();
    assert!(angle > 12.0, "no slide: {angle} deg");
    assert!(angle < 80.0, "spun: {angle} deg");
}

#[test]
fn full_lock_at_speed_does_not_spin_with_the_steering_assist() {
    let (mut world, mut car) = coupe();
    run(&mut world, &mut car, 8.0, VehicleInput { throttle: 1.0, ..Default::default() });
    assert!(car.speed_kmh() > 100.0);
    run(&mut world, &mut car, 4.0, VehicleInput { steer: 1.0, throttle: 0.3, ..Default::default() });
    assert!(car.slide_angle() < 15.0, "slide angle {}", car.slide_angle());
    assert!(car.report.steer > 0.0 && car.report.steer < 0.5, "steer {}", car.report.steer);
    assert!(world.body(car.body).position.x > 5.0, "+1 must turn right");
}

#[test]
fn reverses_and_comes_back() {
    let (mut world, mut car) = coupe();
    run(&mut world, &mut car, 3.0, VehicleInput { throttle: -1.0, ..Default::default() });
    assert_eq!(car.gear(), -1);
    assert!(car.speed_forward < -3.0);
    // Throttle against the gear does nothing: the driver brakes first, then first gear goes in.
    run(&mut world, &mut car, 3.0, VehicleInput { brake: 1.0, ..Default::default() });
    run(&mut world, &mut car, 3.0, VehicleInput { throttle: 1.0, ..Default::default() });
    assert!(car.gear() >= 1 && car.speed_forward > 3.0);
}

#[test]
fn keyboard_driver_launches_without_wheelspin_and_reverses_from_rest() {
    let (mut world, mut car) = coupe();
    car.assists = AssistSettings::OFF; // the ramps alone
    let mut driver = KeyboardDriver::new();
    let mut spun = 0;
    for _ in 0..400 {
        let controls = DriverControls { accelerator: 1.0, ..Default::default() };
        car.input = driver.update(controls, &car, DT);
        car.simulate(&mut world, DT);
        world.step(DT);
        spun += car.wheels().filter(|w| w.is_spinning).count();
    }
    assert!(car.speed_kmh() > 80.0, "{} km/h", car.speed_kmh());
    assert!(spun < 40, "wheels spun in {spun} wheel-steps");
    let mut locked = 0;
    for _ in 0..500 {
        let controls = DriverControls { brake: 1.0, ..Default::default() };
        car.input = driver.update(controls, &car, DT);
        car.simulate(&mut world, DT);
        world.step(DT);
        // Below the lock speed one step of brake torque stops a wheel; that is the model, not a ramp fault.
        if car.speed_forward > 12.0 {
            locked += car.wheels().filter(|w| w.is_locked).count();
        }
    }
    assert!(locked == 0, "wheels locked in {locked} wheel-steps");
    assert!(car.speed_forward < -0.5, "the brake key reverses from rest: {}", car.speed_forward);
}

#[test]
fn rides_a_moving_platform() {
    let mut world = World::new();
    let platform = world.add_platform(vec3(0.0, -0.5, 0.0), vec3(20.0, 0.5, 20.0), Surface::DRY_ASPHALT);
    let (mut world, mut car) =
        spawn_in(world, VehicleSettings::sports_coupe(), Some(Box::new(CombustionDrive::default())));
    let brake = VehicleInput { handbrake: 1.0, brake: 1.0, ..Default::default() };
    // The platform pulls away sideways and forwards, gently, as a ferry does.
    for i in 0..500 {
        let speed = (i as Real * DT * 1.5).min(6.0);
        world.body_mut(platform).velocity = vec3(speed, 0.0, speed * 0.5);
        car.input = brake;
        car.simulate(&mut world, DT);
        world.step(DT);
    }
    let offset = world.body(car.body).position - world.body(platform).position;
    assert!(vec3(offset.x, 0.0, offset.z).length() < 0.3, "slid on the platform: {offset:?}");
    assert!(car.speed_forward.abs() < 0.05, "speed over the ground {}", car.speed_forward);
    assert!(world.body(car.body).velocity.length() > 6.0);
}

#[test]
fn every_ready_vehicle_drives() {
    type Build = (fn() -> VehicleSettings, fn() -> EngineSettings, fn() -> GearboxSettings);
    let garage: [Build; 7] = [
        (VehicleSettings::sports_coupe, EngineSettings::straight_six, GearboxSettings::five_speed_automatic),
        (VehicleSettings::city_car, EngineSettings::three_cylinder, GearboxSettings::five_speed_economy),
        (VehicleSettings::compact, EngineSettings::turbo_four_96kw, GearboxSettings::six_speed_automatic),
        (VehicleSettings::awd_hatch, EngineSettings::turbo_four_235kw, GearboxSettings::seven_speed_dual_clutch),
        (VehicleSettings::supercar, EngineSettings::twin_turbo_v8, GearboxSettings::seven_speed_racing),
        (VehicleSettings::minibus, EngineSettings::van_diesel, GearboxSettings::five_speed_van),
        (VehicleSettings::box_truck, EngineSettings::truck_diesel, GearboxSettings::six_speed_truck),
    ];
    for (i, (settings, engine, gearbox)) in garage.into_iter().enumerate() {
        let settings = settings();
        let mass = settings.mass;
        let (mut world, mut car) = spawn_in(
            World::flat(Surface::DRY_ASPHALT),
            settings,
            Some(Box::new(CombustionDrive::new(engine(), gearbox()))),
        );
        let load: Real = car.wheels().map(|w| w.load).sum();
        assert!((load - mass * G).abs() < 0.02 * mass * G, "vehicle {i}: load {load}");
        run(&mut world, &mut car, 10.0, VehicleInput { throttle: 1.0, ..Default::default() });
        let fast = car.speed_kmh();
        assert!(fast > 35.0 && fast.is_finite(), "vehicle {i}: {fast} km/h after 10 s");
        run(&mut world, &mut car, 2.0, VehicleInput { throttle: 0.5, steer: 0.5, ..Default::default() });
        run(&mut world, &mut car, 12.0, VehicleInput { brake: 1.0, ..Default::default() });
        assert!(car.speed_forward.abs() < 0.2, "vehicle {i}: did not stop");
        let body = world.body(car.body);
        assert!(body.rotation.rotate(Vec3::UP).y > 0.9, "vehicle {i}: fell over");
    }
}

#[test]
fn burnout_spins_the_rear_and_holds_the_front() {
    let (mut world, mut car) = coupe();
    run(&mut world, &mut car, 3.0, VehicleInput { throttle: 1.0, brake: 1.0, burnout: 1.0, ..Default::default() });
    assert!(car.axles[1].wheels().iter().all(|w| w.is_spinning), "rear wheels do not spin");
    assert!(car.speed_forward.abs() < 1.5, "crept away: {}", car.speed_forward);
    assert_eq!(car.gear(), 1, "shifted up in a burnout");
}

#[test]
fn reset_forgets_everything() {
    let (mut world, mut car) = coupe();
    run(&mut world, &mut car, 5.0, VehicleInput { throttle: 1.0, steer: 0.4, ..Default::default() });
    world.teleport(car.body, vec3(0.0, 0.2, 0.0), Quat::IDENTITY);
    car.reset();
    assert_eq!(car.speed_forward, 0.0);
    assert_eq!(car.gear(), 1);
    assert!(car.wheels().all(|w| w.angular_velocity == 0.0));
    run(&mut world, &mut car, 2.0, VehicleInput::default());
    assert!(world.body(car.body).velocity.length() < 0.02);
}

#[test]
fn visuals_follow_the_physics_and_never_write_back() {
    let (mut world, mut car) = coupe();
    run(&mut world, &mut car, 2.0, VehicleInput { throttle: 0.5, steer: 1.0, ..Default::default() });
    let body = Pose::new(world.body(car.body).position, world.body(car.body).rotation);
    for _ in 0..30 {
        car.update_visuals(1.0 / 144.0);
    }
    let poses = car.wheel_poses(body);
    assert_eq!(poses.len(), 4);
    let ground_clearance = poses[0].position.y;
    assert!((ground_clearance - 0.35).abs() < 0.03, "front left wheel centre at {ground_clearance} m");
    let knuckle = pe_car_controller::visuals::knuckle_angle(body, poses[1].rotation);
    assert!((knuckle - car.axles[0].right.visual_steer_angle).abs() < 0.01);
    assert!(knuckle > 1.0, "wheels turn right for steer +1");
    assert!(!car.debug_shapes(body).is_empty());
}
