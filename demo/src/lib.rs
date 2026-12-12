//! Browser demo: the car controller on Rapier, drawn by three.js.
//!
//! All physics is here, compiled to WebAssembly. JavaScript sends the keys,
//! calls [`Demo::frame`] once per rendered frame and reads back poses.

pub mod world;

use pe_car_controller::fixed_step::FixedStep;
use pe_car_controller::prelude::*;
use pe_car_controller::visuals::wheel_pose;
use rapier3d::prelude as rp;
use wasm_bindgen::prelude::*;
use world::{handle_of, to_rp, RapierWorld, GRAVITY};

/// The seven ready vehicles with the engine and gearbox that suit each.
type Build = (&'static str, fn() -> VehicleSettings, fn() -> EngineSettings, fn() -> GearboxSettings);

const GARAGE: [Build; 7] = [
    ("Sports coupé", VehicleSettings::sports_coupe, EngineSettings::straight_six, GearboxSettings::five_speed_automatic),
    ("City car", VehicleSettings::city_car, EngineSettings::three_cylinder, GearboxSettings::five_speed_economy),
    ("Compact", VehicleSettings::compact, EngineSettings::turbo_four_96kw, GearboxSettings::six_speed_automatic),
    ("AWD hatch", VehicleSettings::awd_hatch, EngineSettings::turbo_four_235kw, GearboxSettings::seven_speed_dual_clutch),
    ("Supercar", VehicleSettings::supercar, EngineSettings::twin_turbo_v8, GearboxSettings::seven_speed_racing),
    ("Minibus", VehicleSettings::minibus, EngineSettings::van_diesel, GearboxSettings::five_speed_van),
    ("Box truck", VehicleSettings::box_truck, EngineSettings::truck_diesel, GearboxSettings::six_speed_truck),
];

/// One box of the scene, for the renderer.
struct Shape {
    half: Vec3,
    color: &'static str,
    /// Index into the moving bodies, or −1 for a fixed box.
    moving: i32,
    pose: Pose,
    /// Offset of the box in its body's space.
    offset: Vec3,
}

struct Mover {
    body: rp::RigidBodyHandle,
    previous: Pose,
    current: Pose,
}

#[wasm_bindgen]
pub struct Demo {
    world: RapierWorld,
    car: Vehicle,
    car_body: rp::RigidBodyHandle,
    driver: KeyboardDriver,
    controls: DriverControls,
    clock: FixedStep,
    time: f32,
    /// Every body the renderer follows; the car is the first.
    movers: Vec<Mover>,
    shapes: Vec<Shape>,
    shuttle: rp::RigidBodyHandle,
    vehicle_index: usize,
    electric: bool,
    spawn: Pose,
    max_rpm: f32,
}

fn quat_to_scaled_axis(q: Quat) -> rp::Vector {
    let angle = 2.0 * q.w.clamp(-1.0, 1.0).acos();
    let s = (1.0 - q.w * q.w).max(0.0).sqrt();
    if s < 1e-6 {
        rp::Vector::ZERO
    } else {
        rp::Vector::new(q.x / s * angle, q.y / s * angle, q.z / s * angle)
    }
}

#[wasm_bindgen]
impl Demo {
    #[wasm_bindgen(constructor)]
    pub fn new(vehicle_index: usize, electric: bool) -> Demo {
        let vehicle_index = vehicle_index.min(GARAGE.len() - 1);
        let (_, settings, engine, gearbox) = GARAGE[vehicle_index];
        let settings = settings();
        let clock = FixedStep::default(); // 50 Hz, the step the controller is tuned for
        let mut world = RapierWorld::new(clock.step);
        let mut shapes = Vec::new();
        let mut movers = Vec::new();

        // --- The car: one rigid body. Mass and centre of mass come from the settings,
        // not from the collider, which only keeps the body off the ground and the crates.
        let front = settings.axles.iter().map(|a| a.position).fold(f32::MIN, f32::max);
        let rear = settings.axles.iter().map(|a| a.position).fold(f32::MAX, f32::min);
        let track = settings.axles.iter().map(|a| a.track_width).fold(0.0, f32::max);
        let axle = &settings.axles[0];
        let floor = axle.mount_height - axle.suspension_travel * 0.75 - axle.wheel_radius + 0.22;
        let height = (settings.center_of_mass.y - floor) * 2.0 + 0.25;
        let half = vec3(track * 0.5 - 0.1, height * 0.5, (front - rear) * 0.5 + axle.wheel_radius + 0.25);
        let center = vec3(0.0, floor + half.y, (front + rear) * 0.5);
        let k = settings.mass / 3.0;
        let inertia = rp::Vector::new(
            k * (half.y * half.y + half.z * half.z),
            k * (half.x * half.x + half.z * half.z),
            k * (half.x * half.x + half.y * half.y),
        );
        let spawn = Pose::new(vec3(0.0, axle.wheel_radius + axle.suspension_travel * 0.7 - axle.mount_height + 0.05, 0.0), Quat::IDENTITY);
        let car_body = world.add(
            rp::RigidBodyBuilder::dynamic()
                .translation(to_rp(spawn.position))
                .additional_mass_properties(rp::MassProperties::new(to_rp(settings.center_of_mass), settings.mass, inertia))
                .can_sleep(false)
                .ccd_enabled(true),
            rp::ColliderBuilder::cuboid(half.x, half.y, half.z).translation(to_rp(center)).density(0.0).friction(0.3),
        );
        movers.push(Mover { body: car_body, previous: spawn, current: spawn });
        shapes.push(Shape { half, color: "car", moving: 0, pose: spawn, offset: center });

        // --- Fixed ground. Each surface is a collider with its own grip.
        let fixed = |world: &mut RapierWorld, shapes: &mut Vec<Shape>, center: Vec3, half: Vec3, rotation: Quat, surface: Surface, color: &'static str| {
            let id = world.surface_id(surface);
            world.add(
                rp::RigidBodyBuilder::fixed().translation(to_rp(center)).rotation(quat_to_scaled_axis(rotation)),
                rp::ColliderBuilder::cuboid(half.x, half.y, half.z).user_data(id),
            );
            shapes.push(Shape { half, color, moving: -1, pose: Pose::new(center, rotation), offset: Vec3::ZERO });
        };
        fixed(&mut world, &mut shapes, vec3(0.0, -0.5, 0.0), vec3(300.0, 0.5, 300.0), Quat::IDENTITY, Surface::DRY_ASPHALT, "asphalt");
        // Thin slabs of other surfaces lie on the asphalt; the wheel's ray meets them first.
        fixed(&mut world, &mut shapes, vec3(-30.0, 0.0, 40.0), vec3(12.0, 0.01, 30.0), Quat::IDENTITY, Surface::ICE, "ice");
        fixed(&mut world, &mut shapes, vec3(30.0, 0.0, 40.0), vec3(12.0, 0.01, 30.0), Quat::IDENTITY, Surface::GRAVEL, "gravel");
        fixed(&mut world, &mut shapes, vec3(-30.0, 0.0, -40.0), vec3(12.0, 0.01, 30.0), Quat::IDENTITY, Surface::WET_ASPHALT, "wet");
        // A jump: up a 12° ramp and off the end.
        let ramp = Quat::axis_angle(Vec3::RIGHT, -12.0);
        fixed(&mut world, &mut shapes, vec3(10.0, 0.62, 90.0), vec3(4.0, 0.5, 8.0), ramp, Surface::DRY_ASPHALT, "ramp");
        // A bank to drive along, 18° to the side.
        let bank = Quat::axis_angle(Vec3::FORWARD, 18.0);
        fixed(&mut world, &mut shapes, vec3(62.0, 1.0, -40.0), vec3(8.0, 0.5, 30.0), bank, Surface::DRY_ASPHALT, "ramp");
        // A hill: up, across, down.
        let up = Quat::axis_angle(Vec3::RIGHT, -15.0);
        let down = Quat::axis_angle(Vec3::RIGHT, 15.0);
        fixed(&mut world, &mut shapes, vec3(-70.0, 1.55, -15.5), vec3(5.0, 0.5, 8.0), up, Surface::DRY_ASPHALT, "ramp");
        fixed(&mut world, &mut shapes, vec3(-70.0, 3.6, 0.0), vec3(5.0, 0.5, 8.0), Quat::IDENTITY, Surface::DRY_ASPHALT, "ramp");
        fixed(&mut world, &mut shapes, vec3(-70.0, 1.55, 15.5), vec3(5.0, 0.5, 8.0), down, Surface::DRY_ASPHALT, "ramp");
        // Kerbs to cross: one wheel after the other.
        for i in 0..6 {
            let side = if i % 2 == 0 { -1.0 } else { 1.0 };
            fixed(&mut world, &mut shapes, vec3(18.0 + side * 1.1, 0.0, -20.0 - i as f32 * 3.0), vec3(1.0, 0.07, 0.5), Quat::IDENTITY, Surface::DRY_ASPHALT, "kerb");
        }

        // --- Moving ground: the tires work against the ground under each wheel.
        let kinematic = |world: &mut RapierWorld, shapes: &mut Vec<Shape>, movers: &mut Vec<Mover>, center: Vec3, half: Vec3, color: &'static str| {
            let body = world.add(
                rp::RigidBodyBuilder::kinematic_velocity_based().translation(to_rp(center)),
                rp::ColliderBuilder::cuboid(half.x, half.y, half.z).user_data(0),
            );
            let pose = Pose::new(center, Quat::IDENTITY);
            shapes.push(Shape { half, color, moving: movers.len() as i32, pose, offset: Vec3::ZERO });
            movers.push(Mover { body, previous: pose, current: pose });
            body
        };
        let turntable = kinematic(&mut world, &mut shapes, &mut movers, vec3(30.0, -0.44, -90.0), vec3(9.0, 0.5, 9.0), "turntable");
        world.bodies[turntable].set_angvel(rp::Vector::new(0.0, 0.5, 0.0), true);
        let shuttle = kinematic(&mut world, &mut shapes, &mut movers, vec3(-20.0, -0.44, -90.0), vec3(5.0, 0.5, 7.0), "shuttle");

        // --- Crates to hit and to drive over. A wheel on a crate pushes it down as hard as it is pushed up.
        for i in 0..18 {
            let (column, level) = (i % 6, i / 6);
            let center = vec3(-11.0 + column as f32 * 0.75 + level as f32 * 0.37, 0.35 + level as f32 * 0.7, 30.0);
            if column + level >= 6 {
                continue;
            }
            let body = world.add(
                rp::RigidBodyBuilder::dynamic().translation(to_rp(center)),
                rp::ColliderBuilder::cuboid(0.35, 0.35, 0.35).density(80.0).friction(0.6).user_data(0),
            );
            let pose = Pose::new(center, Quat::IDENTITY);
            shapes.push(Shape { half: vec3(0.35, 0.35, 0.35), color: "crate", moving: movers.len() as i32, pose, offset: Vec3::ZERO });
            movers.push(Mover { body, previous: pose, current: pose });
        }

        let engine = engine();
        let max_rpm = if electric { MotorSettings::default().max_rpm } else { engine.max_rpm };
        let drive: Box<dyn VehicleDrive> = if electric {
            Box::new(ElectricDrive::default())
        } else {
            Box::new(CombustionDrive::new(engine, gearbox()))
        };
        let car = Vehicle::new(handle_of(car_body), settings, Some(drive));

        Demo {
            world,
            car,
            car_body,
            driver: KeyboardDriver::new(),
            controls: DriverControls::default(),
            clock,
            time: 0.0,
            movers,
            shapes,
            shuttle,
            vehicle_index,
            electric,
            spawn,
            max_rpm,
        }
    }

    /// Names of the vehicles, one per line.
    pub fn vehicle_names() -> String {
        GARAGE.iter().map(|v| v.0).collect::<Vec<_>>().join("\n")
    }

    pub fn vehicle_index(&self) -> usize {
        self.vehicle_index
    }

    pub fn is_electric(&self) -> bool {
        self.electric
    }

    /// What the keys ask for. `steer` +1 is right.
    pub fn set_controls(&mut self, accelerator: f32, brake: f32, handbrake: f32, steer: f32) {
        self.controls = DriverControls { accelerator, brake, handbrake, steer };
    }

    /// Strength of each assist, 0…1.
    pub fn set_assists(&mut self, steering: f32, traction: f32, drift: f32, brakes: f32) {
        self.car.assists = AssistSettings { steering, traction, drift, brakes };
    }

    /// Pedal ramps for keys: on, throttle and brake build up to what the tires pass on.
    pub fn set_pedal_ramps(&mut self, on: bool) {
        self.driver.ramps = on;
    }

    /// Puts the car back, upright and at rest. `at_spawn` returns it to the start; otherwise it is righted where it is.
    pub fn reset(&mut self, at_spawn: bool) {
        let mut pose = self.spawn;
        if !at_spawn {
            let here = self.world.pose(self.car_body);
            let forward = here.rotation.rotate(Vec3::FORWARD);
            let heading = forward.x.atan2(forward.z).to_degrees();
            pose = Pose::new(vec3(here.position.x, here.position.y.max(0.0) + self.spawn.position.y + 0.5, here.position.z), Quat::axis_angle(Vec3::UP, heading));
        }
        let body = &mut self.world.bodies[self.car_body];
        body.set_translation(to_rp(pose.position), true);
        body.set_rotation(rp::Rotation::from_xyzw(pose.rotation.x, pose.rotation.y, pose.rotation.z, pose.rotation.w), true);
        body.set_linvel(rp::Vector::ZERO, true);
        body.set_angvel(rp::Vector::ZERO, true);
        body.reset_forces(true);
        body.reset_torques(true);
        self.car.reset();
        self.driver.reset();
        // Move the drawn pose with the body, so interpolation does not smear the jump.
        self.movers[0].previous = pose;
        self.movers[0].current = pose;
    }

    /// One rendered frame: runs as many fixed steps as the frame time holds,
    /// then advances the visible wheels. Returns the number of steps run.
    pub fn frame(&mut self, frame_time: f32) -> u32 {
        let steps = self.clock.advance(frame_time);
        for _ in 0..steps {
            self.step();
        }
        self.car.update_visuals(frame_time.clamp(0.0, 0.25));
        steps
    }

    fn step(&mut self) {
        let dt = self.clock.step;
        self.time += dt;
        // The shuttle slides from side to side.
        let speed = 4.0 * (self.time * 0.4).cos();
        self.world.bodies[self.shuttle].set_linvel(rp::Vector::new(speed, 0.0, 0.0), true);

        self.world.reset_forces(); // Rapier keeps forces until they are reset
        self.car.input = self.driver.update(self.controls, &self.car, dt);
        self.car.simulate(&mut self.world, dt); // adds this step's forces
        self.world.step();

        for mover in &mut self.movers {
            mover.previous = mover.current;
            mover.current = self.world.pose(mover.body);
        }
    }

    /// The scene's boxes as JSON, for the renderer to build its meshes once.
    pub fn scene(&self) -> String {
        let boxes: Vec<String> = self
            .shapes
            .iter()
            .map(|s| {
                let (p, q, o) = (s.pose.position, s.pose.rotation, s.offset);
                format!(
                    r#"{{"half":[{},{},{}],"color":"{}","moving":{},"position":[{},{},{}],"rotation":[{},{},{},{}],"offset":[{},{},{}]}}"#,
                    s.half.x, s.half.y, s.half.z, s.color, s.moving, p.x, p.y, p.z, q.x, q.y, q.z, q.w, o.x, o.y, o.z
                )
            })
            .collect();
        let wheels: Vec<String> = self
            .car
            .settings()
            .axles
            .iter()
            .flat_map(|a| [a, a])
            .map(|a| format!(r#"{{"radius":{},"width":{}}}"#, a.wheel_radius, (a.wheel_radius * 0.62).min(0.32)))
            .collect();
        format!(
            r#"{{"boxes":[{}],"wheels":[{}],"movers":{},"maxRpm":{},"name":"{}"}}"#,
            boxes.join(","),
            wheels.join(","),
            self.movers.len(),
            self.max_rpm,
            GARAGE[self.vehicle_index].0
        )
    }

    /// Poses as drawn this frame, seven numbers each (position, then rotation
    /// x y z w): every moving body, then every wheel. Bodies are blended
    /// between the last two physics steps; the wheels hang on the blended car.
    pub fn poses(&self) -> Vec<f32> {
        let alpha = self.clock.alpha();
        let mut out = Vec::with_capacity((self.movers.len() + self.car.settings().wheel_count()) * 7);
        let mut push = |pose: Pose| {
            let (p, q) = (pose.position, pose.rotation);
            out.extend_from_slice(&[p.x, p.y, p.z, q.x, q.y, q.z, q.w]);
        };
        for mover in &self.movers {
            push(Pose::interpolate(mover.previous, mover.current, alpha));
        }
        let rendered = Pose::interpolate(self.movers[0].previous, self.movers[0].current, alpha);
        for (axle, settings) in self.car.axles.iter().zip(&self.car.settings().axles) {
            push(wheel_pose(&axle.left, settings, rendered));
            push(wheel_pose(&axle.right, settings, rendered));
        }
        out
    }

    /// Gauges: twelve numbers for the car, then eight per wheel.
    ///
    /// Car: km/h, rpm, gear, throttle, brake, steer after the assist,
    /// handbrake, slide angle, drift intent, drift control, wheels on the
    /// ground, upright (the body's up axis against the world's).
    /// Wheel: flags (1 grounded, 2 spinning, 4 locked, 8 anti-lock at work),
    /// slip ratio, slip angle, load as a share of the static load, surface
    /// grip, contact point x y z.
    pub fn telemetry(&self) -> Vec<f32> {
        let car = &self.car;
        let report = &car.report;
        let up = self.world.pose(self.car_body).rotation.rotate(Vec3::UP).y;
        let grounded = car.wheels().filter(|w| w.is_grounded).count();
        let mut out = vec![
            car.speed_kmh(),
            car.rpm(),
            car.gear() as f32,
            report.input.throttle,
            report.input.brake,
            report.steer,
            report.handbrake,
            car.slide_angle(),
            car.drift_intent(),
            car.drift_control(),
            grounded as f32,
            up,
        ];
        let static_load = car.settings().mass * GRAVITY / car.settings().wheel_count().max(1) as f32;
        for wheel in car.wheels() {
            let flags = wheel.is_grounded as u8
                | (wheel.is_spinning as u8) << 1
                | (wheel.is_locked as u8) << 2
                | (wheel.is_anti_lock_active as u8) << 3;
            let point = wheel.contact_point;
            out.extend_from_slice(&[
                flags as f32,
                wheel.slip_ratio,
                wheel.slip_angle_deg,
                wheel.load / static_load,
                wheel.surface_grip,
                point.x,
                point.y,
                point.z,
            ]);
        }
        out
    }
}
