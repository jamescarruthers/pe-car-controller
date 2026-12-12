# Using the library

Every snippet here compiles against the crate as it stands. `use pe_car_controller::prelude::*;`
brings in the common types.

## 1. The smallest working car

```rust
use pe_car_controller::prelude::*;

let settings = VehicleSettings::sports_coupe();
let mut world = World::flat(Surface::DRY_ASPHALT);          // built-in physics world
let body = world.add_body(
    RigidBody::box_shaped(settings.mass, vec3(1.8, 1.2, 4.4), settings.center_of_mass)
        .at(vec3(0.0, 0.2, 0.0), Quat::IDENTITY),
);
let mut car = Vehicle::new(body, settings, Some(Box::new(CombustionDrive::default())));

let dt = 1.0 / 50.0;
loop {
    car.input = VehicleInput { throttle: 1.0, ..Default::default() };
    car.simulate(&mut world, dt);   // reads the body, adds this step's forces
    world.step(dt);                 // the physics engine integrates and clears the forces
    # break;
}
```

Order per step, always: set `car.input`, `car.simulate`, then the physics
engine's step. The body's origin is the vehicle's local frame; mounts, axle
positions and the centre of mass are given relative to it.

Spawn the body a little above its ride height and let it settle for a second
or two before measuring anything.

## 2. Input

`VehicleInput` is what the step reads:

| Field | Range | Meaning |
|---|---|---|
| `throttle` | −1…1 | negative asks for reverse (selected only below 1 m/s) |
| `brake` | 0…1 | share of `max_brake_torque` |
| `handbrake` | 0…1 | share of `max_handbrake_torque`; also read as "I want to slide" |
| `burnout` | 0…1 | line lock: releases the brake on the axle that spins |
| `steer` | −1…1 | **curvature**, not a wheel angle: 1 is the tightest turn; +1 is right |

An AI driver, a replay or a wheel-and-pedal set writes `VehicleInput` directly.

For keys or a gamepad, put `KeyboardDriver` in between. It ramps the pedals up
to what the tires pass on, turns "both pedals at a standstill" into a burnout,
and makes the brake key reverse from rest:

```rust
# use pe_car_controller::prelude::*;
# let settings = VehicleSettings::sports_coupe();
# let mut world = World::flat(Surface::DRY_ASPHALT);
# let body = world.add_body(RigidBody::box_shaped(settings.mass, vec3(1.8, 1.2, 4.4), settings.center_of_mass));
# let mut car = Vehicle::new(body, settings, None);
# let dt = 0.02;
let mut driver = KeyboardDriver::new();
// each fixed step:
let controls = DriverControls { accelerator: 1.0, brake: 0.0, handbrake: 0.0, steer: 0.3 };
car.input = driver.update(controls, &car, dt);
```

`driver.ramps = false` passes analogue pedals through unchanged;
`driver.auto_reverse = false` keeps brake and reverse apart. Call
`driver.reset()` when you reset the car.

Throttle against the selected gear does nothing: a car rolling backwards in
reverse with positive throttle only coasts. Brake first (the `KeyboardDriver`
does this for you).

## 3. Assists

`car.assists` is an `AssistSettings` with four strengths, each 0…1:
`steering`, `traction`, `drift`, `brakes`. Default is `AssistSettings::FULL`
(a keyboard driver); `AssistSettings::OFF` suits a wheel and pedals. They can
be changed at any time. What each does is in [model.md](model.md#assists).

Tune a new vehicle with the assists off; switch them on last.

## 4. Settings and presets

```rust
# use pe_car_controller::prelude::*;
let mut settings = VehicleSettings::compact();        // or sports_coupe, city_car, awd_hatch, supercar, minibus, box_truck
settings.speed_limit = 130.0;                         // km/h, 0 = none
settings.axles[0].tire = TireSettings::touring();     // sport, eco, touring, ultra_high_performance, semi_slick, truck
settings.axles[1].anti_roll_rate = 12_000.0;

let drive = CombustionDrive::new(EngineSettings::turbo_four_96kw(), GearboxSettings::six_speed_automatic());
```

- `VehicleSettings::axles` may hold any number of axles. An axle is "rear" if
  it sits behind the centre of mass (the rearmost one if none does).
- `drive_share` is normalised over all axles: `1.0` rear only is rear-wheel
  drive, `1.0` on both is a 50:50 all-wheel drive.
- `turn_center` is the z position of the line all wheels turn about. On the
  rear axle, only the front steers. Move it and every axle off the line
  steers; axles behind it steer the other way (four-wheel steering).
- `turning_circle` is kerb to kerb, in metres; `VehicleSettings::turning_circle_from_data_sheet` converts a data-sheet figure.
- `settings::start_suspension(mass, wheel_count, travel, gravity)` gives start
  values for spring and damper; `settings::damping_ratio` checks them.
- `GearboxSettings::scale_final_drive` keeps road speed per rpm when your wheel
  radius differs from the real car's.

Change settings on a live vehicle with
`car.update_settings(|s| s.drag_area = 0.7);`. Swap engine or gearbox with
`car.drive_as_mut::<CombustionDrive>().unwrap().set_engine(...)`.

With the `serde` feature every settings type serialises, so one JSON file can
feed this crate and another port.

## 5. Drives

`Vehicle::drive` is `Option<Box<dyn VehicleDrive>>`:

- `CombustionDrive::new(engine, gearbox)`: torque curve, automatic clutch, rev
  limiter, engine braking, automatic gearbox with one reverse gear.
- `ElectricDrive::new(MotorSettings)`: full torque from rest, constant power
  above base speed, hard cut at max rpm, holds the speed limit by braking.
- `None`: a trailer or soapbox.

To write your own, implement `VehicleDrive`. `simulate` receives a
`DriveContext` (wheel speeds of the previous step, ground contact, drift
intent, speed limit) and returns the **total torque at the driven wheels** in
N·m, negative for backwards. `inertia()` returns what the driven wheels feel
of the driveline, in kg·m².

Read-outs: `car.rpm()`, `car.gear()` (−1 reverse, 0 none), `car.speed_kmh()`,
`car.drive_as::<CombustionDrive>()` for `clutch`, `is_at_limiter`, `engine_torque`.

## 6. Reading the car

| Read | Meaning |
|---|---|
| `car.speed_forward`, `car.speed_kmh()` | along the car's axis, relative to the ground under it |
| `car.travel_speed` | as above, but a slide with the tail round still counts as forwards; pedals and gearbox read this |
| `car.slide_angle()`, `car.drift_intent()`, `car.drift_control()` | driver-intent states |
| `car.report` | `StepReport` of the last step: clamped input, limited steer and handbrake, drive torque, counter-steer share, local velocities, assist states |
| `car.axles[i].left` / `.right` | each `Wheel`: `is_grounded`, `load`, `spring_length`, `slip_ratio`, `slip_angle_deg`, `is_spinning`, `is_locked`, `is_rolling`, `force`, `contact_point`, `surface_grip` |
| `car.wheels()` | all wheels, axle by axle, left before right |

For slip read-outs, tire marks and sound use `wheel.shown_slip_speed()` and
`wheel.shown_angular_velocity`, not `angular_velocity`: the physics speed of a
rolling wheel carries one step's drive torque and would look like wheelspin.

## 7. Visuals (once per rendered frame)

```rust
# use pe_car_controller::prelude::*;
# use pe_car_controller::visuals::*;
# let settings = VehicleSettings::sports_coupe();
# let mut world = World::flat(Surface::DRY_ASPHALT);
# let body = world.add_body(RigidBody::box_shaped(settings.mass, vec3(1.8, 1.2, 4.4), settings.center_of_mass));
# let mut car = Vehicle::new(body, settings, None);
# let frame_time = 1.0 / 60.0;
# let (previous, current, alpha) = (Pose::default(), Pose::default(), 0.5);
let rendered = Pose::interpolate(previous, current, alpha); // or your engine's interpolated transform
car.update_visuals(frame_time);                 // advances shown spin and visible steer (200°/s)
let wheel_poses = car.wheel_poses(rendered);    // axle by axle, left before right

// Chassis parts read the wheels as drawn, never the physics values:
let angle = knuckle_angle(rendered, wheel_poses[0].rotation);
let spring = Link::SPRING.stretch(rendered, /* lower mount */ wheel_poses[0].position, /* upper mount */ rendered.transform_point(vec3(-0.74, 0.67, 1.51)));
let steering_wheel = steering_wheel_rotation(first_steered_angle(&[angle]));
```

Wheel rotation is body × steer about y × camber about z × spin about x, spin
last. `Link::stretch` returns position, rotation and the scale for the long
axis only. `car.debug_shapes(pose)` gives rays, wheel circles, tire forces,
centre of mass and the turn-centre line.

On a reset or teleport: move the body with zero velocity, call `car.reset()`,
and move the rendered transform too.

## 8. Your own loop

```rust
use pe_car_controller::fixed_step::FixedStep;
let mut clock = FixedStep::default();           // 50 Hz, at most 0.25 s of catch-up per frame
# let frame_time = 0.016;
for _ in 0..clock.advance(frame_time) {
    // set input; car.simulate(&mut world, clock.step); world.step(clock.step);
}
let alpha = clock.alpha();                      // blend between the last two poses for drawing
```

Never run the controller once per frame, and never use a per-frame factor such
as `speed *= 0.9`.

## 9. A physics engine of your own

Implement `Physics` (`src/physics.rs`) for your engine. The controller needs:

| Method | Notes |
|---|---|
| `position`, `rotation`, `velocity`, `angular_velocity` | the **simulation** pose, not the interpolated transform; velocity is that of the centre of mass |
| `center_of_mass` | in the body's local frame |
| `point_velocity(body, world_point)` | v + ω × (p − c); `porting::point_velocity` if the engine has none |
| `add_force_at_position(body, force, world_point)` | world space; must act for one step only |
| `raycast(origin, direction, max_distance, ignore)` | nearest ground hit, skipping the vehicle's own colliders and triggers; return the hit body (for moving ground) and the `Surface` |
| `is_kinematic(body)` | true for static and kinematic ground; a dynamic ground body gets the reaction force |
| `gravity()` | only read, for the assists' limits |

Engine traps, each of which makes a fresh port "go wild":

- **Rapier**: forces persist. Call `reset_forces` and `reset_torques` at the
  start of every step.
- **Unreal**: centimetres and +X forward, +Z up. Convert at the border with
  `porting::from_unreal`, `to_unreal`, `force_to_unreal`. Use a fixed async
  physics tick.
- **Godot**: `apply_force` takes an offset from the body origin
  (`porting::offset_from_origin`); set a custom centre of mass; set damping to
  *Replace* with 0.
- **Right-handed engines** (Godot, three.js, Bevy/Rapier): the math is
  unchanged, the car is mirrored. Negate the steer input
  (`porting::right_handed_steer`) and mount visual wheels by side, or turn the
  body 180° about up to use the engine's usual −Z forward.
- **Any engine**: the ray must not hit the car's own collider; give the body a
  collider or an explicit inertia (inertia 1 makes it spin like a matchbox);
  set the centre of mass yourself, low (0.4–0.55 m for cars).

Surfaces: return `Surface { grip, rolling_resistance }` per hit. Presets are on
`Surface` (`DRY_ASPHALT`, `WET_ASPHALT`, `GRAVEL`, `SNOW`, `ICE`, …);
`Surface::from_peak_friction` builds one from a friction coefficient.

## 10. The built-in world (`sim`)

`World::flat(surface)`, `World::slope(deg, surface)`, `add_plane`,
`add_patch(center, radius, surface)` for ice or gravel on a plane,
`add_platform(center, half_extents, surface)` for a kinematic box that can
move (set `world.body_mut(handle).velocity`), `teleport`, `step(dt)`.

It has no collisions between bodies or between a body and the ground: the car
stands on its springs only. Use it for tests, tools and servers, not as a game
physics engine.
