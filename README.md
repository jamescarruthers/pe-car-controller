# pe-car-controller

Rust implementation of [vehicle-fundamentals.prototypeeverything.com](https://vehicle-fundamentals.prototypeeverything.com)
(version 1.6.3): a raycast car controller on one rigid body. One ray per
wheel; suspension, tires, drivetrain, steering and driving assists are the
controller's own math. It has no physics engine inside and no dependencies.

```rust
use pe_car_controller::prelude::*;

let settings = VehicleSettings::sports_coupe();
let mut world = World::flat(Surface::DRY_ASPHALT); // built-in test world; or your engine
let body = world.add_body(
    RigidBody::box_shaped(settings.mass, vec3(1.8, 1.2, 4.4), settings.center_of_mass)
        .at(vec3(0.0, 0.2, 0.0), Quat::IDENTITY),
);
let mut car = Vehicle::new(body, settings, Some(Box::new(CombustionDrive::default())));

let dt = 1.0 / 50.0;
for _ in 0..250 {
    car.input = VehicleInput { throttle: 1.0, ..Default::default() };
    car.simulate(&mut world, dt); // adds this step's forces
    world.step(dt);               // the physics engine moves the body
}
println!("{:.0} km/h in gear {}", car.speed_kmh(), car.gear());
```

## What is in it

- **Suspension**: ray contact, spring and damper against the ground's speed, anti-roll bar, moving ground.
- **Tire**: grip curves with a peak, four wheel states (holding, locked, spinning, rolling), combined slip, friction circle, relaxation, torque limit, rolling resistance, surface grip.
- **Steering**: steer as curvature, Ackermann, one turn centre for any number of axles.
- **Drivetrain**: combustion engine with automatic clutch, rev limiter, engine braking and automatic gearbox; electric motor; open and limited-slip differential; driveline inertia.
- **Assists**: steering limit, counter-steer detection, traction control with traction brake, anti-lock brakes, drift assist, handbrake limit, burnout, pedal ramps for keys.
- **Body**: brakes and handbrake, air drag, speed limit.
- **Visuals**: wheel poses with camber and shown spin, carriers, knuckles, stretched links, steering wheel, debug shapes.
- **Tools**: fixed-step clock, conversions for Unreal, Godot and right-handed engines, test drives with predictions, a small physics world for tests.

To use it with a game engine, implement the `Physics` trait: a ray down, a
force at a point, the velocity at a point, gravity.

## Features

| Feature | Effect |
|---|---|
| `f64` | every number is `f64` instead of `f32` |
| `serde` | settings types derive `Serialize` and `Deserialize` |

## Demo

[demo/](demo/README.md) runs the controller on Rapier in a web browser:
seven vehicles, both drives, every assist on a switch.

## Documentation

- [docs/usage.md](docs/usage.md): how to use each part, with code
- [docs/model.md](docs/model.md): what the physics computes and in what order
- [docs/testing.md](docs/testing.md): tests, test drives, expected figures
- [docs/troubleshooting.md](docs/troubleshooting.md): symptom, cause, where to look
- [AGENTS.md](AGENTS.md): rules for AI agents and contributors

## Test

```bash
cargo test --release
```

```bash
cargo run --release --example test_drives
```

## Source and credit

The model, formulas and constants come from Vehicle Fundamentals, whose
knowledge and code snippets are free to use (MIT-0); its text is not reproduced
here. Preset values the source does not give are estimates; see "Values not
from the source" in [docs/model.md](docs/model.md).
