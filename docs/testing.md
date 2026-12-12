# Testing

## What exists

| Where | What it checks |
|---|---|
| `src/*.rs` (`#[cfg(test)]`) | each module against the worked numbers of the source: Ackermann angles, curve peaks, launch rpm, gear speeds, engine braking, steer limit, drift intent, link stretching |
| `tests/drives.rs` | the whole car on the built-in `sim::World`: the five test drives and the cases where classic raycast cars break |
| doc tests | the examples in `src/lib.rs`, `src/fixed_step.rs`, and every Rust block in `docs/usage.md` and this file |
| `examples/test_drives.rs` | prints the five drives next to their predictions |

```bash
cargo test --release
```

```bash
cargo test --release --features f64
```

```bash
cargo run --release --example test_drives
```

Run both precisions before you commit. Debug builds work but the whole-vehicle
tests are slower.

## The five test drives

Run from a standstill on flat ground, with a scripted driver, at the step the
car is tuned for (50 Hz). All are in `measure`:

| Drive | Driver | Read from the log | Physics predicts |
|---|---|---|---|
| 0–100 km/h | `Acceleration` | `time_to_speed` | `acceleration_time_lower_bound`: t ≥ v / (μ·g·driven weight share) |
| Top speed | `TopSpeedRun` | `top_speed`, gear, rpm | `top_speed`: drive force = air drag + rolling resistance, or the limiter in top gear |
| Braking 100–0 | `Braking` | `braking()` → distance and time, `any_wheel_locked` | `braking_distance`: v² / (2·μ·g) |
| Steady circle | `SteadyCircle` | `peak_lateral_g`, slip angles | a little below the tire's lateral peak grip |
| Drift | `Drift` | `largest_slide_angle`, `time_sliding` | holds a slide, does not spin |

```rust
use pe_car_controller::measure::*;
use pe_car_controller::prelude::*;

let settings = VehicleSettings::sports_coupe();
let mut world = World::flat(Surface::DRY_ASPHALT);
let body = world.add_body(
    RigidBody::box_shaped(settings.mass, vec3(1.8, 1.2, 4.4), settings.center_of_mass)
        .at(vec3(0.0, 0.2, 0.0), Quat::IDENTITY),
);
let mut car = Vehicle::new(body, settings, Some(Box::new(CombustionDrive::default())));
let dt = 1.0 / 50.0;
for _ in 0..100 {                    // settle on the springs first
    car.simulate(&mut world, dt);
    world.step(dt);
}

let log = run_drive(&mut world, &mut car, &mut Braking::default(), dt, 60.0, |w, dt| w.step(dt));
let (distance, _time) = log.braking().unwrap();
let predicted = braking_distance(100.0 / 3.6, 1.0, 9.81);
assert!((distance - predicted).abs() < 0.05 * predicted);
assert!(!log.any_wheel_locked());
let _csv = log.to_csv();             // keep it; compare before and after a change
```

`run_drive` works with any `Physics`: the last argument steps your engine.
Write a new drive by implementing `ScriptedDriver` (`input` and `done`).

## Figures for the default coupé on the built-in world

Measured with this crate at 50 Hz, `f32`:

| Drive | This crate | Reference |
|---|---|---|
| 0–100 km/h | 6.3 s | lower bound 5.7 s (source) |
| Braking 100–0, anti-lock on | 39.1 m, no wheel locked | 39.3 m predicted; the source's own controller measures 39.2 m |
| Steady circle | 0.99 g | tire lateral peak 1.05 |
| Top speed | 246 km/h, 5th gear, about 6630 rpm | force balance gives 261 km/h; see below |
| Drift | about 35° largest slide, no spin | – |

The top speed sits below the force balance for a reason inside the model, not
a fault of the port: a rolling wheel's slip comes from one step's drive torque,
and at high speed that slip reads low on the grip curve, so the tire passes on
less than the torque would allow. The source specifies the wheel this way.

## What the whole-vehicle tests guard

Each is a case the source calls out. If one fails, that page is where to read.

| Test | Guards |
|---|---|
| `settles_on_its_springs` | wheel loads add up to the weight; split matches `static_axle_loads` |
| `parked_car_neither_jitters_nor_creeps` | hold below 0.4 m/s and relaxation |
| `brake_holds_on_a_slope` | static hold on 15°; rolls away without the brake |
| `zero_to_hundred`, `top_speed_comes_out_of_the_physics` | drivetrain, gearbox, air drag |
| `braking_distance_matches_the_prediction` | anti-lock brakes hold the tires at their peak |
| `without_anti_lock_the_wheels_lock_and_the_car_stops_later` | locked-wheel state and slide grip |
| `ice_takes_many_times_the_distance` | surface grip reaches the force **and** the peak the assists read |
| `speed_limit_cuts_only_the_push`, `electric_drive_pulls_and_holds_its_limit` | speed limit, electric drive |
| `steady_circle_reaches_the_tires_grip` | lateral grip, load transfer, steering assist |
| `full_lock_at_speed_does_not_spin_with_the_steering_assist` | steer limit; +1 turns right |
| `handbrake_starts_a_drift_and_the_car_does_not_spin` | drift intent, handbrake limit, counter-steer |
| `burnout_spins_the_rear_and_holds_the_front` | line lock, no shift in a burnout |
| `keyboard_driver_launches_without_wheelspin_and_reverses_from_rest` | pedal ramps with every assist off |
| `rides_a_moving_platform` | velocities relative to the ground under each wheel |
| `every_ready_vehicle_drives` | the seven presets settle, accelerate, steer, stop, stay upright |
| `reset_forgets_everything` | teleport and reset |
| `visuals_follow_the_physics_and_never_write_back` | wheel poses, knuckle angle, debug shapes |

## Writing a new test

- Build the car as above and let it settle (`2 s` is plenty) before asserting.
- Compare against a prediction with a tolerance, not against a number copied
  from a run. State the reason for the tolerance in a comment.
- Read wheel state after `simulate`: `is_locked`, `is_spinning`, `is_rolling`,
  `slip_ratio`, `load`.
- Do not judge "locked" by `angular_velocity == 0`. Below the lock speed
  (`measure::lock_speed`: T·dt·r / I) one step of brake torque stops a rolling
  wheel by design; without anti-lock this reads as locked at low speed.
- For a test that is about brakes or tires rather than the launch, give the
  body a start velocity: `world.body_mut(car.body).velocity = vec3(0.0, 0.0, v);`
- A drive that should behave the same in another port: share the settings as
  JSON (`serde` feature), run the same scripts, compare the CSV logs. A few per
  cent apart is the solver; 20 % is a bug.

## Known limits of the built-in world

No collisions: the car is held up by its springs only, and falls through the
ground if it rolls over. No gyroscopic torque. Planes, boxes on bodies and
circular surface patches are the only ground. Tests that need more belong in
a game engine behind the `Physics` trait.
