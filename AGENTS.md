# Guide for AI agents (and people) working in this repository

`pe-car-controller` is a Rust port of the raycast car controller described at
<https://vehicle-fundamentals.prototypeeverything.com> (version 1.6.3; full text for
machines at `/llms-full.txt` on that site). One rigid body, one ray per wheel, and
the controller's own math for suspension, tires, drivetrain, steering and assists.

Read these before you change or use the code:

| File | Read it when |
|---|---|
| [docs/usage.md](docs/usage.md) | you call the library: set-up, the step loop, input, drives, visuals, a physics engine of your own |
| [docs/model.md](docs/model.md) | you touch the physics: what each module computes, in what order, and why |
| [docs/testing.md](docs/testing.md) | you add or run tests, or judge whether a change made the car worse |
| [docs/troubleshooting.md](docs/troubleshooting.md) | the car does something odd: symptom, likely cause, where to look |

## Commands

```bash
cargo test --release                   # unit tests, whole-vehicle tests, doc tests
cargo test --release --features f64    # the same in double precision
cargo build --features serde           # settings with Serialize/Deserialize
cargo clippy --all-targets             # must stay free of warnings
cargo run --release --example test_drives   # the five test drives with predictions
cargo test --release --manifest-path demo/Cargo.toml   # the browser demo's world, on Rapier
./demo/build.sh                        # WebAssembly for the demo, into demo/www/pkg
```

## Rules that keep the port correct

1. **The source is the specification.** Formulas, constants and the order of
   operations come from Vehicle Fundamentals. Do not "improve" the physics
   from general knowledge; if the car misbehaves, find where the code differs
   from the source first. `docs/model.md` names the source page for each module.
2. **Conventions.** x right, y up, z forward (left-handed, as Unity). Metres,
   kilograms, seconds, newtons, N·m. Angles in settings and in `*_deg` or
   `*_angle` fields are degrees; `angular_velocity` is rad/s; engine speed is rpm.
   Steer +1 turns right. Wheel `side` is −1 left, +1 right.
3. **Three math traps** (`src/math.rs`):
   - `lerp` and `inverse_lerp` clamp to 0…1.
   - `sign(0) == 0`, `sign_pos(0) == +1`. Never use `f32::signum` (it gives +1
     at zero): a parked car would be pushed sideways.
   - Curves are cubic Hermite splines with per-key tangents (`src/curve.rs`),
     the same as Unity's `AnimationCurve`.
4. **`Real`** is `f32`, or `f64` with the `f64` feature. Write `Real`, never a
   bare float type, and plain literals (`0.5`), so both compile.
5. **Order inside the step is part of the model.** Do not reorder
   `Vehicle::simulate`, `Axle::simulate` or `Wheel::simulate` without reading
   "Why this order" in `docs/model.md`. In particular: steer before contacts,
   tire force before wheel spin, brake last, speeds at the very end.
6. **Physics in the step, pictures in the frame.** `Vehicle::simulate` runs in
   the fixed step (tuned for 50 Hz) and reads the simulation pose.
   `Vehicle::update_visuals` and everything in `visuals` run once per rendered
   frame, read only, on the interpolated pose. No visual value feeds the physics.
7. **The controller adds forces; it never moves the body.** All contact with a
   physics engine goes through the `Physics` trait (`src/physics.rs`). Forces
   must be cleared by the engine after each step.
8. **Settings are copied.** `Vehicle` owns its `VehicleSettings`. Change them
   through `Vehicle::update_settings` or `set_settings`, which rebuild what is
   derived from them.
9. **Tests guard behaviour, not bits.** Whole-vehicle tests compare against
   what physics predicts, within a tolerance. A change that moves a figure by a
   few per cent is the solver; 20 % is a bug. Never loosen a tolerance to make
   a test pass without knowing why the figure moved.
10. **Say what is estimated.** Values the source does not give (see "Values
    not from the source" in `docs/model.md`) are marked as estimates. Keep that
    list true when you add presets.

## Module map

| Module | Holds |
|---|---|
| `math` | `Real`, `Vec3`, `Quat`, clamped `lerp`, the two signs, `move_towards`, `fade`, unit constants |
| `curve` | `Curve`, `Key`: Hermite curves for grip and torque |
| `physics` | `Physics` trait, `BodyHandle`, `RayHit`, `Surface` and its presets, `find_ground` |
| `settings` | `VehicleSettings`, `AxleSettings`, `TireSettings`, `EngineSettings`, `GearboxSettings`, `MotorSettings`, presets, suspension start values |
| `input` | `VehicleInput` (what the step reads), `KeyboardDriver` (pedal ramps, burnout, auto reverse) |
| `assists` | `AssistSettings`, `AssistState`, steer limit, wheel limit, counter-steer, drift intent and control, handbrake limit, burnout |
| `wheel` | `Wheel`: ray contact, spring and damper, the four tire states, grip, relaxation, friction circle, wheel spin; `TireModel`, `SlipSearch` |
| `axle` | `Axle`: Ackermann, anti-roll bar, traction control, differential, traction brake |
| `drive` | `VehicleDrive` trait, `CombustionDrive` (engine, clutch, limiter, gearbox), `ElectricDrive` |
| `vehicle` | `Vehicle`: the step in order, speeds, air drag, speed limit, reset |
| `visuals` | wheel poses, camber, carriers, knuckles, links, steering wheel, debug shapes |
| `fixed_step` | `FixedStep` accumulator for your own loop |
| `porting` | unit and axis conversions for Unreal, Godot and right-handed engines |
| `measure` | predictions, scripted drivers, `run_drive`, `DriveLog` |
| `sim` | `World`: a small built-in physics world for tests and headless runs |

## The demo

`demo/` is a separate crate (its own workspace and lock file) so the library
stays free of dependencies. It runs the controller on Rapier in the browser;
`demo/src/world.rs` is the reference for putting a physics engine behind the
`Physics` trait. See [demo/README.md](demo/README.md).

## Licence note

The source documentation's knowledge, formulas and snippets may be used freely
(MIT-0). Its text may not be republished. The files under `docs/` are written
in this repository's own words and link to the source pages; keep it that way.
