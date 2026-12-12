# Troubleshooting: symptom, likely cause, where to look

Measure before you change anything (`cargo run --release --example test_drives`),
then change one setting at a time. Source pages are relative to
`https://vehicle-fundamentals.prototypeeverything.com`.

## A fresh integration with a physics engine goes wild

| You see | Likely cause | Look at |
|---|---|---|
| The car flies away, faster every step | the engine keeps forces until reset (Rapier): clear forces and torques each step | `Physics::add_force_at_position`, `/together/porting/` |
| Drops through its springs or leaps up (Unreal) | centimetres not converted | `porting::from_unreal`, `force_to_unreal` |
| Hovers, or the springs act up from step one | the ray hits the car's own collider | `Physics::raycast` must skip `ignore` |
| A parked car creeps or is pushed sideways | a sign that returns +1 at zero | `math::sign` vs `sign_pos` |
| Wheels turn far too much | degrees read as radians | settings are degrees |
| A blend runs past its end | an unclamped lerp | `math::lerp` clamps |
| Steering right turns left; left wheels on the right | right-handed engine | `porting::right_handed_steer` |
| Tips over in every turn | centre of mass too high (taken from a collider) | `VehicleSettings::center_of_mass`, your engine's body |
| Spins wildly on touching the ground | the body has no inertia | give the body a collider or an explicit inertia |
| Godot: tips or explodes far from the origin | `apply_force` given a world point | `porting::offset_from_origin` |
| Godot: slows down with nothing braking | default damping 0.1 | set damping to zero |
| Behaves differently by frame rate | controller or physics in the frame, not the fixed step | `fixed_step::FixedStep` |
| Slightly different with interpolation on | the step reads the interpolated transform | `Physics::position` must be the simulation pose |
| Seen sliding to its new place after a respawn | only the body was moved | `Vehicle::reset` plus the rendered transform |
| Freezes for seconds after a hitch | catch-up without a cap | `FixedStep::max_frame_time` |

## Standing still and driving slowly

| You see | Likely cause | Look at |
|---|---|---|
| At a perfect standstill the car will not move off | zero speed gave zero slip | `Wheel::update_grip`: full slip at standstill |
| A parked car shivers | slip divided by near-zero speed, no relaxation | relaxation lengths in `TireSettings`; `/tire/low-speed/` |
| Creeps down a slope with the brake held | no static hold | `HOLD_SPEED`, the holding state |
| Slow wheels flicker forwards and backwards under braking | the brake pushes the wheel past zero | brake last, `move_towards(…, 0, …)` in `Wheel::simulate` |

## Suspension and body

| You see | Likely cause | Look at |
|---|---|---|
| Leans like a boat | no anti-roll bar | `AxleSettings::anti_roll_rate` |
| Bounces on and on | damper too weak | `settings::damping_ratio`, start value k/20 |
| Sinks to the bump stop | spring too soft | `settings::start_suspension` |
| Pushes itself sideways when it leans | strut force along the tilted body | `Wheel::upright_part` |
| Slides off a moving platform | velocities against the world | `Wheel::update_contact`, `RayHit::body` must be set |
| A wheel jumps at a kerb | one ray sees one point | a limit of the method |
| A tall vehicle tips in turns | high centre of mass, no anti-roll bars, steering assist off | `assists::roll_grip`, `VehicleSettings::rollover_threshold` |

## Steering and handling

| You see | Likely cause | Look at |
|---|---|---|
| Twitchy at speed; a key press spins the car | steering assist off, or steer used as an angle | `AssistSettings::steering`, `SteerLimit` |
| Turns in like a ship | steer limit without lead | `LEAD` in `assists.rs` |
| Rear wheels steer | `turn_center` is not on the rear axle | `VehicleSettings::turn_center` |
| Counter-steer is blocked in a slide | counter-steer share not reaching the limits | `DriverIntent::counter_steer_share` |
| Understeers everywhere | centre of mass too far forward, front tire weaker | settings |
| Spins the moment it turns | centre of mass too far back, rear tire weaker, limited slip too strong | settings |
| Never slides, no drift | grip curve without a peak and fall | `TireSettings` curves |
| Grips on ice as on asphalt | `Surface` not returned by the raycast | `RayHit::surface` |
| On a slippery surface wheels lock under anti-lock | surface factor missing from the peak grips | `Wheel::set_surface` |
| A handbrake pull on a key always spins | handbrake limit off | `AssistSettings::drift` |
| Full throttle in a drift spins the car | no drift grip | `AssistState::drift_grip` |

## Drive and gears

| You see | Likely cause | Look at |
|---|---|---|
| Wheelspin in every gear | torque × first gear × final drive far above μ × axle load × r | engine, gearbox, `scale_final_drive` |
| A key gives wheelspin | no pedal ramp | `KeyboardDriver` |
| Bogs down moving off | clutch drags the engine to idle | `CombustionDrive::launch_rpm` |
| Throttle and brake together do nothing | no line lock | `VehicleInput::burnout`, `KeyboardDriver` |
| Shifts up in every burnout | shifting by wheel spin | `driven_rolling_speed` in `DriveContext` |
| Hunts between two gears | shift points too close | `shift_up_rpm`, `shift_down_rpm`, `SHIFT_DELAY` |
| Off throttle slows the same in every gear | engine braking not multiplied by the ratio | `CombustionDrive::simulate` |
| Rolling backwards in gear, it speeds up | engine braking with the wrong sign | `sign(gearbox_rpm)` |
| With one wheel in the air it hardly moves | open differential, traction assist off | `limited_slip`, `AssistSettings::traction` |
| Positive throttle while rolling backwards in reverse does nothing | by design: brake first | `KeyboardDriver::auto_reverse` |
| Top speed off | drag area or last gear ratio | `drag_area`, `measure::top_speed` |
| Top speed a few per cent under the force balance | by design, see [testing.md](testing.md) | – |

## Brakes

| You see | Likely cause | Look at |
|---|---|---|
| A brake key locks the wheels | anti-lock off, no ramp | `AssistSettings::brakes`, `KeyboardDriver` |
| `is_locked` at low speed without anti-lock | below the lock speed one step of brake torque stops the wheel: by design | `measure::lock_speed` |
| Long braking distance | brake torque too low, or wheels lock | `max_brake_torque` (about 4000 N·m per wheel for a car) |
| A hard stop in a bend spins the car | rear brakes not limited by the friction circle | `AssistState::cornering_brakes` |
| Brake plus handbrake brakes too hard | torques added | the wheel takes the larger |

## On screen

| You see | Likely cause | Look at |
|---|---|---|
| Wheels trail the body or jitter | placed from the simulation pose, or in the fixed step | `Vehicle::wheel_poses(rendered_pose)` once per frame |
| Driven wheels seem to spin on every launch | drawn from `angular_velocity` | `shown_angular_velocity` |
| A steered wheel tumbles | spin applied before steer | `visuals::wheel_local_rotation` |
| Knuckle or steering wheel flickers | steer read from Euler angles | `visuals::knuckle_angle` |
| Knuckle turns before its wheel | read the physics steer angle | read the wheel as drawn |
| Debug circle turns before the wheel | the visible wheel follows at 200°/s: not a bug | – |
