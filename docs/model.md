# The model: what the code computes, and in what order

This is a map of the physics for someone about to read or change the code. It
says what each part does, where it lives, and which page of the source
explains the reasoning. Source pages are under
`https://vehicle-fundamentals.prototypeeverything.com`; paths below are
relative to it. Constants are named as in the code; their values live there.

## The idea

For the physics engine the car is a box with a mass. Per wheel the controller
casts one ray down, works out a suspension force and a tire force, and pushes
the box at the contact point. Wheels have no bodies: each is a spring length,
a few speeds and an angular velocity.

Conventions: x right, y up, z forward; SI units; degrees for angles in
settings; steer +1 turns right (`/foundations/units/`).

## The step, in order (`Vehicle::simulate`, source `/together/update-order/`)

1. **Snapshot.** Clamp the input. Read position, rotation, velocity and centre
   of mass once. Forces added later act only after this step.
2. **Local velocities**, relative to the ground velocity of the previous step.
   Velocity at the rear axle, slide angle, rear slide angle, slide rate.
3. **Driver intent** (`assists::DriverIntent`): burnout slide, drift intent,
   drift control, counter-steer share.
4. **Steering.**
   a. Steer limit on the input (`SteerLimit::limit`), blended by the steering
      assist, which fades out going backwards.
   b. Per axle: Ackermann angles (`Axle::steer`), then the per-wheel limit
      (`Axle::limit_steer`).
   c. Per axle: contacts (`Axle::update_contacts`): rays, spring and damper,
      anti-roll bar, each wheel's forward and right directions on the ground.
5. **Handbrake limit** (`DriverIntent::limit_handbrake`).
6. **Drive torque** from the drive, using the wheel speeds of the previous
   step. Then the speed limit fades the push (not engine braking) over
   `SPEED_LIMIT_BAND` below the limit.
7. **Assist states** for the rear and the front axles (`AssistState`).
8. **Per axle** (`Axle::simulate`): torque share, brake and handbrake torque,
   then inside the axle: traction control, differential, traction brake, both
   wheels.
9. **Air drag** at the centre of mass: F = −½·ρ·CdA·|v|·v, against the world.
10. **Speeds for the next step**: mean ground velocity of the grounded wheels,
    `speed_forward`, `travel_speed`.

Inside one wheel (`Wheel::simulate`): anti-lock brakes cap the brake torque;
tire force from the slip the wheel had at the **start** of the step; wheel
spin; brake last.

### Why this order

- Steer before contacts: the contact step builds the wheel's directions from
  its steer angle.
- Intent before drive: steer limit, drive and tires all read drift intent.
- Contacts before drive: the gearbox must know whether a driven wheel is on
  the ground; the traction brake needs this step's loads.
- Drive from last step's wheel speeds: a 20 ms delay at 50 Hz.
- Tire force before wheel spin: the tire reads the slip from the previous
  step's drive torque; the wheel then starts again at road speed. This keeps
  the stiff loop torque → spin → slip → force from oscillating.
- Brake last: it can stop a wheel but never turn it backwards.
- Speeds last: consistent with this step's forces.

## Suspension (`wheel.rs`, `axle.rs`)

| Part | What the code does | Source |
|---|---|---|
| Ray | from the mount along the body's down axis, length travel + radius; `spring_length = hit distance − radius`; no hit: fully extended, no force | `/suspension/raycast/` |
| Spring and damper | F = max(0, k·compression + c·compression speed). The compression speed is the body's velocity **relative to the ground** along the strut, not the change of spring length. On tilted ground it blends to the exact speed along the normal | `/suspension/spring-damper/` |
| Anti-roll bar | (left compression − right compression) · rate, added to one wheel and taken from the other; an airborne wheel's force never goes below zero | `/suspension/anti-roll-bar/` |
| Wheel load | the tire's load is the suspension force; the push on the body goes along the ground normal (`upright_part` handles steep ground) | `/suspension/wheel-load/` |
| Moving ground | every velocity the damper and tire see is relative to the hit body's velocity at the contact; a dynamic ground body receives the opposite force | `/foundations/moving-ground/` |

Start values: k = (m/n)·2g/s, c = k/20 (`settings::start_suspension`).

## Tire (`wheel.rs`)

Slip ratio = (ω·r − v_forward) / |v_forward|, clamped to ±1; at an exact
standstill a turning wheel slips fully. Slip angle = atan2(|v_side|, |v_forward|).

Two Hermite curves per tire: longitudinal grip over slip ratio, lateral grip
over slip angle / 90°. Both rise to a peak and fall to a slide value
(`/tire/grip-curves/`). The default sport tire peaks at slip 0.15 with grip
1.0 forwards and at 6° with 1.05 sideways.

**Four states** (`Wheel::update_grip`, `/tire/low-speed/`, `/tire/tire-force/`):

| State | When | Force |
|---|---|---|
| holding | braked and slower than `HOLD_SPEED` (0.4 m/s) | static friction against the motion, limited by relaxation: this is what parks the car on a slope without jitter |
| locked | braked, wheel stopped, anti-lock not holding it | combined slip at full slip: the slide part of the curves |
| spinning | drive torque above `SPIN_OVERLOAD` × peak torque, or already loose and still slipping | combined slip from the wheel's own spin |
| rolling | otherwise | curve at the slip, never past the peak; friction circle; slip read back from the force |

Then, in order:

1. **Relaxation**: each grip moves to its target by slip distance /
   relaxation length (`/tire/low-speed/`).
2. **Torque limit**: the tire cannot pass on more torque than the wheel got in
   the step (or the brake torque) (`/tire/tire-force/`).
3. **Friction circle** for rolling wheels: longitudinal and lateral grip, each
   against its peak, are scaled back onto the unit circle
   (`/tire/friction-circle/`). The share before scaling is `drive_overload`,
   which traction control reads.
4. **Slip search**: a rolling wheel's shown slip is the slip a real tire would
   have for the force it gives (`SlipSearch`, a bisection on the rising part).
5. **Rolling resistance**: Crr·load against the motion, fading in below
   `ROLLING_RESISTANCE_SPEED` (`/tire/rolling/`).

**Surface grip** scales the force **and** the peak grips that the torque limit,
anti-lock brakes, traction control and steer limit read
(`Wheel::set_surface`). Scaling only the force is a classic bug.

**Wheel spin** (`/tire/wheel-spin/`): a rolling wheel's angular velocity is
road speed plus one step of drive torque over the wheel's inertia. A spinning
or airborne wheel integrates its own spin with wheel plus driveline inertia.
`shown_angular_velocity` is the value for the eye, for tire marks and sound.

## Steering (`axle.rs`, `assists.rs`)

- **Steer is curvature.** Input 1 is the tightest turn, radius
  `min_turn_radius` from the kerb-to-kerb `turning_circle`
  (`/steering/turn-radius/`).
- **Ackermann** (`axle::ackermann_angles`): each wheel points at right angles
  to the line to the turn centre, so the inner wheel steers more
  (`/steering/ackermann/`). Default coupé at full lock: 31.8° and 25.0°.
- **Turn centre line** at `turn_center` (z): axles on it do not steer, axles
  behind it steer the other way (`/steering/turn-centre/`).
- The physics steer angle is not smoothed. Only the visible wheel follows at
  `VISUAL_STEER_SPEED`.

## Drivetrain (`drive.rs`, `axle.rs`)

Velocity goes up from the wheels to the engine; torque comes down
(`/drivetrain/overview/`).

**Combustion drive** (`CombustionDrive::simulate`):

- Engine torque = curve(rpm between idle and max) × `max_torque` × throttle
  (`/drivetrain/combustion-engine/`).
- **Clutch** is automatic: share = throttle / `CLUTCH_CLOSED_THROTTLE`,
  closed from a quarter throttle. Closed, the engine turns with the driven
  wheels but never below the rpm of peak torque, so the car moves off at peak
  torque (`/drivetrain/clutch/`).
- **Rev limiter**: torque fades to zero over `LIMITER_BAND` below max rpm; no
  hard cut.
- **Engine braking**: `engine_brake_torque` × how far the gearbox speed is
  between 1.25 × idle and 0.9 × max, against the turning direction; it works
  in gear, also under throttle (`/drivetrain/engine-braking/`).
- Output torque = (engine torque × clutch − engine braking) × gear × final drive.
- **Gearbox** shifts by the **road speed** of the driven wheels, not their
  spin; only on the ground; with `SHIFT_DELAY` between shifts; up also when
  held at the limiter by slipping wheels, unless the driver asked for a slide.
  Reverse is selected by negative throttle below `DIRECTION_CHANGE_SPEED`
  (`/drivetrain/gearbox/`).
- Driveline inertia at the wheels = engine inertia × ratio².

**Electric drive**: torque = min(max torque, power / motor speed) × throttle ×
reduction; nothing above max rpm; over the speed limit the motor brakes
(`/drivetrain/electric-drive/`).

**Per axle** (`Axle::simulate`, `/drivetrain/differential/`):

1. Traction control scales the axle's torque.
2. Open differential: half each.
3. Limited slip: while a wheel has its own spin, moves up to `limited_slip` ×
   half the torque from the faster wheel to the slower, ramped over
   `LIMITED_SLIP_FULL_DIFFERENCE`.
4. Driveline inertia per wheel: a quarter, or half when both spin.
5. Traction brake on the weaker wheel.

## Brakes and body (`vehicle.rs`, `wheel.rs`)

Brake torque per wheel = `max_brake_torque` × brake × axle `brake_share`;
handbrake likewise. The wheel takes the **larger** of the two, never the sum.
Air drag and the speed limit are described in the step above
(`/brakes/brakes/`, `/brakes/air-drag/`).

## Assists

Each strength is 0…1 in `AssistSettings`; `fade(without, with, strength)`
blends (`/assists/overview/`).

| Assist | What it does | Code | Source |
|---|---|---|---|
| Steering | Limits steer to the curvature the tires hold at this speed (`grip_steer`), with a `reach` that grows while the driver holds steer and a lead that turns in quickly. A tall vehicle is limited by `roll_grip` before it tips. A second, per-wheel limit keeps each steered wheel near its peak slip angle. Fades out going backwards | `SteerLimit`, `limited_steer_angle` | `/assists/steering/` |
| Counter-steer | Detects steering against a rear slide; that share of the steer stays free of the limits and is remembered for `COUNTER_STEER_MEMORY` | `DriverIntent::counter_steer_share` | `/assists/counter-steer/` |
| Traction | Cuts drive while the driven wheels spin (by slip ratio) or overload the friction circle; cut fast, give back slowly. Brakes a single spinning wheel so an open differential still drives | `Axle::update_traction_control`, `apply_traction_brake` | `/assists/traction/` |
| Anti-lock | Caps each wheel's brake torque at what its tire passes on at the peak. At the rear it leaves grip for cornering (`cornering_brakes`) | top of `Wheel::simulate` | `/assists/anti-lock/` |
| Drift | Handbrake or burnout raises **drift intent**: traction control turns from holding grip to holding a drift angle (`drift_drive`), the friction circle steps back, the traction brake lets go. **Drift control** rises when the driver holds a slide with throttle and counter-steer; it gives spinning rear tires side grip (`drift_grip`) and keeps the front from straightening the car (`counter_steer_closing`) | `DriverIntent` | `/assists/drift/`, `/assists/drift-angle/` |
| Handbrake limit | At speed, lets the handbrake go before the slide passes what counter-steer can catch | `DriverIntent::limit_handbrake` | `/assists/handbrake-drift/` |
| Burnout | Both pedals at a standstill: line lock frees the brake on the axle that spins; an all-wheel drive moves its split to 70 % rear | `burnout_slide`, `Vehicle::drive_weight` | `/assists/burnout/` |
| Pedal ramps | Input layer, outside the step: throttle and brake build up to what the tires pass on | `KeyboardDriver` | `/assists/pedal-ramps/` |

## Outside the step

- **Visuals** (`visuals.rs`, `/visuals/wheels/`, `/visuals/suspension-parts/`):
  wheel at mount − up × spring length; rotation body × steer(y) × camber(z) ×
  spin(x); camber from spring length between `bump_camber` and `droop_camber`;
  chassis parts read the wheels as drawn.
- **Reset** (`Vehicle::reset`): assist states, speeds, wheels, drive.
- **Fixed step** (`fixed_step.rs`, `/foundations/fixed-time-step/`).

## Values not from the source

The source gives the seven vehicles as a table of headline figures. These
were filled in by estimate and are **not** authoritative:

- Presets other than the default coupé: track width, mount height, wheel
  radius and mass, brake torques, drag areas where the table has none.
- Engine presets other than the default: the shape of the torque curve
  (`diesel_torque_curve`, `turbo_torque_curve`).
- Gearbox presets: reverse ratios, shift points, and final drives the table
  does not list.
- `sim::World` is this crate's own; so are `measure::SteadyCircle` and
  `measure::Drift` beyond the one-line recipes the source gives.

Everything in `wheel`, `axle`, `assists`, `drive`, `vehicle`, `input` and
`visuals` follows the source's snippets and constants.
