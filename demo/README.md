# Browser demo

The car controller driving on [Rapier](https://rapier.rs), compiled to
WebAssembly and drawn with three.js. Seven vehicles, a combustion engine or an
electric motor, every assist on a switch, and a small playground: ice, gravel
and wet patches, a jump, a bank, a hill, kerbs, a turntable, a sliding
platform and crates.

## Run it

Once:

```bash
rustup target add wasm32-unknown-unknown
```

```bash
cargo install wasm-bindgen-cli --version 0.2.130 --locked
```

Then, from the repository root:

```bash
./demo/build.sh
```

```bash
python3 -m http.server --directory demo/www 8080
```

Open <http://localhost:8080>. The page loads three.js from a CDN, so it needs
a network connection. It must be served over HTTP; opening `index.html` from
disk does not work, because browsers will not load WebAssembly that way.

The workflow in `.github/workflows/pages.yml` builds the same thing and
publishes `demo/www` to GitHub Pages on every push to `main`. In the
repository settings, set Pages → Source to "GitHub Actions".

## Keys

| Key | Does |
|---|---|
| W / ↑ | accelerate |
| S / ↓ | brake; reverse from rest |
| A D / ← → | steer |
| Space | handbrake |
| W + S at rest | burnout |
| R | right the car where it is |
| Backspace | back to the start |
| C | camera: chase, close, top |
| H | hide the panel |

A gamepad works too: triggers for the pedals, left stick to steer, A for the
handbrake.

On a touch screen the page shows its own controls:

| Control | Does |
|---|---|
| left pad | steer: drag left or right from where your thumb lands; let go to centre |
| Gas, Brake | hold; Brake from rest reverses; both at rest for a burnout |
| Hand brake | hold |
| ☰ | open or close the options |
| Cam | next camera |
| Flip | right the car where it is |
| Start | back to the start |

Several fingers work at once. The controls appear when the device's main
pointer is a finger, or on the first touch.

## How it is built

| File | Holds |
|---|---|
| `src/world.rs` | `RapierWorld`: Rapier behind the controller's `Physics` trait. The only code that knows about Rapier |
| `src/lib.rs` | `Demo`: the scene, the fixed-step loop, and what JavaScript may call |
| `tests/drive.rs` | the demo's world driven without a browser |
| `www/main.js` | three.js: meshes, camera, gauges, keys, gamepad, touch. No physics |

`src/world.rs` is a working example of the porting notes in
[docs/usage.md](../docs/usage.md#9-a-physics-engine-of-your-own):

- **Forces persist in Rapier.** `RapierWorld::reset_forces` clears forces and
  torques at the start of every step, before the vehicle adds its own.
- **The ray skips the car's own collider** and sensors.
- **Mass and centre of mass come from the settings**, set as additional mass
  properties; the car's collider has density 0.
- **Moving ground**: a hit on a body that is not fixed returns that body, so
  the tires work against the turntable and the platform, and a crate under a
  wheel gets the opposite force.
- **Surfaces** are looked up from each collider's `user_data`.
- **Right-handed renderer**: the simulation runs in the controller's own
  frame. `main.js` mirrors x when it places a mesh, so steer +1 still turns
  right on screen and no sign in the physics changes.
- **Fixed step**: `Demo::frame` takes the frame time, runs whole 50 Hz steps,
  and blends the drawn poses between the last two.

## Test

```bash
cargo test --release --manifest-path demo/Cargo.toml
```

The tests check that every vehicle settles, drives and stops on Rapier, and
that the coupé's 0–100 km/h time and braking distance match the figures in
[docs/testing.md](../docs/testing.md).

The demo is its own crate with its own lock file, so the library keeps having
no dependencies.
