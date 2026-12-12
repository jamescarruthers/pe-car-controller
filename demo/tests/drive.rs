//! The demo's world, driven without a browser: the car must behave on Rapier
//! as it does on the library's own test world.

use pe_car_demo::Demo;

const FRAME: f32 = 1.0 / 50.0;

fn run(demo: &mut Demo, seconds: f32) {
    for _ in 0..(seconds / FRAME).round() as usize {
        demo.frame(FRAME);
    }
}

#[test]
fn every_vehicle_settles_drives_and_stops_on_rapier() {
    let names = Demo::vehicle_names();
    for (i, name) in names.lines().enumerate() {
        let mut demo = Demo::new(i, false);
        run(&mut demo, 3.0);
        let t = demo.telemetry();
        assert!(t[0].abs() < 0.5, "{name}: moves at rest, {} km/h", t[0]);
        assert_eq!(t[10], 4.0, "{name}: wheels on the ground");
        assert!(t[11] > 0.99, "{name}: not upright");

        demo.set_controls(1.0, 0.0, 0.0, 0.0);
        run(&mut demo, 6.0);
        let fast = demo.telemetry()[0];
        assert!(fast > 30.0 && fast.is_finite(), "{name}: {fast} km/h after 6 s");

        demo.set_controls(0.0, 1.0, 0.0, 0.0);
        // The brake key reverses from rest, so stop the clock as soon as the car has slowed right down.
        let mut time = 0.0;
        while demo.telemetry()[0] > 8.0 && time < 10.0 {
            demo.frame(FRAME);
            time += FRAME;
        }
        assert!(time < 10.0, "{name}: did not stop, {} km/h", demo.telemetry()[0]);
        assert!(demo.poses().iter().all(|v| v.is_finite()), "{name}: pose not finite");
    }
}

#[test]
fn coupe_matches_the_library_figures() {
    let mut demo = Demo::new(0, false);
    demo.set_pedal_ramps(false);
    run(&mut demo, 2.0);
    demo.set_controls(1.0, 0.0, 0.0, 0.0);
    let mut time = 0.0;
    while demo.telemetry()[0] < 100.0 && time < 20.0 {
        demo.frame(FRAME);
        time += FRAME;
    }
    // 6.3 s on the library's own world.
    assert!(time > 5.0 && time < 8.0, "0-100 km/h in {time} s");
    let z_start = demo.poses()[2];
    demo.set_controls(0.0, 1.0, 0.0, 0.0);
    while demo.telemetry()[0] > 0.5 {
        demo.frame(FRAME);
    }
    let distance = demo.poses()[2] - z_start;
    // 39.3 m predicted at the tires' peak; 39.1 m on the library's own world.
    assert!(distance > 37.0 && distance < 42.0, "braking distance {distance} m");
}

#[test]
fn steer_right_turns_right_and_reset_restores() {
    let mut demo = Demo::new(0, true);
    assert!(demo.is_electric());
    run(&mut demo, 2.0);
    demo.set_controls(0.6, 0.0, 0.0, 1.0);
    run(&mut demo, 4.0);
    assert!(demo.poses()[0] > 2.0, "x after steering right: {}", demo.poses()[0]);
    demo.set_controls(0.0, 0.0, 0.0, 0.0);
    demo.reset(true);
    run(&mut demo, 2.0);
    let p = demo.poses();
    assert!(p[0].abs() < 0.05 && p[2].abs() < 0.05, "not back at the start");
    assert!(demo.telemetry()[0].abs() < 0.5);
}
