//! The fixed time step: physics in the step, pictures in the frame.
//!
//! The car is tuned for one step length. Run the vehicle and the physics
//! engine at that length whatever the frame rate, and draw in between.

use crate::math::Real;

/// 50 Hz, the step the controller is tuned for.
pub const DEFAULT_STEP: Real = 1.0 / 50.0;
/// s: after a pause, do not try to catch up for seconds.
pub const MAX_FRAME_TIME: Real = 0.25;

/// Collects frame time and hands it out in whole steps.
///
/// ```
/// use pe_car_controller::fixed_step::FixedStep;
/// let mut clock = FixedStep::default();
/// for _ in 0..clock.advance(1.0 / 60.0) {
///     // vehicle.simulate(&mut world, clock.step); world.step(clock.step);
/// }
/// let _blend = clock.alpha(); // between the last two physics poses, for drawing
/// ```
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FixedStep {
    /// s, the length of one physics step.
    pub step: Real,
    /// s of frame time not yet simulated.
    pub accumulator: Real,
    /// s, the most frame time one frame may add.
    pub max_frame_time: Real,
}

impl Default for FixedStep {
    fn default() -> Self {
        FixedStep::new(DEFAULT_STEP)
    }
}

impl FixedStep {
    pub fn new(step: Real) -> Self {
        FixedStep { step, accumulator: 0.0, max_frame_time: MAX_FRAME_TIME }
    }

    /// Adds a frame's time and returns how many physics steps to run now.
    pub fn advance(&mut self, frame_time: Real) -> u32 {
        if self.step <= 0.0 {
            return 0;
        }
        self.accumulator += frame_time.max(0.0).min(self.max_frame_time);
        let mut steps = 0;
        while self.accumulator >= self.step {
            self.accumulator -= self.step;
            steps += 1;
        }
        steps
    }

    /// 0…1: how far the frame lies between the last two physics steps.
    pub fn alpha(&self) -> Real {
        if self.step > 0.0 {
            self.accumulator / self.step
        } else {
            0.0
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hands_out_whole_steps_and_caps_a_pause() {
        let mut clock = FixedStep::new(0.02);
        assert_eq!(clock.advance(0.05), 2);
        assert!((clock.alpha() - 0.5).abs() < 1e-3);
        assert_eq!(clock.advance(0.01), 1);
        assert!(clock.advance(10.0) <= 13); // 0.25 s at most
    }
}
