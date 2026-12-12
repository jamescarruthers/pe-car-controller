//! Cubic Hermite curves – the same as Unity's `AnimationCurve` – for tire grip
//! and engine torque.

use crate::math::Real;

/// One key of a [`Curve`]: a time, a value and a slope (tangent) on each side.
#[derive(Clone, Copy, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Key {
    pub time: Real,
    pub value: Real,
    pub in_tangent: Real,
    pub out_tangent: Real,
}

/// A key with flat tangents.
pub const fn key(time: Real, value: Real) -> Key {
    Key { time, value, in_tangent: 0.0, out_tangent: 0.0 }
}

/// A key with the same slope on both sides.
pub const fn key_slope(time: Real, value: Real, slope: Real) -> Key {
    Key { time, value, in_tangent: slope, out_tangent: slope }
}

/// A cubic Hermite spline through a few keys, flat before the first and after the last.
#[derive(Clone, Debug, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Curve {
    pub keys: Vec<Key>,
}

impl Curve {
    /// Keys must be sorted by time. An empty curve evaluates to 0.
    pub fn new(keys: impl Into<Vec<Key>>) -> Self {
        Curve { keys: keys.into() }
    }

    pub fn evaluate(&self, t: Real) -> Real {
        let k = &self.keys;
        let Some(first) = k.first() else { return 0.0 };
        let last = k[k.len() - 1];
        if t <= first.time {
            return first.value; // flat before the first key
        }
        if t >= last.time {
            return last.value; // and after the last
        }
        let mut i = 0;
        while t > k[i + 1].time {
            i += 1;
        }
        let (a, b) = (k[i], k[i + 1]);
        let dt = b.time - a.time;
        let s = (t - a.time) / dt;
        let s2 = s * s;
        let s3 = s2 * s;
        // cubic Hermite: values at both ends, slopes scaled to the interval
        (2.0 * s3 - 3.0 * s2 + 1.0) * a.value
            + (s3 - 2.0 * s2 + s) * dt * a.out_tangent
            + (-2.0 * s3 + 3.0 * s2) * b.value
            + (s3 - s2) * dt * b.in_tangent
    }

    /// The highest key: with flat tangents at the peak, as in all curves here,
    /// the most the curve gives. 0 for an empty curve.
    pub fn peak_value(&self) -> Real {
        self.keys.iter().map(|k| k.value).reduce(Real::max).unwrap_or(0.0)
    }

    /// Where the highest key is.
    pub fn peak_time(&self) -> Real {
        let mut best: Option<Key> = None;
        for k in &self.keys {
            if best.is_none_or(|b| k.value > b.value) {
                best = Some(*k);
            }
        }
        best.map_or(0.0, |k| k.time)
    }

    /// The same curve with every value and slope multiplied by `factor`.
    pub fn scaled(&self, factor: Real) -> Curve {
        Curve {
            keys: self
                .keys
                .iter()
                .map(|k| Key {
                    time: k.time,
                    value: k.value * factor,
                    in_tangent: k.in_tangent * factor,
                    out_tangent: k.out_tangent * factor,
                })
                .collect(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hermite_hits_keys_and_peak() {
        let c = Curve::new([key_slope(0.0, 0.0, 6.6666665), key(0.15, 1.0), key_slope(1.0, 0.7, 0.005827481)]);
        assert_eq!(c.evaluate(-1.0), 0.0);
        assert!((c.evaluate(0.15) - 1.0).abs() < 1e-6);
        assert_eq!(c.evaluate(2.0), 0.7);
        assert_eq!(c.peak_value(), 1.0);
        assert_eq!(c.peak_time(), 0.15);
        let mid = c.evaluate(0.075);
        assert!(mid > 0.5 && mid < 1.0);
    }
}
