use super::pose::{quat_exp, ImuSample};
use glam::{Quat, Vec3};

#[derive(Debug, Clone, Copy)]
struct Entry {
    time: f64,
    orientation: Quat,
    rate: Vec3,
}

/// Integrates gyro readings into an orientation history, so the sensor's rotation can be
/// looked up for any timestamp (used to deskew points and to predict the next pose).
///
/// The orientation is relative to the first integrated sample; only *relative* rotations
/// between two times are meaningful.
#[derive(Debug, Clone)]
pub struct GyroIntegrator {
    pub bias: Vec3,
    /// How much history to keep, in seconds.
    pub horizon: f64,
    history: Vec<Entry>,
    /// Index of the oldest live entry (amortised trimming).
    head: usize,
}

impl Default for GyroIntegrator {
    fn default() -> Self {
        Self { bias: Vec3::ZERO, horizon: 10.0, history: Vec::new(), head: 0 }
    }
}

impl GyroIntegrator {
    pub fn latest_time(&self) -> Option<f64> {
        self.history.last().map(|e| e.time)
    }

    pub fn earliest_time(&self) -> Option<f64> {
        self.history.get(self.head).map(|e| e.time)
    }

    pub fn add(&mut self, s: &ImuSample) {
        let rate = s.gyro - self.bias;
        let Some(last) = self.history.last().copied() else {
            self.history.push(Entry { time: s.time, orientation: Quat::IDENTITY, rate });
            return;
        };
        let dt = s.time - last.time;
        if dt <= 0.0 {
            return; // duplicate / out of order
        }
        let mut q = last.orientation;
        if dt < 0.2 {
            // Trapezoidal rate, body-frame (right) multiplication.
            let w = (last.rate + rate) * 0.5 * dt as f32;
            q = (q * quat_exp(w)).normalize();
        } // else: a gap in the data; hold orientation rather than integrate garbage.
        self.history.push(Entry { time: s.time, orientation: q, rate });

        // Trim old entries.
        while self.head < self.history.len() - 1 && s.time - self.history[self.head].time > self.horizon {
            self.head += 1;
        }
        if self.head > 4096 {
            self.history.drain(..self.head);
            self.head = 0;
        }
    }

    /// Orientation at time `t`, interpolated; extrapolates up to `slack` seconds past the ends.
    pub fn orientation(&self, t: f64, slack: f64) -> Option<Quat> {
        if self.head >= self.history.len() {
            return None;
        }
        let first = self.history[self.head];
        let last = self.history[self.history.len() - 1];
        if t <= first.time {
            return (first.time - t <= slack).then_some(first.orientation);
        }
        if t >= last.time {
            if t - last.time > slack {
                return None;
            }
            return Some((last.orientation * quat_exp(last.rate * (t - last.time) as f32)).normalize());
        }
        // Binary search for the bracketing pair.
        let (mut lo, mut hi) = (self.head, self.history.len() - 1);
        while hi - lo > 1 {
            let mid = (lo + hi) / 2;
            if self.history[mid].time <= t {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let (a, b) = (self.history[lo], self.history[hi]);
        let u = ((t - a.time) / (b.time - a.time)) as f32;
        Some(a.orientation.slerp(b.orientation, u))
    }

    /// Rotation that takes a vector in the body frame at `t1` to the body frame at `t0`:
    /// R(t0)⁻¹ · R(t1).
    pub fn relative_rotation(&self, from_t1: f64, to_t0: f64) -> Option<Quat> {
        let q0 = self.orientation(to_t0, 0.05)?;
        let q1 = self.orientation(from_t1, 0.05)?;
        Some((q0.inverse() * q1).normalize())
    }
}
