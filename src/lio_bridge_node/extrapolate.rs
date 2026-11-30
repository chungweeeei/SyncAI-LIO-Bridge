//! Carry the newest LIO pose forward from its stamp to `now` with the IMU.
//!
//! Point-LIO's pose is ~0.13 s old when it arrives (the end-of-scan stamp, plus the scan merger's
//! hold-back and the filter's work), and every consumer reads it as current. The controllers then
//! steer on where the robot was: an in-place turn at 1 rad/s overruns its heading by that much.
//! The gyro has no such lag, so the rotation since the stamp is integrated from it, and the
//! translation from LIO's own body-frame velocity along that rotation.
//!
//! Pure: no ROS types and no clock; times are nanoseconds on the clock the stamps are on.

use std::collections::VecDeque;

use super::geometry::{Quaternion, Transform};

/// How much gyro history is kept behind the newest sample. Longer than any horizon the parameter
/// clamp allows, so the samples a horizon needs are never pruned.
const HISTORY_NSEC: i64 = 2_000_000_000;
/// A hard bound on the buffer, whatever rate the IMU runs at.
const HISTORY_MAX_SAMPLES: usize = 4096;

/// Gyro samples in the IMU's own frame, which is the frame of Point-LIO's body.
#[derive(Default)]
pub struct ImuHistory {
    samples: VecDeque<(i64, [f64; 3])>,
}

impl ImuHistory {
    /// A sample older than the newest is dropped: DDS can reorder a best-effort stream, and the
    /// integration walks the buffer in order.
    pub fn push(&mut self, stamp_nsec: i64, gyro: [f64; 3]) {
        if !gyro.iter().all(|v| v.is_finite()) {
            return;
        }
        if let Some(&(newest, _)) = self.samples.back() {
            if stamp_nsec <= newest {
                return;
            }
        }
        self.samples.push_back((stamp_nsec, gyro));
        while let Some(&(oldest, _)) = self.samples.front() {
            let too_old = stamp_nsec - oldest > HISTORY_NSEC;
            if too_old || self.samples.len() > HISTORY_MAX_SAMPLES {
                self.samples.pop_front();
            } else {
                break;
            }
        }
    }

    pub fn newest(&self) -> Option<[f64; 3]> {
        self.samples.back().map(|&(_, gyro)| gyro)
    }

    /// The gyro over `[from, to)`, as `(duration in seconds, rate)` pieces: each sample holds
    /// until the next, the newest until `to`, and the one before `from` covers its start. With
    /// no sample at all there are no pieces, i.e. no rotation.
    fn pieces(&self, from: i64, to: i64) -> Vec<(f64, [f64; 3])> {
        let mut out = Vec::new();
        if to <= from || self.samples.is_empty() {
            return out;
        }
        // The last sample at or before `from`, else the first: it holds from `from`
        let start = self.samples.partition_point(|&(t, _)| t <= from);
        let mut index = start.saturating_sub(1);
        let mut t = from;
        while t < to {
            let rate = self.samples[index].1;
            let next = self.samples.get(index + 1).map_or(to, |&(s, _)| s.min(to));
            if next > t {
                out.push(((next - t) as f64 * 1e-9, rate));
                t = next;
            }
            index += 1;
            if index >= self.samples.len() {
                if t < to {
                    out.push(((to - t) as f64 * 1e-9, rate));
                }
                break;
            }
        }
        out
    }
}

/// `exp` of a rotation vector (axis times angle, radians).
fn rotation_from_vector(v: [f64; 3]) -> Quaternion {
    let angle = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    if angle < 1e-12 {
        return Quaternion::default();
    }
    let (sin, cos) = (angle / 2.0).sin_cos();
    let k = sin / angle;
    Quaternion {
        x: v[0] * k,
        y: v[1] * k,
        z: v[2] * k,
        w: cos,
    }
}

/// `pose` (`lio_odom <- lio_body` at `pose_nsec`) carried to `min(target_nsec, pose_nsec +
/// max_horizon_nsec)`: the body turns by the gyro, and moves at `velocity` (body frame, held
/// constant in the body, so a turn while walking is an arc). A target at or before the pose's
/// stamp, or a zero horizon, returns the pose unchanged.
#[must_use]
pub fn extrapolate(
    pose: Transform,
    velocity: [f64; 3],
    pose_nsec: i64,
    imu: &ImuHistory,
    target_nsec: i64,
    max_horizon_nsec: i64,
) -> Transform {
    let end = target_nsec.min(pose_nsec.saturating_add(max_horizon_nsec.max(0)));
    if end <= pose_nsec {
        return pose;
    }
    let mut out = pose;
    let mut step = |dt: f64, rate: [f64; 3]| {
        // Midpoint attitude for the translation: a turn while walking traces its arc, not the
        // tangent at the start of each piece
        let half =
            rotation_from_vector([rate[0] * dt / 2.0, rate[1] * dt / 2.0, rate[2] * dt / 2.0]);
        let v = out.rotation.multiply(half).rotate(velocity);
        for (p, vi) in out.translation.iter_mut().zip(v) {
            *p += vi * dt;
        }
        let full = rotation_from_vector([rate[0] * dt, rate[1] * dt, rate[2] * dt]);
        out.rotation = out.rotation.multiply(full);
    };
    let pieces = imu.pieces(pose_nsec, end);
    if pieces.is_empty() {
        step((end - pose_nsec) as f64 * 1e-9, [0.0; 3]);
    }
    for (dt, rate) in pieces {
        step(dt, rate);
    }
    // Renormalised: many small products drift off unit norm, and check_rigid's tolerance is tight
    let n = out.rotation.norm();
    out.rotation = Quaternion {
        x: out.rotation.x / n,
        y: out.rotation.y / n,
        z: out.rotation.z / n,
        w: out.rotation.w / n,
    };
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lio_bridge_node::test_util::{assert_close, pitch};
    use std::f64::consts::FRAC_PI_2;

    const MS: i64 = 1_000_000;

    fn at(x: f64, y: f64, yaw: f64) -> Transform {
        Transform {
            translation: [x, y, 0.0],
            rotation: Quaternion::from_yaw(yaw),
        }
    }

    /// A gyro at 200 Hz from `from` to `to` (ms), turning at `wz` about the body's z.
    fn spinning(from: i64, to: i64, wz: f64) -> ImuHistory {
        let mut imu = ImuHistory::default();
        let mut t = from;
        while t <= to {
            imu.push(t * MS, [0.0, 0.0, wz]);
            t += 5;
        }
        imu
    }

    #[test]
    fn a_target_at_or_before_the_stamp_changes_nothing() {
        let imu = spinning(0, 1000, 1.0);
        let pose = at(1.0, 2.0, 0.3);
        assert_eq!(
            extrapolate(pose, [1.0, 0.0, 0.0], 500 * MS, &imu, 500 * MS, 300 * MS),
            pose
        );
        assert_eq!(
            extrapolate(pose, [1.0, 0.0, 0.0], 500 * MS, &imu, 400 * MS, 300 * MS),
            pose
        );
    }

    #[test]
    fn a_zero_horizon_changes_nothing() {
        let imu = spinning(0, 1000, 1.0);
        let pose = at(1.0, 2.0, 0.3);
        assert_eq!(
            extrapolate(pose, [1.0, 0.0, 0.0], 500 * MS, &imu, 700 * MS, 0),
            pose
        );
    }

    #[test]
    fn an_in_place_turn_adds_the_gyro_angle() {
        // The robot01 case: 0.92 rad/s, a pose 0.18 s old
        let imu = spinning(0, 1000, 0.92);
        let out = extrapolate(
            at(0.0, 0.0, 1.0),
            [0.0; 3],
            500 * MS,
            &imu,
            680 * MS,
            350 * MS,
        );
        assert_close(out.rotation.yaw(), 1.0 + 0.92 * 0.18);
        assert_close(out.translation[0], 0.0);
    }

    #[test]
    fn the_horizon_caps_how_far_it_goes() {
        let imu = spinning(0, 2000, 1.0);
        let out = extrapolate(at(0.0, 0.0, 0.0), [0.0; 3], 0, &imu, 1500 * MS, 300 * MS);
        assert_close(out.rotation.yaw(), 0.3);
    }

    #[test]
    fn the_newest_rate_holds_past_the_newest_sample() {
        let imu = spinning(0, 500, 0.5);
        let out = extrapolate(
            at(0.0, 0.0, 0.0),
            [0.0; 3],
            400 * MS,
            &imu,
            600 * MS,
            350 * MS,
        );
        assert_close(out.rotation.yaw(), 0.5 * 0.2);
    }

    #[test]
    fn a_change_of_rate_is_followed_sample_by_sample() {
        let mut imu = ImuHistory::default();
        imu.push(0, [0.0, 0.0, 1.0]);
        imu.push(100 * MS, [0.0, 0.0, -1.0]);
        imu.push(300 * MS, [0.0, 0.0, 0.0]);
        // 50 ms at +1 from the stamp, 200 ms at -1, then 0
        let out = extrapolate(
            at(0.0, 0.0, 0.0),
            [0.0; 3],
            50 * MS,
            &imu,
            400 * MS,
            1000 * MS,
        );
        assert_close(out.rotation.yaw(), 0.05 - 0.2);
    }

    #[test]
    fn straight_walking_moves_along_the_heading() {
        let imu = spinning(0, 1000, 0.0);
        let out = extrapolate(
            at(1.0, 0.0, FRAC_PI_2),
            [0.5, 0.0, 0.0],
            0,
            &imu,
            200 * MS,
            350 * MS,
        );
        assert_close(out.translation[0], 1.0);
        assert_close(out.translation[1], 0.1);
        assert_close(out.rotation.yaw(), FRAC_PI_2);
    }

    #[test]
    fn walking_while_turning_traces_the_arc() {
        // v 1 m/s, w 1 rad/s: a circle of radius 1 about (0, 1); a quarter of it ends at (1, 1)
        let imu = spinning(0, 1600, 1.0);
        let horizon = (FRAC_PI_2 * 1e9) as i64;
        let out = extrapolate(
            at(0.0, 0.0, 0.0),
            [1.0, 0.0, 0.0],
            0,
            &imu,
            horizon,
            horizon,
        );
        assert!((out.translation[0] - 1.0).abs() < 1e-3);
        assert!((out.translation[1] - 1.0).abs() < 1e-3);
        assert!((out.rotation.yaw() - FRAC_PI_2).abs() < 1e-3);
    }

    #[test]
    fn a_tilted_body_turns_about_its_own_axis() {
        // The G23's IMU is pitched 0.25 rad: its z rate is a turn about its own tilted axis,
        // and the projected yaw follows it by cos(pitch) only to first order. Composed in 3D,
        // a full turn about the body z comes back to the start.
        // Samples to 1.5 s; the newest rate holds for the rest of the turn
        let imu = spinning(0, 1500, 1.0);
        let pose = Transform {
            translation: [0.0; 3],
            rotation: pitch(0.25),
        };
        let horizon = (2.0 * std::f64::consts::PI * 1e9) as i64;
        let out = extrapolate(pose, [0.0; 3], 0, &imu, horizon, horizon);
        assert!((out.rotation.yaw() - pose.rotation.yaw()).abs() < 1e-6);
        assert!(out.check_rigid().is_ok());
    }

    #[test]
    fn without_imu_only_the_velocity_moves_it() {
        let imu = ImuHistory::default();
        let out = extrapolate(
            at(0.0, 0.0, 0.0),
            [1.0, 0.0, 0.0],
            0,
            &imu,
            100 * MS,
            350 * MS,
        );
        assert_close(out.translation[0], 0.1);
        assert_close(out.rotation.yaw(), 0.0);
    }

    #[test]
    fn late_and_non_finite_samples_are_dropped() {
        let mut imu = ImuHistory::default();
        imu.push(100 * MS, [0.0, 0.0, 1.0]);
        imu.push(50 * MS, [0.0, 0.0, 9.0]);
        imu.push(100 * MS, [0.0, 0.0, 9.0]);
        imu.push(150 * MS, [0.0, 0.0, f64::NAN]);
        assert_eq!(imu.samples.len(), 1);
        assert_eq!(imu.newest(), Some([0.0, 0.0, 1.0]));
    }

    #[test]
    fn old_history_is_pruned() {
        let imu = spinning(0, 5000, 1.0);
        let (oldest, _) = imu.samples[0];
        let (newest, _) = *imu.samples.back().unwrap();
        assert!(newest - oldest <= HISTORY_NSEC);
    }
}
