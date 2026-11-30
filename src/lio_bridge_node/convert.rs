//! The ROS message boundary, in both directions.
//!
//! `geometry.rs`, `tf.rs` and `bridge.rs` know no message type: whatever crosses between them and
//! `geometry_msgs` / `builtin_interfaces` crosses here, so each conversion is written once.

use ros_env::builtin_interfaces::msg::Time as TimeMsg;
use ros_env::geometry_msgs::msg::{
    Point, Pose, Quaternion as QuaternionMsg, Transform as TransformMsg, Vector3,
};
use std::time::Duration;

use super::geometry::{Pose2D, Quaternion, Transform};

impl From<&QuaternionMsg> for Quaternion {
    fn from(q: &QuaternionMsg) -> Self {
        Self {
            x: q.x,
            y: q.y,
            z: q.z,
            w: q.w,
        }
    }
}

impl From<Quaternion> for QuaternionMsg {
    fn from(q: Quaternion) -> Self {
        Self {
            x: q.x,
            y: q.y,
            z: q.z,
            w: q.w,
        }
    }
}

impl From<&TransformMsg> for Transform {
    fn from(t: &TransformMsg) -> Self {
        Self {
            translation: [t.translation.x, t.translation.y, t.translation.z],
            rotation: (&t.rotation).into(),
        }
    }
}

/// A pose in a stamped message is the child frame in its `header.frame_id`, i.e. a transform.
impl From<&Pose> for Transform {
    fn from(pose: &Pose) -> Self {
        Self {
            translation: [pose.position.x, pose.position.y, pose.position.z],
            rotation: (&pose.orientation).into(),
        }
    }
}

/// Planar by construction: z, roll and pitch are zero.
impl From<Pose2D> for TransformMsg {
    fn from(pose: Pose2D) -> Self {
        Self {
            translation: Vector3 {
                x: pose.x,
                y: pose.y,
                z: 0.0,
            },
            rotation: Quaternion::from_yaw(pose.yaw).into(),
        }
    }
}

/// Planar by construction: z, roll and pitch are zero.
impl From<Pose2D> for Pose {
    fn from(pose: Pose2D) -> Self {
        Self {
            position: Point {
                x: pose.x,
                y: pose.y,
                z: 0.0,
            },
            orientation: Quaternion::from_yaw(pose.yaw).into(),
        }
    }
}

/// ROS 2 frame ids carry no leading slash, but a bridged or hand-written ROS 1 publisher still
/// emits one. tf2 strips it for the same reason: otherwise `/map` and `map` are two frames and a
/// lookup fails with nothing in the log to explain why.
pub(super) fn strip_leading_slash(frame_id: &str) -> &str {
    frame_id.strip_prefix('/').unwrap_or(frame_id)
}

/// `builtin_interfaces/Time` from a nanosecond count, built by hand because the `ros-env` the
/// node's messages come from (0.2) is not the one rclrs's `Time::to_ros_msg` returns (0.3).
///
/// Euclidean division so a (pathological) negative count still yields a `nanosec` in range.
pub(super) fn stamp_of(nsec: i64) -> TimeMsg {
    TimeMsg {
        sec: i32::try_from(nsec.div_euclid(1_000_000_000)).unwrap_or(i32::MAX),
        nanosec: u32::try_from(nsec.rem_euclid(1_000_000_000)).unwrap_or(0),
    }
}

/// The inverse of [`stamp_of`]: a message stamp as the `i64` nanoseconds `Time::nsec` counts in.
pub(super) fn nsec_of(stamp: &TimeMsg) -> i64 {
    i64::from(stamp.sec) * 1_000_000_000 + i64::from(stamp.nanosec)
}

/// A `Duration` as the `i64` nanoseconds `Time::nsec` counts in. Saturates instead of panicking
/// on a value a `Time` could not hold; the parameter clamp keeps it far from that anyway.
pub(super) fn duration_nsec(d: Duration) -> i64 {
    i64::try_from(d.as_nanos()).unwrap_or(i64::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ros1_style_frame_id_loses_its_slash() {
        assert_eq!(strip_leading_slash("/map"), "map");
        assert_eq!(strip_leading_slash("map"), "map");
        assert_eq!(
            strip_leading_slash("/robot01/pointlio_odom"),
            "robot01/pointlio_odom"
        );
        assert_eq!(strip_leading_slash(""), "");
    }

    #[test]
    fn a_pose_and_a_transform_message_with_the_same_fields_are_the_same_transform() {
        let pose = Pose {
            position: Point {
                x: 1.0,
                y: 2.0,
                z: 3.0,
            },
            orientation: QuaternionMsg {
                x: 0.0,
                y: 0.0,
                z: 0.5,
                w: 0.8660254,
            },
        };
        let t = Transform::from(&pose);
        assert_eq!(t.translation, [1.0, 2.0, 3.0]);
        assert_eq!(t.rotation.z, 0.5);
        assert_eq!(t.rotation.w, 0.8660254);

        let same = Transform::from(&TransformMsg {
            translation: Vector3 {
                x: 1.0,
                y: 2.0,
                z: 3.0,
            },
            rotation: pose.orientation.clone(),
        });
        assert_eq!(same, t);
    }

    #[test]
    fn the_broadcast_quaternion_is_a_pure_yaw() {
        let q = QuaternionMsg::from(Quaternion::from_yaw(std::f64::consts::PI));
        assert_eq!(q.x, 0.0);
        assert_eq!(q.y, 0.0);
        assert!((q.z - 1.0).abs() < 1e-12);
        assert!(q.w.abs() < 1e-12);
    }

    /// Both outgoing shapes of a planar pose: the TF broadcast and the odom topic's pose.
    #[test]
    fn a_planar_pose_goes_out_with_z_roll_and_pitch_zero() {
        let pose = Pose2D {
            x: 1.5,
            y: -2.5,
            yaw: 0.7,
        };

        let transform = TransformMsg::from(pose);
        assert_eq!(transform.translation.x, 1.5);
        assert_eq!(transform.translation.y, -2.5);
        assert_eq!(transform.translation.z, 0.0);
        assert_eq!(transform.rotation.x, 0.0);
        assert_eq!(transform.rotation.y, 0.0);

        let odom_pose = Pose::from(pose);
        assert_eq!(odom_pose.position.x, 1.5);
        assert_eq!(odom_pose.position.y, -2.5);
        assert_eq!(odom_pose.position.z, 0.0);
        assert_eq!(odom_pose.orientation, transform.rotation);
        // and it reads back as the yaw it was made from
        assert!((Transform::from(&odom_pose).rotation.yaw() - 0.7).abs() < 1e-12);
    }

    #[test]
    fn a_stamp_splits_into_seconds_and_nanoseconds() {
        let stamp = stamp_of(1_700_000_000_123_456_789);
        assert_eq!(stamp.sec, 1_700_000_000);
        assert_eq!(stamp.nanosec, 123_456_789);
    }

    #[test]
    fn a_stamp_round_trips_through_nanoseconds() {
        for nsec in [0, 1_700_000_000_123_456_789, -1] {
            assert_eq!(nsec_of(&stamp_of(nsec)), nsec);
        }
    }

    #[test]
    fn a_zero_clock_is_a_zero_stamp() {
        let stamp = stamp_of(0);
        assert_eq!((stamp.sec, stamp.nanosec), (0, 0));
    }

    /// A clock that has gone backwards past the epoch still produces a nanosec field in range,
    /// which is what a consumer validates.
    #[test]
    fn a_negative_count_keeps_nanosec_in_range() {
        let stamp = stamp_of(-1);
        assert_eq!(stamp.sec, -1);
        assert_eq!(stamp.nanosec, 999_999_999);
    }

    #[test]
    fn the_tolerance_is_added_in_nanoseconds() {
        assert_eq!(duration_nsec(Duration::from_millis(100)), 100_000_000);
        assert_eq!(duration_nsec(Duration::ZERO), 0);
    }
}
