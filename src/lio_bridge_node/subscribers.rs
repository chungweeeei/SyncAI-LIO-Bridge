//! The four subscriptions, all on the node's single worker.
//!
//! `pointlio/lio_odom` is relative so it inherits the `<robot_id>` namespace, like every other
//! topic in the stack, and so is the G23's IMU topic (`livox/imu`). The IMU topic is the
//! `imu_topic` parameter since 2026-11 because the M20's is not ours: the vendor stack publishes
//! its body IMU on an absolute `/IMU`, with no namespace, and a name hard-coded here left the
//! odom topic's yaw rate at zero on that robot with nothing said.
//! `/tf` and `/tf_static` are absolute because TF is global
//! in ROS 2 — which is why the launch file prefixes the FRAME names (`<robot_id>/base_link`)
//! instead: frames are how this stack separates robots that share one `/tf`.
//!
//! The QoS of each one mirrors its publisher. Getting one wrong is silent — a reliable subscriber
//! simply never matches a best-effort publisher and receives nothing at all — so check with
//! `ros2 topic info /<robot_id>/<topic> --verbose` rather than by reading the code.

use rclrs::*;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::Imu;
use ros_env::tf2_msgs::msg::TFMessage;

use super::convert::{nsec_of, strip_leading_slash};
use super::geometry::Transform;
use super::state::LioBridgeData;

/// tf2's own listener QoS: depth 100 and reliable, with `/tf_static` additionally transient-local
/// so the static transforms published before this node started are still delivered. Without the
/// transient-local the `base_link -> lidar_frame` extrinsic — published exactly once by
/// `robot_state_publisher`, usually long before this node starts — would never arrive.
const TF_DEPTH: u32 = 100;

pub struct Subscriptions {
    _lio: WorkerSubscription<Odometry, LioBridgeData>,
    _imu: WorkerSubscription<Imu, LioBridgeData>,
    _tf: WorkerSubscription<TFMessage, LioBridgeData>,
    _tf_static: WorkerSubscription<TFMessage, LioBridgeData>,
}

impl Subscriptions {
    pub fn create(worker: &Worker<LioBridgeData>, imu_topic: &str) -> Result<Self, RclrsError> {
        Ok(Self {
            // From Point-LIO. Sensor-data QoS (best-effort) on both sensor subscriptions: it is
            // compatible with either a reliable (pointlio_node) or a best-effort publisher.
            _lio: worker.create_subscription(
                "pointlio/lio_odom".sensor_data_qos(),
                |data: &mut LioBridgeData, msg: Odometry| {
                    let v = &msg.twist.twist.linear;
                    data.accept_lio(
                        strip_leading_slash(&msg.header.frame_id),
                        nsec_of(&msg.header.stamp),
                        Transform::from(&msg.pose.pose),
                        [v.x, v.y, v.z],
                    );
                },
            )?,

            // The IMU Point-LIO's body frame is: the Livox MID360 driver's on the G23, the
            // vendor's body IMU on the M20 (whose writer is reliable; a best-effort reader
            // matches either).
            _imu: worker.create_subscription(
                imu_topic.sensor_data_qos(),
                |data: &mut LioBridgeData, msg: Imu| {
                    let w = &msg.angular_velocity;
                    data.accept_imu(nsec_of(&msg.header.stamp), [w.x, w.y, w.z]);
                },
            )?,

            // The TransformListener of this port: tf2_ros's own QoS on both topics.
            _tf: worker.create_subscription(
                "/tf".keep_last(TF_DEPTH),
                |data: &mut LioBridgeData, msg: TFMessage| {
                    accept_tf_message(data, msg);
                },
            )?,
            _tf_static: worker.create_subscription(
                "/tf_static".keep_last(TF_DEPTH).transient_local(),
                |data: &mut LioBridgeData, msg: TFMessage| {
                    accept_tf_message(data, msg);
                },
            )?,
        })
    }
}

/// Both TF topics land here: the buffer expires nothing, so it has no reason to tell static
/// transforms from dynamic ones (see `tf.rs`).
fn accept_tf_message(data: &mut LioBridgeData, msg: TFMessage) {
    for stamped in &msg.transforms {
        data.accept_transform(
            strip_leading_slash(&stamped.header.frame_id),
            strip_leading_slash(&stamped.child_frame_id),
            Transform::from(&stamped.transform),
        );
    }
}
