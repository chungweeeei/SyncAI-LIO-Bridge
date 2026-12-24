//! The worker payload: the I/O half of the node.
//!
//! [`BridgeState`] (`tick.rs`) holds what the node knows and decides what a tick publishes; this
//! wraps it with the publishers, the clock and the logger. Everything runs on the node's single
//! [`Worker`], whose callbacks never overlap, so nothing here is locked.

use rclrs::*;
use ros_env::builtin_interfaces::msg::Time as TimeMsg;
use ros_env::geometry_msgs::msg::TransformStamped;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::std_msgs::msg::Header;
use ros_env::tf2_msgs::msg::TFMessage;
use std::time::{Duration, Instant};

use super::convert::{duration_nsec, stamp_of};
use super::geometry::{Pose2D, Transform};
use super::low_rate::{LowRate, ODOM_LOW_RATE_PERIOD};
use super::parameters::Config;
use super::tick::{BridgeState, OdomTick, Tick};

/// Every throttled line, at the 5 s the C++ throttles its "waiting for ..." lines at. The
/// throttle is per call site, so one period does not make two lines share a budget.
const LOG_THROTTLE: Duration = Duration::from_secs(5);

pub struct LioBridgeData {
    state: BridgeState,
    /// Only named in the WARN while no IMU sample has arrived; the subscription is made on it
    /// in `subscribers.rs`.
    imu_topic: String,
    /// See [`Config::transform_tolerance`].
    transform_tolerance: Duration,
    odom_publisher: Publisher<Odometry>,
    /// `odom`, thinned to [`ODOM_LOW_RATE_PERIOD`] by `odom_low_rate`.
    odom_low_rate_publisher: Publisher<Odometry>,
    odom_low_rate: LowRate,
    /// The `tf2_ros::TransformBroadcaster` of this port: a plain publisher on `/tf`.
    tf_publisher: Publisher<TFMessage>,
    clock: Clock,
    logger: Logger,
    /// Whether the first `map -> odom` has gone out. Only drives the one-shot "localization
    /// bridged" line.
    localized: bool,
}

impl LioBridgeData {
    pub fn new(
        config: Config,
        odom_publisher: Publisher<Odometry>,
        odom_low_rate_publisher: Publisher<Odometry>,
        tf_publisher: Publisher<TFMessage>,
        clock: Clock,
        logger: Logger,
    ) -> Self {
        Self {
            odom_low_rate: LowRate::new(ODOM_LOW_RATE_PERIOD, config.publish_period),
            state: BridgeState::new(config.frames, duration_nsec(config.max_extrapolation)),
            imu_topic: config.imu_topic,
            transform_tolerance: config.transform_tolerance,
            odom_publisher,
            odom_low_rate_publisher,
            tf_publisher,
            clock,
            logger,
            localized: false,
        }
    }

    // --- sample intake, one per subscription -------------------------------------------------

    pub fn accept_lio(
        &mut self,
        frame_id: &str,
        stamp_nsec: i64,
        pose: Transform,
        velocity: [f64; 3],
    ) {
        if self
            .state
            .accept_lio(frame_id, stamp_nsec, pose, velocity)
            .is_err()
        {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[LioBridge] Ignoring a pointlio/lio_odom pose that is not a finite rigid \
                 transform; holding the previous one"
            );
        }
    }

    pub fn accept_imu(&mut self, stamp_nsec: i64, gyro: [f64; 3]) {
        self.state.accept_imu(stamp_nsec, gyro);
    }

    pub fn accept_transform(&mut self, parent: &str, child: &str, transform: Transform) {
        if let Err(reason) = self.state.accept_transform(parent, child, transform) {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[LioBridge] Ignoring TF '{parent}' -> '{child}': {reason}"
            );
        }
    }

    // --- the tick ------------------------------------------------------------------------------

    pub fn on_timer(&mut self) {
        // One reading for the whole tick: the pose is carried to the instant it is stamped with
        let now_nsec = self.clock.now().nsec;
        match self.state.tick(now_nsec) {
            Tick::WaitingForLio => {
                log_info!(
                    self.logger.throttle(LOG_THROTTLE),
                    "[LioBridge] waiting for pointlio/lio_odom (LIO initializing?)"
                );
            }
            Tick::WaitingForExtrinsic(e) => {
                let frames = self.state.frames();
                log_info!(
                    self.logger.throttle(LOG_THROTTLE),
                    "[LioBridge] waiting for {} -> {}: {e}",
                    frames.base,
                    frames.lidar,
                );
            }
            Tick::Odom(odom) => self.publish(now_nsec, odom),
        }
    }

    fn publish(&mut self, now_nsec: i64, odom: OdomTick) {
        // Before `frames` borrows the state for the rest of the tick.
        let low_rate_due = self.odom_low_rate.is_due(Instant::now());
        let tf_stamp = stamp_of(now_nsec.saturating_add(duration_nsec(self.transform_tolerance)));
        let frames = self.state.frames();

        self.broadcast(&tf_stamp, &frames.odom, &frames.base, odom.odom_base);

        // Published without an IMU sample too — the pose chain does not need one — but said,
        // because the yaw rate is then a constant 0 that reads as a robot standing still.
        if odom.yaw_rate.is_none() {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[LioBridge] no sample on imu_topic '{}' yet: the odom topic's angular.z is 0 \
                 until one arrives (is that this robot model's IMU topic, and is it published?)",
                self.imu_topic,
            );
        }
        self.publish_odom(stamp_of(now_nsec), &odom, low_rate_due);

        let map_odom = match odom.map_odom {
            Ok(pose) => pose,
            Err(e) => {
                log_info!(
                    self.logger.throttle(LOG_THROTTLE),
                    "[LioBridge] waiting for TF (relocalized yet?): {e}"
                );
                return;
            }
        };
        self.broadcast(&tf_stamp, &frames.map, &frames.odom, map_odom);

        if !self.localized {
            self.localized = true;
            log_info!(
                &self.logger,
                "[LioBridge] localization bridged: {} -> {} = ({:.3}, {:.3}, yaw {:.3})",
                frames.map,
                frames.odom,
                map_odom.x,
                map_odom.y,
                map_odom.yaw,
            );
        }
    }

    /// One `TransformStamped` per `TFMessage`, as `tf2_ros::TransformBroadcaster::sendTransform`
    /// sends a single transform: the two broadcasts of a tick reach listeners as two messages.
    fn broadcast(&self, stamp: &TimeMsg, frame_id: &str, child_frame_id: &str, pose: Pose2D) {
        let msg = TFMessage {
            transforms: vec![TransformStamped {
                header: Header {
                    stamp: stamp.clone(),
                    frame_id: frame_id.to_owned(),
                },
                child_frame_id: child_frame_id.to_owned(),
                transform: pose.into(),
            }],
        };
        if let Err(e) = self.tf_publisher.publish(msg) {
            log_error!(
                self.logger.throttle(LOG_THROTTLE),
                "[LioBridge] publish /tf {frame_id} -> {child_frame_id} failed: {e}"
            );
        }
    }

    /// The covariances stay all-zero, and the twist is LIO's body-frame one, not rotated by the
    /// mount extrinsic (README, "Gotchas"). `low_rate_due`: whether this one goes out on
    /// `odom_low_rate` too.
    fn publish_odom(&self, stamp: TimeMsg, tick: &OdomTick, low_rate_due: bool) {
        let frames = self.state.frames();
        let mut odom = Odometry {
            header: Header {
                stamp,
                frame_id: frames.odom.clone(),
            },
            child_frame_id: frames.base.clone(),
            ..Default::default()
        };
        odom.pose.pose = tick.odom_base.into();
        odom.twist.twist.linear.x = tick.linear[0];
        odom.twist.twist.linear.y = tick.linear[1];
        odom.twist.twist.angular.z = tick.yaw_rate.unwrap_or(0.0);

        if low_rate_due {
            if let Err(e) = self.odom_low_rate_publisher.publish(odom.clone()) {
                log_error!(
                    self.logger.throttle(LOG_THROTTLE),
                    "[LioBridge] publish odom_low_rate failed: {e}"
                );
            }
        }
        if let Err(e) = self.odom_publisher.publish(odom) {
            log_error!(
                self.logger.throttle(LOG_THROTTLE),
                "[LioBridge] publish odom failed: {e}"
            );
        }
    }
}
