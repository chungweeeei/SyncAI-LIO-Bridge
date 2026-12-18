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
use super::parameters::Config;
use super::tf::LookupError;
use super::tick::{BridgeState, Tick};

/// Every throttled line, at the 5 s the C++ throttles its "waiting for ..." lines at. The
/// throttle is per call site, so one period does not make two lines share a budget.
const LOG_THROTTLE: Duration = Duration::from_secs(5);

/// The `odom_low_rate` period. The backend deserialises every message it is subscribed to in
/// Python, and its console shows the pose at 20 Hz: at the launch's 50 Hz, `odom` cost it ~9 % of
/// a core for samples it dropped.
const ODOM_LOW_RATE_PERIOD: Duration = Duration::from_millis(50);

/// When the next `odom_low_rate` message is due. The deadline steps by whole periods, not from the
/// moment of sending, so the 50 Hz ticks average out to the period (40 / 60 ms) instead of every
/// period stretching to the tick after it; after a gap longer than a period (no LIO) it restarts
/// from now rather than bursting to catch up.
struct LowRate {
    period: Duration,
    /// A tick this much early still counts as on time: half the timer's period, so at a timer rate
    /// at or below 20 Hz every tick goes out despite timer jitter.
    slack: Duration,
    due: Option<Instant>,
}

impl LowRate {
    fn new(period: Duration, timer_period: Duration) -> Self {
        Self {
            period,
            slack: timer_period / 2,
            due: None,
        }
    }

    fn is_due(&mut self, now: Instant) -> bool {
        let next = match self.due {
            Some(due) if now + self.slack < due => return false,
            Some(due) if now.saturating_duration_since(due) < self.period => due,
            _ => now,
        };
        self.due = Some(next + self.period);
        true
    }
}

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
        match self.state.tick(self.clock.now().nsec) {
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
            Tick::Odom {
                odom_base,
                linear,
                yaw_rate,
                map_odom,
            } => self.publish(odom_base, linear, yaw_rate, map_odom),
        }
    }

    fn publish(
        &mut self,
        odom_base: Pose2D,
        linear: [f64; 2],
        yaw_rate: Option<f64>,
        map_odom: Result<Pose2D, LookupError>,
    ) {
        let now = self.clock.now();
        // Before `frames` borrows the state for the rest of the tick.
        let low_rate_due = self.odom_low_rate.is_due(Instant::now());
        let tf_stamp = stamp_of(
            now.nsec
                .saturating_add(duration_nsec(self.transform_tolerance)),
        );
        let frames = self.state.frames();

        self.broadcast(&tf_stamp, &frames.odom, &frames.base, odom_base);

        // Published without an IMU sample too — the pose chain does not need one — but said,
        // because the yaw rate is then a constant 0 that reads as a robot standing still.
        if yaw_rate.is_none() {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[LioBridge] no sample on imu_topic '{}' yet: the odom topic's angular.z is 0 \
                 until one arrives (is that this robot model's IMU topic, and is it published?)",
                self.imu_topic,
            );
        }
        self.publish_odom(
            stamp_of(now.nsec),
            odom_base,
            linear,
            yaw_rate.unwrap_or(0.0),
            low_rate_due,
        );

        let map_odom = match map_odom {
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

    /// The odom topic, for its twist: no consumer reads the pose out of it. The covariances stay
    /// all-zero, and the twist is LIO's body-frame one, not rotated by the mount extrinsic
    /// (README, "Gotchas").
    /// `low_rate_due`: whether this one goes out on `odom_low_rate` too.
    fn publish_odom(
        &self,
        stamp: TimeMsg,
        pose: Pose2D,
        linear: [f64; 2],
        yaw_rate: f64,
        low_rate_due: bool,
    ) {
        let frames = self.state.frames();
        let mut odom = Odometry {
            header: Header {
                stamp,
                frame_id: frames.odom.clone(),
            },
            child_frame_id: frames.base.clone(),
            ..Default::default()
        };
        odom.pose.pose = pose.into();
        odom.twist.twist.linear.x = linear[0];
        odom.twist.twist.linear.y = linear[1];
        odom.twist.twist.angular.z = yaw_rate;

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

#[cfg(test)]
mod tests {
    use super::*;

    /// Which of `ticks` (ms after the first) go out.
    fn sent(timer_period: Duration, ticks: &[u64]) -> Vec<u64> {
        let start = Instant::now();
        let mut low_rate = LowRate::new(ODOM_LOW_RATE_PERIOD, timer_period);
        ticks
            .iter()
            .copied()
            .filter(|&t| low_rate.is_due(start + Duration::from_millis(t)))
            .collect()
    }

    #[test]
    fn the_launchs_50_hz_goes_out_at_20_hz_on_average() {
        let ticks: Vec<u64> = (0..=10).map(|i| i * 20).collect();
        assert_eq!(
            sent(Duration::from_millis(20), &ticks),
            [0, 40, 100, 140, 200]
        );
    }

    #[test]
    fn at_20_hz_an_early_tick_still_goes_out() {
        assert_eq!(
            sent(Duration::from_millis(50), &[0, 49, 101, 148]),
            [0, 49, 101, 148]
        );
    }

    #[test]
    fn after_a_gap_it_restarts_rather_than_bursting() {
        assert_eq!(
            sent(Duration::from_millis(20), &[0, 500, 520, 540, 560]),
            [0, 500, 540]
        );
    }
}
