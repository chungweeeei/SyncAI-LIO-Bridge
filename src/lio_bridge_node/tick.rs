//! What the node knows and what one tick publishes, with the ROS I/O taken out.
//!
//! `state.rs` feeds the samples in and turns each [`Tick`] into log lines and messages. The order
//! things come up in — LIO, then the mount extrinsic, then the map correction — is decided here,
//! over plain Rust types, so it is unit-tested without a ROS environment or the robot.

use super::bridge;
use super::extrapolate::{ImuHistory, extrapolate};
use super::geometry::{NotRigid, Pose2D, Transform};
use super::tf::{InvalidTransform, LookupError, TfBuffer};

/// The four configured frame names. The LIO odom frame is not one of them: it is read off every
/// `pointlio/lio_odom` header.
pub struct Frames {
    /// Never namespaced: `map` is the one frame every robot shares.
    pub map: String,
    /// TF frame names are not namespaced by ROS; the launch file prefixes this one and the two
    /// below with `<robot_id>/` itself.
    pub odom: String,
    pub base: String,
    /// The URDF link of the IMU Point-LIO's body frame physically is (the G23's `lidar_top_imu`,
    /// the M20's `imu`), from the robot model's params file. A name the URDF does not have keeps
    /// the node at [`Tick::WaitingForExtrinsic`] for good.
    pub lidar: String,
}

/// The newest `pointlio/lio_odom`, kept whole: none of its parts means anything without the
/// others.
struct LioSample {
    /// From the message header rather than a parameter, so a Point-LIO `world_frame` renamed
    /// upstream needs no change here.
    odom_frame: String,
    /// `lio_odom -> lio_body`.
    pose: Transform,
    /// The header stamp: the end of the scan the pose was fitted to.
    stamp_nsec: i64,
    /// Body-frame linear velocity, from LIO's own twist.
    velocity: [f64; 3],
}

/// What one tick found, for the caller to log and publish.
#[derive(Clone, Debug, PartialEq)]
pub enum Tick {
    /// No `pointlio/lio_odom` yet. Nothing to publish.
    WaitingForLio,
    /// The `base -> lidar` mount extrinsic is not in TF. Nothing to publish, not even the odom
    /// chain: every output is computed through it.
    WaitingForExtrinsic(LookupError),
    /// The odom chain, which needs only LIO and the extrinsic, and the map correction when the
    /// localizer's transform is there. The first never waits for the second, as AMCL's
    /// `odom -> base_link` exists before an initial pose: the robot can be driven, and the
    /// odom-frame local costmap works, with no map.
    Odom {
        /// `odom -> base`, planar.
        odom_base: Pose2D,
        /// Body-frame linear velocity (x, y).
        linear: [f64; 2],
        /// `None` until an IMU sample has arrived.
        yaw_rate: Option<f64>,
        /// `map -> odom`, or why `map -> <lio odom frame>` could not be looked up.
        map_odom: Result<Pose2D, LookupError>,
    },
}

/// The latest LIO and IMU samples, the TF tree and the cached mount extrinsic.
pub struct BridgeState {
    frames: Frames,
    tf: TfBuffer,
    lio: Option<LioSample>,
    /// The gyro of the IMU Point-LIO's body frame is: the yaw rate, and the rotation the LIO pose
    /// is carried forward by. Not LIO's own `twist.angular`, which follows the same gyro and is
    /// several times noisier (README, "Angular velocity comes from the IMU").
    imu: ImuHistory,
    /// How far past its stamp the LIO pose may be carried; 0 publishes it as it came.
    max_extrapolation_nsec: i64,
    /// `base -> lidar`, looked up once: it is a static transform from the URDF.
    base_lidar: Option<Transform>,
}

impl BridgeState {
    pub fn new(frames: Frames, max_extrapolation_nsec: i64) -> Self {
        Self {
            frames,
            tf: TfBuffer::default(),
            lio: None,
            imu: ImuHistory::default(),
            max_extrapolation_nsec,
            base_lidar: None,
        }
    }

    pub fn frames(&self) -> &Frames {
        &self.frames
    }

    /// The latest `pointlio/lio_odom`. A pose that is not a rigid transform is refused and the
    /// previous sample kept, as the TF buffer does with a malformed transform: composed, it
    /// would go out as a NaN on `/tf`.
    pub fn accept_lio(
        &mut self,
        frame_id: &str,
        stamp_nsec: i64,
        pose: Transform,
        velocity: [f64; 3],
    ) -> Result<(), NotRigid> {
        pose.check_rigid()?;
        if !velocity.iter().all(|v| v.is_finite()) {
            return Err(NotRigid::NonFinite);
        }
        match &mut self.lio {
            Some(sample) => {
                // Reuses the allocation: the frame is the same on every message but the first
                frame_id.clone_into(&mut sample.odom_frame);
                sample.pose = pose;
                sample.stamp_nsec = stamp_nsec;
                sample.velocity = velocity;
            }
            None => {
                self.lio = Some(LioSample {
                    odom_frame: frame_id.to_owned(),
                    pose,
                    stamp_nsec,
                    velocity,
                });
            }
        }
        Ok(())
    }

    /// One gyro sample. Its z is the yaw rate (the robot is treated as planar); all three turn
    /// the carried-forward pose.
    pub fn accept_imu(&mut self, stamp_nsec: i64, gyro: [f64; 3]) {
        self.imu.push(stamp_nsec, gyro);
    }

    /// One transform off `/tf` or `/tf_static`.
    pub fn accept_transform(
        &mut self,
        parent: &str,
        child: &str,
        transform: Transform,
    ) -> Result<(), InvalidTransform> {
        self.tf.insert(parent, child, transform)
    }

    /// What to publish at `now_nsec`, on the clock the LIO and IMU stamps are on.
    pub fn tick(&mut self, now_nsec: i64) -> Tick {
        let Some(lio) = &self.lio else {
            return Tick::WaitingForLio;
        };

        let base_lidar = match self.base_lidar {
            Some(cached) => cached,
            None => match self.tf.lookup(&self.frames.base, &self.frames.lidar) {
                Ok(found) => {
                    self.base_lidar = Some(found);
                    found
                }
                Err(e) => return Tick::WaitingForExtrinsic(e),
            },
        };

        let pose = extrapolate(
            lio.pose,
            lio.velocity,
            lio.stamp_nsec,
            &self.imu,
            now_nsec,
            self.max_extrapolation_nsec,
        );
        let chain = bridge::odom_to_base(pose, base_lidar);
        let map_odom = self
            .tf
            .lookup(&self.frames.map, &lio.odom_frame)
            .map(|map_lio_odom| bridge::map_to_odom(map_lio_odom, chain));

        Tick::Odom {
            odom_base: chain.odom_base,
            linear: [lio.velocity[0], lio.velocity[1]],
            yaw_rate: self.imu.newest().map(|gyro| gyro[2]),
            map_odom,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::lio_bridge_node::geometry::Quaternion;
    use crate::lio_bridge_node::test_util::{assert_close, pitch};
    use std::f64::consts::FRAC_PI_2;

    const LIO_ODOM: &str = "robot/pointlio_odom";

    /// No extrapolation: these tests are about the chain, at the LIO stamp.
    fn state() -> BridgeState {
        state_extrapolating(0)
    }

    fn state_extrapolating(max_nsec: i64) -> BridgeState {
        BridgeState::new(
            Frames {
                map: "map".into(),
                odom: "robot/odom".into(),
                base: "robot/base_link".into(),
                lidar: "robot/lidar_top_imu".into(),
            },
            max_nsec,
        )
    }

    /// The mount of the README's "Running it without the robot": the IMU 0.2 m ahead of and
    /// 0.5 m above the base, pitched 0.25 rad.
    fn mount() -> Transform {
        Transform {
            translation: [0.2, 0.0, 0.5],
            rotation: pitch(0.25),
        }
    }

    /// How far behind the IMU that mount puts the base, in the plane.
    fn mount_setback() -> f64 {
        0.2 * (0.25_f64).cos() - 0.5 * (0.25_f64).sin()
    }

    fn at(x: f64, y: f64, yaw: f64) -> Transform {
        Transform {
            translation: [x, y, 0.0],
            rotation: Quaternion::from_yaw(yaw),
        }
    }

    fn with_mount(state: &mut BridgeState) {
        state
            .accept_transform("robot/base_link", "robot/lidar_top_imu", mount())
            .unwrap();
    }

    struct Odom {
        odom_base: Pose2D,
        linear: [f64; 2],
        yaw_rate: Option<f64>,
        map_odom: Result<Pose2D, LookupError>,
    }

    fn odom(tick: Tick) -> Odom {
        match tick {
            Tick::Odom {
                odom_base,
                linear,
                yaw_rate,
                map_odom,
            } => Odom {
                odom_base,
                linear,
                yaw_rate,
                map_odom,
            },
            other => panic!("expected an odom tick, got {other:?}"),
        }
    }

    #[test]
    fn nothing_goes_out_before_lio_whatever_tf_holds() {
        let mut state = state();
        assert_eq!(state.tick(0), Tick::WaitingForLio);

        with_mount(&mut state);
        state
            .accept_transform("map", LIO_ODOM, at(10.0, 20.0, FRAC_PI_2))
            .unwrap();
        state.accept_imu(0, [0.0, 0.0, 0.1]);
        assert_eq!(state.tick(0), Tick::WaitingForLio);
    }

    #[test]
    fn without_the_mount_extrinsic_not_even_the_odom_chain_goes_out() {
        let mut state = state();
        state
            .accept_lio(LIO_ODOM, 0, at(1.0, 0.0, 0.0), [0.5, 0.0, 0.0])
            .unwrap();
        // The localizer's transform alone does not help: the base cannot be placed
        state
            .accept_transform("map", LIO_ODOM, at(10.0, 20.0, FRAC_PI_2))
            .unwrap();

        assert_eq!(
            state.tick(0),
            Tick::WaitingForExtrinsic(LookupError::UnknownFrame("robot/base_link".into()))
        );
    }

    #[test]
    fn the_odom_chain_goes_out_before_the_map_correction() {
        let mut state = state();
        with_mount(&mut state);
        state
            .accept_lio(LIO_ODOM, 0, at(1.0, 0.0, 0.0), [0.5, 0.0, 0.0])
            .unwrap();

        let tick = odom(state.tick(0));
        assert_close(tick.odom_base.x, 1.0 - mount_setback());
        assert_close(tick.odom_base.y, 0.0);
        assert_close(tick.odom_base.yaw, 0.0);
        assert_eq!(tick.linear, [0.5, 0.0]);
        assert_eq!(tick.map_odom, Err(LookupError::UnknownFrame("map".into())));
    }

    /// The README's walk-through, end to end: the numbers it tells the reader to expect.
    #[test]
    fn the_map_correction_follows_once_the_localizer_transform_is_there() {
        let mut state = state();
        with_mount(&mut state);
        state
            .accept_lio(LIO_ODOM, 0, at(1.0, 0.0, 0.0), [0.5, 0.0, 0.0])
            .unwrap();
        state
            .accept_transform("map", LIO_ODOM, at(10.0, 20.0, FRAC_PI_2))
            .unwrap();

        let tick = odom(state.tick(0));
        // "odom -> base_link reads (0.930, 0, 0)"
        assert!((tick.odom_base.x - 0.930).abs() < 5e-4);
        // "localization bridged: map -> odom = (10.000, 20.000, yaw 1.571)"
        let map_odom = tick.map_odom.unwrap();
        assert_close(map_odom.x, 10.0);
        assert_close(map_odom.y, 20.0);
        assert_close(map_odom.yaw, FRAC_PI_2);
        // "map -> base_link reads (10.000, 20.930, yaw 1.571)"
        let map_base = Pose2D::project(map_odom.to_transform().then(tick.odom_base.to_transform()));
        assert_close(map_base.x, 10.0);
        assert!((map_base.y - 20.930).abs() < 5e-4);
        assert_close(map_base.yaw, FRAC_PI_2);
    }

    #[test]
    fn the_extrinsic_is_looked_up_once() {
        let mut state = state();
        with_mount(&mut state);
        state
            .accept_lio(LIO_ODOM, 0, at(1.0, 0.0, 0.0), [0.0, 0.0, 0.0])
            .unwrap();
        let before = odom(state.tick(0)).odom_base;

        // A later, different base -> lidar is not read: the first answer is cached
        state
            .accept_transform("robot/base_link", "robot/lidar_top_imu", at(5.0, 5.0, 1.0))
            .unwrap();
        assert_eq!(odom(state.tick(0)).odom_base, before);
    }

    /// The `/tf` subscription hears the node's own two broadcasts. They lengthen the chains the
    /// lookups walk and must change no answer.
    #[test]
    fn hearing_its_own_broadcasts_changes_nothing() {
        let mut state = state();
        with_mount(&mut state);
        state
            .accept_lio(LIO_ODOM, 0, at(1.0, 0.0, 0.0), [0.0, 0.0, 0.0])
            .unwrap();
        state
            .accept_transform("map", LIO_ODOM, at(10.0, 20.0, FRAC_PI_2))
            .unwrap();
        let first = state.tick(0);
        let heard = odom(first.clone());

        state
            .accept_transform(
                "robot/odom",
                "robot/base_link",
                heard.odom_base.to_transform(),
            )
            .unwrap();
        state
            .accept_transform("map", "robot/odom", heard.map_odom.unwrap().to_transform())
            .unwrap();
        assert_eq!(state.tick(0), first);
    }

    #[test]
    fn a_malformed_lio_pose_is_refused_and_the_previous_one_kept() {
        let mut state = state();
        with_mount(&mut state);

        let mut nan = at(9.0, 9.0, 0.0);
        nan.translation[0] = f64::NAN;
        // Refused as the first sample too: there is still nothing to publish
        assert_eq!(
            state.accept_lio(LIO_ODOM, 0, nan, [1.0, 1.0, 0.0]),
            Err(NotRigid::NonFinite)
        );
        assert_eq!(state.tick(0), Tick::WaitingForLio);

        state
            .accept_lio(LIO_ODOM, 0, at(1.0, 0.0, 0.0), [0.5, 0.0, 0.0])
            .unwrap();
        let good = state.tick(0);

        assert_eq!(
            state.accept_lio("another_frame", 0, nan, [1.0, 1.0, 0.0]),
            Err(NotRigid::NonFinite)
        );
        let zero_quaternion = Transform {
            translation: [9.0, 9.0, 0.0],
            rotation: Quaternion {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 0.0,
            },
        };
        assert_eq!(
            state.accept_lio("another_frame", 0, zero_quaternion, [1.0, 1.0, 0.0]),
            Err(NotRigid::NotUnitQuaternion)
        );
        // Pose, velocity and frame are all still the good sample's
        assert_eq!(state.tick(0), good);
    }

    #[test]
    fn the_lio_odom_frame_follows_the_message_header() {
        let mut state = state();
        with_mount(&mut state);
        state
            .accept_transform("map", LIO_ODOM, at(10.0, 20.0, 0.0))
            .unwrap();
        state
            .accept_lio(LIO_ODOM, 0, at(1.0, 0.0, 0.0), [0.0, 0.0, 0.0])
            .unwrap();
        assert_close(odom(state.tick(0)).map_odom.unwrap().x, 10.0);

        // Point-LIO comes back under another world_frame: the correction is looked up there
        state
            .accept_lio("robot/lio_odom", 0, at(1.0, 0.0, 0.0), [0.0, 0.0, 0.0])
            .unwrap();
        assert_eq!(
            odom(state.tick(0)).map_odom,
            Err(LookupError::UnknownFrame("robot/lio_odom".into()))
        );

        state
            .accept_transform("map", "robot/lio_odom", at(-3.0, 0.0, 0.0))
            .unwrap();
        assert_close(odom(state.tick(0)).map_odom.unwrap().x, -3.0);
    }

    #[test]
    fn the_yaw_rate_is_absent_until_an_imu_sample_and_then_the_newest() {
        let mut state = state();
        with_mount(&mut state);
        state
            .accept_lio(LIO_ODOM, 0, at(0.0, 0.0, 0.0), [0.3, -0.1, 0.0])
            .unwrap();
        let tick = odom(state.tick(0));
        assert_eq!(tick.yaw_rate, None);
        assert_eq!(tick.linear, [0.3, -0.1]);

        state.accept_imu(1, [0.0, 0.0, 0.25]);
        state.accept_imu(2, [0.0, 0.0, -0.4]);
        assert_eq!(odom(state.tick(0)).yaw_rate, Some(-0.4));
    }

    #[test]
    fn a_malformed_tf_is_refused_and_the_tree_unchanged() {
        let mut state = state();
        with_mount(&mut state);
        state
            .accept_lio(LIO_ODOM, 0, at(1.0, 0.0, 0.0), [0.0, 0.0, 0.0])
            .unwrap();
        state
            .accept_transform("map", LIO_ODOM, at(10.0, 20.0, 0.0))
            .unwrap();
        let before = state.tick(0);

        let mut nan = at(0.0, 0.0, 0.0);
        nan.translation[1] = f64::NAN;
        assert_eq!(
            state.accept_transform("map", LIO_ODOM, nan),
            Err(InvalidTransform::NonFinite)
        );
        assert_eq!(
            state.accept_transform("map", "map", at(0.0, 0.0, 0.0)),
            Err(InvalidTransform::SelfParent)
        );
        assert_eq!(state.tick(0), before);
    }

    const MS: i64 = 1_000_000;

    /// An in-place turn seen 180 ms after the LIO stamp: odom -> base carries the gyro's turn,
    /// and map -> odom, the localizer's correction, is the same as without it.
    #[test]
    fn the_odom_chain_is_carried_to_now_and_the_correction_is_not() {
        let mut fresh = state_extrapolating(350 * MS);
        let mut held = state();
        for state in [&mut fresh, &mut held] {
            // A level mount 0.2 m ahead of the base: the turn is about the IMU's z
            state
                .accept_transform("robot/base_link", "robot/lidar_top_imu", at(0.2, 0.0, 0.0))
                .unwrap();
            state
                .accept_lio(LIO_ODOM, 1000 * MS, at(1.0, 0.0, 0.0), [0.0; 3])
                .unwrap();
            state
                .accept_transform("map", LIO_ODOM, at(10.0, 20.0, FRAC_PI_2))
                .unwrap();
            let mut t = 900;
            while t <= 1180 {
                state.accept_imu(t * MS, [0.0, 0.0, 0.92]);
                t += 5;
            }
        }
        let fresh = odom(fresh.tick(1180 * MS));
        let held = odom(held.tick(1180 * MS));
        let turned = fresh.odom_base.yaw - held.odom_base.yaw;
        assert!((turned - 0.92 * 0.18).abs() < 1e-9, "turned {turned}");
        let (a, b) = (fresh.map_odom.unwrap(), held.map_odom.unwrap());
        assert!((a.x - b.x).abs() < 1e-9 && (a.y - b.y).abs() < 1e-9);
        assert!((a.yaw - b.yaw).abs() < 1e-9);
    }

    /// LIO stops: the pose is carried no further than the horizon past its last stamp.
    #[test]
    fn a_stalled_lio_is_carried_no_further_than_the_horizon() {
        let mut state = state_extrapolating(300 * MS);
        state
            .accept_transform("robot/base_link", "robot/lidar_top_imu", at(0.0, 0.0, 0.0))
            .unwrap();
        state
            .accept_lio(LIO_ODOM, 0, at(0.0, 0.0, 0.0), [1.0, 0.0, 0.0])
            .unwrap();
        state.accept_imu(0, [0.0, 0.0, 0.0]);
        let tick = odom(state.tick(5000 * MS));
        assert!((tick.odom_base.x - 0.3).abs() < 1e-9);
    }
}
