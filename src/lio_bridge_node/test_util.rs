//! What the unit tests of the pure modules share.

use super::geometry::Quaternion;

pub fn assert_close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-9,
        "expected {expected}, got {actual}"
    );
}

/// A rotation of `angle` radians about Y: the tilt the planar projection has to survive.
pub fn pitch(angle: f64) -> Quaternion {
    let (sin, cos) = (angle / 2.0).sin_cos();
    Quaternion {
        x: 0.0,
        y: sin,
        z: 0.0,
        w: cos,
    }
}
