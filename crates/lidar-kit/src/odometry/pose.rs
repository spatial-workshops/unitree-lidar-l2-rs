use crate::cloud::LidarPoint;
use crate::protocol::LidarImuPacket;
use glam::{Quat, Vec3};

/// A lidar point with an absolute timestamp on the lidar's clock (seconds).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimedPoint {
    pub point: LidarPoint,
    pub time: f64,
}

/// One IMU reading in the lidar frame (the L2's IMU axes are parallel to the lidar's).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub time: f64,
    /// rad/s
    pub gyro: Vec3,
    /// m/s² (specific force: reads about +9.8 on the up axis at rest)
    pub accel: Vec3,
}

impl From<&LidarImuPacket> for ImuSample {
    fn from(p: &LidarImuPacket) -> Self {
        Self {
            time: p.info.timestamp(),
            gyro: Vec3::from_array(p.angular_velocity),
            accel: Vec3::from_array(p.linear_acceleration),
        }
    }
}

/// Rigid transform: p_world = rotation * p_body + translation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose {
    pub rotation: Quat,
    pub translation: Vec3,
}

impl Default for Pose {
    fn default() -> Self {
        Self::IDENTITY
    }
}

impl Pose {
    pub const IDENTITY: Pose = Pose { rotation: Quat::IDENTITY, translation: Vec3::ZERO };

    pub fn new(rotation: Quat, translation: Vec3) -> Self {
        Self { rotation, translation }
    }

    #[inline]
    pub fn apply(&self, p: Vec3) -> Vec3 {
        self.rotation * p + self.translation
    }

    pub fn inverse(&self) -> Pose {
        let inv = self.rotation.inverse();
        Pose { rotation: inv, translation: -(inv * self.translation) }
    }
}

impl std::ops::Mul for Pose {
    type Output = Pose;
    /// self ∘ other
    fn mul(self, b: Pose) -> Pose {
        Pose {
            rotation: (self.rotation * b.rotation).normalize(),
            translation: self.rotation * b.translation + self.translation,
        }
    }
}

/// Exponential map of a rotation vector (axis * angle) to a unit quaternion.
#[inline]
pub fn quat_exp(w: Vec3) -> Quat {
    let angle = w.length();
    if angle < 1e-9 {
        return Quat::from_xyzw(w.x * 0.5, w.y * 0.5, w.z * 0.5, 1.0).normalize();
    }
    Quat::from_axis_angle(w / angle, angle)
}

/// Rotation angle of a unit quaternion (radians, 0…π).
#[inline]
pub fn quat_angle(q: Quat) -> f32 {
    2.0 * q.xyz().length().atan2(q.w.abs())
}

/// Smallest rotation taking unit vector `a` onto unit vector `b`.
pub fn rotation_between(a: Vec3, b: Vec3) -> Quat {
    let (an, bn) = (a.normalize(), b.normalize());
    let d = an.dot(bn);
    if d > 0.999_999 {
        return Quat::IDENTITY;
    }
    if d < -0.999_999 {
        let mut axis = Vec3::X.cross(an);
        if axis.length() < 1e-3 {
            axis = Vec3::Y.cross(an);
        }
        return Quat::from_axis_angle(axis.normalize(), std::f32::consts::PI);
    }
    Quat::from_rotation_arc(an, bn)
}
