//! Turntable camera orbiting a target point in a Z-up world (the lidar frame is Z-up).

use glam::{Mat4, Vec3};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct OrbitCamera {
    pub target: Vec3,
    pub distance: f32,
    /// Rotation around +Z, radians.
    pub yaw: f32,
    /// Elevation above the XY plane, radians.
    pub pitch: f32,
    pub field_of_view: f32,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self {
            target: Vec3::ZERO,
            distance: 8.0,
            yaw: -std::f32::consts::PI * 0.75,
            pitch: 0.5,
            field_of_view: 50f32.to_radians(),
        }
    }
}

impl OrbitCamera {
    pub fn eye(&self) -> Vec3 {
        let c = self.pitch.cos();
        self.target + self.distance * Vec3::new(c * self.yaw.cos(), c * self.yaw.sin(), self.pitch.sin())
    }

    /// `dx`, `dy` in logical pixels (y grows downwards).
    pub fn orbit(&mut self, dx: f32, dy: f32) {
        self.yaw -= dx * 0.008;
        self.pitch = (self.pitch + dy * 0.008).clamp(-1.55, 1.55);
    }

    /// Moves the target so the point under the cursor follows the mouse.
    pub fn pan(&mut self, dx: f32, dy: f32, view_height: f32) {
        let forward = (self.target - self.eye()).normalize();
        let right = forward.cross(Vec3::Z).normalize();
        let up = right.cross(forward);
        let world_per_pixel = 2.0 * self.distance * (self.field_of_view / 2.0).tan() / view_height.max(1.0);
        self.target += (-dx * right + dy * up) * world_per_pixel;
    }

    pub fn zoom(&mut self, factor: f32) {
        if factor.is_finite() && factor > 0.0 {
            self.distance = (self.distance * factor).clamp(0.05, 5_000.0);
        }
    }

    pub fn fit(&mut self, center: Vec3, radius: f32) {
        self.target = center;
        self.distance = radius.max(0.5) / (self.field_of_view / 2.0).sin() * 0.9;
    }

    pub fn view_matrix(&self) -> Mat4 {
        Mat4::look_at_rh(self.eye(), self.target, Vec3::Z)
    }

    /// Right-handed perspective with wgpu's [0, 1] clip-space depth.
    pub fn projection_matrix(&self, aspect: f32) -> Mat4 {
        let near = (self.distance * 0.002).max(0.005);
        let far = self.distance * 50.0 + 500.0;
        Mat4::perspective_rh(self.field_of_view, aspect.max(1e-3), near, far)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn target_projects_to_screen_centre() {
        let mut cam = OrbitCamera::default();
        cam.fit(Vec3::new(1.0, 2.0, 0.5), 3.0);
        let clip = cam.projection_matrix(1.5) * cam.view_matrix() * cam.target.extend(1.0);
        let ndc = clip.truncate() / clip.w;
        assert!(ndc.x.abs() < 1e-5 && ndc.y.abs() < 1e-5);
        assert!(ndc.z > 0.0 && ndc.z < 1.0);
    }

    #[test]
    fn up_is_up() {
        // A point above the target appears above the centre of the screen.
        let cam = OrbitCamera::default();
        let clip = cam.projection_matrix(1.0) * cam.view_matrix() * Vec3::new(0.0, 0.0, 1.0).extend(1.0);
        assert!(clip.y / clip.w > 0.0);
    }
}
