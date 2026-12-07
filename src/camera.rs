//! Pure camera math for orbit controls and downstream-provided views.

use glam::{Mat4, Vec3};

use crate::protocol::View;

/// Size of the camera uniform buffer: `mat4x4<f32>` plus `vec2<f32>` viewport
/// and `vec2<f32>` padding.
pub const UNIFORM_SIZE: usize = 80;

/// Camera operations needed to convert screen deltas into world/group frames.
///
/// Implemented by both the convenience [`OrbitCamera`] and the
/// [`ViewCamera`] derived from a downstream [`View`].
pub trait CameraMath: Copy {
    fn depth_of(&self, point: Vec3) -> f32;
    fn screen_delta_to_world(&self, dx: f32, dy: f32, depth: f32, height: u32) -> Vec3;
    fn screen_drift(&self, point: Vec3, width: u32, height: u32) -> Vec3;
    fn forward(&self) -> Vec3;
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OrbitCamera {
    pub yaw: f32,
    pub pitch: f32,
    pub distance: f32,
    pub target: Vec3,
    pub fov_y: f32,
}

impl Default for OrbitCamera {
    fn default() -> Self {
        Self {
            yaw: 0.72,
            pitch: 0.42,
            distance: 5.2,
            target: Vec3::ZERO,
            fov_y: std::f32::consts::FRAC_PI_4,
        }
    }
}

impl OrbitCamera {
    pub fn eye(&self) -> Vec3 {
        self.target
            + Vec3::new(
                self.distance * self.yaw.sin() * self.pitch.cos(),
                self.distance * self.pitch.sin(),
                self.distance * self.yaw.cos() * self.pitch.cos(),
            )
    }

    pub fn view_projection(&self, width: u32, height: u32) -> Mat4 {
        let aspect = width as f32 / height.max(1) as f32;
        let view = Mat4::look_at_rh(self.eye(), self.target, Vec3::Y);
        let projection = Mat4::perspective_rh(self.fov_y, aspect, 0.05, 100.0);
        projection * view
    }

    pub fn matrix_bytes(&self, width: u32, height: u32) -> [u8; 64] {
        matrix_bytes(self.view_projection(width, height))
    }

    /// The camera uniform: view-projection followed by viewport size.
    pub fn uniform_bytes(&self, width: u32, height: u32) -> [u8; UNIFORM_SIZE] {
        uniform_bytes(self.view_projection(width, height), width, height)
    }

    /// Distance from the eye to `point` along the camera forward axis.
    pub fn depth_of(&self, point: Vec3) -> f32 {
        (point - self.eye()).dot(self.forward()).max(0.05)
    }

    /// Converts a screen-space pixel delta to a world-space delta on the plane
    /// at `depth` in front of the camera.
    pub fn screen_delta_to_world(&self, dx: f32, dy: f32, depth: f32, height: u32) -> Vec3 {
        let world_per_pixel = 2.0 * depth * (self.fov_y * 0.5).tan() / height.max(1) as f32;
        self.right() * (dx * world_per_pixel) - self.up() * (dy * world_per_pixel)
    }

    /// Camera-plane drift per unit of depth at `point`.
    pub fn screen_drift(&self, point: Vec3, width: u32, height: u32) -> Vec3 {
        let clip = self.view_projection(width, height) * point.extend(1.0);
        let w = clip.w.max(1.0e-6);
        let x = (clip.x / w * 0.5 + 0.5) * width as f32 - width as f32 * 0.5;
        let y = (0.5 - clip.y / w * 0.5) * height as f32 - height as f32 * 0.5;
        let scale = 2.0 * (self.fov_y * 0.5).tan() / height.max(1) as f32;
        (self.right() * x - self.up() * y) * scale
    }

    /// Unit vector from the eye towards the target.
    pub fn forward(&self) -> Vec3 {
        (self.target - self.eye()).normalize()
    }

    fn right(&self) -> Vec3 {
        self.forward().cross(Vec3::Y).normalize_or_zero()
    }

    fn up(&self) -> Vec3 {
        self.right().cross(self.forward()).normalize_or_zero()
    }
}

impl CameraMath for OrbitCamera {
    fn depth_of(&self, point: Vec3) -> f32 {
        OrbitCamera::depth_of(self, point)
    }

    fn screen_delta_to_world(&self, dx: f32, dy: f32, depth: f32, height: u32) -> Vec3 {
        OrbitCamera::screen_delta_to_world(self, dx, dy, depth, height)
    }

    fn screen_drift(&self, point: Vec3, width: u32, height: u32) -> Vec3 {
        OrbitCamera::screen_drift(self, point, width, height)
    }

    fn forward(&self) -> Vec3 {
        OrbitCamera::forward(self)
    }
}

/// Camera basis and scale derived from a downstream view-projection matrix.
///
/// This v1 form supports standard right-handed perspective projection, whose
/// third row is `(0, 0, -1, 0)`. Orthographic projection is not supported.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewCamera {
    pub view: View,
    pub view_projection: Mat4,
    pub forward: Vec3,
    pub right: Vec3,
    pub up: Vec3,
    /// `tan(fov_y / 2)`, recovered from the projection's second row.
    pub tan_half_fov_y: f32,
}

impl ViewCamera {
    pub fn from_view(view: View) -> Self {
        let view_projection = Mat4::from_cols_array(&view.view_projection);
        let row0 = view_projection.row(0);
        let row1 = view_projection.row(1);
        let row3 = view_projection.row(3);
        let right = Vec3::new(row0.x, row0.y, row0.z).normalize_or_zero();
        let up = Vec3::new(row1.x, row1.y, row1.z).normalize_or_zero();
        let forward = Vec3::new(row3.x, row3.y, row3.z).normalize_or_zero();
        let row1_length = Vec3::new(row1.x, row1.y, row1.z).length();
        let tan_half_fov_y = if row1_length > f32::EPSILON {
            1.0 / row1_length
        } else {
            1.0
        };
        Self {
            view,
            view_projection,
            forward,
            right,
            up,
            tan_half_fov_y,
        }
    }

    pub fn uniform_bytes(&self) -> [u8; UNIFORM_SIZE] {
        uniform_bytes(self.view_projection, self.view.width, self.view.height)
    }
}

impl CameraMath for ViewCamera {
    fn depth_of(&self, point: Vec3) -> f32 {
        (self.view_projection * point.extend(1.0)).w.max(0.05)
    }

    fn screen_delta_to_world(&self, dx: f32, dy: f32, depth: f32, height: u32) -> Vec3 {
        let world_per_pixel = 2.0 * depth * self.tan_half_fov_y / height.max(1) as f32;
        self.right * (dx * world_per_pixel) - self.up * (dy * world_per_pixel)
    }

    fn screen_drift(&self, point: Vec3, width: u32, height: u32) -> Vec3 {
        let clip = self.view_projection * point.extend(1.0);
        let w = clip.w.max(1.0e-6);
        let x = (clip.x / w * 0.5 + 0.5) * width as f32 - width as f32 * 0.5;
        let y = (0.5 - clip.y / w * 0.5) * height as f32 - height as f32 * 0.5;
        let scale = 2.0 * self.tan_half_fov_y / height.max(1) as f32;
        (self.right * x - self.up * y) * scale
    }

    fn forward(&self) -> Vec3 {
        self.forward
    }
}

pub(crate) fn matrix_bytes(matrix: Mat4) -> [u8; 64] {
    let mut bytes = [0; 64];
    for (chunk, value) in bytes
        .as_chunks_mut::<4>()
        .0
        .iter_mut()
        .zip(matrix.to_cols_array())
    {
        chunk.copy_from_slice(&value.to_le_bytes());
    }
    bytes
}

pub(crate) fn uniform_bytes(matrix: Mat4, width: u32, height: u32) -> [u8; UNIFORM_SIZE] {
    let mut bytes = [0; UNIFORM_SIZE];
    bytes[..64].copy_from_slice(&matrix_bytes(matrix));
    bytes[64..68].copy_from_slice(&(width as f32).to_le_bytes());
    bytes[68..72].copy_from_slice(&(height as f32).to_le_bytes());
    bytes
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn screen_delta_uses_camera_basis() {
        let camera = OrbitCamera {
            yaw: 0.0,
            pitch: 0.0,
            distance: 5.0,
            target: Vec3::ZERO,
            fov_y: std::f32::consts::FRAC_PI_2,
        };
        let dx = camera.screen_delta_to_world(10.0, 0.0, 5.0, 100);
        let dy = camera.screen_delta_to_world(0.0, 10.0, 5.0, 100);
        assert!((dx - Vec3::new(1.0, 0.0, 0.0)).length() < 1.0e-5);
        assert!((dy - Vec3::new(0.0, -1.0, 0.0)).length() < 1.0e-5);
    }

    #[test]
    fn screen_drift_points_from_the_screen_centre() {
        let camera = OrbitCamera {
            yaw: 0.0,
            pitch: 0.0,
            distance: 5.0,
            target: Vec3::ZERO,
            fov_y: std::f32::consts::FRAC_PI_2,
        };
        assert!(camera.screen_drift(Vec3::ZERO, 100, 100).length() < 1.0e-6);
        let drift = camera.screen_drift(Vec3::new(1.0, 0.0, 0.0), 100, 100);
        assert!(drift.x > 0.0);
        assert!(drift.y.abs() < 1.0e-6);
        assert!((drift.x - 0.2).abs() < 1.0e-5);
    }

    #[test]
    fn view_camera_matches_orbit_camera_math() {
        let orbit = OrbitCamera {
            yaw: 0.0,
            pitch: 0.0,
            distance: 5.0,
            target: Vec3::ZERO,
            fov_y: std::f32::consts::FRAC_PI_2,
        };
        let view = View {
            width: 100,
            height: 100,
            view_projection: orbit.view_projection(100, 100).to_cols_array(),
        };
        let derived = ViewCamera::from_view(view);
        let point = Vec3::new(0.4, -0.2, 0.0);
        assert!((derived.depth_of(point) - orbit.depth_of(point)).abs() < 1.0e-5);
        assert!(
            (derived.screen_delta_to_world(3.0, -2.0, derived.depth_of(point), 100)
                - orbit.screen_delta_to_world(3.0, -2.0, orbit.depth_of(point), 100))
            .length()
                < 1.0e-5
        );
        assert!(
            (derived.screen_drift(point, 100, 100) - orbit.screen_drift(point, 100, 100)).length()
                < 1.0e-5
        );
    }
}
