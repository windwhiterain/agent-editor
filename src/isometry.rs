//! Rigid transforms used by controller data and the example transform tree.

use glam::{Mat3, Quat, Vec3};

/// A rigid isometry: a translation followed by a rotation in the local frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Isometry {
    pub translation: Vec3,
    pub rotation: Quat,
}

impl Default for Isometry {
    fn default() -> Self {
        Self::identity()
    }
}

impl Isometry {
    pub const fn identity() -> Self {
        Self {
            translation: Vec3::ZERO,
            rotation: Quat::IDENTITY,
        }
    }

    pub const fn from_translation(translation: Vec3) -> Self {
        Self {
            translation,
            rotation: Quat::IDENTITY,
        }
    }

    pub const fn from_rotation(rotation: Quat) -> Self {
        Self {
            translation: Vec3::ZERO,
            rotation,
        }
    }

    /// Returns `self * local`, applying `local` first and then `self`.
    pub fn then(self, local: Self) -> Self {
        Self {
            translation: self.apply_point(local.translation),
            rotation: self.rotation * local.rotation,
        }
    }

    pub fn apply_point(self, point: Vec3) -> Vec3 {
        self.translation + self.rotation * point
    }

    pub fn apply_vector(self, vector: Vec3) -> Vec3 {
        self.rotation * vector
    }

    pub fn inverse(self) -> Self {
        let rotation = self.rotation.conjugate();
        Self {
            translation: -(rotation * self.translation),
            rotation,
        }
    }
}

/// A rest frame in the world: where a joint sits, and the linear map that takes
/// its parent-frame vectors there.
///
/// The map is a general 3×3. On a rig that mirrors a side with
/// `scale = (-1, -1, -1)` it is improper, and under a non-uniform scale it is
/// not even a similarity — so this is not an [`Isometry`], and anything that
/// wants "just the rotation" has to say so out loud (see [`Frame::rotation`]).
/// Every vector crossing the boundary goes through [`Frame::to_world`] or
/// [`Frame::to_frame`]; they are inverses, which is what makes a drag land where
/// the handle points however the rig scales.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Frame {
    pub origin: Vec3,
    pub linear: Mat3,
}

impl Default for Frame {
    fn default() -> Self {
        Self::identity()
    }
}

impl Frame {
    pub const fn new(origin: Vec3, linear: Mat3) -> Self {
        Self { origin, linear }
    }

    pub const fn identity() -> Self {
        Self {
            origin: Vec3::ZERO,
            linear: Mat3::IDENTITY,
        }
    }

    /// The frame of a rigid transform: a rotation, no scale.
    pub fn from_isometry(isometry: Isometry) -> Self {
        Self {
            origin: isometry.translation,
            linear: Mat3::from_quat(isometry.rotation),
        }
    }

    /// A frame-space point, in the world.
    pub fn to_world(&self, point: Vec3) -> Vec3 {
        self.origin + self.linear * point
    }

    /// A world point, in this frame — the exact inverse of [`Frame::to_world`].
    ///
    /// `linear` is inverted rather than transposed: the map may carry scale and
    /// shear, and a transposed rotation is only the inverse when it carries
    /// neither.
    pub fn to_frame(&self, point: Vec3) -> Vec3 {
        self.linear.inverse() * (point - self.origin)
    }

    /// A frame-space direction, in the world. Not normalized: the caller decides
    /// whether a length is meaningful (a rail is not, a displacement is).
    pub fn vector(&self, vector: Vec3) -> Vec3 {
        self.linear * vector
    }

    /// A world direction, in this frame.
    pub fn vector_back(&self, vector: Vec3) -> Vec3 {
        self.linear.inverse() * vector
    }

    /// The frame's rotation, as a rotation — for code that is asking about
    /// orientation and is known not to care about scale or a mirror.
    pub fn rotation(&self) -> Quat {
        Quat::from_mat3(&self.linear)
    }
}

/// A shortest-arc rotation from `from` to `to`.
///
/// This small helper avoids relying on a particular glam version's arc helper
/// and handles the antiparallel case deterministically.
pub fn rotation_from_to(from: Vec3, to: Vec3) -> Quat {
    let from = from.normalize_or_zero();
    let to = to.normalize_or_zero();
    if from.length_squared() < f32::EPSILON || to.length_squared() < f32::EPSILON {
        return Quat::IDENTITY;
    }

    let dot = from.dot(to).clamp(-1.0, 1.0);
    if dot > 1.0 - f32::EPSILON {
        return Quat::IDENTITY;
    }
    if dot < -1.0 + f32::EPSILON {
        let axis = orthogonal_axis(from);
        return Quat::from_axis_angle(axis, std::f32::consts::PI);
    }

    let axis = from.cross(to).normalize_or_zero();
    if axis.length_squared() < f32::EPSILON {
        Quat::IDENTITY
    } else {
        Quat::from_axis_angle(axis, dot.acos())
    }
}

fn orthogonal_axis(vector: Vec3) -> Vec3 {
    let reference = if vector.x.abs() < 0.9 {
        Vec3::X
    } else {
        Vec3::Y
    };
    vector.cross(reference).normalize_or_zero()
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;

    #[test]
    fn composition_applies_local_then_parent() {
        let parent = Isometry {
            translation: Vec3::new(3.0, 0.0, 0.0),
            rotation: Quat::from_axis_angle(Vec3::Y, std::f32::consts::FRAC_PI_2),
        };
        let local = Isometry::from_translation(Vec3::new(1.0, 0.0, 0.0));
        let point = parent.then(local).apply_point(Vec3::ZERO);
        assert!((point - Vec3::new(3.0, 0.0, -1.0)).length() < 1.0e-5);
    }

    #[test]
    fn inverse_round_trips() {
        let transform = Isometry {
            translation: Vec3::new(2.0, -1.0, 4.0),
            rotation: Quat::from_axis_angle(Vec3::new(1.0, 2.0, 3.0).normalize(), 0.7),
        };
        let point = Vec3::new(-2.0, 5.0, 1.0);
        let restored = transform
            .inverse()
            .apply_point(transform.apply_point(point));
        assert!((restored - point).length() < 1.0e-5);
    }

    #[test]
    fn a_mirrored_frame_still_maps_back_to_where_it_came_from() {
        // The frame a rig's mirrored side hands the editor is improper, and a
        // non-uniform scale makes it worse than improper. Both must survive a
        // round trip, or a drag lands somewhere else than the handle points.
        let frame = Frame::new(
            Vec3::new(3.0, -1.0, 2.0),
            Mat3::from_quat(Quat::from_axis_angle(Vec3::Y, 0.4))
                * Mat3::from_diagonal(Vec3::new(-2.0, 1.5, 0.5)),
        );
        let point = Vec3::new(-1.0, 4.0, -2.5);
        let round = frame.to_frame(frame.to_world(point));
        assert!((round - point).length() < 1.0e-5, "{round:?} vs {point:?}");
        let vector = Vec3::new(0.3, -0.2, 1.1);
        let round = frame.vector_back(frame.vector(vector));
        assert!(
            (round - vector).length() < 1.0e-5,
            "{round:?} vs {vector:?}"
        );
    }

    #[test]
    fn shortest_arc_handles_opposite_vectors() {
        let rotation = rotation_from_to(Vec3::X, -Vec3::X);
        assert!((rotation * Vec3::X + Vec3::X).length() < 1.0e-5);
    }
}
