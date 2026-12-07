//! Controller data, schemas, groups, and the R3/SO3 editing semantics from SPEC.

use glam::{Mat3, Quat, Vec3};

use crate::isometry::{Frame, rotation_from_to};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct SchemaId(pub u32);

impl SchemaId {
    pub const fn new(id: u32) -> Self {
        Self(id)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct GroupId(pub u32);

impl GroupId {
    pub const fn new(id: u32) -> Self {
        Self(id)
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Index(pub usize);

impl Index {
    pub const fn new(index: usize) -> Self {
        Self(index)
    }

    pub fn get<T>(self, values: &[T]) -> Option<&T> {
        values.get(self.0)
    }

    pub fn get_mut<T>(self, values: &mut [T]) -> Option<&mut T> {
        values.get_mut(self.0)
    }
}

/// Linear RGBA colour. Values are kept in linear space for the renderer.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Color(pub [f32; 4]);

impl Color {
    pub const BLACK: Self = Self([0.0, 0.0, 0.0, 1.0]);
    pub const WHITE: Self = Self([1.0, 1.0, 1.0, 1.0]);
    pub const RED: Self = Self([1.0, 0.15, 0.12, 1.0]);
    pub const GREEN: Self = Self([0.2, 0.9, 0.3, 1.0]);
    pub const BLUE: Self = Self([0.2, 0.45, 1.0, 1.0]);
    pub const YELLOW: Self = Self([1.0, 0.85, 0.15, 1.0]);
    pub const CYAN: Self = Self([0.15, 0.85, 0.9, 1.0]);
    pub const ORANGE: Self = Self([1.0, 0.45, 0.12, 1.0]);
    pub const PURPLE: Self = Self([0.7, 0.3, 1.0, 1.0]);

    pub const fn new(r: f32, g: f32, b: f32, a: f32) -> Self {
        Self([r, g, b, a])
    }

    pub const fn to_array(self) -> [f32; 4] {
        self.0
    }

    pub const fn with_alpha(self, alpha: f32) -> Self {
        Self([self.0[0], self.0[1], self.0[2], alpha])
    }

    pub fn lerp(self, other: Self, amount: f32) -> Self {
        let amount = amount.clamp(0.0, 1.0);
        Self([
            self.0[0] + (other.0[0] - self.0[0]) * amount,
            self.0[1] + (other.0[1] - self.0[1]) * amount,
            self.0[2] + (other.0[2] - self.0[2]) * amount,
            self.0[3] + (other.0[3] - self.0[3]) * amount,
        ])
    }
}

/// Controller-indexed colours supplied by the downstream application.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct GroupSchema {
    pub colors: Vec<Color>,
}

impl GroupSchema {
    pub fn new(colors: impl Into<Vec<Color>>) -> Self {
        Self {
            colors: colors.into(),
        }
    }

    pub fn color(&self, controller: Index) -> Color {
        self.colors
            .get(controller.0)
            .copied()
            .unwrap_or(Color::WHITE)
    }
}

/// R3 controller data: a local segment represented by its end point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct R3 {
    pub translation: Vec3,
}

impl R3 {
    pub const fn new(translation: Vec3) -> Self {
        Self { translation }
    }

    /// Adds a drag delta to the translation.
    ///
    /// Translation is stored in the parent frame, so `delta` and the Q/W/E
    /// constraints are expressed in the parent's current orientation.
    /// `frame_rotation` may map another interaction frame into that parent
    /// frame; pass identity when `delta` is already parent-frame.
    pub fn drag(&mut self, delta: Vec3, axes: AxisConstraint, frame_rotation: Quat) {
        self.translation += frame_rotation * axes.constrain(delta);
    }
}

/// Swing-twist decomposition of an SO3 rotation around the local Z axis.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SwingTwist {
    pub swing: Quat,
    pub twist: Quat,
    /// Signed twist angle in radians, in `[-PI, PI]`.
    pub angle: f32,
}

/// SO3 controller data: a unit-quaternion delta rotation in this node's rest
/// orientation. The current node rotation is `rest_rotation * delta_rotation`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SO3 {
    pub rotation: Quat,
}

impl SO3 {
    pub const fn new(rotation: Quat) -> Self {
        Self { rotation }
    }

    pub fn decompose(&self) -> SwingTwist {
        let rotation = self.rotation.normalize();
        let projection_length = rotation.z.abs();
        let twist = if projection_length > f32::EPSILON {
            Quat::from_xyzw(0.0, 0.0, rotation.z, rotation.w).normalize()
        } else {
            // A pure swing (or the identity) has no observable Z twist. Keep the
            // sign of W so composing the decomposition remains stable.
            if rotation.w >= 0.0 {
                Quat::IDENTITY
            } else {
                Quat::from_xyzw(0.0, 0.0, 0.0, -1.0)
            }
        };
        let swing = (rotation * twist.conjugate()).normalize();
        let angle = wrap_angle(2.0 * twist.z.atan2(twist.w));
        SwingTwist {
            swing,
            twist,
            angle,
        }
    }

    pub fn from_swing_twist(swing: Quat, angle: f32) -> Self {
        Self {
            rotation: (swing.normalize() * Quat::from_axis_angle(Vec3::Z, angle)).normalize(),
        }
    }

    /// The edited rotation, decomposed about the stick.
    ///
    /// Swing-twist is arithmetic about Z, so the rotation is conjugated into a
    /// frame whose Z is the stick first: `A⁻¹ · R · A` with `A·Z = axis`. The
    /// result is still in that frame; the swing's axis and the twist's angle are
    /// what callers draw.
    pub fn decompose_in(&self, context: &SO3Context) -> SwingTwist {
        let align = context.align();
        Self::new(align.conjugate() * self.rotation * align).decompose()
    }

    /// Moves the swing endpoint towards `direction` (joint-local), keeping twist.
    pub fn swing_towards_in(&mut self, context: &SO3Context, direction: Vec3, amount: f32) {
        let align = context.align();
        let mut delta = Self::new(align.conjugate() * self.rotation * align);
        delta.swing_towards(align.conjugate() * direction, amount);
        self.rotation = (align * delta.rotation * align.conjugate()).normalize();
    }

    /// Moves the twist towards `direction`, keeping the swing.
    pub fn twist_towards_in(&mut self, context: &SO3Context, direction: Vec3, amount: f32) {
        let align = context.align();
        let mut delta = Self::new(align.conjugate() * self.rotation * align);
        delta.twist_towards(align.conjugate() * direction, amount);
        self.rotation = (align * delta.rotation * align.conjugate()).normalize();
    }

    /// Moves the swing's unit Z endpoint toward `direction`, preserving twist.
    pub fn swing_towards(&mut self, direction: Vec3, amount: f32) {
        let direction = direction.normalize_or_zero();
        let amount = amount.clamp(0.0, 1.0);
        if direction.length_squared() < f32::EPSILON || amount == 0.0 {
            return;
        }
        let decomposition = self.decompose();

        // Interpolate the swing endpoint, then rebuild the minimal rotation
        // from +Z to that endpoint. Its axis is perpendicular to Z, so the
        // resulting swing has no twist component. Composing arbitrary swing
        // quaternions is not sufficient: their vector cross product can
        // introduce a Z component and change twist.
        let endpoint = decomposition.swing * Vec3::Z;
        let arc = rotation_from_to(endpoint, direction);
        let step = Quat::IDENTITY.slerp(arc, amount);
        let swing = rotation_from_to(Vec3::Z, step * endpoint);
        self.rotation = (swing * decomposition.twist).normalize();
    }

    /// Rotates the twist's unit X endpoint toward `direction`, projected into
    /// the swing-local XY plane. The swing itself is preserved.
    pub fn twist_towards(&mut self, direction: Vec3, amount: f32) {
        let amount = amount.clamp(0.0, 1.0);
        if amount == 0.0 {
            return;
        }
        let decomposition = self.decompose();
        let local_direction = (decomposition.swing.conjugate() * direction).normalize_or_zero();
        let target = Vec3::new(local_direction.x, local_direction.y, 0.0);
        if target.length_squared() < f32::EPSILON {
            return;
        }
        let target = target.normalize();
        let target_angle = target.y.atan2(target.x);
        let delta = wrap_angle(target_angle - decomposition.angle);
        let angle = decomposition.angle + delta * amount;
        self.rotation = (decomposition.swing * Quat::from_axis_angle(Vec3::Z, angle)).normalize();
    }

    /// Applies the SPEC's Q/E drag behaviour to a group-frame screen delta.
    ///
    /// The delta rotation is stored in the node's rest orientation.
    /// `frame_rotation` may map another interaction frame into that rest
    /// frame; pass identity when `delta` is already rest-frame.
    pub fn drag(
        &mut self,
        delta: Vec3,
        swing: bool,
        twist: bool,
        amount: f32,
        frame_rotation: Quat,
    ) {
        let delta = frame_rotation * delta;
        if swing {
            self.swing_towards(delta, amount);
        }
        if twist {
            self.twist_towards(delta, amount);
        }
    }

    /// Applies Q/E editing. `delta` is in the joint's own local space — the map
    /// into it from the world is `(context.linear · self.rotation)⁻¹`, which is
    /// what the editor has when it hands this over.
    pub fn drag_in(
        &mut self,
        context: &SO3Context,
        delta: Vec3,
        swing: bool,
        twist: bool,
        amount: f32,
    ) {
        if swing {
            self.swing_towards_in(context, delta, amount);
        }
        if twist {
            self.twist_towards_in(context, delta, amount);
        }
    }
}

/// The frame an SO3 controller's data is read in: the joint's rest basis in the
/// world, and the stick in the joint's own local space.
///
/// `linear` carries what comes from outside the joint — the parent chain and the
/// rest rotation — and `scale` is the joint's own local scale, kept apart on
/// purpose: the edited rotation goes *between* them, because a joint turns its
/// own scale with it. `axis` is the one thing no matrix can say: where the bone
/// points in the joint's own coordinates.
///
/// Splitting the scale out is what makes this exact for a non-uniform one. All
/// in one matrix, `linear · edited` would apply the delta *after* the scale, and
/// the two only commute when the scale is uniform — which is why a rig with a
/// `(2, 1, 1)` joint would have its stick drawn and dragged along the wrong arc.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SO3Context {
    pub linear: Mat3,
    pub axis: Vec3,
    pub scale: Mat3,
}

impl SO3Context {
    pub const fn new(linear: Mat3, axis: Vec3, scale: Mat3) -> Self {
        Self {
            linear,
            axis,
            scale,
        }
    }

    /// A context for a joint whose own scale is uniform — the ordinary case.
    pub fn uniform(linear: Mat3, axis: Vec3, scale: f32) -> Self {
        Self::new(linear, axis, Mat3::from_diagonal(Vec3::splat(scale)))
    }

    /// The rotation that takes Z onto the stick, so the swing-twist arithmetic
    /// (which is about Z) can be done about the bone.
    pub fn align(&self) -> Quat {
        crate::isometry::rotation_from_to(Vec3::Z, self.axis.normalize_or_zero())
    }

    /// The joint's current basis in the world: the rest basis, turned by the
    /// edit, then carrying the joint's own scale.
    pub fn world(&self, edited: Quat) -> Mat3 {
        self.linear * Mat3::from_quat(edited) * self.scale
    }

    /// The basis with no edit applied — where the joint rests.
    pub fn rest(&self) -> Mat3 {
        self.world(Quat::IDENTITY)
    }
}
/// A controller variant together with the context its edited data lives in.
///
/// R3 data is a translation in an isometry context. SO3 data is an absolute
/// rotation whose swing-twist decomposition is taken in its SO3 context.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DataEnum {
    R3 { context: Frame, data: R3 },
    SO3 { context: SO3Context, data: SO3 },
}

impl DataEnum {
    pub const fn r3(context: Frame, data: R3) -> Self {
        Self::R3 { context, data }
    }

    pub const fn so3(context: SO3Context, data: SO3) -> Self {
        Self::SO3 { context, data }
    }

    /// The frame the edited data is read in — the one thing both variants have.
    ///
    /// An SO3's data is a rotation, so only its frame's linear part and its
    /// axis are used; the origin is the group's own world position.
    pub fn frame(&self) -> Frame {
        match self {
            Self::R3 { context, .. } => *context,
            Self::SO3 { context, .. } => Frame::new(Vec3::ZERO, context.linear),
        }
    }

    pub fn as_r3(&self) -> Option<&R3> {
        match self {
            Self::R3 { data, .. } => Some(data),
            Self::SO3 { .. } => None,
        }
    }

    pub fn as_r3_mut(&mut self) -> Option<&mut R3> {
        match self {
            Self::R3 { data, .. } => Some(data),
            Self::SO3 { .. } => None,
        }
    }

    pub fn as_so3(&self) -> Option<&SO3> {
        match self {
            Self::R3 { .. } => None,
            Self::SO3 { data, .. } => Some(data),
        }
    }

    pub fn as_so3_mut(&mut self) -> Option<&mut SO3> {
        match self {
            Self::R3 { .. } => None,
            Self::SO3 { data, .. } => Some(data),
        }
    }
}

/// One selectable controller on a group.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Controller {
    pub data: DataEnum,
}

impl Controller {
    pub const fn new(data: DataEnum) -> Self {
        Self { data }
    }

    pub const fn r3(context: Frame, data: R3) -> Self {
        Self::new(DataEnum::r3(context, data))
    }

    pub const fn so3(context: SO3Context, data: SO3) -> Self {
        Self::new(DataEnum::so3(context, data))
    }
}

/// The SPEC's original spelling is retained as a compatibility alias.
pub type Cotroller = Controller;

/// A selectable point and its controllers. `position` and every controller
/// context are supplied by the downstream application in world space; the
/// editor does not impose a transform hierarchy or shared orientation.
#[derive(Clone, Debug, PartialEq)]
pub struct Group {
    pub id: GroupId,
    pub schema: SchemaId,
    pub position: R3,
    pub controllers: Vec<Controller>,
    pub current_controller: Index,
    pub children: Vec<Group>,
}

impl Group {
    pub fn new(id: GroupId, schema: SchemaId, position: R3, controllers: Vec<Controller>) -> Self {
        Self {
            id,
            schema,
            position,
            controllers,
            current_controller: Index::default(),
            children: Vec::new(),
        }
    }

    pub fn with_child(mut self, child: Group) -> Self {
        self.children.push(child);
        self
    }

    pub fn current_controller(&self) -> Option<&Controller> {
        self.current_controller.get(&self.controllers)
    }

    pub fn current_controller_mut(&mut self) -> Option<&mut Controller> {
        self.current_controller.get_mut(&mut self.controllers)
    }

    pub fn cycle_current_controller(&mut self) -> bool {
        if self.controllers.is_empty() {
            return false;
        }
        self.current_controller =
            Index::new((self.current_controller.0 + 1) % self.controllers.len());
        true
    }

    pub fn find(&self, id: GroupId) -> Option<&Group> {
        if self.id == id {
            return Some(self);
        }
        self.children.iter().find_map(|child| child.find(id))
    }

    pub fn find_mut(&mut self, id: GroupId) -> Option<&mut Group> {
        if self.id == id {
            return Some(self);
        }
        self.children
            .iter_mut()
            .find_map(|child| child.find_mut(id))
    }
}

/// Q/W/E constrain R3 drag deltas to group X/Y/Z. Bits may be combined.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct AxisConstraint(u8);

impl AxisConstraint {
    pub const X: Self = Self(1 << 0);
    pub const Y: Self = Self(1 << 1);
    pub const Z: Self = Self(1 << 2);

    pub const fn from_bools(x: bool, y: bool, z: bool) -> Self {
        Self((Self::X.0 * x as u8) | (Self::Y.0 * y as u8) | (Self::Z.0 * z as u8))
    }

    pub const fn contains(self, other: Self) -> bool {
        self.0 & other.0 == other.0
    }

    /// SO3: `Q` selects twist; without it dragging moves the swing.
    pub const fn twist(self) -> bool {
        self.contains(Self::X)
    }

    pub const fn is_empty(self) -> bool {
        self.0 == 0
    }

    /// Keeps only the held axes. With no axis held the delta is unconstrained.
    pub fn constrain(self, delta: Vec3) -> Vec3 {
        if self.is_empty() {
            return delta;
        }
        Vec3::new(
            if self.contains(Self::X) { delta.x } else { 0.0 },
            if self.contains(Self::Y) { delta.y } else { 0.0 },
            if self.contains(Self::Z) { delta.z } else { 0.0 },
        )
    }
}

pub fn wrap_angle(angle: f32) -> f32 {
    let tau = std::f32::consts::TAU;
    (angle + std::f32::consts::PI).rem_euclid(tau) - std::f32::consts::PI
}

#[cfg(test)]
mod tests {
    use crate::isometry::Isometry;

    use super::*;

    #[test]
    fn r3_constraints_are_combinable() {
        let mut data = R3::new(Vec3::ZERO);
        data.drag(
            Vec3::new(1.0, 2.0, 3.0),
            AxisConstraint::from_bools(true, false, true),
            Quat::IDENTITY,
        );
        assert_eq!(data.translation, Vec3::new(1.0, 0.0, 3.0));
    }

    #[test]
    fn r3_drag_without_a_key_is_unconstrained() {
        let mut data = R3::new(Vec3::ZERO);
        data.drag(
            Vec3::new(1.0, 2.0, 3.0),
            AxisConstraint::default(),
            Quat::IDENTITY,
        );
        assert_eq!(data.translation, Vec3::new(1.0, 2.0, 3.0));
    }

    #[test]
    fn r3_drag_lands_in_the_frame_the_translation_lives_in() {
        // A group turned a quarter turn about Z: its X axis is the frame's Y.
        let mut data = R3::new(Vec3::ZERO);
        data.drag(
            Vec3::new(1.0, 0.0, 0.0),
            AxisConstraint::X,
            Quat::from_axis_angle(Vec3::Z, std::f32::consts::FRAC_PI_2),
        );
        assert!((data.translation - Vec3::new(0.0, 1.0, 0.0)).length() < 1.0e-5);
    }

    #[test]
    fn swing_twist_recomposes_rotation() {
        let swing = Quat::from_axis_angle(Vec3::new(1.0, 0.0, 0.0).normalize(), 0.6);
        let twist = Quat::from_axis_angle(Vec3::Z, -0.9);
        let data = SO3::new(swing * twist);
        let decomposition = data.decompose();
        let recomposed = decomposition.swing * decomposition.twist;
        assert!((data.rotation.dot(recomposed).abs() - 1.0).abs() < 1.0e-5);
    }

    #[test]
    fn swing_drag_moves_endpoint_toward_delta() {
        let mut data = SO3::new(Quat::IDENTITY);
        let target = Vec3::new(1.0, 0.0, 0.0);
        data.swing_towards(target, 0.5);
        let endpoint = data.decompose().swing * Vec3::Z;
        assert!(endpoint.dot(target) > 0.0);
    }

    #[test]
    fn swing_drag_preserves_nonzero_twist() {
        let swing = Quat::from_axis_angle(Vec3::new(1.0, 2.0, 0.0).normalize(), 0.7);
        let twist_angle = -1.1;
        let mut data = SO3::from_swing_twist(swing, twist_angle);
        let directions = [
            Vec3::X,
            Vec3::Y,
            -Vec3::X,
            Vec3::new(0.3, -0.8, 0.5).normalize(),
        ];

        for direction in directions {
            data.swing_towards(direction, 0.35);
            let decomposition = data.decompose();
            assert!(
                (wrap_angle(decomposition.angle - twist_angle)).abs() < 1.0e-5,
                "direction={direction:?}, angle={}, expected={twist_angle}, swing={:?}, twist={:?}",
                decomposition.angle,
                decomposition.swing,
                decomposition.twist,
            );
            let expected_twist = Quat::from_axis_angle(Vec3::Z, twist_angle);
            assert!((decomposition.twist.dot(expected_twist).abs() - 1.0).abs() < 1.0e-5);
        }
    }

    #[test]
    fn twist_drag_preserves_swing_and_changes_angle() {
        let swing = Quat::from_axis_angle(Vec3::X, 0.4);
        let mut data = SO3::new(swing);
        data.twist_towards(Vec3::Y, 0.5);
        let decomposition = data.decompose();
        assert!(decomposition.angle > 0.0);
        assert!((decomposition.swing.dot(swing).abs() - 1.0).abs() < 1.0e-5);
    }

    #[test]
    fn so3_decomposes_its_delta_about_the_stick() {
        // The frame's Z is not the bone: `axis` is. A matrix says where the
        // joint's Z goes, not where its bone points.
        let context = SO3Context::new(
            Mat3::from_quat(Quat::from_axis_angle(
                Vec3::new(1.0, 2.0, 3.0).normalize(),
                0.8,
            )),
            Vec3::new(0.3, -0.2, 1.0).normalize(),
            Mat3::IDENTITY,
        );
        let swing = Quat::from_axis_angle(Vec3::X, 0.35);
        let twist = Quat::from_axis_angle(Vec3::Z, -0.7);
        // The swing and the twist live in the frame whose Z is the stick, so the
        // edited rotation is that, carried back into the joint's own space.
        let align = context.align();
        let edited = SO3::new(align * (swing * twist) * align.conjugate());
        let decomposition = edited.decompose_in(&context);
        assert!((decomposition.swing - swing).length() < 1.0e-5);
        assert!((decomposition.twist - twist).length() < 1.0e-5);
        assert!((decomposition.angle + 0.7).abs() < 1.0e-5);
    }

    #[test]
    fn controllers_on_one_group_can_have_unrelated_contexts() {
        let r3_context = Quat::from_axis_angle(Vec3::X, 0.4);
        let so3_context = Quat::from_axis_angle(Vec3::Y, -0.9);
        let group = Group::new(
            GroupId::new(1),
            SchemaId::new(1),
            R3::new(Vec3::ZERO),
            vec![
                Controller::r3(
                    Frame::from_isometry(Isometry::from_rotation(r3_context)),
                    R3::new(Vec3::X),
                ),
                Controller::so3(
                    SO3Context::new(Mat3::from_quat(so3_context), Vec3::Z, Mat3::IDENTITY),
                    SO3::new(Quat::from_axis_angle(Vec3::Z, 0.2)),
                ),
            ],
        );
        // Each controller carries the frame its data is read in, and the two can
        // be unrelated. Asking a matrix for its rotation costs a couple of ULPs,
        // so rotations are compared on the quaternion's vector part.
        let round =
            r3_context.conjugate() * Quat::from_mat3(&group.controllers[0].data.frame().linear);
        assert!(round.xyz().length() < 1.0e-6, "{round:?}");
        assert_eq!(
            group.controllers[1].data.frame().linear,
            Mat3::from_quat(so3_context)
        );
    }

    #[test]
    fn group_cycles_controller_index() {
        let mut group = Group::new(
            GroupId::new(1),
            SchemaId::new(1),
            R3::new(Vec3::ZERO),
            vec![
                Controller::r3(Frame::identity(), R3::new(Vec3::ZERO)),
                Controller::so3(
                    SO3Context::new(Mat3::IDENTITY, Vec3::Z, Mat3::IDENTITY),
                    SO3::new(Quat::IDENTITY),
                ),
            ],
        );
        assert_eq!(group.current_controller, Index::new(0));
        assert!(group.cycle_current_controller());
        assert_eq!(group.current_controller, Index::new(1));
        assert!(group.cycle_current_controller());
        assert_eq!(group.current_controller, Index::new(0));
    }
}
