//! Input state and screen-to-controller delta conversion.

use glam::{Mat3, Quat, Vec3};

use crate::camera::CameraMath;
use crate::controller::{AxisConstraint, DataEnum, Hit, Point, PointId};
use crate::isometry::Isometry;
use crate::picking::nearest_in_region;
use crate::protocol::{PickQuery, PickRegion};

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ScreenDelta {
    pub dx: f32,
    pub dy: f32,
}

impl ScreenDelta {
    pub fn is_zero(self) -> bool {
        self.dx == 0.0 && self.dy == 0.0
    }
}

/// A window- and IPC-independent input event.
///
/// Real winit events and agent IPC events are both translated into this
/// vocabulary, so the editor's input policy has exactly one implementation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum InputEvent {
    CursorMoved {
        x: f32,
        y: f32,
    },
    PointerButton {
        button: PointerButton,
        pressed: bool,
    },
    Wheel {
        lines: f32,
    },
    Key {
        key: Key,
        pressed: bool,
    },
    FocusLost,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PointerButton {
    Primary,
    Secondary,
    Middle,
}

/// The keys the SPEC gives a meaning to. `Q`/`W`/`E` are the R3 axis
/// constraints; for SO3, `Q` selects twist and no key selects swing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Key {
    Tab,
    Escape,
    Q,
    W,
    E,
}

impl Key {
    /// Maps a single character to a key, ignoring case.
    pub fn from_character(character: &str) -> Option<Self> {
        match character.to_ascii_lowercase().as_str() {
            "q" => Some(Self::Q),
            "w" => Some(Self::W),
            "e" => Some(Self::E),
            _ => None,
        }
    }
}

/// A cursor delta expressed in a group's own frame, together with what the
/// camera sees of that frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrameDelta {
    /// The SPEC's delta: the cursor's screen delta in the group's frame.
    pub delta: Vec3,
    /// The camera's forward direction in the group's frame.
    pub forward: Vec3,
    /// The camera's screen drift in the group's frame.
    pub perspective: Vec3,
}

impl FrameDelta {
    /// What a displacement in this frame looks like on screen, in the
    /// camera-plane world units `delta` is measured in.
    pub fn on_screen(&self, displacement: Vec3) -> Vec3 {
        let depth = displacement.dot(self.forward);
        displacement - (self.forward + self.perspective) * depth
    }
}

/// Converts a cursor delta into the frame a controller's data lives in.
///
/// `linear` is that frame's map into the world. It is a rotation for a rigid
/// frame, but a rig's mirrored or scaled one is not a rotation, and mapping the
/// delta with `rotation.conjugate()` alone is exactly the bug that sent a
/// mirrored joint's handle one way and the joint the other. Everything the
/// delta is compared against later — the rails, the constrained axes, the
/// on-screen projection — is in the same frame units, so the scale cancels for
/// a uniform one; a frame with a non-uniform scale would want the map carried
/// through [`FrameDelta`] as well.
pub fn screen_delta_to_frame_at<C: CameraMath>(
    camera: C,
    origin: Vec3,
    linear: Mat3,
    delta: ScreenDelta,
    width: u32,
    height: u32,
) -> FrameDelta {
    let depth = camera.depth_of(origin);
    let world_delta = camera.screen_delta_to_world(delta.dx, delta.dy, depth, height);
    let to_frame = linear.inverse();
    FrameDelta {
        delta: to_frame * world_delta,
        forward: to_frame * camera.forward(),
        perspective: to_frame * camera.screen_drift(origin, width, height),
    }
}

/// Converts a cursor delta to the selected group's own frame.
pub fn screen_delta_to_frame<C: CameraMath>(
    camera: C,
    world: Isometry,
    delta: ScreenDelta,
    width: u32,
    height: u32,
) -> FrameDelta {
    let depth = camera.depth_of(world.translation);
    let world_delta = camera.screen_delta_to_world(delta.dx, delta.dy, depth, height);
    let to_frame = world.rotation.conjugate();
    FrameDelta {
        delta: to_frame * world_delta,
        forward: to_frame * camera.forward(),
        perspective: to_frame * camera.screen_drift(world.translation, width, height),
    }
}

/// The SPEC's conversion: a cursor delta in the selected group's own frame.
pub fn screen_delta_to_local<C: CameraMath>(
    camera: C,
    world: Isometry,
    delta: ScreenDelta,
    height: u32,
) -> Vec3 {
    let depth = camera.depth_of(world.translation);
    let world_delta = camera.screen_delta_to_world(delta.dx, delta.dy, depth, height);
    world.rotation.conjugate() * world_delta
}

/// The smallest on-screen length a unit step along a constrained axis may have
/// before the correction is capped. An axis that leans further towards the
/// camera than this cannot keep up with the cursor.
const MIN_AXIS_IMAGE: f32 = 1.0 / 8.0;

/// Constrains a group-frame drag delta to the held axes so that the dragged
/// point keeps up with the cursor on screen.
///
/// Zeroing the other components is the literal SPEC rule, but a group's axis
/// that leans towards the camera covers less screen distance per world unit,
/// and a point away from the screen centre slides as its depth changes, so the
/// plain projection would lag behind the cursor. Solving for the delta whose
/// on-screen image is the cursor delta keeps the point under it.
pub fn follow_cursor(frame: FrameDelta, axes: AxisConstraint) -> Vec3 {
    let keep = [
        axes.contains(AxisConstraint::X),
        axes.contains(AxisConstraint::Y),
        axes.contains(AxisConstraint::Z),
    ];
    if keep.iter().all(|kept| *kept) {
        return frame.delta;
    }
    let images = [
        frame.on_screen(Vec3::X),
        frame.on_screen(Vec3::Y),
        frame.on_screen(Vec3::Z),
    ];
    let wanted = [
        frame.delta.dot(images[0]),
        frame.delta.dot(images[1]),
        frame.delta.dot(images[2]),
    ];
    let mut kept = [0.0; 3];
    match keep {
        [true, false, false] => {
            kept[0] = wanted[0] / images[0].length_squared().max(MIN_AXIS_IMAGE);
        }
        [false, true, false] => {
            kept[1] = wanted[1] / images[1].length_squared().max(MIN_AXIS_IMAGE);
        }
        [false, false, true] => {
            kept[2] = wanted[2] / images[2].length_squared().max(MIN_AXIS_IMAGE);
        }
        [true, true, false] => axis_plane(&mut kept, frame.delta, images, wanted, 0, 1),
        [true, false, true] => axis_plane(&mut kept, frame.delta, images, wanted, 0, 2),
        [false, true, true] => axis_plane(&mut kept, frame.delta, images, wanted, 1, 2),
        _ => return frame.delta,
    }
    Vec3::from_array(kept)
}

/// Solves for the in-plane delta whose on-screen image is the cursor delta.
/// The plane of axes `i` and `j` is seen edge-on when its two axis images
/// become parallel.
fn axis_plane(
    kept: &mut [f32; 3],
    delta: Vec3,
    images: [Vec3; 3],
    wanted: [f32; 3],
    i: usize,
    j: usize,
) {
    let a = images[i].length_squared();
    let b = images[i].dot(images[j]);
    let c = images[j].length_squared();
    let determinant = a * c - b * b;
    if determinant < MIN_AXIS_IMAGE * MIN_AXIS_IMAGE {
        // Seen edge-on: one in-plane direction is invisible, so keep the plain
        // projection.
        let component = delta.to_array();
        kept[i] = component[i];
        kept[j] = component[j];
        return;
    }
    kept[i] = (wanted[i] * c - wanted[j] * b) / determinant;
    kept[j] = (wanted[j] * a - wanted[i] * b) / determinant;
}

/// Applies one drag step to controller data.
///
/// `frame` is the SPEC's group-frame delta with the camera's view of that
/// frame, `screen` the cursor's own pixel delta, and `axes` holds the held
/// Q/W/E keys. `frame_rotation` is the group's rotation relative to the frame
/// its data is stored in, which is the frame of the group's transform.
/// `r1_sweep` is the vertical travel, in pixels, that sweeps an R1's whole
/// interval.
///
/// R3 is constrained to the held axes. For SO3, no key swings and `Q`
/// twists. R1 is read in no frame and constrained to no axis: the cursor's
/// own `drag.y` moves it — up for more — and `r1_sweep` pixels of it cover
/// the whole interval.
pub fn apply_controller_drag(
    data: &mut DataEnum,
    frame: FrameDelta,
    screen: ScreenDelta,
    axes: AxisConstraint,
    rotation_amount: f32,
    frame_rotation: Quat,
    r1_sweep: f32,
) {
    match data {
        DataEnum::R3 { data: r3, .. } => r3.drag(follow_cursor(frame, axes), axes, frame_rotation),
        DataEnum::SO3 { context, data: so3 } => {
            let twist = axes.twist();
            let swing = !twist;
            // `frame.delta` is already in the frame the swing lives in: the
            // context's rest basis, conjugated onto the stick. It is *not* the
            // joint's current basis — the bone tilts inside the rest frame, so
            // undoing `edited` here would aim the swing somewhere else.
            so3.drag_in(
                context,
                frame_rotation * frame.delta,
                swing,
                twist,
                rotation_amount,
            );
        }
        DataEnum::R1 { context, data: r1 } => {
            // A number has no frame, so the frame delta means nothing to it:
            // the cursor's own vertical travel is the drag. Screen `y` grows
            // downwards, so dragging up raises the value.
            r1.drag(context, -screen.dy * context.span() / r1_sweep.max(1.0));
        }
    }
}

/// Applies one drag step to a point's current controller.
///
/// `frame` must already be expressed in the current controller's context.
/// Each controller owns that context, so controllers on one point may use
/// unrelated orientations. `screen` is the cursor's own pixel delta and
/// `r1_sweep` the vertical travel that sweeps an R1's whole interval; see
/// [`apply_controller_drag`]. Returns `false` when the point has no
/// controller.
pub fn apply_point_drag(
    point: &mut Point,
    frame: FrameDelta,
    screen: ScreenDelta,
    axes: AxisConstraint,
    rotation_amount: f32,
    r1_sweep: f32,
) -> bool {
    let Some(controller) = point.current_controller_mut() else {
        return false;
    };
    apply_controller_drag(
        &mut controller.data,
        frame,
        screen,
        axes,
        rotation_amount,
        Quat::IDENTITY,
        r1_sweep,
    );
    true
}

/// Window-independent interaction state. Picking and tree mutation remain app
/// policy; this type only tracks selection, drag ownership, and Q/W/E state.
///
/// What is snapped is a [`Hit`]: a point — which drags and cycles controllers —
/// or the switch beside one, which is pressed to turn its group over and grabs
/// nothing.
#[derive(Clone, Debug, Default)]
pub struct Interaction {
    pub snapped: Option<Hit>,
    pub dragging: Option<PointId>,
    pub axes: AxisConstraint,
    pub orbiting: bool,
    /// Pick request awaiting raw texels from the downstream renderer.
    pub pending_pick: Option<PickQuery>,
    cursor: Option<(f32, f32)>,
}

impl Interaction {
    pub fn request_pick(&mut self, x: u32, y: u32, radius: u32, width: u32, height: u32) {
        self.pending_pick = if x < width && y < height {
            Some(PickQuery { x, y, radius })
        } else {
            None
        };
    }

    /// Resolves the outstanding pick request from downstream texture readback.
    pub fn resolve_pick(&mut self, region: &PickRegion) {
        let Some(query) = self.pending_pick.take() else {
            return;
        };
        let picked =
            nearest_in_region(region, query.x, query.y, query.radius).map(Hit::from_pick_id);
        self.set_snapped(picked);
    }

    pub fn set_snapped(&mut self, hit: Option<Hit>) {
        self.snapped = hit;
        let point = hit.map(Hit::point);
        if self.dragging.is_some() && self.dragging != point {
            self.dragging = None;
        }
    }

    /// Whether what is snapped can be dragged: a switch cannot.
    pub fn snapped_point(&self) -> Option<PointId> {
        self.snapped.filter(|hit| !hit.is_switch()).map(Hit::point)
    }

    pub fn begin_drag(&mut self) -> bool {
        match self.snapped {
            Some(Hit::Point(id)) => {
                self.dragging = Some(id);
                true
            }
            _ => false,
        }
    }

    pub fn end_drag(&mut self) {
        self.dragging = None;
    }

    pub fn cursor_moved(&mut self, x: f32, y: f32) -> Option<ScreenDelta> {
        let delta = self.cursor.map(|(previous_x, previous_y)| ScreenDelta {
            dx: x - previous_x,
            dy: y - previous_y,
        });
        self.cursor = Some((x, y));
        delta
    }

    pub fn clear_cursor(&mut self) {
        self.cursor = None;
    }

    pub fn set_r3_axes(&mut self, q: bool, w: bool, e: bool) {
        self.axes = AxisConstraint::from_bools(q, w, e);
    }

    pub fn reset(&mut self) {
        self.dragging = None;
        self.orbiting = false;
        self.axes = AxisConstraint::default();
        self.cursor = None;
        self.pending_pick = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::controller::{Controller, PointId, R1, R1Context, R3, SO3, SO3Context, SchemaId};
    use crate::isometry::Frame;

    fn frame(delta: Vec3, forward: Vec3, perspective: Vec3) -> FrameDelta {
        FrameDelta {
            delta,
            forward,
            perspective,
        }
    }

    #[test]
    fn interaction_keeps_drag_target_until_release() {
        let id = PointId::new(4);
        let mut interaction = Interaction::default();
        interaction.set_snapped(Some(Hit::Point(id)));
        assert!(interaction.begin_drag());
        assert_eq!(interaction.dragging, Some(id));
        interaction.set_snapped(None);
        assert_eq!(interaction.dragging, None);
    }

    #[test]
    fn a_switch_is_snapped_but_never_dragged() {
        let id = PointId::new(4);
        let mut interaction = Interaction::default();
        interaction.set_snapped(Some(Hit::Switch(id)));
        assert_eq!(interaction.snapped, Some(Hit::Switch(id)));
        assert!(!interaction.begin_drag());
        assert_eq!(interaction.dragging, None);
        assert_eq!(interaction.snapped_point(), None);
        // A point of the same id still drags: the hit, not the id, decides.
        interaction.set_snapped(Some(Hit::Point(id)));
        assert_eq!(interaction.snapped_point(), Some(id));
        assert!(interaction.begin_drag());
    }

    #[test]
    fn controller_drag_updates_r3_data() {
        let mut data = DataEnum::r3(Frame::identity(), R3::new(Vec3::ZERO));
        apply_controller_drag(
            &mut data,
            frame(Vec3::new(1.0, 2.0, 3.0), Vec3::Z, Vec3::ZERO),
            ScreenDelta::default(),
            AxisConstraint::Y,
            0.2,
            Quat::IDENTITY,
            240.0,
        );
        assert_eq!(data.as_r3().unwrap().translation, Vec3::new(0.0, 2.0, 0.0));
    }

    #[test]
    fn point_drag_keeps_r3_data_in_the_supplied_parent_frame() {
        let mut point = Point::new(
            PointId::new(1),
            SchemaId::new(1),
            R3::new(Vec3::ZERO),
            vec![Controller::r3(Frame::identity(), R3::new(Vec3::ZERO))],
        );
        assert!(apply_point_drag(
            &mut point,
            frame(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, Vec3::ZERO),
            ScreenDelta::default(),
            AxisConstraint::X,
            0.2,
            240.0
        ));
        let translation = point
            .current_controller()
            .unwrap()
            .data
            .as_r3()
            .unwrap()
            .translation;
        assert!((translation - Vec3::X).length() < 1.0e-5);
    }

    #[test]
    fn so3_drag_without_a_key_still_swings() {
        let mut data = DataEnum::so3(
            SO3Context::new(Mat3::IDENTITY, Vec3::Z, Mat3::IDENTITY),
            SO3::new(Quat::IDENTITY),
        );
        apply_controller_drag(
            &mut data,
            frame(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, Vec3::ZERO),
            ScreenDelta::default(),
            AxisConstraint::default(),
            0.5,
            Quat::IDENTITY,
            240.0,
        );
        let endpoint = data.as_so3().unwrap().decompose().swing * Vec3::Z;
        assert!(endpoint.dot(Vec3::X) > 0.0);
    }

    #[test]
    fn so3_drag_turns_the_delta_about_the_stick() {
        // The data is the joint's own delta; the context's linear map is the
        // rest basis, so a world drag reaches the delta through `edited⁻¹` as
        // well.
        let context = SO3Context::new(
            Mat3::from_quat(Quat::from_axis_angle(Vec3::Y, 0.8)),
            Vec3::new(0.2, 0.0, 1.0).normalize(),
            Mat3::IDENTITY,
        );
        let mut data = DataEnum::so3(context, SO3::new(Quat::IDENTITY));
        apply_controller_drag(
            &mut data,
            frame(Vec3::new(1.0, 0.0, 0.0), Vec3::Z, Vec3::ZERO),
            ScreenDelta::default(),
            AxisConstraint::default(),
            0.5,
            Quat::IDENTITY,
            240.0,
        );
        let edited = *data.as_so3().unwrap();
        let swung = edited.rotation * context.axis;
        assert!(
            swung.dot(context.axis) < 0.999,
            "the stick actually tilted: {swung:?}"
        );
    }

    #[test]
    fn so3_drag_with_q_only_twists() {
        let mut data = DataEnum::so3(
            SO3Context::new(Mat3::IDENTITY, Vec3::Z, Mat3::IDENTITY),
            SO3::new(Quat::IDENTITY),
        );
        apply_controller_drag(
            &mut data,
            frame(Vec3::new(0.0, 1.0, 0.0), Vec3::Z, Vec3::ZERO),
            ScreenDelta::default(),
            AxisConstraint::X,
            0.5,
            Quat::IDENTITY,
            240.0,
        );
        let decomposition = data.as_so3().unwrap().decompose();
        assert!(decomposition.angle > 0.0);
        assert!((decomposition.swing * Vec3::Z - Vec3::Z).length() < 1.0e-5);
    }

    #[test]
    fn r1_drag_follows_the_cursors_own_vertical_travel() {
        let context = R1Context::new(0.0, 10.0);
        let mut data = DataEnum::r1(context, R1::new(5.0));
        // A tenth of the sweep is a tenth of the interval, and the frame delta
        // and the held axes mean nothing to a number: only `drag.y` counts.
        apply_controller_drag(
            &mut data,
            frame(Vec3::new(3.0, -7.0, 2.0), Vec3::Z, Vec3::ZERO),
            ScreenDelta {
                dx: 40.0,
                dy: -24.0,
            },
            AxisConstraint::from_bools(true, true, true),
            0.5,
            Quat::IDENTITY,
            240.0,
        );
        assert_eq!(data.as_r1().unwrap().value, 6.0, "up is more");
        // Sideways is nothing.
        apply_controller_drag(
            &mut data,
            frame(Vec3::ZERO, Vec3::Z, Vec3::ZERO),
            ScreenDelta { dx: 300.0, dy: 0.0 },
            AxisConstraint::default(),
            0.5,
            Quat::IDENTITY,
            240.0,
        );
        assert_eq!(data.as_r1().unwrap().value, 6.0, "sideways is nothing");
        // Down is less, and the interval's ends stop it.
        apply_controller_drag(
            &mut data,
            frame(Vec3::ZERO, Vec3::Z, Vec3::ZERO),
            ScreenDelta { dx: 0.0, dy: 24.0 },
            AxisConstraint::default(),
            0.5,
            Quat::IDENTITY,
            240.0,
        );
        assert_eq!(data.as_r1().unwrap().value, 5.0, "down is less");
        // The interval's ends stop it.
        apply_controller_drag(
            &mut data,
            frame(Vec3::ZERO, Vec3::Z, Vec3::ZERO),
            ScreenDelta {
                dx: 0.0,
                dy: 2400.0,
            },
            AxisConstraint::default(),
            0.5,
            Quat::IDENTITY,
            240.0,
        );
        assert_eq!(data.as_r1().unwrap().value, 0.0, "the interval's bottom");
        apply_controller_drag(
            &mut data,
            frame(Vec3::ZERO, Vec3::Z, Vec3::ZERO),
            ScreenDelta {
                dx: 0.0,
                dy: -2400.0,
            },
            AxisConstraint::default(),
            0.5,
            Quat::IDENTITY,
            240.0,
        );
        assert_eq!(data.as_r1().unwrap().value, 10.0, "the interval's top");
        // A drag that is not a number changes nothing.
        apply_controller_drag(
            &mut data,
            frame(Vec3::ZERO, Vec3::Z, Vec3::ZERO),
            ScreenDelta {
                dx: 0.0,
                dy: f32::NAN,
            },
            AxisConstraint::default(),
            0.5,
            Quat::IDENTITY,
            240.0,
        );
        assert_eq!(data.as_r1().unwrap().value, 10.0, "a NaN drag does nothing");
    }

    #[test]
    fn an_unconstrained_delta_is_untouched() {
        let frame = frame(Vec3::new(0.3, -0.2, 0.1), Vec3::Z, Vec3::new(0.1, 0.0, 0.0));
        assert_eq!(follow_cursor(frame, AxisConstraint::default()), frame.delta);
        assert_eq!(
            follow_cursor(frame, AxisConstraint::from_bools(true, true, true)),
            frame.delta
        );
    }

    #[test]
    fn a_single_axis_keeps_up_with_the_cursor() {
        // The X axis leans 60 degrees towards the camera; the cursor moves
        // along the axis' on-screen direction, which is perpendicular to the
        // view direction.
        let frame = frame(
            Vec3::new(0.5, 0.0, -0.866_025_4),
            Vec3::new(0.866_025_4, 0.0, 0.5),
            Vec3::ZERO,
        );
        let kept = follow_cursor(frame, AxisConstraint::X);
        assert_eq!(kept.y, 0.0);
        assert_eq!(kept.z, 0.0);
        assert!((frame.on_screen(kept) - frame.delta).length() < 1.0e-5);
        // The plain projection would have covered only a quarter of it.
        assert!((frame.on_screen(frame.delta) - frame.delta).length() < 1.0e-5);
        assert!((kept - frame.delta).length() > 1.0);
    }

    #[test]
    fn two_axes_keep_up_with_the_cursor() {
        // The camera is rolled 30 degrees about X, so the XY plane is seen at
        // an angle.
        let frame = frame(
            Vec3::new(0.4, 0.3, -0.173_205_1),
            Vec3::new(0.0, 0.5, 0.866_025_4),
            Vec3::ZERO,
        );
        let kept = follow_cursor(frame, AxisConstraint::from_bools(true, true, false));
        assert!((frame.on_screen(kept) - frame.delta).length() < 1.0e-5);
    }

    #[test]
    fn perspective_drift_is_part_of_the_screen_image() {
        // Looking down Z at a point right of centre: moving along Z slides
        // the point sideways on screen.
        let frame = frame(Vec3::new(0.3, 0.0, 0.0), Vec3::Z, Vec3::new(0.5, 0.0, 0.0));
        let kept = follow_cursor(frame, AxisConstraint::Z);
        assert!((frame.on_screen(kept) - frame.delta).length() < 1.0e-5);
        // The plain projection would have moved nothing on screen.
        let plain = kept - frame.forward * kept.dot(frame.forward);
        assert!(plain.length() < 1.0e-6);
    }

    #[test]
    fn an_edge_on_plane_falls_back_to_the_plain_projection() {
        let frame = frame(Vec3::new(0.4, 0.0, 0.3), Vec3::Z, Vec3::ZERO);
        let kept = follow_cursor(frame, AxisConstraint::from_bools(true, false, true));
        assert_eq!(kept, frame.delta);
    }
}
