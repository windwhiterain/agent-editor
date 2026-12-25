//! GPU-free editor state machine and layer-frame production.

use std::collections::BTreeMap;

use crate::camera::ViewCamera;
use crate::controller::{DataEnum, Group, Hit, Point, PointId, Schema, SchemaId};
use crate::gizmo::{self, GizmoStyle};
use crate::input::{
    InputEvent, Interaction, Key, PointerButton, ScreenDelta, apply_point_drag,
    screen_delta_to_frame_at,
};
use crate::layer;
use crate::protocol::{BufferUpdate, LayerFrame, LayerProgram, PickRegion, TextureUpdate, View};
use glam::Mat3;

/// Owns controller trees, groups, schemas, interaction state, and layer
/// production.
///
/// Two kinds of node share the frame: the point tree — each point a world
/// position, its controllers and a disc of its own — and the groups, which are
/// independent of it: a place, a switch, a colour and the groups of points
/// behind that switch. The switch is the editor's own; clicking it turns the
/// group over, and `Tab` on it turns to the next group of points.
///
/// The downstream application still owns the camera and decides how controller
/// data is written into transforms. It calls [`Editor::set_root`] or mutates
/// [`Editor::root_mut`], applies its policy, then asks for a new layer frame.
pub struct Editor {
    root: Option<Point>,
    groups: Vec<Group>,
    schemas: BTreeMap<SchemaId, Schema>,
    interaction: Interaction,
    style: GizmoStyle,
    namespace: u32,
    key_q: bool,
    key_w: bool,
    key_e: bool,
    frame: u64,
    geometry: Option<crate::geometry::Geometry>,
    geometry_revision: u64,
    camera_revision: u64,
    texture_revision: u64,
    last_view: Option<View>,
    last_size: Option<(u32, u32)>,
    last_pick: Option<crate::protocol::PickQuery>,
}

impl Editor {
    pub fn new(schemas: BTreeMap<SchemaId, Schema>) -> Self {
        Self {
            root: None,
            groups: Vec::new(),
            schemas,
            interaction: Interaction::default(),
            style: GizmoStyle::default(),
            namespace: 0,
            key_q: false,
            key_w: false,
            key_e: false,
            frame: 0,
            geometry: None,
            geometry_revision: 0,
            camera_revision: 0,
            texture_revision: 0,
            last_view: None,
            last_size: None,
            last_pick: None,
        }
    }

    pub fn with_namespace(mut self, namespace: u32) -> Self {
        self.namespace = namespace & 0xffff;
        self
    }

    pub fn with_style(mut self, style: GizmoStyle) -> Self {
        self.style = style;
        self
    }

    pub fn set_root(&mut self, root: Point) {
        self.root = Some(root);
    }

    pub fn root(&self) -> Option<&Point> {
        self.root.as_ref()
    }

    pub fn root_mut(&mut self) -> Option<&mut Point> {
        self.root.as_mut()
    }

    /// Replaces the groups: what the switches stand for, and what they hold.
    pub fn set_groups(&mut self, groups: Vec<Group>) {
        self.groups = groups;
    }

    pub fn groups(&self) -> &[Group] {
        &self.groups
    }

    pub fn groups_mut(&mut self) -> &mut Vec<Group> {
        &mut self.groups
    }

    pub fn schemas(&self) -> &BTreeMap<SchemaId, Schema> {
        &self.schemas
    }

    pub fn interaction(&self) -> &Interaction {
        &self.interaction
    }

    pub fn interaction_mut(&mut self) -> &mut Interaction {
        &mut self.interaction
    }

    pub fn style(&self) -> GizmoStyle {
        self.style
    }

    pub fn set_style(&mut self, style: GizmoStyle) {
        self.style = style;
    }

    pub fn namespace(&self) -> u32 {
        self.namespace
    }

    /// Static resources and pipelines for this editor layer.
    pub fn program(&self) -> LayerProgram {
        layer::program(self.namespace)
    }

    /// Produces the next self-describing frame.
    ///
    /// Buffer and texture updates are emitted only when their revision changes.
    /// The small pass lists are emitted every frame.
    pub fn layer_frame(&mut self, view: View) -> LayerFrame {
        let geometry = gizmo::build_geometry(
            self.root.as_ref(),
            &self.groups,
            &self.schemas,
            self.interaction.snapped,
            self.interaction.dragging.is_some(),
            self.interaction.axes,
            view,
            self.style,
        );
        let geometry_changed = self.geometry.as_ref() != Some(&geometry);
        let view_changed = self.last_view != Some(view);
        let size = (view.width, view.height);
        let size_changed = self.last_size != Some(size);
        let pick_changed = self.last_pick != self.interaction.pending_pick;
        if geometry_changed || view_changed || size_changed || pick_changed {
            self.frame = self.frame.saturating_add(1);
        }

        let mut buffers = Vec::new();
        if geometry_changed {
            self.geometry_revision = self.geometry_revision.saturating_add(1);
            buffers.push(BufferUpdate {
                buffer: layer::shape_buffer(self.namespace),
                revision: self.geometry_revision,
                bytes: geometry.vertices.clone(),
            });
            self.geometry = Some(geometry);
        }
        if view_changed {
            self.camera_revision = self.camera_revision.saturating_add(1);
            buffers.push(BufferUpdate {
                buffer: layer::camera_buffer(self.namespace),
                revision: self.camera_revision,
                bytes: layer::camera_uniform(view).to_vec(),
            });
        }

        let mut textures = Vec::new();
        if size_changed {
            self.texture_revision = self.texture_revision.saturating_add(1);
            for texture in [
                layer::depth_texture(self.namespace),
                layer::id_texture(self.namespace),
            ] {
                textures.push(TextureUpdate {
                    texture,
                    revision: self.texture_revision,
                    width: view.width,
                    height: view.height,
                });
            }
        }

        let vertex_count = self
            .geometry
            .as_ref()
            .map_or(0, crate::geometry::Geometry::vertex_count);
        let frame = LayerFrame {
            frame: self.frame,
            view,
            buffers,
            textures,
            color_passes: layer::build_passes(self.namespace, vertex_count, false),
            id_passes: layer::build_passes(self.namespace, vertex_count, true),
            pick: self.interaction.pending_pick,
        };
        self.last_view = Some(view);
        self.last_size = Some(size);
        self.last_pick = self.interaction.pending_pick;
        frame
    }

    /// Applies window-independent editor input policy.
    ///
    /// Wheel and secondary-button camera orbiting are intentionally left to the
    /// downstream host; the editor only tracks that orbiting is active so it
    /// does not issue picks or drags at the same time.
    pub fn on_input(&mut self, event: InputEvent, view: View) {
        match event {
            InputEvent::Key { key, pressed } => match key {
                Key::Tab => {
                    if pressed {
                        self.cycle_snapped();
                    }
                }
                Key::Escape => {}
                Key::Q => {
                    self.key_q = pressed;
                    self.update_axes();
                }
                Key::W => {
                    self.key_w = pressed;
                    self.update_axes();
                }
                Key::E => {
                    self.key_e = pressed;
                    self.update_axes();
                }
            },
            InputEvent::PointerButton { button, pressed } => match button {
                PointerButton::Primary => {
                    if pressed {
                        self.interaction.pending_pick = None;
                        // A press on a switch turns its group over and grabs
                        // nothing: the points inside come on screen, or go.
                        // Anywhere else it is the start of a drag.
                        match self.interaction.snapped {
                            Some(Hit::Switch(id)) => {
                                self.toggle_group(id);
                            }
                            // A point that is only data draws no handle, so a
                            // stale pick that still names it grabs nothing.
                            Some(Hit::Point(id)) if !self.point_has_handle(id) => {}
                            _ => {
                                self.interaction.begin_drag();
                            }
                        }
                    } else {
                        self.interaction.end_drag();
                    }
                }
                PointerButton::Secondary => self.interaction.orbiting = pressed,
                PointerButton::Middle => {}
            },
            InputEvent::CursorMoved { x, y } => {
                let delta = self.interaction.cursor_moved(x, y);
                if self.interaction.orbiting {
                    return;
                }
                if self.interaction.dragging.is_some() {
                    if let Some(delta) = delta {
                        self.edit_drag(delta, view);
                    }
                    return;
                }
                if x >= 0.0 && y >= 0.0 && (x as u32) < view.width && (y as u32) < view.height {
                    let radius = (self.style.pick_radius * view.height.max(1) as f32
                        / self.style.reference_height.max(1.0))
                    .round()
                    .max(1.0) as u32;
                    self.interaction.request_pick(
                        x as u32,
                        y as u32,
                        radius,
                        view.width,
                        view.height,
                    );
                } else {
                    self.interaction.pending_pick = None;
                    self.interaction.set_snapped(None);
                }
            }
            InputEvent::Wheel { .. } => {}
            InputEvent::FocusLost => {
                self.key_q = false;
                self.key_w = false;
                self.key_e = false;
                self.update_axes();
                self.interaction.reset();
            }
        }
    }

    /// Resolves the outstanding pick from downstream ID-texture readback.
    pub fn resolve_pick(&mut self, region: &PickRegion) {
        self.interaction.resolve_pick(region);
    }

    /// Turns the switch of the group with this id over — opening it or putting
    /// it away. Answers whether there was such a group.
    pub fn toggle_group(&mut self, id: PointId) -> bool {
        match self.groups.iter_mut().find(|group| group.id == id) {
            Some(group) => {
                group.toggle();
                true
            }
            None => false,
        }
    }

    /// The groups whose switches are on, in the order they were given.
    pub fn open_groups(&self) -> Vec<PointId> {
        self.groups
            .iter()
            .filter(|group| group.open)
            .map(|group| group.id)
            .collect()
    }

    /// `Tab`: on a point, the next controller; on a switch, the next group of
    /// points — and so its colour.
    fn cycle_snapped(&mut self) {
        match self.interaction.snapped {
            Some(Hit::Point(id)) => {
                if let Some(point) = find_point_mut(&mut self.root, &mut self.groups, id) {
                    point.cycle_current_controller();
                }
            }
            Some(Hit::Switch(id)) => {
                if let Some(group) = self.groups.iter_mut().find(|group| group.id == id) {
                    group.cycle_current();
                }
            }
            None => {}
        }
    }

    fn update_axes(&mut self) {
        self.interaction
            .set_r3_axes(self.key_q, self.key_w, self.key_e);
    }

    fn edit_drag(&mut self, delta: ScreenDelta, view: View) {
        if delta.is_zero() {
            return;
        }
        let Some(id) = self.interaction.dragging else {
            return;
        };
        let Some((position, controller)) = self.point_context(id) else {
            return;
        };
        // Screen deltas are converted at the point's world position, then
        // expressed in this controller's own frame. Controllers on the same
        // point are therefore free to use unrelated frames — and a rig's
        // mirrored one maps the delta by its own linear map, not by a rotation.
        let linear = match &controller.data {
            DataEnum::R3 { context, .. } => context.linear,
            DataEnum::SO3 { context, .. } => context.linear,
            // A number is read in no frame: the cursor's own pixels are its
            // drag, and `apply_point_drag` never looks at the frame.
            DataEnum::R1 { .. } => Mat3::IDENTITY,
        };
        let frame = screen_delta_to_frame_at(
            ViewCamera::from_view(view),
            position.translation,
            linear,
            delta,
            view.width,
            view.height,
        );
        let rotation_amount = 1.0 - (-delta.dx.hypot(delta.dy) * 0.018).exp();
        // How far a vertical drag has to travel to sweep an R1's whole
        // interval: a pixel size, so it grows with the viewport like the rest.
        let r1_sweep =
            self.style.r1_sweep * view.height.max(1) as f32 / self.style.reference_height.max(1.0);
        if let Some(point) = find_point_mut(&mut self.root, &mut self.groups, id) {
            apply_point_drag(
                point,
                frame,
                delta,
                self.interaction.axes,
                rotation_amount,
                r1_sweep,
            );
        }
    }

    /// The point with this id, wherever it is: in the tree, or inside a group —
    /// open or closed, since an edit already in flight has to find it.
    pub fn find_point(&self, id: PointId) -> Option<&Point> {
        find_point(&self.root, &self.groups, id)
    }

    pub fn find_point_mut(&mut self, id: PointId) -> Option<&mut Point> {
        find_point_mut(&mut self.root, &mut self.groups, id)
    }

    /// A point anywhere in the frame: the tree's, or one a group holds.
    fn point_has_handle(&self, id: PointId) -> bool {
        find_point(&self.root, &self.groups, id).is_some_and(|point| point.handle)
    }

    fn point_context(
        &self,
        id: PointId,
    ) -> Option<(crate::controller::R3, &crate::controller::Controller)> {
        let point = find_point(&self.root, &self.groups, id)?;
        Some((point.position, point.current_controller()?))
    }
}

/// The point with this id, wherever it is: in the tree, or inside a group's
/// sets — open or closed, since an edit already in flight has to find it.
fn find_point<'a>(root: &'a Option<Point>, groups: &'a [Group], id: PointId) -> Option<&'a Point> {
    root.as_ref()
        .and_then(|root| root.find(id))
        .or_else(|| groups.iter().find_map(|group| group.find(id)))
}

fn find_point_mut<'a>(
    root: &'a mut Option<Point>,
    groups: &'a mut [Group],
    id: PointId,
) -> Option<&'a mut Point> {
    if let Some(found) = root.as_mut().and_then(|root| root.find_mut(id)) {
        return Some(found);
    }
    groups.iter_mut().find_map(|group| group.find_mut(id))
}

#[cfg(test)]
mod tests {
    use crate::isometry::Frame;
    use glam::Mat3;

    use super::*;
    use crate::controller::{Color, Controller, PointSet, R1, R1Context, R3, SO3, SO3Context};
    use crate::picking::encode_id_bytes;
    use glam::{Quat, Vec3};

    fn view() -> View {
        let camera = crate::OrbitCamera::default();
        View {
            width: 960,
            height: 720,
            view_projection: camera.view_projection(960, 720).to_cols_array(),
        }
    }

    fn controllers() -> Vec<Controller> {
        vec![
            Controller::r3(Frame::identity(), R3::new(Vec3::ZERO)),
            Controller::so3(
                SO3Context::new(Mat3::IDENTITY, Vec3::Z, Mat3::IDENTITY),
                SO3::new(Quat::IDENTITY),
            ),
        ]
    }

    fn editor() -> Editor {
        let schemas = BTreeMap::from([(
            SchemaId::new(1),
            Schema::new([Color::ORANGE, Color::PURPLE]),
        )]);
        let mut point = Point::new(
            PointId::new(1),
            SchemaId::new(1),
            R3::new(Vec3::ZERO),
            controllers(),
        );
        point = point.with_child(Point::new(
            PointId::new(8),
            SchemaId::new(1),
            R3::new(Vec3::Z),
            Vec::new(),
        ));
        // A group of its own, holding two groups of points: the one it shows
        // first, and the one `Tab` turns to.
        let first = PointSet::new(vec![
            Point::new(
                PointId::new(2),
                SchemaId::new(1),
                R3::new(Vec3::X),
                Vec::new(),
            ),
            Point::new(
                PointId::new(3),
                SchemaId::new(1),
                R3::new(Vec3::Y),
                Vec::new(),
            ),
        ]);
        let second = PointSet::new(vec![Point::new(
            PointId::new(4),
            SchemaId::new(1),
            R3::new(Vec3::new(0.0, 1.0, 1.0)),
            Vec::new(),
        )]);
        let group = Group::new(
            PointId::new(9),
            SchemaId::new(1),
            R3::new(Vec3::new(2.0, 0.0, 0.0)),
            vec![first, second],
        );
        let mut editor = Editor::new(schemas);
        editor.set_root(point);
        editor.set_groups(vec![group]);
        editor
    }

    fn press(editor: &mut Editor, pressed: bool) {
        editor.on_input(
            InputEvent::PointerButton {
                button: PointerButton::Primary,
                pressed,
            },
            view(),
        );
    }

    fn tab(editor: &mut Editor) {
        editor.on_input(
            InputEvent::Key {
                key: Key::Tab,
                pressed: true,
            },
            view(),
        );
    }

    #[test]
    fn first_frame_uploads_every_resource_and_unchanged_frame_uploads_none() {
        let mut editor = editor();
        let first = editor.layer_frame(view());
        assert_eq!(first.frame, 1);
        assert_eq!(first.buffers.len(), 2);
        assert_eq!(first.textures.len(), 2);
        let second = editor.layer_frame(view());
        assert_eq!(second.frame, 1);
        assert!(second.buffers.is_empty());
        assert!(second.textures.is_empty());
    }

    #[test]
    fn cursor_requests_pick_and_readback_snaps_point() {
        let mut editor = editor();
        let view = view();
        editor.on_input(InputEvent::CursorMoved { x: 100.0, y: 120.0 }, view);
        let frame = editor.layer_frame(view);
        let query = frame.pick.unwrap();
        assert_eq!((query.x, query.y, query.radius), (100, 120, 4));
        let region = PickRegion {
            x: query.x,
            y: query.y,
            width: 1,
            height: 1,
            rgba8: encode_id_bytes(1).to_vec(),
        };
        editor.resolve_pick(&region);
        assert_eq!(
            editor.interaction().snapped,
            Some(Hit::Point(PointId::new(1)))
        );
    }

    #[test]
    fn a_press_on_the_switch_opens_the_group_and_a_press_on_a_point_drags_it() {
        let mut editor = editor();
        let switch = PointId::new(9);
        assert!(editor.open_groups().is_empty());

        // The switch sits at the group's own place. A press on it turns the
        // group over and grabs nothing.
        editor
            .interaction_mut()
            .set_snapped(Some(Hit::Switch(switch)));
        press(&mut editor, true);
        assert_eq!(editor.open_groups(), vec![switch]);
        assert_eq!(editor.interaction().dragging, None);
        press(&mut editor, false);

        // And only now are the points it holds drawn and pickable: pressing one
        // of them drags it.
        editor
            .interaction_mut()
            .set_snapped(Some(Hit::Point(PointId::new(2))));
        press(&mut editor, true);
        assert_eq!(editor.interaction().dragging, Some(PointId::new(2)));
        press(&mut editor, false);

        // The same switch closes it again.
        editor
            .interaction_mut()
            .set_snapped(Some(Hit::Switch(switch)));
        press(&mut editor, true);
        assert!(editor.open_groups().is_empty());
        assert!(editor.groups()[0].visible().is_empty());
    }

    #[test]
    fn a_point_without_a_handle_is_not_drawn_and_grabs_nothing() {
        let mut editor = editor();
        // The root is data only, as a rig's joints are.
        editor.root_mut().unwrap().handle = false;
        let id = PointId::new(1);
        editor.interaction_mut().set_snapped(Some(Hit::Point(id)));
        press(&mut editor, true);
        assert_eq!(
            editor.interaction().dragging,
            None,
            "a stale pick grabs nothing"
        );
    }

    #[test]
    fn only_an_open_groups_points_are_drawn() {
        let mut editor = editor();
        // The two handles of the point tree, and the closed group's switch.
        let shut = editor.layer_frame(view());
        assert_eq!(
            shapes_uploaded(&shut),
            2 + 2 + 2,
            "two handles and a switch"
        );
        assert!(editor.toggle_group(PointId::new(9)));
        let open = editor.layer_frame(view());
        assert_eq!(open.buffers.len(), 1, "the shape buffer changed");
        assert_eq!(
            shapes_uploaded(&open),
            2 + 2 + 1 + 4,
            "two handles, the open switch's ring, and a handle and rim for each of the two points"
        );
    }

    #[test]
    fn dragging_an_r1_point_moves_its_value_by_the_vertical_travel() {
        let schemas = BTreeMap::from([(
            SchemaId::new(1),
            Schema::new([Color::ORANGE, Color::PURPLE]),
        )]);
        let point = Point::new(
            PointId::new(1),
            SchemaId::new(1),
            R3::new(Vec3::ZERO),
            vec![Controller::r1(R1Context::new(0.0, 100.0), R1::new(50.0))],
        );
        let mut editor = Editor::new(schemas);
        editor.set_root(point);
        let view = view();
        editor
            .interaction_mut()
            .set_snapped(Some(Hit::Point(PointId::new(1))));
        press(&mut editor, true);
        // The first move only says where the cursor is; the second is the drag.
        editor.on_input(InputEvent::CursorMoved { x: 300.0, y: 300.0 }, view);
        editor.on_input(InputEvent::CursorMoved { x: 340.0, y: 276.0 }, view);
        press(&mut editor, false);
        // 24 pixels up is a tenth of the 240-pixel sweep, and so a tenth of the
        // interval: the view is 720 high, the style's reference height.
        let value = editor.root().expect("a root").controllers[0]
            .data
            .as_r1()
            .expect("an R1")
            .value;
        assert!((value - 60.0).abs() < 1.0e-3, "{value}");
    }

    #[test]
    fn tab_cycles_the_snapped_point_and_the_snapped_group() {
        let mut editor = editor();
        // A point: its own controllers, as always.
        editor
            .interaction
            .set_snapped(Some(Hit::Point(PointId::new(1))));
        tab(&mut editor);
        assert_eq!(editor.root().unwrap().current_controller.0, 1);

        // A switch: the groups of points behind it, and their colour.
        editor
            .interaction
            .set_snapped(Some(Hit::Switch(PointId::new(9))));
        assert_eq!(editor.groups()[0].current.0, 0);
        tab(&mut editor);
        assert_eq!(editor.groups()[0].current.0, 1);
        tab(&mut editor);
        assert_eq!(editor.groups()[0].current.0, 0);
    }

    /// How many primitives the frame's shape buffer holds.
    fn shapes_uploaded(frame: &LayerFrame) -> usize {
        frame.buffers[0].bytes.len() / (crate::geometry::VERTEX_STRIDE * 6)
    }

    #[test]
    fn tab_cycles_the_snapped_controllers_point() {
        let mut editor = editor();
        editor
            .interaction
            .set_snapped(Some(Hit::Point(PointId::new(1))));
        editor.on_input(
            InputEvent::Key {
                key: Key::Tab,
                pressed: true,
            },
            view(),
        );
        assert_eq!(editor.root().unwrap().current_controller.0, 1);
        // A switch has no controller to cycle: `Tab` on one does nothing.
        editor
            .interaction
            .set_snapped(Some(Hit::Switch(PointId::new(1))));
        editor.on_input(
            InputEvent::Key {
                key: Key::Tab,
                pressed: true,
            },
            view(),
        );
        assert_eq!(editor.root().unwrap().current_controller.0, 1);
    }
}
