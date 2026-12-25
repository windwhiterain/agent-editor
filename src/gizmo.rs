//! CPU-side gizmo geometry generation from SPEC controller state.

use std::collections::BTreeMap;

use glam::{Quat, Vec3};

use crate::camera::ViewCamera;
use crate::controller::{
    AxisConstraint, Color, DataEnum, Group, Hit, Point, R1, R1Context, R3, SO3, SO3Context, Schema,
    SchemaId, wrap_angle,
};
use crate::geometry::GeometryBuilder;
use crate::isometry::{Frame, rotation_from_to};
use crate::protocol::View;

/// Sizes used by the editor's gizmos.
///
/// Pixel sizes are authored at `reference_height`; world sizes are unchanged
/// by viewport scaling.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GizmoStyle {
    pub reference_height: f32,
    pub point_radius: f32,
    pub outline_radius: f32,
    pub outline_width: f32,
    pub axis_width: f32,
    pub data_width: f32,
    pub guide_width: f32,
    pub axis_length: f32,
    pub rail_length: f32,
    pub arrow_length: f32,
    pub arrow_head: f32,
    pub dial_radius: f32,
    pub swing_arc_radius: f32,
    /// Radius of the dial an R1 controller is drawn as: a clock over its
    /// interval. A world length, like the other radii.
    pub clock_radius: f32,
    /// The vertical drag, in pixels, that sweeps an R1's whole interval.
    pub r1_sweep: f32,
    pub pick_radius: f32,
    /// Radius of the dot that is a closed point's switch.
    pub switch_radius: f32,
    /// Outer radius of the ring that is an open point's switch, and its width.
    pub switch_ring: f32,
    pub switch_ring_width: f32,
}

impl Default for GizmoStyle {
    fn default() -> Self {
        Self {
            reference_height: 720.0,
            point_radius: 5.0,
            outline_radius: 11.0,
            outline_width: 2.0,
            axis_width: 2.0,
            data_width: 3.5,
            guide_width: 1.5,
            axis_length: 0.3,
            rail_length: 1.6,
            arrow_length: 0.7,
            arrow_head: 0.17,
            dial_radius: 0.34,
            swing_arc_radius: 0.5,
            clock_radius: 0.34,
            r1_sweep: 240.0,
            pick_radius: 4.0,
            switch_radius: 4.5,
            switch_ring: 9.0,
            switch_ring_width: 2.0,
        }
    }
}

#[derive(Clone, Copy)]
struct RenderState {
    snapped: Option<Hit>,
    dragging: bool,
    axes: AxisConstraint,
    scale: f32,
    style: GizmoStyle,
    /// The camera's own right and up: what an R1's clock is drawn in.
    right: Vec3,
    up: Vec3,
}

/// Builds all gizmo geometry for one frame.
///
/// The point tree first — its handles and the controllers of the snapped one —
/// then the groups: a switch at each group's place, and, for an open one, the
/// points of the group it currently shows. Nothing of a group that is closed is
/// drawn, and a point that carries `handle = false` is not drawn at all.
///
/// `view` is the camera's: its height scales the pixel sizes, and its own
/// right and up are the plane an R1's clock is drawn in.
#[allow(clippy::too_many_arguments)]
pub fn build_geometry(
    root: Option<&Point>,
    groups: &[Group],
    schemas: &BTreeMap<SchemaId, Schema>,
    snapped: Option<Hit>,
    dragging: bool,
    axes: AxisConstraint,
    view: View,
    style: GizmoStyle,
) -> crate::geometry::Geometry {
    let mut builder = GeometryBuilder::default();
    let camera = ViewCamera::from_view(view);
    let state = RenderState {
        snapped,
        dragging,
        axes,
        scale: view.height.max(1) as f32 / style.reference_height.max(1.0),
        style,
        right: camera.right,
        up: camera.up,
    };
    if let Some(root) = root {
        visit_point(root, &state, schemas, &mut builder);
    }
    for group in groups {
        visit_group(group, &state, schemas, &mut builder);
    }
    builder.finish()
}

/// The switch of a group, and — while it is open — the points of the group it
/// shows. The switch comes first, so a point that stands where the group does is
/// drawn over it: it stays visible, and clickable, in the ring's hole.
fn visit_group(
    group: &Group,
    state: &RenderState,
    schemas: &BTreeMap<SchemaId, Schema>,
    builder: &mut GeometryBuilder,
) {
    let colour = schemas
        .get(&group.schema)
        .map(|schema| schema.color(group.current))
        .unwrap_or(Color::WHITE);
    render_switch(group, colour, state, builder);
    for point in group.visible() {
        visit_point(point, state, schemas, builder);
    }
}

fn visit_point(
    point: &Point,
    state: &RenderState,
    schemas: &BTreeMap<SchemaId, Schema>,
    builder: &mut GeometryBuilder,
) {
    let position = point.position.translation;
    let id = point.id;
    let color = schemas
        .get(&point.schema)
        .map(|schema| schema.color(point.current_controller))
        .unwrap_or(Color::WHITE);
    let snapped = state.snapped == Some(Hit::Point(id));
    let scale = state.scale;
    let style = state.style;
    // A point that is only data is in the tree and found by id, but has nothing
    // to draw and no id to be picked by.
    if point.handle {
        if snapped && let Some(controller) = point.current_controller() {
            match controller.data {
                DataEnum::R3 { context, data } => {
                    render_r3(builder, context, data, position, color, state, id.0)
                }
                DataEnum::SO3 { context, data } => {
                    render_so3(builder, context, data, position, state, id.0)
                }
                DataEnum::R1 { context, data } => {
                    render_r1(builder, context, data, position, color, state, id.0)
                }
            }
        }

        builder.handle(position, style.point_radius * scale, color, id.0);
        if snapped {
            let outline = if state.dragging {
                Color::YELLOW
            } else {
                Color::WHITE
            };
            builder.ring(
                position,
                style.outline_radius * scale,
                style.outline_width * scale,
                outline,
                id.0,
            );
        }
    }

    for child in &point.children {
        visit_point(child, state, schemas, builder);
    }
}

/// The switch that opens a point's group: a ring beside the point while the
/// group is closed, a filled disc while it is open, and an outline of its own
/// while the pointer is on it.
/// The switch on a group: a filled dot while it is closed, a ring around its own
/// position while it is open.
///
/// It sits where the group says it does — not where any point is — so a group is
/// a place with a boolean in it. Open, the ring leaves the middle free, so a
/// point that happens to stand in the group's position (a key point at the
/// current time, say) stays visible, and clickable, inside it.
fn render_switch(group: &Group, colour: Color, state: &RenderState, builder: &mut GeometryBuilder) {
    let scale = state.scale;
    let style = state.style;
    let centre = group.position.translation;
    // The switch is the group's own, so it is the group's id the ID texture
    // names, at the group's place.
    let hit = Hit::Switch(group.id);
    let id = hit.pick_id();
    if state.snapped == Some(hit) {
        // A switch is only ever the click target, never a drag: its outline
        // says the pointer is on it, and nothing else.
        builder.ring(
            centre,
            (style.switch_ring + 2.5) * scale,
            style.switch_ring_width * scale,
            Color::WHITE,
            id,
        );
    }
    if group.open {
        builder.ring(
            centre,
            style.switch_ring * scale,
            style.switch_ring_width * scale,
            colour,
            id,
        );
    } else {
        builder.handle(centre, style.switch_radius * scale, colour, id);
    }
}

fn render_r3(
    builder: &mut GeometryBuilder,
    context: Frame,
    data: R3,
    position: Vec3,
    color: Color,
    state: &RenderState,
    id: u32,
) {
    let scale = state.scale;
    builder.segment(
        context.origin,
        context.to_world(data.translation),
        color,
        id,
        state.style.data_width * scale,
    );
    for (axis, axis_color, held) in [
        (Vec3::X, Color::RED, state.axes.contains(AxisConstraint::X)),
        (
            Vec3::Y,
            Color::GREEN,
            state.axes.contains(AxisConstraint::Y),
        ),
        (Vec3::Z, Color::BLUE, state.axes.contains(AxisConstraint::Z)),
    ] {
        if held {
            let direction = context.vector(axis).normalize_or_zero();
            builder.segment(
                position - direction * state.style.rail_length,
                position + direction * state.style.rail_length,
                axis_color.with_alpha(0.55),
                id,
                state.style.guide_width * scale,
            );
        }
    }
}

fn render_so3(
    builder: &mut GeometryBuilder,
    context: SO3Context,
    data: SO3,
    position: Vec3,
    state: &RenderState,
    id: u32,
) {
    let scale = state.scale;
    let style = state.style;
    let origin = position;
    let decomposition = data.decompose_in(&context);
    let color = twist_color(decomposition.angle);
    // The joint's own basis, and its stick at rest and now — all through the
    // context's linear map, so a mirrored or scaled parent is drawn as it is.
    let basis = context.world(data.rotation.normalize());
    let rest_z = (context.rest() * context.axis).normalize_or_zero();
    let z = (basis * context.axis).normalize_or_zero();
    let x = (basis * Vec3::X).normalize_or_zero();
    let swung = context.align() * decomposition.swing;
    let u = (basis * (swung * Vec3::X)).normalize_or_zero();
    let v = (basis * (swung * Vec3::Y)).normalize_or_zero();

    builder.segment(
        origin,
        origin + rest_z * style.arrow_length,
        Color::new(0.3, 0.4, 0.7, 1.0),
        id,
        style.guide_width * scale,
    );

    let swing_end = z;
    let swing_angle = rest_z.angle_between(swing_end);
    if swing_angle > 1.0e-3 {
        let arc = rotation_from_to(rest_z, swing_end);
        let steps = ((swing_angle / (std::f32::consts::TAU / 72.0)).ceil() as usize).clamp(1, 72);
        let points = (0..=steps)
            .map(|step| {
                let t = step as f32 / steps as f32;
                origin + Quat::IDENTITY.slerp(arc, t) * rest_z * style.swing_arc_radius
            })
            .collect::<Vec<_>>();
        builder.polyline(
            &points,
            Color::new(0.75, 0.62, 0.12, 1.0),
            id,
            style.guide_width * scale,
        );
    }

    builder.arc(
        origin,
        u,
        v,
        style.dial_radius,
        0.0,
        std::f32::consts::TAU,
        Color::new(0.42, 0.46, 0.55, 1.0),
        id,
        style.guide_width * scale,
    );
    if decomposition.angle.abs() > 1.0e-3 {
        builder.arc(
            origin,
            u,
            v,
            style.dial_radius,
            0.0,
            decomposition.angle,
            color,
            id,
            style.data_width * scale,
        );
    }
    let marker = origin
        + (u * decomposition.angle.cos() + v * decomposition.angle.sin()) * style.dial_radius;
    let marker_radius = if state.axes.twist() { 6.5 } else { 4.5 } * scale;
    builder.handle(marker, marker_radius, color, id);

    let tip = origin + z * style.arrow_length;
    builder.segment(origin, tip, color, id, style.data_width * scale);
    builder.segment(
        tip,
        tip - z * style.arrow_head + x * style.arrow_head * 0.6,
        color,
        id,
        style.data_width * scale,
    );
    builder.segment(
        tip,
        tip - z * style.arrow_head - x * style.arrow_head * 0.6,
        color,
        id,
        style.data_width * scale,
    );
    let tip_radius = if !state.axes.twist() { 7.5 } else { 5.5 } * scale;
    builder.handle(tip, tip_radius, color, id);
}

/// The clock an R1 controller is drawn as: a dial facing the camera, the whole
/// interval one turn of it, `min` at twelve o'clock and the hand turning
/// clockwise from there.
///
/// It faces the camera because a number has no frame to be drawn in, and a
/// dial lying in some fixed plane would be edge-on from half the views. The
/// tick at twelve is where the interval starts — and where a full turn ends.
fn render_r1(
    builder: &mut GeometryBuilder,
    context: R1Context,
    data: R1,
    position: Vec3,
    color: Color,
    state: &RenderState,
    id: u32,
) {
    let scale = state.scale;
    let style = state.style;
    let radius = style.clock_radius;
    let dial = Color::new(0.42, 0.46, 0.55, 1.0);
    builder.arc(
        position,
        state.right,
        state.up,
        radius,
        0.0,
        std::f32::consts::TAU,
        dial,
        id,
        style.guide_width * scale,
    );
    builder.segment(
        position + state.up * radius * 0.8,
        position + state.up * radius * 1.2,
        dial,
        id,
        style.guide_width * scale,
    );
    let swept = context.fraction(data.value) * std::f32::consts::TAU;
    if swept > 1.0e-3 {
        // `arc` measures from `u` towards `v`; a clock measures from `up`
        // towards `right`, which is the other way round.
        builder.arc(
            position,
            state.right,
            state.up,
            radius,
            std::f32::consts::FRAC_PI_2 - swept,
            std::f32::consts::FRAC_PI_2,
            color,
            id,
            style.data_width * scale,
        );
    }
    let hand = state.up * swept.cos() + state.right * swept.sin();
    let tip = position + hand * radius;
    builder.segment(position, tip, color, id, style.data_width * scale);
    builder.handle(tip, 4.5 * scale, color, id);
}

/// Red for positive twist, white for none, blue for negative twist.
pub fn twist_color(angle: f32) -> Color {
    let amount = (wrap_angle(angle) / std::f32::consts::PI).clamp(-1.0, 1.0);
    if amount >= 0.0 {
        Color::WHITE.lerp(Color::RED, amount)
    } else {
        Color::WHITE.lerp(Color::BLUE, -amount)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::controller::{
        Controller, Index, PointId, PointSet, R1, R1Context, R3, SO3, SO3Context, Schema, SchemaId,
    };
    use crate::geometry::{Geometry, VERTEX_STRIDE};
    use crate::isometry::Isometry;
    use glam::Mat3;

    /// The camera every test is drawn from: the editor's own default orbit.
    fn view() -> View {
        let camera = crate::OrbitCamera::default();
        View {
            width: 960,
            height: 720,
            view_projection: camera.view_projection(960, 720).to_cols_array(),
        }
    }

    fn first_vertex(geometry: &Geometry, shape: usize) -> (Vec3, Vec3, Color) {
        let base = shape * 6 * VERTEX_STRIDE;
        let floats = geometry.vertices[base..base + VERTEX_STRIDE]
            .as_chunks::<4>()
            .0
            .iter()
            .map(|bytes| f32::from_le_bytes(*bytes))
            .collect::<Vec<_>>();
        (
            Vec3::new(floats[0], floats[1], floats[2]),
            Vec3::new(floats[11], floats[12], floats[13]),
            Color([floats[3], floats[4], floats[5], floats[6]]),
        )
    }

    #[test]
    fn twist_color_has_the_specified_signs() {
        assert_eq!(twist_color(0.0), Color::WHITE);
        assert!(twist_color(std::f32::consts::FRAC_PI_2).0[0] > 0.9);
        assert!(twist_color(-std::f32::consts::FRAC_PI_2).0[2] > 0.9);
    }

    #[test]
    fn a_group_draws_its_switch_at_its_own_position() {
        let group_position = Vec3::new(-4.0, 0.5, 2.0);
        let mut group = Group::new(
            PointId::new(7),
            SchemaId::new(1),
            R3::new(group_position),
            Vec::<PointSet>::new(),
        );
        let groups = vec![group.clone()];
        let schemas = BTreeMap::from([(
            SchemaId::new(1),
            Schema::new([Color::ORANGE, Color::PURPLE]),
        )]);
        let style = GizmoStyle::default();
        let geometry = build_geometry(
            None,
            &groups,
            &schemas,
            None,
            false,
            AxisConstraint::default(),
            view(),
            style,
        );
        // A closed switch is one dot at the group's position: its rim and its
        // disc, both carrying the group's id as the switch.
        assert_eq!(geometry.shape_count, 2, "the switch's rim and disc");
        let rim = all_floats(&geometry, 0);
        let dot = all_floats(&geometry, 1);
        assert_eq!(
            &dot[0..3],
            &[group_position.x, group_position.y, group_position.z]
        );
        assert_eq!(dot[14], style.switch_radius, "the disc");
        assert_eq!(rim[14], style.switch_radius + 1.5, "its rim");
        for shape in 0..geometry.shape_count as usize {
            let texel = from_pick_id_le_bytes(&all_floats(&geometry, shape)[7..11]);
            assert_eq!(Hit::from_pick_id(texel), Hit::Switch(PointId::new(7)));
        }
        // The colour is the schema's, for the group of points it is current on.
        assert_eq!(
            &dot[3..6],
            &[Color::ORANGE.0[0], Color::ORANGE.0[1], Color::ORANGE.0[2]]
        );

        // Open, it is a ring around that place, so a point that stands in it —
        // a key point at the current time, say — still shows, and can still be
        // clicked, in its hole.
        group.open = true;
        group.current = Index::new(1);
        let groups = vec![group];
        let open = build_geometry(
            None,
            &groups,
            &schemas,
            None,
            false,
            AxisConstraint::default(),
            view(),
            style,
        );
        assert_eq!(open.shape_count, 1, "the ring alone");
        let ring = all_floats(&open, 0);
        assert_eq!(
            &ring[0..3],
            &[group_position.x, group_position.y, group_position.z]
        );
        assert_eq!(ring[14], style.switch_ring);
        assert!(
            ring[14] - ring[15] >= style.switch_ring_width,
            "a ring of that width"
        );
        assert!(
            ring[15] > style.switch_radius * 1.2,
            "with a hole in the middle"
        );
        // `Tab` turned it to the second group of points, and its colour.
        assert_eq!(
            &ring[3..6],
            &[Color::PURPLE.0[0], Color::PURPLE.0[1], Color::PURPLE.0[2]]
        );
    }

    #[test]
    fn an_open_group_draws_the_points_it_holds() {
        let held = Point::new(
            PointId::new(2),
            SchemaId::new(1),
            R3::new(Vec3::X),
            Vec::new(),
        );
        let groups = vec![Group::opened(
            PointId::new(9),
            SchemaId::new(1),
            R3::new(Vec3::ZERO),
            vec![PointSet::new(vec![held])],
        )];
        let schemas = BTreeMap::from([(SchemaId::new(1), Schema::new([Color::ORANGE]))]);
        let geometry = build_geometry(
            None,
            &groups,
            &schemas,
            None,
            false,
            AxisConstraint::default(),
            view(),
            GizmoStyle::default(),
        );
        // The switch's ring at the group's place, then the point it holds: its
        // rim and its disc, at its own position.
        assert_eq!(geometry.shape_count, 3);
        let rim = all_floats(&geometry, 1);
        assert_eq!(&rim[0..3], &[1.0, 0.0, 0.0]);
        let texel = from_pick_id_le_bytes(&rim[7..11]);
        assert_eq!(Hit::from_pick_id(texel), Hit::Point(PointId::new(2)));
    }

    /// The pick id a shape's vertex carries, back as the texel an ID texture
    /// would hold.
    fn from_pick_id_le_bytes(channels: &[f32]) -> u32 {
        let bytes = channels
            .iter()
            .map(|channel| (channel * 255.0).round() as u8)
            .collect::<Vec<_>>();
        u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]])
    }

    fn all_floats(geometry: &Geometry, shape: usize) -> Vec<f32> {
        let base = shape * 6 * VERTEX_STRIDE;
        geometry.vertices[base..base + VERTEX_STRIDE]
            .as_chunks::<4>()
            .0
            .iter()
            .map(|bytes| f32::from_le_bytes(*bytes))
            .collect()
    }

    #[test]
    fn r3_geometry_contains_point_data_and_outline() {
        let point = Point::new(
            PointId::new(1),
            SchemaId::new(1),
            R3::new(Vec3::X),
            vec![Controller::r3(Frame::identity(), R3::new(Vec3::X))],
        );
        let schemas = BTreeMap::from([(SchemaId::new(1), Schema::new([Color::ORANGE]))]);
        let geometry = build_geometry(
            Some(&point),
            &[],
            &schemas,
            Some(Hit::Point(point.id)),
            false,
            AxisConstraint::default(),
            view(),
            GizmoStyle::default(),
        );
        assert!(geometry.shape_count >= 3);
        assert_eq!(
            geometry.vertices.len(),
            geometry.shape_count as usize * 6 * VERTEX_STRIDE
        );
        assert!((0..geometry.shape_count as usize).any(|shape| {
            let (a, b, color) = first_vertex(&geometry, shape);
            a == Vec3::ZERO && b == Vec3::X && color == Color::ORANGE
        }));
    }

    #[test]
    fn r3_axis_rails_use_its_own_isometry_context() {
        let context = Frame::from_isometry(Isometry::from_rotation(Quat::from_axis_angle(
            Vec3::Z,
            std::f32::consts::FRAC_PI_2,
        )));
        let position = Vec3::new(2.0, 3.0, 0.0);
        let point = Point::new(
            PointId::new(2),
            SchemaId::new(1),
            R3::new(position),
            vec![Controller::r3(context, R3::new(Vec3::X))],
        );
        let schemas = BTreeMap::from([(SchemaId::new(1), Schema::new([Color::ORANGE]))]);
        let style = GizmoStyle::default();
        let geometry = build_geometry(
            Some(&point),
            &[],
            &schemas,
            Some(Hit::Point(point.id)),
            false,
            AxisConstraint::X,
            view(),
            style,
        );
        let direction = context.vector(Vec3::X).normalize_or_zero();
        let expected_a = position - direction * style.rail_length;
        let expected_b = position + direction * style.rail_length;
        assert!((0..geometry.shape_count as usize).any(|shape| {
            let (a, b, color) = first_vertex(&geometry, shape);
            (a - expected_a).length() < 1.0e-5
                && (b - expected_b).length() < 1.0e-5
                && color == Color::RED.with_alpha(0.55)
        }));
    }

    #[test]
    fn so3_arrow_and_decomposition_use_its_own_context() {
        let context = Quat::from_axis_angle(Vec3::X, 0.2) * Quat::from_axis_angle(Vec3::Y, 0.5);
        let delta = Quat::from_axis_angle(Vec3::Z, 0.4);
        let position = Vec3::new(2.0, 3.0, -1.0);
        let point = Point::new(
            PointId::new(2),
            SchemaId::new(1),
            R3::new(position),
            vec![Controller::so3(
                SO3Context::new(Mat3::from_quat(context), Vec3::Z, Mat3::IDENTITY),
                SO3::new(delta),
            )],
        );
        let schemas = BTreeMap::from([(SchemaId::new(1), Schema::new([Color::PURPLE]))]);
        let style = GizmoStyle::default();
        let geometry = build_geometry(
            Some(&point),
            &[],
            &schemas,
            Some(Hit::Point(point.id)),
            false,
            AxisConstraint::default(),
            view(),
            style,
        );
        let absolute = context * delta;
        let expected_tip = position + absolute * Vec3::Z * style.arrow_length;
        let wanted = twist_color(0.4);
        let found = (0..geometry.shape_count as usize).any(|shape| {
            let (a, b, color) = first_vertex(&geometry, shape);
            (a - position).length() < 1.0e-5
                && (b - expected_tip).length() < 1.0e-5
                && (color.0[0] - wanted.0[0]).abs() < 1.0e-5
                && (color.0[1] - wanted.0[1]).abs() < 1.0e-5
                && (color.0[2] - wanted.0[2]).abs() < 1.0e-5
        });
        assert!(found, "a tip segment with the twist colour");
    }

    #[test]
    fn so3_geometry_is_nonempty_and_vertex_aligned() {
        let mut point = Point::new(
            PointId::new(2),
            SchemaId::new(1),
            R3::new(Vec3::ZERO),
            vec![Controller::so3(
                SO3Context::new(Mat3::IDENTITY, Vec3::Z, Mat3::IDENTITY),
                SO3::new(Quat::from_axis_angle(Vec3::Y, 0.4)),
            )],
        );
        point.current_controller = Index::new(0);
        let schemas = BTreeMap::from([(SchemaId::new(1), Schema::new([Color::PURPLE]))]);
        let geometry: Geometry = build_geometry(
            Some(&point),
            &[],
            &schemas,
            Some(Hit::Point(point.id)),
            false,
            AxisConstraint::default(),
            view(),
            GizmoStyle::default(),
        );
        assert!(geometry.shape_count > 72);
        assert_eq!(geometry.vertices.len() % VERTEX_STRIDE, 0);
        let rotation = Quat::from_axis_angle(Vec3::Y, 0.4);
        let expected_tip = rotation * Vec3::Z * GizmoStyle::default().arrow_length;
        assert!((0..geometry.shape_count as usize).any(|shape| {
            let (a, b, color) = first_vertex(&geometry, shape);
            a == Vec3::ZERO && (b - expected_tip).length() < 1.0e-5 && color == Color::WHITE
        }));
    }

    /// A point carrying one R1 controller, snapped, with the schema colour
    /// `Color::GREEN` — and the shapes it is drawn as.
    fn r1_clock(value: f32) -> (Vec3, GizmoStyle, Geometry) {
        let position = Vec3::new(1.0, 2.0, -0.5);
        let mut point = Point::new(
            PointId::new(3),
            SchemaId::new(1),
            R3::new(position),
            vec![Controller::r1(R1Context::new(10.0, 20.0), R1::new(value))],
        );
        point.current_controller = Index::new(0);
        let schemas = BTreeMap::from([(SchemaId::new(1), Schema::new([Color::GREEN]))]);
        let style = GizmoStyle::default();
        let geometry = build_geometry(
            Some(&point),
            &[],
            &schemas,
            Some(Hit::Point(point.id)),
            false,
            AxisConstraint::default(),
            view(),
            style,
        );
        (position, style, geometry)
    }

    /// Whether some shape is a segment from `a` to `b` in `color`, to within
    /// the rounding of a hand's trigonometry.
    fn has_segment(geometry: &Geometry, a: Vec3, b: Vec3, color: Color) -> bool {
        (0..geometry.shape_count as usize).any(|shape| {
            let (from, to, found) = first_vertex(geometry, shape);
            from.distance(a) < 1.0e-5 && to.distance(b) < 1.0e-5 && found == color
        })
    }

    #[test]
    fn an_r1_is_drawn_as_a_clock_over_its_interval() {
        let camera = ViewCamera::from_view(view());
        let (position, style, geometry) = r1_clock(12.5);
        let radius = style.clock_radius;

        // A quarter of the way through the interval is three o'clock: the hand
        // points along the camera's own right, in the camera's plane.
        assert!(
            has_segment(
                &geometry,
                position,
                position + camera.right * radius,
                Color::GREEN
            ),
            "the hand, at a quarter of the interval"
        );
        // Twelve o'clock is where the interval starts, and it is ticked.
        let dial = Color::new(0.42, 0.46, 0.55, 1.0);
        assert!(
            has_segment(
                &geometry,
                position + camera.up * radius * 0.8,
                position + camera.up * radius * 1.2,
                dial
            ),
            "the tick at the start of the interval"
        );
        // The dial is a whole circle of round-capped segments, and every shape
        // is the point's own: the clock is drawn, not picked.
        assert!(geometry.shape_count > 72);
        for shape in 0..geometry.shape_count as usize {
            let texel = from_pick_id_le_bytes(&all_floats(&geometry, shape)[7..11]);
            assert_eq!(Hit::from_pick_id(texel), Hit::Point(PointId::new(3)));
        }

        // The bottom of the interval is twelve o'clock, a half is six, a
        // quarter is three — and outside the interval the hand stays at the
        // nearer end.
        for (value, expected) in [
            (10.0, camera.up),
            (20.0, camera.up),
            (15.0, -camera.up),
            (17.5, -camera.right),
            (9.0, camera.up),
            (21.0, camera.up),
        ] {
            let (position, style, geometry) = r1_clock(value);
            let tip = position + expected * style.clock_radius;
            assert!(
                has_segment(&geometry, position, tip, Color::GREEN),
                "value {value} points at {expected:?}"
            );
        }
    }

    #[test]
    fn an_r1_clock_is_drawn_only_for_the_snapped_point() {
        let point = Point::new(
            PointId::new(3),
            SchemaId::new(1),
            R3::new(Vec3::ZERO),
            vec![Controller::r1(R1Context::new(0.0, 1.0), R1::new(0.5))],
        );
        let schemas = BTreeMap::from([(SchemaId::new(1), Schema::new([Color::GREEN]))]);
        let geometry = build_geometry(
            Some(&point),
            &[],
            &schemas,
            None,
            false,
            AxisConstraint::default(),
            view(),
            GizmoStyle::default(),
        );
        assert_eq!(geometry.shape_count, 2, "the handle's rim and its disc");
    }
}
