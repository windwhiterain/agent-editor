//! CPU-side gizmo geometry generation from SPEC controller state.

use std::collections::BTreeMap;

use glam::{Quat, Vec3};

use crate::controller::{
    AxisConstraint, Color, DataEnum, Group, GroupId, GroupSchema, R3, SO3, SO3Context, SchemaId,
    wrap_angle,
};
use crate::geometry::GeometryBuilder;
use crate::isometry::{Frame, rotation_from_to};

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
    pub pick_radius: f32,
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
            pick_radius: 4.0,
        }
    }
}

#[derive(Clone, Copy)]
struct RenderState {
    snapped: Option<GroupId>,
    dragging: bool,
    axes: AxisConstraint,
    scale: f32,
    style: GizmoStyle,
}

/// Builds all gizmo geometry for one frame.
pub fn build_geometry(
    root: Option<&Group>,
    schemas: &BTreeMap<SchemaId, GroupSchema>,
    snapped: Option<GroupId>,
    dragging: bool,
    axes: AxisConstraint,
    viewport_height: u32,
    style: GizmoStyle,
) -> crate::geometry::Geometry {
    let mut builder = GeometryBuilder::default();
    let state = RenderState {
        snapped,
        dragging,
        axes,
        scale: viewport_height.max(1) as f32 / style.reference_height.max(1.0),
        style,
    };
    if let Some(root) = root {
        visit_group(root, &state, schemas, &mut builder);
    }
    builder.finish()
}

fn visit_group(
    group: &Group,
    state: &RenderState,
    schemas: &BTreeMap<SchemaId, GroupSchema>,
    builder: &mut GeometryBuilder,
) {
    let position = group.position.translation;
    let id = group.id.0;
    let color = schemas
        .get(&group.schema)
        .map(|schema| schema.color(group.current_controller))
        .unwrap_or(Color::WHITE);
    let snapped = state.snapped == Some(group.id);
    let scale = state.scale;
    let style = state.style;

    if snapped && let Some(controller) = group.current_controller() {
        match controller.data {
            DataEnum::R3 { context, data } => {
                render_r3(builder, context, data, position, color, state, id)
            }
            DataEnum::SO3 { context, data } => {
                render_so3(builder, context, data, position, state, id)
            }
        }
    }

    builder.handle(position, style.point_radius * scale, color, id);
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
            id,
        );
    }

    for child in &group.children {
        visit_group(child, state, schemas, builder);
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
    use crate::controller::{Controller, GroupId, Index, R3, SO3, SO3Context, SchemaId};
    use crate::geometry::{Geometry, VERTEX_STRIDE};
    use crate::isometry::Isometry;
    use glam::Mat3;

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
    fn r3_geometry_contains_point_data_and_outline() {
        let group = Group::new(
            GroupId::new(1),
            SchemaId::new(1),
            R3::new(Vec3::X),
            vec![Controller::r3(Frame::identity(), R3::new(Vec3::X))],
        );
        let schemas = BTreeMap::from([(SchemaId::new(1), GroupSchema::new([Color::ORANGE]))]);
        let geometry = build_geometry(
            Some(&group),
            &schemas,
            Some(group.id),
            false,
            AxisConstraint::default(),
            720,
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
        let group = Group::new(
            GroupId::new(2),
            SchemaId::new(1),
            R3::new(position),
            vec![Controller::r3(context, R3::new(Vec3::X))],
        );
        let schemas = BTreeMap::from([(SchemaId::new(1), GroupSchema::new([Color::ORANGE]))]);
        let style = GizmoStyle::default();
        let geometry = build_geometry(
            Some(&group),
            &schemas,
            Some(group.id),
            false,
            AxisConstraint::X,
            720,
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
        let group = Group::new(
            GroupId::new(2),
            SchemaId::new(1),
            R3::new(position),
            vec![Controller::so3(
                SO3Context::new(Mat3::from_quat(context), Vec3::Z, Mat3::IDENTITY),
                SO3::new(delta),
            )],
        );
        let schemas = BTreeMap::from([(SchemaId::new(1), GroupSchema::new([Color::PURPLE]))]);
        let style = GizmoStyle::default();
        let geometry = build_geometry(
            Some(&group),
            &schemas,
            Some(group.id),
            false,
            AxisConstraint::default(),
            720,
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
        let mut group = Group::new(
            GroupId::new(2),
            SchemaId::new(1),
            R3::new(Vec3::ZERO),
            vec![Controller::so3(
                SO3Context::new(Mat3::IDENTITY, Vec3::Z, Mat3::IDENTITY),
                SO3::new(Quat::from_axis_angle(Vec3::Y, 0.4)),
            )],
        );
        group.current_controller = Index::new(0);
        let schemas = BTreeMap::from([(SchemaId::new(1), GroupSchema::new([Color::PURPLE]))]);
        let geometry: Geometry = build_geometry(
            Some(&group),
            &schemas,
            Some(group.id),
            false,
            AxisConstraint::default(),
            720,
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
}
