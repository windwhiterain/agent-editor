//! CPU-side geometry for the editor's render graph.
//!
//! Every primitive is a screen-space quad that the vertex shader expands around
//! a world-space anchor: a capsule for a segment, a disc or ring for a point.
//! Widths and radii are in pixels, so handles keep a constant on-screen size
//! and points are round from every angle.

use glam::Vec3;

use crate::controller::Color;
use crate::picking::encode_id;

/// Bytes per vertex: position 3, colour 4, pick id 4, other end 3, size 2,
/// corner 2, kind 1.
pub const VERTEX_STRIDE: usize = 19 * std::mem::size_of::<f32>();

/// Vertices per primitive: two triangles.
pub const VERTICES_PER_SHAPE: u32 = 6;

const KIND_SEGMENT: f32 = 0.0;
const KIND_POINT: f32 = 1.0;

/// The points, rings, and segments of one frame, ready for the vertex buffer.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Geometry {
    pub vertices: Vec<u8>,
    /// Number of primitives (quads), not vertices.
    pub shape_count: u32,
}

impl Geometry {
    pub fn is_empty(&self) -> bool {
        self.shape_count == 0
    }

    pub fn vertex_count(&self) -> u32 {
        self.shape_count.saturating_mul(VERTICES_PER_SHAPE)
    }
}

#[derive(Clone, Debug, Default)]
pub struct GeometryBuilder {
    vertices: Vec<u8>,
    shape_count: u32,
}

impl GeometryBuilder {
    /// Adds a round-capped segment `width_px` pixels wide.
    pub fn segment(&mut self, a: Vec3, b: Vec3, color: Color, id: u32, width_px: f32) {
        let size = [width_px * 0.5, 0.0];
        // `corner.x` is the side, `corner.y` selects which end the vertex sits on.
        for (position, other, corner) in [
            (a, b, [-1.0, 0.0]),
            (a, b, [1.0, 0.0]),
            (b, a, [-1.0, 1.0]),
            (a, b, [1.0, 0.0]),
            (b, a, [1.0, 1.0]),
            (b, a, [-1.0, 1.0]),
        ] {
            push_vertex(
                &mut self.vertices,
                position,
                color,
                id,
                other,
                size,
                corner,
                KIND_SEGMENT,
            );
        }
        self.shape_count = self.shape_count.saturating_add(1);
    }

    /// Adds a straight run of round-capped segments through `points`.
    pub fn polyline(&mut self, points: &[Vec3], color: Color, id: u32, width_px: f32) {
        for pair in points.windows(2) {
            self.segment(pair[0], pair[1], color, id, width_px);
        }
    }

    /// Adds a circular arc around `center` in the plane spanned by the
    /// orthonormal `u` and `v`, from `start` to `end` radians.
    #[allow(clippy::too_many_arguments)]
    pub fn arc(
        &mut self,
        center: Vec3,
        u: Vec3,
        v: Vec3,
        radius: f32,
        start: f32,
        end: f32,
        color: Color,
        id: u32,
        width_px: f32,
    ) {
        let span = end - start;
        if span.abs() < f32::EPSILON {
            return;
        }
        let steps = ((span.abs() / (std::f32::consts::TAU / 72.0)).ceil() as usize).clamp(1, 144);
        let mut previous = center + (u * start.cos() + v * start.sin()) * radius;
        for step in 1..=steps {
            let angle = start + span * step as f32 / steps as f32;
            let next = center + (u * angle.cos() + v * angle.sin()) * radius;
            self.segment(previous, next, color, id, width_px);
            previous = next;
        }
    }

    /// Adds a filled round point of `radius_px` pixels.
    pub fn point(&mut self, center: Vec3, radius_px: f32, color: Color, id: u32) {
        self.shape(center, radius_px, 0.0, color, id);
    }

    /// Adds a round ring with the given outer radius and thickness in pixels.
    pub fn ring(&mut self, center: Vec3, radius_px: f32, thickness_px: f32, color: Color, id: u32) {
        self.shape(
            center,
            radius_px,
            (radius_px - thickness_px).max(0.0),
            color,
            id,
        );
    }

    /// Adds a round handle: a filled point with a dark rim that separates it
    /// from whatever it overlaps.
    pub fn handle(&mut self, center: Vec3, radius_px: f32, color: Color, id: u32) {
        self.ring(
            center,
            radius_px + 1.5,
            1.5,
            Color::new(0.02, 0.025, 0.04, 1.0),
            id,
        );
        self.point(center, radius_px, color, id);
    }

    fn shape(&mut self, center: Vec3, radius_px: f32, inner_px: f32, color: Color, id: u32) {
        let size = [radius_px, inner_px];
        for corner in [
            [-1.0, -1.0],
            [1.0, -1.0],
            [-1.0, 1.0],
            [1.0, -1.0],
            [1.0, 1.0],
            [-1.0, 1.0],
        ] {
            push_vertex(
                &mut self.vertices,
                center,
                color,
                id,
                center,
                size,
                corner,
                KIND_POINT,
            );
        }
        self.shape_count = self.shape_count.saturating_add(1);
    }

    pub fn finish(self) -> Geometry {
        Geometry {
            vertices: self.vertices,
            shape_count: self.shape_count,
        }
    }
}

#[allow(clippy::too_many_arguments)]
fn push_vertex(
    bytes: &mut Vec<u8>,
    position: Vec3,
    color: Color,
    id: u32,
    other: Vec3,
    size: [f32; 2],
    corner: [f32; 2],
    kind: f32,
) {
    for value in [position.x, position.y, position.z] {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    for value in color.to_array() {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    for value in encode_id(id) {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    for value in [other.x, other.y, other.z] {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
    for value in size.into_iter().chain(corner).chain([kind]) {
        bytes.extend_from_slice(&value.to_le_bytes());
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vertex_layout_matches_wgsl_stride() {
        let mut builder = GeometryBuilder::default();
        builder.point(Vec3::ZERO, 5.0, Color::RED, 7);
        builder.segment(Vec3::ZERO, Vec3::Z, Color::BLUE, 7, 2.0);
        let geometry = builder.finish();
        assert_eq!(geometry.shape_count, 2);
        assert_eq!(geometry.vertex_count(), 12);
        assert_eq!(geometry.vertices.len(), 12 * VERTEX_STRIDE);
    }

    #[test]
    fn rings_keep_their_outer_radius() {
        let mut builder = GeometryBuilder::default();
        builder.ring(Vec3::ZERO, 10.0, 2.0, Color::WHITE, 1);
        let geometry = builder.finish();
        let floats = geometry
            .vertices
            .as_chunks::<4>()
            .0
            .iter()
            .map(|bytes| f32::from_le_bytes(*bytes))
            .collect::<Vec<_>>();
        // `size` sits after position (3), colour (4), pick id (4), other end (3).
        let offset = 14;
        assert_eq!(&floats[offset..offset + 2], &[10.0, 8.0]);
    }

    #[test]
    fn arcs_are_made_of_round_capped_segments() {
        let mut builder = GeometryBuilder::default();
        builder.arc(
            Vec3::ZERO,
            Vec3::X,
            Vec3::Y,
            1.0,
            0.0,
            std::f32::consts::TAU,
            Color::WHITE,
            1,
            2.0,
        );
        let geometry = builder.finish();
        assert_eq!(geometry.shape_count, 72);
        assert_eq!(geometry.vertices.len(), 72 * 6 * VERTEX_STRIDE);
    }

    #[test]
    fn degenerate_arcs_add_nothing() {
        let mut builder = GeometryBuilder::default();
        builder.arc(
            Vec3::ZERO,
            Vec3::X,
            Vec3::Y,
            1.0,
            0.3,
            0.3,
            Color::WHITE,
            1,
            2.0,
        );
        assert!(builder.finish().is_empty());
    }
}
