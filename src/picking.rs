//! Group-ID encoding and CPU-side nearest-ID search over a picked texture region.

use crate::protocol::PickRegion;

/// Encodes a group ID for the vertex shader as normalized little-endian bytes.
pub fn encode_id(id: u32) -> [f32; 4] {
    encode_id_bytes(id).map(|byte| f32::from(byte) / 255.0)
}

/// Encodes a group ID exactly as it appears in an RGBA8 ID texture.
pub const fn encode_id_bytes(id: u32) -> [u8; 4] {
    id.to_le_bytes()
}

/// Decodes a group ID from an RGBA8 ID-texture pixel.
pub const fn decode_id(bytes: [u8; 4]) -> u32 {
    u32::from_le_bytes(bytes)
}

/// Returns the nearest non-zero group ID to `(x, y)` inside a square kernel.
///
/// `region` may already be clipped to the texture. Distances use absolute
/// texture coordinates, and malformed or truncated readback is treated as a
/// miss. Search cost depends only on the kernel area, never on group count.
pub fn nearest_in_region(region: &PickRegion, x: u32, y: u32, radius: u32) -> Option<u32> {
    if region.is_empty() {
        return None;
    }
    let expected = (region.width as usize)
        .checked_mul(region.height as usize)?
        .checked_mul(4)?;
    if region.rgba8.len() < expected {
        return None;
    }

    let radius_squared = u64::from(radius).saturating_mul(u64::from(radius));
    let mut best: Option<(u64, u32)> = None;
    for row in 0..region.height {
        for column in 0..region.width {
            let pixel_x = region.x.saturating_add(column);
            let pixel_y = region.y.saturating_add(row);
            let distance =
                u64::from(pixel_x.abs_diff(x)).pow(2) + u64::from(pixel_y.abs_diff(y)).pow(2);
            if distance > radius_squared {
                continue;
            }
            let start = (row as usize * region.width as usize + column as usize) * 4;
            let id = decode_id([
                region.rgba8[start],
                region.rgba8[start + 1],
                region.rgba8[start + 2],
                region.rgba8[start + 3],
            ]);
            if id == 0 {
                continue;
            }
            if best.is_none_or(|(best_distance, _)| distance < best_distance) {
                best = Some((distance, id));
            }
        }
    }
    best.map(|(_, id)| id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ids_round_trip_through_rgba_bytes() {
        for id in [0, 1, 255, 256, 0x123456, 0xffff_ffff] {
            assert_eq!(decode_id(encode_id_bytes(id)), id);
            let bytes = encode_id(id).map(|channel| (channel * 255.0).round() as u8);
            assert_eq!(decode_id(bytes), id);
        }
    }

    #[test]
    fn nearest_nonzero_id_wins() {
        let region = PickRegion {
            x: 10,
            y: 20,
            width: 3,
            height: 3,
            rgba8: vec![
                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 7, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                0, 0, 0, 0, 9, 0, 0, 0,
            ],
        };
        assert_eq!(nearest_in_region(&region, 11, 21, 1), Some(7));
        assert_eq!(nearest_in_region(&region, 10, 21, 0), None);
    }

    #[test]
    fn truncated_readback_is_a_miss() {
        let region = PickRegion {
            x: 0,
            y: 0,
            width: 2,
            height: 1,
            rgba8: vec![1, 0, 0, 0],
        };
        assert_eq!(nearest_in_region(&region, 0, 0, 1), None);
    }
}
