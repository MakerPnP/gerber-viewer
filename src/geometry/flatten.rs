//! Conversion of curves into straight line segments.
//!
//! All vertices of a flattened curve are on the curve, so the flattened curve is never further away from the real curve
//! than the requested tolerance.

use std::f64::consts::PI;

use nalgebra::{Point2, Vector2};

use crate::objects::{ArcGeometry, Contour, ContourSegment};

const MIN_CIRCLE_SEGMENTS: usize = 8;
const MAX_CIRCLE_SEGMENTS: usize = 1 << 14;

/// The number of segments required for a full circle, always a multiple of 4.
///
/// Being a multiple of 4 ensures the bounding box of a flattened circle is exact.
pub(crate) fn circle_segments(radius: f64, tolerance: f64) -> usize {
    if !(tolerance > 0.0 && tolerance < radius) {
        return MIN_CIRCLE_SEGMENTS;
    }
    let step = 2.0 * (1.0 - tolerance / radius).acos();
    let segments = (2.0 * PI / step).ceil() as usize;

    segments
        .clamp(MIN_CIRCLE_SEGMENTS, MAX_CIRCLE_SEGMENTS)
        .next_multiple_of(4)
}

/// Direction of the vertex at `index`, exact for the axis-aligned vertices.
fn unit_vertex(index: i64, segments: usize) -> Vector2<f64> {
    let segments = segments as i64;
    let index = index.rem_euclid(segments);

    let quarter = segments / 4;
    if index % quarter == 0 {
        return match index / quarter {
            0 => Vector2::new(1.0, 0.0),
            1 => Vector2::new(0.0, 1.0),
            2 => Vector2::new(-1.0, 0.0),
            _ => Vector2::new(0.0, -1.0),
        };
    }
    let (sin, cos) = (2.0 * PI * index as f64 / segments as f64).sin_cos();
    Vector2::new(cos, sin)
}

/// Counter-clockwise, vertices are relative to the circle's center.
pub(crate) fn flatten_circle(radius: f64, tolerance: f64) -> Vec<Vector2<f64>> {
    let segments = circle_segments(radius, tolerance);
    (0..segments as i64)
        .map(|index| unit_vertex(index, segments) * radius)
        .collect()
}

/// Returns the vertices *between* the start and end of an arc; the start and end are NOT included.
///
/// The vertices are always a subset of those returned by [`flatten_circle`], thus arcs which share the same center and
/// radius have identical vertices where they overlap, no matter where they start and end.
///
/// Vertices are relative to the arc's center.
pub(crate) fn flatten_arc_interior(
    radius: f64,
    start_angle: f64,
    sweep_angle: f64,
    tolerance: f64,
) -> Vec<Vector2<f64>> {
    // avoids creating vertices that are practically the same as the start and end vertices.
    const EPSILON: f64 = 1e-6;

    let segments = circle_segments(radius, tolerance);
    let step = 2.0 * PI / segments as f64;

    let start = start_angle / step;
    let end = (start_angle + sweep_angle) / step;

    let first = (start.min(end) + EPSILON).ceil() as i64;
    let last = (start.max(end) - EPSILON).floor() as i64;

    let vertices = (first..=last).map(|index| unit_vertex(index, segments) * radius);

    match sweep_angle >= 0.0 {
        true => vertices.collect(),
        false => vertices.rev().collect(),
    }
}

/// Returns the vertices of a closed contour, the first vertex is not repeated at the end.
pub(crate) fn flatten_contour(contour: &Contour, tolerance: f64) -> Vec<Point2<f64>> {
    let mut vertices = Vec::with_capacity(contour.segments.len() + 1);
    vertices.push(contour.start);

    for segment in &contour.segments {
        if let ContourSegment::Arc {
            arc,
            end,
        } = segment
        {
            flatten_contour_arc(&mut vertices, arc, *end, tolerance);
        }
        vertices.push(segment.end());
    }

    if vertices.len() > 1 && vertices.first() == vertices.last() {
        vertices.pop();
    }

    vertices
}

fn flatten_contour_arc(vertices: &mut Vec<Point2<f64>>, arc: &ArcGeometry, end: Point2<f64>, tolerance: f64) {
    if arc.is_full_circle() {
        let sweep = 2.0 * PI;
        vertices.extend(
            flatten_arc_interior(arc.radius, arc.start_angle, sweep, tolerance)
                .into_iter()
                .map(|vertex| arc.center + vertex),
        );
        return;
    }

    // Due to the resolution of the coordinates the distances from the center to the start and to the end are rarely
    // identical, blend between them so that there's no step at the end of the arc.
    let to_end = end - arc.center;
    let end_radius = to_end.x.hypot(to_end.y);
    let interior = flatten_arc_interior(arc.radius, arc.start_angle, arc.sweep_angle, tolerance);
    let count = interior.len();

    vertices.extend(
        interior
            .into_iter()
            .enumerate()
            .map(|(index, vertex)| {
                let progress = (index + 1) as f64 / (count + 1) as f64;
                let radius = arc.radius + (end_radius - arc.radius) * progress;
                arc.center + vertex * (radius / arc.radius)
            }),
    );
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use rstest::rstest;

    use super::*;

    #[rstest]
    #[case(0.05, 0.001)]
    #[case(1.0, 0.001)]
    #[case(100.0, 0.001)]
    #[case(100.0, 0.1)]
    fn test_flattened_circle_is_within_tolerance(#[case] radius: f64, #[case] tolerance: f64) {
        let vertices = flatten_circle(radius, tolerance);

        for (index, vertex) in vertices.iter().enumerate() {
            let next = vertices[(index + 1) % vertices.len()];
            let middle = (vertex + next) / 2.0;
            let deviation = radius - middle.x.hypot(middle.y);

            assert!((vertex.x.hypot(vertex.y) - radius).abs() < 1e-9);
            assert!(deviation <= tolerance * 1.000001, "deviation: {}", deviation);
        }
    }

    #[test]
    fn test_arc_interior_direction_and_exclusion_of_endpoints() {
        let ccw = flatten_arc_interior(1.0, 0.0, FRAC_PI_2, 0.01);
        let cw = flatten_arc_interior(1.0, FRAC_PI_2, -FRAC_PI_2, 0.01);

        assert!(!ccw.is_empty());
        assert!(!ccw.contains(&Vector2::new(1.0, 0.0)));
        assert!(!ccw.contains(&Vector2::new(0.0, 1.0)));

        let reversed: Vec<_> = cw.into_iter().rev().collect();
        assert_eq!(ccw, reversed);
    }

    #[test]
    fn test_degenerate_radius() {
        assert_eq!(circle_segments(0.0, 0.001), MIN_CIRCLE_SEGMENTS);
        assert_eq!(circle_segments(f64::NAN, 0.001), MIN_CIRCLE_SEGMENTS);
    }
}
