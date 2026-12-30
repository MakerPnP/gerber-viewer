//! Find out how an image was created, e.g. which gerber commands affected a position on the film.

use std::fmt::{Debug, Formatter};
use std::ops::{BitOr, BitOrAssign};
use std::sync::{Arc, OnceLock};

use gerber_types::{Polarity, Unit};
use nalgebra::{Point2, Vector2};

use crate::geometry::BoundingBox;
use crate::image::{GerberImage, ImageShape, ObjectImager};
use crate::objects::{ApertureTransformation, GraphicalObject, ObjectShape, ObjectSource};
use crate::types::Exposure;

/// See section 2.3 of the gerber spec (2024.05)
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ObjectKind {
    /// An aperture that was flashed (D03)
    Flash,
    /// A straight line (D01), which the gerber spec calls a 'draw'
    Line,
    /// A curved line (D01)
    Arc,
    /// A filled area (G36/G37)
    Region,
}

/// Any combination of [`ObjectKind`]s, e.g. `ObjectKinds::LINES | ObjectKinds::ARCS`
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct ObjectKinds(u8);

impl ObjectKinds {
    pub const NONE: Self = Self(0);
    pub const FLASHES: Self = Self::from_kind(ObjectKind::Flash);
    pub const LINES: Self = Self::from_kind(ObjectKind::Line);
    pub const ARCS: Self = Self::from_kind(ObjectKind::Arc);
    pub const REGIONS: Self = Self::from_kind(ObjectKind::Region);
    pub const ALL: Self = Self(Self::FLASHES.0 | Self::LINES.0 | Self::ARCS.0 | Self::REGIONS.0);

    const fn from_kind(kind: ObjectKind) -> Self {
        Self(1 << kind as u8)
    }

    pub const fn contains(self, kind: ObjectKind) -> bool {
        self.0 & Self::from_kind(kind).0 != 0
    }

    /// Add or remove a kind.
    pub fn set(&mut self, kind: ObjectKind, is_included: bool) {
        match is_included {
            true => self.0 |= Self::from_kind(kind).0,
            false => self.0 &= !Self::from_kind(kind).0,
        }
    }
}

impl Default for ObjectKinds {
    fn default() -> Self {
        Self::ALL
    }
}

impl From<ObjectKind> for ObjectKinds {
    fn from(kind: ObjectKind) -> Self {
        Self::from_kind(kind)
    }
}

impl BitOr for ObjectKinds {
    type Output = Self;

    fn bitor(self, other: Self) -> Self {
        Self(self.0 | other.0)
    }
}

impl BitOrAssign for ObjectKinds {
    fn bitor_assign(&mut self, other: Self) {
        *self = *self | other;
    }
}

impl Debug for ObjectKinds {
    fn fmt(&self, f: &mut Formatter<'_>) -> std::fmt::Result {
        let kinds = [ObjectKind::Flash, ObjectKind::Line, ObjectKind::Arc, ObjectKind::Region];
        f.debug_set()
            .entries(
                kinds
                    .into_iter()
                    .filter(|kind| self.contains(*kind)),
            )
            .finish()
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum PolarityFilter {
    #[default]
    All,
    /// Only objects which draw
    Dark,
    /// Only objects which clear
    Clear,
}

impl PolarityFilter {
    pub fn matches(self, polarity: Polarity) -> bool {
        match self {
            PolarityFilter::All => true,
            PolarityFilter::Dark => polarity == Polarity::Dark,
            PolarityFilter::Clear => polarity == Polarity::Clear,
        }
    }
}

/// How precise [`GerberLayer::objects_at`](crate::GerberLayer::objects_at) is.
///
/// Use the same rules for searching as for drawing, so that users can find the things they can see.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct HitTest {
    /// Objects that are thinner than this are treated as if they have this width, so that they're easier to find. In gerber
    /// units.
    ///
    /// When using egui see `GerberRenderer::points_to_gerber_units`.
    pub minimum_width: f64,
    /// Include [zero-size objects](GerberObject::is_zero_size), but not the clear ones since those are never visible.
    ///
    /// They have no area, so this also needs a minimum width.
    pub include_zero_size: bool,
}

impl HitTest {
    /// Only find objects that affect the position on the film.
    pub const EXACT: Self = Self {
        minimum_width: 0.0,
        include_zero_size: false,
    };
}

/// The definition of an object. Coordinates and sizes are in gerber units, with all transformations applied.
#[derive(Debug, Clone, PartialEq)]
pub enum ObjectDetails {
    Flash {
        position: Point2<f64>,
        /// Includes the transformations of the blocks it's part of.
        transformation: ApertureTransformation,
    },
    Line {
        start: Point2<f64>,
        end: Point2<f64>,
        /// Perpendicular to the line. When it's drawn using a rectangular aperture this depends on the direction of the line.
        width: f64,
    },
    Arc {
        start: Point2<f64>,
        end: Point2<f64>,
        center: Point2<f64>,
        radius: f64,
        /// in degrees, positive = counter-clockwise. +/-360 = full circle
        sweep_angle: f64,
        /// When it's drawn using a rectangular aperture the width isn't constant, this is the diagonal of the aperture.
        width: f64,
    },
    Region {
        contour_count: usize,
    },
}

/// A primitive of an aperture macro, see [`GerberObject::macro_primitives_at`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MacroPrimitive {
    /// The index in [`ApertureMacro::content`](gerber_types::ApertureMacro)
    pub content_index: usize,
    /// true = exposure on. When it's off the primitive makes a hole in the preceding primitives of the *same* macro.
    pub exposure: bool,
}

/// Something that was drawn on, or cleared from, the film. See [`GerberLayer::objects`](crate::GerberLayer::objects).
///
/// Objects in block apertures and step-repeat blocks result in a separate object for each copy.
#[derive(Debug, Clone)]
pub struct GerberObject {
    index: usize,
    object: GraphicalObject,
    bounding_box: BoundingBox,
    imager: Arc<ObjectImager>,
    /// Created when needed
    image: OnceLock<Arc<GerberImage>>,
}

pub(crate) fn create_gerber_objects(
    objects: Vec<GraphicalObject>,
    unit: Unit,
    curve_tolerance: f64,
) -> Arc<[GerberObject]> {
    let imager = Arc::new(ObjectImager::new(&objects, unit, curve_tolerance));

    objects
        .into_iter()
        .enumerate()
        .map(|(index, object)| GerberObject {
            index,
            bounding_box: object.bounding_box(curve_tolerance),
            object,
            imager: imager.clone(),
            image: OnceLock::new(),
        })
        .collect()
}

impl GerberObject {
    /// The position in the drawing order, i.e. the index in [`GerberLayer::objects`](crate::GerberLayer::objects).
    pub fn index(&self) -> usize {
        self.index
    }

    pub fn kind(&self) -> ObjectKind {
        match &self.object.shape {
            ObjectShape::Flash(_) => ObjectKind::Flash,
            ObjectShape::Draw(_) => ObjectKind::Line,
            ObjectShape::Arc(_) => ObjectKind::Arc,
            ObjectShape::Region(_) => ObjectKind::Region,
        }
    }

    /// Dark objects draw, clear objects erase. Takes the polarity of block apertures into account.
    pub fn polarity(&self) -> Polarity {
        self.object.polarity
    }

    fn source(&self) -> &ObjectSource {
        &self.object.source
    }

    /// The index, in [`GerberLayer::commands`](crate::GerberLayer::commands), of the command that created the object.
    ///
    /// For regions this is the command which started the region.
    pub fn command_index(&self) -> usize {
        self.source().command_index
    }

    /// The indexes of the commands that created this copy of the object, innermost first.
    ///
    /// Each one either flashed a block aperture or opened a step-repeat block. Empty if the object isn't part of a block.
    pub fn block_command_indexes(&self) -> &[usize] {
        &self.source().placed_by
    }

    /// The D-code of the aperture, see [`GerberLayer::aperture`](crate::GerberLayer::aperture). Regions don't have one.
    pub fn aperture_code(&self) -> Option<i32> {
        self.source().aperture_code
    }

    pub fn details(&self) -> ObjectDetails {
        let transform = &self.object.transform;

        match &self.object.shape {
            ObjectShape::Flash(_) => ObjectDetails::Flash {
                position: Point2::from(*transform.translation()),
                transformation: self.source().transformation,
            },
            ObjectShape::Draw(draw) => {
                let draw = draw.transformed(transform);
                ObjectDetails::Line {
                    start: draw.start,
                    end: draw.end,
                    width: draw
                        .pen
                        .line_width(draw.end - draw.start),
                }
            }
            ObjectShape::Arc(stroke) => {
                let stroke = stroke.transformed(transform);
                let arc = stroke.arc;
                let position = |angle: f64| arc.center + Vector2::new(angle.cos(), angle.sin()) * arc.radius;

                ObjectDetails::Arc {
                    start: position(arc.start_angle),
                    end: position(arc.end_angle()),
                    center: arc.center,
                    radius: arc.radius,
                    sweep_angle: arc.turn_angle().to_degrees(),
                    width: stroke.pen.largest_width(),
                }
            }
            ObjectShape::Region(contours) => ObjectDetails::Region {
                contour_count: contours.len(),
            },
        }
    }

    pub fn bounding_box(&self) -> &BoundingBox {
        &self.bounding_box
    }

    /// The entire area that was drawn or cleared by the object, even if other objects changed it afterwards.
    pub fn image(&self) -> &GerberImage {
        if let Some(image) = self.image.get() {
            return image;
        }

        // Must not be created inside `get_or_init`, for the same reason as `GerberImage::mesh`.
        let image = Arc::new(self.imager.object_image(&self.object));
        self.image.get_or_init(|| image)
    }

    /// Returns true if the object drew, or cleared, the position. i.e. not when it's in a hole.
    pub fn contains(&self, position: Point2<f64>) -> bool {
        // avoids creating the image of every object
        self.bounding_box.contains(position) && self.image().contains(position)
    }

    /// Returns true if the object was drawn using a circle aperture that has a diameter of zero.
    ///
    /// Spec 4.3.3 "Zero-size objects do not affect the image but they can be used to indicate locations in the image plane".
    /// e.g. some EDA tools use them for outlines, and local fiducials on component layers must be flashes of a zero-size
    /// aperture.
    ///
    /// The [`image`](Self::image) is empty, use [`path`](Self::path) instead.
    pub fn is_zero_size(&self) -> bool {
        self.object.is_zero_size()
    }

    /// The path that the center of the aperture followed, arcs are converted to short lines. A flash has a single point, and
    /// regions have none.
    pub fn path(&self) -> Vec<Point2<f64>> {
        self.object
            .path(self.imager.curve_tolerance())
    }

    /// Like [`contains`](Self::contains), but treats the object as if it's at least as wide as the minimum width.
    pub(crate) fn is_near(&self, position: Point2<f64>, minimum_width: f64) -> bool {
        let half_width = minimum_width.max(0.0) / 2.0;
        let margin = Vector2::new(half_width, half_width);
        let bounds = BoundingBox {
            min: self.bounding_box.min - margin,
            max: self.bounding_box.max + margin,
        };

        // avoids creating the image of every object
        if !bounds.contains(position) {
            return false;
        }

        if self.is_zero_size() {
            return distance_to_path(position, &self.path()) <= half_width;
        }

        let image = self.image();
        image.contains(position)
            || image.shapes().iter().any(|shape| {
                let margin = half_width - estimate_thickness(shape) / 2.0;
                margin > 0.0
                    && shape.contours().iter().any(|contour| {
                        let closing_edge = [contour[contour.len() - 1], contour[0]];
                        distance_to_path(position, contour).min(distance_to_path(position, &closing_edge)) <= margin
                    })
            })
    }

    /// Find the primitives which affect a position, the last one is returned first and decides if the position is part of
    /// the aperture. Empty if the object isn't a flash of an aperture macro.
    ///
    /// Also finds primitives which make a hole at the position, so this can be used when [`GerberObject::contains`] is false.
    pub fn macro_primitives_at(&self, position: Point2<f64>) -> Vec<MacroPrimitive> {
        let ObjectShape::Flash(aperture) = &self.object.shape else {
            return Vec::new();
        };

        aperture
            .macro_content_indexes
            .iter()
            .zip(&aperture.primitives)
            .rev()
            .filter(|(_, primitive)| {
                self.imager
                    .primitive_image(primitive, &self.object.transform)
                    .contains(position)
            })
            .map(|(content_index, primitive)| MacroPrimitive {
                content_index: *content_index,
                exposure: primitive.exposure() == Exposure::Add,
            })
            .collect()
    }
}

/// Returns infinity when the path is empty.
fn distance_to_path(position: Point2<f64>, path: &[Point2<f64>]) -> f64 {
    let distance_to = |point: Point2<f64>| (position.x - point.x).hypot(position.y - point.y);

    match path {
        [] => f64::INFINITY,
        [point] => distance_to(*point),
        _ => path
            .windows(2)
            .map(|edge| {
                let direction = edge[1] - edge[0];
                let length_squared = direction.dot(&direction);
                let fraction = match length_squared > 0.0 {
                    true => ((position - edge[0]).dot(&direction) / length_squared).clamp(0.0, 1.0),
                    false => 0.0,
                };
                distance_to(edge[0] + direction * fraction)
            })
            .fold(f64::INFINITY, f64::min),
    }
}

/// The width of a rectangle that has the same area and perimeter, so it's exact for rectangles and circles, and nearly exact
/// for anything that's long and thin.
fn estimate_thickness(shape: &ImageShape) -> f64 {
    let area = shape.area();
    let perimeter: f64 = shape
        .contours()
        .iter()
        .flat_map(|contour| {
            contour
                .iter()
                .zip(contour.iter().cycle().skip(1))
        })
        .map(|(a, b)| (a.x - b.x).hypot(a.y - b.y))
        .sum();
    if perimeter == 0.0 {
        return 0.0;
    }

    let half_perimeter = perimeter / 2.0;
    let discriminant = half_perimeter.powi(2) - 4.0 * area;
    match discriminant > 0.0 {
        true => (half_perimeter - discriminant.sqrt()) / 2.0,
        // rounder than a square
        false => 4.0 * area / perimeter,
    }
}

#[cfg(test)]
mod tests {
    use rstest::rstest;

    use super::*;

    #[rstest]
    #[case::none(&[], f64::INFINITY)]
    #[case::point(&[(3.0, 4.0)], 5.0)]
    #[case::beside_a_line(&[(-10.0, 2.0), (10.0, 2.0)], 2.0)]
    #[case::beyond_the_end(&[(3.0, 4.0), (30.0, 4.0)], 5.0)]
    #[case::no_length(&[(3.0, 4.0), (3.0, 4.0)], 5.0)]
    #[case::nearest_edge(&[(-10.0, 2.0), (10.0, 2.0), (10.0, -1.0), (-10.0, -1.0)], 1.0)]
    fn test_distance_to_path(#[case] path: &[(f64, f64)], #[case] expected: f64) {
        let path: Vec<_> = path
            .iter()
            .map(|(x, y)| Point2::new(*x, *y))
            .collect();

        assert_eq!(distance_to_path(Point2::origin(), &path), expected);
    }
}
