//! The ordered stream of graphical objects described by section 2.3 of the gerber spec (2024.05).
//!
//! Objects retain their exact definition (diameters, arc centers, etc.), curves are only flattened when the objects are
//! converted into something else, e.g. a [`GerberImage`](crate::GerberImage).

use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

use gerber_types::{InterpolationMode, Mirroring, Polarity, QuadrantMode};
use nalgebra::{Matrix2, Point2, Vector2};

use crate::geometry::{BoundingBox, flatten_arc_interior, flatten_contour};
use crate::layer::{GerberPrimitive, WithBoundingBox};

/// A combination of mirroring, rotation, uniform scaling and translation (applied in that order)
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct ObjectTransform {
    linear: Matrix2<f64>,
    translation: Vector2<f64>,
}

impl ObjectTransform {
    pub fn identity() -> Self {
        Self::from_translation(Vector2::new(0.0, 0.0))
    }

    pub fn from_translation(translation: Vector2<f64>) -> Self {
        Self {
            linear: Matrix2::identity(),
            translation,
        }
    }

    pub fn without_translation(&self) -> Self {
        Self {
            translation: Vector2::new(0.0, 0.0),
            ..*self
        }
    }

    pub fn linear(&self) -> &Matrix2<f64> {
        &self.linear
    }

    pub fn translation(&self) -> &Vector2<f64> {
        &self.translation
    }

    pub fn apply(&self, point: Point2<f64>) -> Point2<f64> {
        if self.is_translation_only() {
            // avoids needless floating point noise
            return point + self.translation;
        }
        Point2::from(self.linear * point.coords + self.translation)
    }

    /// Returns a transform which applies `self` first, and then `outer`.
    pub fn then(&self, outer: &ObjectTransform) -> Self {
        Self {
            linear: outer.linear * self.linear,
            translation: outer
                .apply(Point2::from(self.translation))
                .coords,
        }
    }

    pub fn is_translation_only(&self) -> bool {
        self.linear == Matrix2::identity()
    }

    pub fn is_mirrored(&self) -> bool {
        self.linear.m11 * self.linear.m22 < self.linear.m12 * self.linear.m21
    }

    pub fn scale(&self) -> f64 {
        // the scaling is always uniform, so either column will do.
        self.linear.m11.hypot(self.linear.m21)
    }

    /// Transform a direction.
    ///
    /// * `angle` in radians.
    pub fn apply_to_angle(&self, angle: f64) -> f64 {
        if self.is_translation_only() {
            return angle;
        }
        let (sin, cos) = angle.sin_cos();
        let direction = self.linear * Vector2::new(cos, sin);
        direction.y.atan2(direction.x)
    }
}

/// How an aperture is transformed when it's flashed, as set by the LM, LR and LS commands.
///
/// Spec 4.9.1 "The apertures are mirrored/rotated/scaled around the flash point according to the transformation
/// parameters and then used as such in flashes, draws and arcs. Mirroring is performed before rotation."
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ApertureTransformation {
    pub mirroring: Mirroring,
    /// in degrees, counter-clockwise
    pub rotation: f64,
    pub scale: f64,
}

impl Default for ApertureTransformation {
    fn default() -> Self {
        Self {
            mirroring: Mirroring::None,
            rotation: 0.0,
            scale: 1.0,
        }
    }
}

impl ApertureTransformation {
    pub(crate) fn to_flash_transform(self, position: Point2<f64>) -> ObjectTransform {
        let (mirror_x, mirror_y) = match self.mirroring {
            Mirroring::None => (1.0, 1.0),
            Mirroring::X => (-1.0, 1.0),
            Mirroring::Y => (1.0, -1.0),
            Mirroring::XY => (-1.0, -1.0),
        };

        // `sin_cos` isn't exact for quarter turns, which are by far the most frequently used rotations.
        let (sin, cos) = match self.rotation.rem_euclid(360.0) {
            0.0 => (0.0, 1.0),
            90.0 => (1.0, 0.0),
            180.0 => (0.0, -1.0),
            270.0 => (-1.0, 0.0),
            degrees => degrees.to_radians().sin_cos(),
        };

        #[rustfmt::skip]
        let linear = Matrix2::new(
            cos * mirror_x, -sin * mirror_y,
            sin * mirror_x, cos * mirror_y,
        ) * self.scale;

        ObjectTransform {
            linear,
            translation: position.coords,
        }
    }

    /// Returns the equivalent of applying `self` first, and then `outer`.
    pub(crate) fn then(&self, outer: &Self) -> Self {
        let axes = |mirroring| match mirroring {
            Mirroring::None => (false, false),
            Mirroring::X => (true, false),
            Mirroring::Y => (false, true),
            Mirroring::XY => (true, true),
        };
        let (inner_x, inner_y) = axes(self.mirroring);
        let (outer_x, outer_y) = axes(outer.mirroring);

        // Mirroring a single axis reverses the direction of the rotation that preceded it.
        let rotation = match outer_x != outer_y {
            true => outer.rotation - self.rotation,
            false => outer.rotation + self.rotation,
        };

        Self {
            mirroring: match (inner_x != outer_x, inner_y != outer_y) {
                (false, false) => Mirroring::None,
                (true, false) => Mirroring::X,
                (false, true) => Mirroring::Y,
                (true, true) => Mirroring::XY,
            },
            rotation: rotation.rem_euclid(360.0),
            scale: self.scale * outer.scale,
        }
    }
}

pub(crate) fn toggle_polarity(polarity: Polarity) -> Polarity {
    match polarity {
        Polarity::Dark => Polarity::Clear,
        Polarity::Clear => Polarity::Dark,
    }
}

/// See [`ObjectShape`] for the shapes.
///
/// Cloning is cheap.
#[derive(Debug, Clone)]
pub(crate) struct GraphicalObject {
    pub polarity: Polarity,
    pub transform: ObjectTransform,
    pub shape: ObjectShape,
    pub source: ObjectSource,
}

/// Where an object came from, this isn't required to create the image.
#[derive(Debug, Clone)]
pub(crate) struct ObjectSource {
    /// Index of the command which created the object, for regions this is the start of the region.
    pub command_index: usize,
    /// Regions don't use an aperture
    pub aperture_code: Option<i32>,
    /// Already included in the object's transform.
    pub transformation: ApertureTransformation,
    /// Indexes of the commands which created a copy of the object: block flashes, and step and repeats. Innermost first.
    pub placed_by: Vec<usize>,
}

impl GraphicalObject {
    /// Create a copy of an object that's part of a block.
    ///
    /// Spec 4.11 "If the polarity is dark (LPD) when the block is flashed then the block aperture is inserted as is. If
    /// the polarity is clear (LPC) then the polarity of all objects in the block is toggled"
    ///
    /// * `position` and `transformation` of the block.
    /// * `command_index` is the command that placed the block.
    pub fn replicate(
        &self,
        position: Point2<f64>,
        transformation: &ApertureTransformation,
        block_polarity: Polarity,
        command_index: usize,
    ) -> Self {
        let mut source = self.source.clone();
        source.transformation = source
            .transformation
            .then(transformation);
        source.placed_by.push(command_index);

        Self {
            polarity: match block_polarity {
                Polarity::Dark => self.polarity,
                Polarity::Clear => toggle_polarity(self.polarity),
            },
            transform: self
                .transform
                .then(&transformation.to_flash_transform(position)),
            shape: self.shape.clone(),
            source,
        }
    }

    /// Includes everything that's drawn, even if it has no area.
    ///
    /// * `curve_tolerance` in gerber units.
    pub fn bounding_box(&self, curve_tolerance: f64) -> BoundingBox {
        let transform = &self.transform;
        let mut bounding_box = BoundingBox::default();

        let mut expand = |points: &[Point2<f64>], margin: Vector2<f64>| {
            if points.is_empty() {
                return;
            }
            let mut bounds = BoundingBox::from_points(points);
            bounds.min -= margin;
            bounds.max += margin;
            bounding_box.expand(&bounds);
        };

        match &self.shape {
            ObjectShape::Flash(aperture) => aperture
                .primitives
                .iter()
                .for_each(|primitive| {
                    expand(
                        &primitive
                            .transformed(transform)
                            .bounding_box()
                            .vertices(),
                        Vector2::zeros(),
                    )
                }),
            ObjectShape::Draw(draw) => {
                let draw = draw.transformed(transform);
                expand(&[draw.start, draw.end], draw.pen.extent());
            }
            ObjectShape::Arc(stroke) => {
                let stroke = stroke.transformed(transform);
                expand(&stroke.arc.flatten(curve_tolerance), stroke.pen.extent());
            }
            ObjectShape::Region(contours) => contours.iter().for_each(|contour| {
                expand(
                    &flatten_contour(&contour.transformed(transform), curve_tolerance),
                    Vector2::zeros(),
                )
            }),
        }
        bounding_box
    }

    /// Spec 4.3.3 "Zero-size Apertures", only standard circle apertures are allowed to have a diameter of zero.
    pub fn is_zero_size(&self) -> bool {
        let has_zero_size_pen = |pen: &Pen| matches!(pen, Pen::Circle { diameter } if *diameter == 0.0);

        match &self.shape {
            ObjectShape::Flash(aperture) => aperture.is_zero_size,
            ObjectShape::Draw(draw) => has_zero_size_pen(&draw.pen),
            ObjectShape::Arc(stroke) => has_zero_size_pen(&stroke.pen),
            ObjectShape::Region(_) => false,
        }
    }

    /// The path of the center of the aperture, which is a single point for flashes. Empty for regions.
    ///
    /// * `curve_tolerance` in gerber units.
    pub fn path(&self, curve_tolerance: f64) -> Vec<Point2<f64>> {
        match &self.shape {
            ObjectShape::Flash(_) => vec![Point2::from(self.transform.translation)],
            ObjectShape::Draw(draw) => [draw.start, draw.end]
                .map(|point| self.transform.apply(point))
                .to_vec(),
            ObjectShape::Arc(stroke) => stroke
                .arc
                .transformed(&self.transform)
                .flatten(curve_tolerance),
            ObjectShape::Region(_) => Vec::new(),
        }
    }
}

#[derive(Debug, Clone)]
pub(crate) enum ObjectShape {
    /// The aperture's origin is at 0,0
    Flash(Arc<FlashAperture>),
    Draw(DrawStroke),
    Arc(ArcStroke),
    Region(Arc<Vec<Contour>>),
}

/// An aperture which creates a single object when flashed, i.e. everything except block apertures.
#[derive(Debug)]
pub(crate) struct FlashAperture {
    /// Relative to 0,0.
    ///
    /// Primitives which have their exposure 'off' only erase the preceding primitives of the *same* aperture.
    pub primitives: Vec<GerberPrimitive>,
    /// The index in [`ApertureMacro::content`](gerber_types::ApertureMacro) of each primitive, empty for standard apertures.
    pub macro_content_indexes: Vec<usize>,
    /// A hole in the center, which is NOT included in the primitives.
    pub hole_diameter: Option<f64>,
    /// See [`GraphicalObject::is_zero_size`]
    pub is_zero_size: bool,
}

/// The shape that's moved along a path to create a draw or an arc. It's never rotated to align it with the path.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) enum Pen {
    Circle {
        diameter: f64,
    },
    /// Both are from the center to the middle of a side, so that it can be rotated.
    Rectangle {
        half_width: Vector2<f64>,
        half_height: Vector2<f64>,
    },
}

impl Pen {
    pub fn rectangle(width: f64, height: f64) -> Self {
        Self::Rectangle {
            half_width: Vector2::new(width / 2.0, 0.0),
            half_height: Vector2::new(0.0, height / 2.0),
        }
    }

    pub fn transformed(&self, transform: &ObjectTransform) -> Self {
        match self {
            Pen::Circle {
                diameter,
            } => Pen::Circle {
                diameter: diameter * transform.scale(),
            },
            Pen::Rectangle {
                half_width,
                half_height,
            } => Pen::Rectangle {
                half_width: transform.linear * half_width,
                half_height: transform.linear * half_height,
            },
        }
    }

    /// The maximum distance from the center, on each axis.
    pub fn extent(&self) -> Vector2<f64> {
        match self {
            Pen::Circle {
                diameter,
            } => Vector2::new(diameter / 2.0, diameter / 2.0),
            Pen::Rectangle {
                half_width,
                half_height,
            } => half_width.abs() + half_height.abs(),
        }
    }

    /// The width of a line, which depends on its direction when it's drawn using a rectangle.
    pub fn line_width(&self, direction: Vector2<f64>) -> f64 {
        let length = direction.x.hypot(direction.y);

        match self {
            Pen::Rectangle {
                half_width,
                half_height,
            } if length > 0.0 => {
                let across = Vector2::new(-direction.y, direction.x) / length;
                2.0 * (half_width.dot(&across).abs() + half_height.dot(&across).abs())
            }
            _ => self.largest_width(),
        }
    }

    /// The width of the widest line that can be drawn, i.e. the diameter, or the diagonal.
    pub fn largest_width(&self) -> f64 {
        match self {
            Pen::Circle {
                diameter,
            } => *diameter,
            Pen::Rectangle {
                half_width,
                half_height,
            } => {
                let diagonal = half_width + half_height;
                2.0 * diagonal.x.hypot(diagonal.y)
            }
        }
    }
}

/// A straight line.
#[derive(Debug, Clone, Copy)]
pub(crate) struct DrawStroke {
    pub start: Point2<f64>,
    pub end: Point2<f64>,
    pub pen: Pen,
}

impl DrawStroke {
    pub fn transformed(&self, transform: &ObjectTransform) -> Self {
        Self {
            start: transform.apply(self.start),
            end: transform.apply(self.end),
            pen: self.pen.transformed(transform),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct ArcStroke {
    pub arc: ArcGeometry,
    pub pen: Pen,
}

impl ArcStroke {
    pub fn transformed(&self, transform: &ObjectTransform) -> Self {
        Self {
            arc: self.arc.transformed(transform),
            pen: self.pen.transformed(transform),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct ArcGeometry {
    pub center: Point2<f64>,
    pub radius: f64,
    /// in radians
    pub start_angle: f64,
    /// in radians, positive = counter-clockwise. 0.0 = full circle
    pub sweep_angle: f64,
}

impl ArcGeometry {
    /// Includes the start and the end.
    pub fn flatten(&self, tolerance: f64) -> Vec<Point2<f64>> {
        let end = |angle: f64| Vector2::new(angle.cos(), angle.sin()) * self.radius;

        [end(self.start_angle)]
            .into_iter()
            .chain(flatten_arc_interior(
                self.radius,
                self.start_angle,
                self.turn_angle(),
                tolerance,
            ))
            .chain([end(self.end_angle())])
            .map(|offset| self.center + offset)
            .collect()
    }

    /// * `offset` the I and J parameters, relative to `start`.
    ///
    /// Returns `None` for linear interpolation.
    pub fn from_interpolation(
        start: Point2<f64>,
        end: Point2<f64>,
        offset: Vector2<f64>,
        interpolation_mode: InterpolationMode,
        quadrant_mode: QuadrantMode,
    ) -> Option<Self> {
        let center = start + offset;

        // Calculate radius (distance from start position to center)
        let radius = ((offset.x * offset.x) + (offset.y * offset.y)).sqrt();

        let start_angle = (start.y - center.y).atan2(start.x - center.x);
        let end_angle = (end.y - center.y).atan2(end.x - center.x);

        // Calculate sweep angle based on interpolation mode
        let mut sweep_angle = match interpolation_mode {
            InterpolationMode::Linear => return None,
            InterpolationMode::ClockwiseCircular if end_angle > start_angle => end_angle - start_angle - 2.0 * PI,
            InterpolationMode::CounterclockwiseCircular if end_angle < start_angle => {
                end_angle - start_angle + 2.0 * PI
            }
            _ => end_angle - start_angle,
        };

        // In single quadrant mode, sweep angle is always <= 90°
        if let QuadrantMode::Single = quadrant_mode {
            sweep_angle = sweep_angle.clamp(-FRAC_PI_2, FRAC_PI_2);
        }

        Some(Self {
            center,
            radius,
            start_angle,
            sweep_angle,
        })
    }

    pub fn transformed(&self, transform: &ObjectTransform) -> Self {
        Self {
            center: transform.apply(self.center),
            radius: self.radius * transform.scale(),
            start_angle: transform.apply_to_angle(self.start_angle),
            sweep_angle: match transform.is_mirrored() {
                true => -self.sweep_angle,
                false => self.sweep_angle,
            },
        }
    }

    /// Direction from the center to the end of the arc.
    pub fn end_angle(&self) -> f64 {
        self.start_angle + self.sweep_angle
    }

    /// The sweep angle, but never 0.0 for a full circle.
    pub fn turn_angle(&self) -> f64 {
        match self.is_full_circle() {
            true => (2.0 * PI).copysign(self.sweep_angle),
            false => self.sweep_angle,
        }
    }

    /// Spec 4.7.2 "When start point and end point coincide the result is a full 360° arc"
    ///
    /// However, we avoid being too strict due to rounding errors.
    pub fn is_full_circle(&self) -> bool {
        const EPSILON: f64 = 1e-10;

        let sweep = self.sweep_angle.abs();
        sweep < EPSILON || (sweep - 2.0 * PI).abs() < EPSILON
    }
}

/// A closed sequence of connected segments, the last segment ends at `start`.
#[derive(Debug, Clone)]
pub(crate) struct Contour {
    pub start: Point2<f64>,
    pub segments: Vec<ContourSegment>,
}

impl Contour {
    pub fn transformed(&self, transform: &ObjectTransform) -> Self {
        Self {
            start: transform.apply(self.start),
            segments: self
                .segments
                .iter()
                .map(|segment| match segment {
                    ContourSegment::Line {
                        end,
                    } => ContourSegment::Line {
                        end: transform.apply(*end),
                    },
                    ContourSegment::Arc {
                        end,
                        arc,
                    } => ContourSegment::Arc {
                        end: transform.apply(*end),
                        arc: arc.transformed(transform),
                    },
                })
                .collect(),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) enum ContourSegment {
    Line { end: Point2<f64> },
    Arc { end: Point2<f64>, arc: ArcGeometry },
}

impl ContourSegment {
    pub fn end(&self) -> Point2<f64> {
        match self {
            ContourSegment::Line {
                end,
            }
            | ContourSegment::Arc {
                end, ..
            } => *end,
        }
    }
}

#[cfg(test)]
mod tests {
    use rstest::rstest;

    use super::*;

    /// Combining the parameters must have the same result as combining the transforms.
    #[rstest]
    fn test_combined_aperture_transformations(
        #[values(Mirroring::None, Mirroring::X, Mirroring::Y, Mirroring::XY)] inner_mirroring: Mirroring,
        #[values(Mirroring::None, Mirroring::X, Mirroring::Y, Mirroring::XY)] outer_mirroring: Mirroring,
        #[values(0.0, 90.0, 30.0)] inner_rotation: f64,
        #[values(0.0, 270.0, -45.0)] outer_rotation: f64,
    ) {
        let inner = ApertureTransformation {
            mirroring: inner_mirroring,
            rotation: inner_rotation,
            scale: 2.0,
        };
        let outer = ApertureTransformation {
            mirroring: outer_mirroring,
            rotation: outer_rotation,
            scale: 0.75,
        };
        let origin = Point2::origin();

        let combined = inner
            .then(&outer)
            .to_flash_transform(origin);

        let expected = inner
            .to_flash_transform(origin)
            .then(&outer.to_flash_transform(origin));
        assert!((combined.linear - expected.linear).amax() < 1e-12);
    }
}
