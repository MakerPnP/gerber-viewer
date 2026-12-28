use std::ops::Add;
use std::sync::Arc;

use gerber_types::{Command, ExtendedCode, ImageRotation, Polarity};
use log::{info, trace};
use nalgebra::{Point2, Vector2};

use super::spacial::deduplicate::DedupEpsilon;
use super::{GerberImageTransform, ToVector, geometry};
use crate::geometry::{BoundingBox, PolygonMesh, flatten_contour};
use crate::image::{GerberImage, ImageOptions};
use crate::interpreter::{build_objects, find_unit};
use crate::objects::{GraphicalObject, ObjectShape, ObjectTransform};
use crate::types::{Exposure, Winding};

/// FUTURE if the rendering is always real-time, then caching the points at the time the primitives are created would have
///        a performance benefit. e.g. `GerberArcPrimitive::generate_points` and similar methods.

#[derive(Clone, Debug)]
pub struct GerberLayer {
    /// Storing the commands, soon we'll want to tag the primitives with the `Command` used to build them.
    #[allow(unused)]
    commands: Vec<Command>,
    gerber_primitives: Vec<GerberPrimitive>,
    image: GerberImage,
    bounding_box: BoundingBox,

    image_transform: GerberImageTransform,
}

impl GerberLayer {
    fn build_image_transform(commands: &Vec<Command>) -> GerberImageTransform {
        let mut transform = GerberImageTransform::default();

        for cmd in commands.iter() {
            match cmd {
                Command::ExtendedCode(ExtendedCode::AxisSelect(axis_select)) => {
                    transform.axis_select = *axis_select;
                }
                Command::ExtendedCode(ExtendedCode::ScaleImage(image_scaling)) => {
                    transform.scale[0] = image_scaling.a;
                    transform.scale[1] = image_scaling.b;
                }
                Command::ExtendedCode(ExtendedCode::OffsetImage(image_offset)) => {
                    transform.offset[0] = image_offset.a;
                    transform.offset[1] = image_offset.b;
                }
                Command::ExtendedCode(ExtendedCode::RotateImage(image_rotation)) => {
                    let degrees: f64 = match image_rotation {
                        ImageRotation::None => 0.0,
                        ImageRotation::CCW_90 => 90.0,
                        ImageRotation::CCW_180 => 180.0,
                        ImageRotation::CCW_270 => 270.0,
                    };

                    transform.rotation = degrees.to_radians();
                }
                Command::ExtendedCode(ExtendedCode::MirrorImage(image_mirroring)) => {
                    transform.mirroring = *image_mirroring;
                }

                _ => {}
            }
        }

        transform
    }
}

impl GerberLayer {
    pub fn new(commands: Vec<Command>) -> Self {
        Self::with_image_options(commands, &ImageOptions::default())
    }

    #[profiling::function]
    pub fn with_image_options(commands: Vec<Command>, image_options: &ImageOptions) -> Self {
        let unit = find_unit(&commands);
        let objects = build_objects(&commands);
        let gerber_primitives = GerberLayer::build_primitives(&objects, image_options.curve_tolerance_in(unit));
        let image = GerberImage::from_objects(&objects, unit, image_options);

        let bounding_box = match image.is_blank() {
            // Some files only use zero-width apertures, e.g. for outlines, which still need to be located.
            true => GerberLayer::calculate_bounding_box(&gerber_primitives),
            false => image.bounding_box().clone(),
        };
        let image_transform = GerberLayer::build_image_transform(&commands);

        Self {
            commands,
            gerber_primitives,
            image,
            bounding_box,
            image_transform,
        }
    }

    /// It's possible to have a gerber file with no primitives
    pub fn is_empty(&self) -> bool {
        self.bounding_box.is_empty()
    }

    /// Bounds of the final [`image`](Self::image), things that have been cleared are not included.
    pub fn bounding_box(&self) -> &BoundingBox {
        &self.bounding_box
    }

    /// Do the work required to render the layer, which is otherwise done the first time that the layer is rendered.
    ///
    /// This can be used to avoid blocking the UI, since the layer can be created in another thread.
    #[cfg(feature = "egui")]
    pub fn prepare_for_rendering(&self) {
        self.image.mesh();
    }

    /// The final image, with polarity taken into account.
    pub fn image(&self) -> &GerberImage {
        &self.image
    }

    /// Return the bounding box if the gerber file resulted in primitives which need drawing.
    pub fn try_bounding_box(&self) -> Option<&BoundingBox> {
        match self.is_empty() {
            true => None,
            false => Some(&self.bounding_box),
        }
    }

    #[allow(unused)]
    pub(crate) fn primitives(&self) -> &[GerberPrimitive] {
        &self.gerber_primitives
    }

    pub fn image_transform(&self) -> &GerberImageTransform {
        &self.image_transform
    }
}

pub trait WithBoundingBox {
    fn bounding_box(&self) -> BoundingBox;
}

impl WithBoundingBox for CircleGerberPrimitive {
    fn bounding_box(&self) -> BoundingBox {
        let Self {
            center,
            diameter,
            ..
        } = self;
        let radius = diameter / 2.0;
        BoundingBox {
            min: Point2::new(center.x - radius, center.y - radius),
            max: Point2::new(center.x + radius, center.y + radius),
        }
    }
}

impl WithBoundingBox for ArcGerberPrimitive {
    fn bounding_box(&self) -> BoundingBox {
        let Self {
            center,
            width,
            ..
        } = self;
        let half_width = width / 2.0;

        let points = self.generate_points();
        let mut bbox = BoundingBox::default();

        for point in points {
            // TODO this could be improved by using a tangent of the arc at each point and
            //      using a vector, of length `half_width`, pointing away from the arc origin, to calculate the
            //      real outer point.

            let center_point = center + point.to_vector();
            let (x, y) = (center_point.x, center_point.y);
            // Use an axis aligned SQUARE of the stroke width at the point to calculate the bounding box
            // For now this approximation is sufficient for current purposes.
            let stroke_bbox = BoundingBox {
                min: Point2::new(x - half_width, y - half_width),
                max: Point2::new(x + half_width, y + half_width),
            };

            // Update bounding box using the stroke bbox
            bbox.expand(&stroke_bbox);
        }

        bbox
    }
}

impl WithBoundingBox for RectangleGerberPrimitive {
    fn bounding_box(&self) -> BoundingBox {
        let Self {
            origin,
            width,
            height,
            ..
        } = self;
        BoundingBox {
            min: Point2::new(origin.x, origin.y),
            max: Point2::new(origin.x + width, origin.y + height),
        }
    }
}

impl WithBoundingBox for LineGerberPrimitive {
    fn bounding_box(&self) -> BoundingBox {
        let Self {
            start,
            end,
            width,
            ..
        } = self;

        let radius = width / 2.0;
        let mut bbox = BoundingBox {
            min: Point2::new(start.x - radius, start.y - radius),
            max: Point2::new(start.x + radius, start.y + radius),
        };
        let end_bbox = BoundingBox {
            min: Point2::new(end.x - radius, end.y - radius),
            max: Point2::new(end.x + radius, end.y + radius),
        };
        bbox.expand(&end_bbox);

        bbox
    }
}

impl WithBoundingBox for PolygonGerberPrimitive {
    fn bounding_box(&self) -> BoundingBox {
        let Self {
            center,
            geometry,
            ..
        } = self;

        let center: Vector2<f64> = center.coords;

        let points = geometry
            .relative_vertices
            .iter()
            .map(|position| position.add(center))
            .collect::<Vec<_>>();

        BoundingBox::from_points(&points)
    }
}

impl WithBoundingBox for GerberPrimitive {
    fn bounding_box(&self) -> BoundingBox {
        match self {
            GerberPrimitive::Circle(primitive) => primitive.bounding_box(),
            GerberPrimitive::Arc(primitive) => primitive.bounding_box(),
            GerberPrimitive::Rectangle(primitive) => primitive.bounding_box(),
            GerberPrimitive::Line(primitive) => primitive.bounding_box(),
            GerberPrimitive::Polygon(primitive) => primitive.bounding_box(),
        }
    }
}

impl GerberLayer {
    fn calculate_bounding_box(primitives: &[GerberPrimitive]) -> BoundingBox {
        let mut bbox = BoundingBox::default();

        for primitive in primitives {
            bbox.expand(&primitive.bounding_box());
        }

        trace!("layer bbox: {:?}", bbox);

        bbox
    }

    /// The primitives are a simplified version of the objects, which are used for debugging.
    ///
    /// Clear objects use [`Exposure::CutOut`], but unlike the image, holes in macros are not transparent.
    ///
    /// * `curve_tolerance` in gerber units.
    fn build_primitives(objects: &[GraphicalObject], curve_tolerance: f64) -> Vec<GerberPrimitive> {
        let mut primitives = Vec::new();

        for GraphicalObject {
            polarity,
            transform,
            shape,
        } in objects
        {
            let first_index = primitives.len();

            match shape {
                ObjectShape::Flash(aperture) => primitives.extend(
                    aperture
                        .primitives
                        .iter()
                        .map(|primitive| primitive.transformed(transform)),
                ),
                ObjectShape::Draw(draw) => {
                    let draw = draw.transformed(transform);
                    primitives.push(GerberPrimitive::Line(LineGerberPrimitive {
                        start: draw.start,
                        end: draw.end,
                        width: draw.width,
                        exposure: Exposure::Add,
                    }));
                }
                ObjectShape::Arc(stroke) => {
                    let stroke = stroke.transformed(transform);
                    let arc = ArcGerberPrimitive {
                        center: stroke.arc.center,
                        radius: stroke.arc.radius,
                        width: stroke.width,
                        start_angle: stroke.arc.start_angle,
                        sweep_angle: stroke.arc.sweep_angle,
                        exposure: Exposure::Add,
                    };

                    // an arc needs a circle at each end, unless it's a full circle
                    let points = arc.generate_points();
                    let cap = |point: &Point2<f64>| {
                        GerberPrimitive::Circle(CircleGerberPrimitive {
                            center: point + stroke.arc.center.to_vector(),
                            diameter: stroke.width,
                            exposure: Exposure::Add,
                        })
                    };
                    let start_cap = cap(points.first().unwrap());
                    let end_cap = cap(points.last().unwrap());

                    match arc.is_full_circle() {
                        true => primitives.push(GerberPrimitive::Arc(arc)),
                        false => primitives.extend([start_cap, GerberPrimitive::Arc(arc), end_cap]),
                    }
                }
                ObjectShape::Region(contours) => primitives.extend(contours.iter().filter_map(|contour| {
                    let vertices = flatten_contour(&contour.transformed(transform), curve_tolerance);
                    GerberPrimitive::from_vertices(vertices)
                })),
            }

            if *polarity == Polarity::Clear {
                // holes in objects that clear do nothing.
                let cleared: Vec<_> = primitives
                    .drain(first_index..)
                    .filter(|primitive| primitive.exposure() == Exposure::Add)
                    .map(|primitive| primitive.with_exposure(Exposure::CutOut))
                    .collect();
                primitives.extend(cleared);
            }
        }

        info!("layer_primitives: {:?}", primitives.len());
        trace!("layer_primitives: {:?}", primitives);

        primitives
    }
}

#[derive(Debug, Clone)]
pub(crate) enum GerberPrimitive {
    Circle(CircleGerberPrimitive),
    Rectangle(RectangleGerberPrimitive),
    Line(LineGerberPrimitive),
    Arc(ArcGerberPrimitive),
    Polygon(PolygonGerberPrimitive),
}

#[derive(Debug, Clone)]
pub(crate) struct CircleGerberPrimitive {
    pub center: Point2<f64>,
    pub diameter: f64,
    pub exposure: Exposure,
}

#[derive(Debug, Clone)]
pub(crate) struct RectangleGerberPrimitive {
    pub origin: Point2<f64>,
    pub width: f64,
    pub height: f64,
    pub exposure: Exposure,
}

#[derive(Debug, Clone)]
pub(crate) struct LineGerberPrimitive {
    pub start: Point2<f64>,
    pub end: Point2<f64>,
    pub width: f64,
    pub exposure: Exposure,
}

#[derive(Debug, Clone)]
pub(crate) struct PolygonGerberPrimitive {
    pub center: Point2<f64>,
    pub exposure: Exposure,
    pub geometry: Arc<PolygonGeometry>,
}

#[derive(Debug, Clone)]
pub(crate) struct ArcGerberPrimitive {
    pub center: Point2<f64>,
    pub radius: f64,
    pub width: f64,
    pub start_angle: f64, // in radians
    pub sweep_angle: f64, // in radians, positive = clockwise
    pub exposure: Exposure,
}

impl ArcGerberPrimitive {
    /// Spec 4.7.2 "When start point and end point coincide the result is a full 360° arc"
    ///
    /// However, we to avoid being to strict due to rounding errors.
    pub fn is_full_circle(&self) -> bool {
        // A full circle in Gerber is either:
        // 1. Sweep angle is exactly 0 (special Gerber convention)
        // 2. Sweep angle is exactly 2π (360 degrees)
        const EPSILON: f64 = 1e-10;

        // Check for zero sweep (Gerber convention for full circle)
        if self.sweep_angle.abs() < EPSILON {
            return true;
        }

        // Check for 2π sweep (360 degrees)
        let normalized_sweep = (self.sweep_angle.abs() - 2.0 * std::f64::consts::PI).abs();
        if normalized_sweep < EPSILON {
            return true;
        }

        false
    }

    pub fn generate_points(&self) -> Vec<Point2<f64>> {
        let Self {
            radius,
            start_angle,
            sweep_angle,
            ..
        } = self;

        // Check if this is a full circle
        let is_full_circle = self.is_full_circle();

        let steps = if is_full_circle { 33 } else { 32 };

        let effective_sweep = if is_full_circle {
            2.0 * std::f64::consts::PI
        } else {
            *sweep_angle
        };

        // Calculate the absolute sweep for determining the step size
        let abs_sweep = effective_sweep.abs();
        let angle_step = abs_sweep / (steps - 1) as f64;

        // Generate points along the outer radius
        let mut points = Vec::with_capacity(steps);
        for i in 0..steps {
            // Adjust the angle based on sweep direction
            let angle = if effective_sweep >= 0.0 {
                start_angle + angle_step * i as f64
            } else {
                start_angle - angle_step * i as f64
            };

            let x = *radius * angle.cos();
            let y = *radius * angle.sin();

            points.push(Point2::new(x, y));
        }

        // Ensure exact closure for full circles
        if is_full_circle {
            points[steps - 1] = points[0];
        }

        points
    }
}

#[derive(Debug, Clone)]
pub struct PolygonGeometry {
    pub relative_vertices: Vec<Point2<f64>>, // Relative to center
    pub tessellation: Option<PolygonMesh>,   // Precomputed tessellation data
    pub is_convex: bool,
}

#[derive(Debug)]
pub struct GerberPolygon {
    pub(crate) center: Point2<f64>,
    /// Relative to center
    pub(crate) vertices: Vec<Point2<f64>>,
    pub(crate) exposure: Exposure,
}

impl GerberPolygon {
    /// Checks if a polygon is convex by verifying that all cross products
    /// between consecutive edges have the same sign
    pub fn is_convex(&self) -> bool {
        geometry::is_convex(&self.vertices)
    }
}

impl GerberPrimitive {
    pub fn exposure(&self) -> Exposure {
        match self {
            GerberPrimitive::Circle(primitive) => primitive.exposure,
            GerberPrimitive::Rectangle(primitive) => primitive.exposure,
            GerberPrimitive::Line(primitive) => primitive.exposure,
            GerberPrimitive::Arc(primitive) => primitive.exposure,
            GerberPrimitive::Polygon(primitive) => primitive.exposure,
        }
    }

    fn with_exposure(mut self, new_exposure: Exposure) -> Self {
        match &mut self {
            GerberPrimitive::Circle(primitive) => primitive.exposure = new_exposure,
            GerberPrimitive::Rectangle(primitive) => primitive.exposure = new_exposure,
            GerberPrimitive::Line(primitive) => primitive.exposure = new_exposure,
            GerberPrimitive::Arc(primitive) => primitive.exposure = new_exposure,
            GerberPrimitive::Polygon(primitive) => primitive.exposure = new_exposure,
        }
        self
    }

    pub fn transformed(&self, transform: &ObjectTransform) -> Self {
        let scale = transform.scale();

        match self {
            GerberPrimitive::Circle(circle) => GerberPrimitive::Circle(CircleGerberPrimitive {
                center: transform.apply(circle.center),
                diameter: circle.diameter * scale,
                exposure: circle.exposure,
            }),
            GerberPrimitive::Line(line) => GerberPrimitive::Line(LineGerberPrimitive {
                start: transform.apply(line.start),
                end: transform.apply(line.end),
                width: line.width * scale,
                exposure: line.exposure,
            }),
            GerberPrimitive::Arc(arc) => GerberPrimitive::Arc(ArcGerberPrimitive {
                center: transform.apply(arc.center),
                radius: arc.radius * scale,
                width: arc.width * scale,
                start_angle: transform.apply_to_angle(arc.start_angle),
                sweep_angle: match transform.is_mirrored() {
                    true => -arc.sweep_angle,
                    false => arc.sweep_angle,
                },
                exposure: arc.exposure,
            }),
            GerberPrimitive::Rectangle(rectangle) if transform.is_translation_only() => {
                GerberPrimitive::Rectangle(RectangleGerberPrimitive {
                    origin: transform.apply(rectangle.origin),
                    ..rectangle.clone()
                })
            }
            GerberPrimitive::Rectangle(rectangle) => {
                let half_width = rectangle.width / 2.0;
                let half_height = rectangle.height / 2.0;
                let linear = transform.without_translation();

                GerberPrimitive::new_polygon(GerberPolygon {
                    center: transform.apply(rectangle.origin + Vector2::new(half_width, half_height)),
                    vertices: [
                        Point2::new(-half_width, -half_height),
                        Point2::new(half_width, -half_height),
                        Point2::new(half_width, half_height),
                        Point2::new(-half_width, half_height),
                    ]
                    .map(|vertex| linear.apply(vertex))
                    .to_vec(),
                    exposure: rectangle.exposure,
                })
            }
            GerberPrimitive::Polygon(polygon) if transform.is_translation_only() => {
                GerberPrimitive::Polygon(PolygonGerberPrimitive {
                    center: transform.apply(polygon.center),
                    ..polygon.clone()
                })
            }
            GerberPrimitive::Polygon(polygon) => {
                let linear = transform.without_translation();

                GerberPrimitive::new_polygon(GerberPolygon {
                    center: transform.apply(polygon.center),
                    vertices: polygon
                        .geometry
                        .relative_vertices
                        .iter()
                        .map(|vertex| linear.apply(*vertex))
                        .collect(),
                    exposure: polygon.exposure,
                })
            }
        }
    }

    /// Returns `None` if there aren't enough vertices.
    fn from_vertices(vertices: Vec<Point2<f64>>) -> Option<Self> {
        if vertices.len() < 3 {
            return None;
        }

        // Make vertices relative to the center of the bounding box
        let bounding_box = BoundingBox::from_points(&vertices);
        let center = Point2::new(
            (bounding_box.min.x + bounding_box.max.x) / 2.0,
            (bounding_box.min.y + bounding_box.max.y) / 2.0,
        );

        Some(GerberPrimitive::new_polygon(GerberPolygon {
            center,
            vertices: vertices
                .into_iter()
                .map(|vertex| vertex - center.coords)
                .collect(),
            exposure: Exposure::Add,
        }))
    }

    pub(crate) fn new_polygon(polygon: GerberPolygon) -> Self {
        trace!("new_polygon: {:?}", polygon);
        let is_convex = polygon.is_convex();
        let mut relative_vertices = polygon.vertices;

        // Calculate and fix winding order
        let winding = Winding::from_vertices(&relative_vertices);
        if matches!(winding, Winding::Clockwise) {
            relative_vertices.reverse();
        }

        // Deduplicate adjacent vertices with geometric tolerance
        let epsilon = 1e-6; // 1 nanometer in mm units
        let relative_vertices = relative_vertices.dedup_with_epsilon(epsilon);

        // Precompute tessellation for concave polygons
        let tessellation = if !is_convex {
            Some(geometry::tessellate_polygon(&relative_vertices))
        } else {
            None
        };

        let polygon = GerberPrimitive::Polygon(PolygonGerberPrimitive {
            center: polygon.center,
            exposure: polygon.exposure,
            geometry: Arc::new(PolygonGeometry {
                relative_vertices,
                tessellation,
                is_convex,
            }),
        });

        trace!("polygon: {:?}", polygon);

        polygon
    }
}

#[cfg(test)]
mod circular_plotting_tests {
    use std::convert::TryFrom;
    use std::f64::consts::{FRAC_PI_2, PI};

    use gerber_types::{
        Aperture, ApertureDefinition, Circle, Command, CoordinateFormat, CoordinateMode, CoordinateNumber,
        CoordinateOffset, Coordinates, DCode, GCode, InterpolationMode, Operation, Unit, ZeroOmission,
    };

    use super::*;
    use crate::layer::{GerberLayer, GerberPrimitive};
    use crate::testing::dump_gerber_source;

    #[test]
    fn test_rounded_rectangle_outline() {
        // Given
        env_logger::init();

        // and
        let corner_radius: f64 = 5.0; // mm
        let line_width: f64 = 0.1; // mm

        let format = CoordinateFormat::new(ZeroOmission::Leading, CoordinateMode::Absolute, 3, 5);

        let mut commands: Vec<Command> = Vec::new();

        // Set unit to millimeters
        commands.push(Command::ExtendedCode(ExtendedCode::Unit(Unit::Millimeters)));

        // Define circle aperture for outline
        commands.push(Command::ExtendedCode(ExtendedCode::ApertureDefinition(
            ApertureDefinition::new(12, Aperture::Circle(Circle::new(line_width))),
        )));

        // Format codes
        commands.push(Command::ExtendedCode(ExtendedCode::CoordinateFormat(format)));
        commands.push(GCode::InterpolationMode(InterpolationMode::Linear).into());

        // Start at top-left corner
        commands.push(
            DCode::Operation(Operation::Move(Some(Coordinates::new(
                CoordinateNumber::try_from(5.0).unwrap(),
                CoordinateNumber::try_from(15.0).unwrap(),
                format,
            ))))
            .into(),
        );

        // Select aperture
        commands.push(DCode::SelectAperture(12).into());

        // Draw top-left corner arc (counterclockwise)
        commands.push(GCode::InterpolationMode(InterpolationMode::CounterclockwiseCircular).into());
        commands.push(
            DCode::Operation(Operation::Interpolate(
                Some(Coordinates::new(
                    CoordinateNumber::try_from(0.0).unwrap(),
                    CoordinateNumber::try_from(10.0).unwrap(),
                    format,
                )),
                Some(CoordinateOffset::new(
                    CoordinateNumber::try_from(0.0).unwrap(),
                    CoordinateNumber::try_from(-5.0).unwrap(),
                    format,
                )),
            ))
            .into(),
        );

        // Linear interpolation for left side
        commands.push(GCode::InterpolationMode(InterpolationMode::Linear).into());
        commands.push(
            DCode::Operation(Operation::Interpolate(
                Some(Coordinates::new(
                    CoordinateNumber::try_from(0.0).unwrap(),
                    CoordinateNumber::try_from(5.0).unwrap(),
                    format,
                )),
                None,
            ))
            .into(),
        );

        // Bottom-left corner arc (counterclockwise)
        commands.push(GCode::InterpolationMode(InterpolationMode::CounterclockwiseCircular).into());
        commands.push(
            DCode::Operation(Operation::Interpolate(
                Some(Coordinates::new(
                    CoordinateNumber::try_from(5.0).unwrap(),
                    CoordinateNumber::try_from(0.0).unwrap(),
                    format,
                )),
                Some(CoordinateOffset::new(
                    CoordinateNumber::try_from(5.0).unwrap(),
                    CoordinateNumber::try_from(0.0).unwrap(),
                    format,
                )),
            ))
            .into(),
        );

        // Linear interpolation for bottom side
        commands.push(GCode::InterpolationMode(InterpolationMode::Linear).into());
        commands.push(
            DCode::Operation(Operation::Interpolate(
                Some(Coordinates::new(
                    CoordinateNumber::try_from(15.0).unwrap(),
                    CoordinateNumber::try_from(0.0).unwrap(),
                    format,
                )),
                None,
            ))
            .into(),
        );

        // Bottom-right corner arc (counterclockwise)
        commands.push(GCode::InterpolationMode(InterpolationMode::CounterclockwiseCircular).into());
        commands.push(
            DCode::Operation(Operation::Interpolate(
                Some(Coordinates::new(
                    CoordinateNumber::try_from(20.0).unwrap(),
                    CoordinateNumber::try_from(5.0).unwrap(),
                    format,
                )),
                Some(CoordinateOffset::new(
                    CoordinateNumber::try_from(0.0).unwrap(),
                    CoordinateNumber::try_from(5.0).unwrap(),
                    format,
                )),
            ))
            .into(),
        );

        // Linear interpolation for right side
        commands.push(GCode::InterpolationMode(InterpolationMode::Linear).into());
        commands.push(
            DCode::Operation(Operation::Interpolate(
                Some(Coordinates::new(
                    CoordinateNumber::try_from(20.0).unwrap(),
                    CoordinateNumber::try_from(10.0).unwrap(),
                    format,
                )),
                None,
            ))
            .into(),
        );

        // Top-right corner arc (counterclockwise)
        commands.push(GCode::InterpolationMode(InterpolationMode::CounterclockwiseCircular).into());
        commands.push(
            DCode::Operation(Operation::Interpolate(
                Some(Coordinates::new(
                    CoordinateNumber::try_from(15.0).unwrap(),
                    CoordinateNumber::try_from(15.0).unwrap(),
                    format,
                )),
                Some(CoordinateOffset::new(
                    CoordinateNumber::try_from(-5.0).unwrap(),
                    CoordinateNumber::try_from(0.0).unwrap(),
                    format,
                )),
            ))
            .into(),
        );

        // Linear interpolation for top side (back to start)
        commands.push(GCode::InterpolationMode(InterpolationMode::Linear).into());
        commands.push(
            DCode::Operation(Operation::Interpolate(
                Some(Coordinates::new(
                    CoordinateNumber::try_from(5.0).unwrap(),
                    CoordinateNumber::try_from(15.0).unwrap(),
                    format,
                )),
                None,
            ))
            .into(),
        );

        // and
        dump_gerber_source(&commands);

        // When
        let gerber_layer = GerberLayer::new(commands);
        let primitives = gerber_layer.primitives();
        println!("primitives");
        primitives
            .iter()
            .for_each(|primitive| println!("{:?}", primitive));

        // Then
        // Verify primitives count - should have 4 lines and 4 arcs and 8 circles
        assert_eq!(primitives.len(), 16);

        // Verify that we have the required groups
        for i in 0..16 {
            match i % 4 {
                0 => assert!(
                    matches!(primitives[i], GerberPrimitive::Circle { .. }),
                    "Expected Circle at index {}",
                    i
                ),
                1 => assert!(
                    matches!(primitives[i], GerberPrimitive::Arc { .. }),
                    "Expected Arc at index {}",
                    i
                ),
                2 => assert!(
                    matches!(primitives[i], GerberPrimitive::Circle { .. }),
                    "Expected Circle at index {}",
                    i
                ),
                3 => assert!(
                    matches!(primitives[i], GerberPrimitive::Line { .. }),
                    "Expected Line at index {}",
                    i
                ),
                _ => unreachable!(),
            }
        }

        // Define the expected positions for centers and radii first
        let expected_centers = [(5.0, 10.0), (5.0, 5.0), (15.0, 5.0), (15.0, 10.0)];

        // Collect all arcs for property testing
        let arcs: Vec<_> = primitives
            .iter()
            .cloned()
            .enumerate()
            .filter_map(|(i, p)| {
                if let GerberPrimitive::Arc(arc) = p {
                    Some((i, arc))
                } else {
                    None
                }
            })
            .collect();

        // Verify we have exactly 4 arcs
        assert_eq!(arcs.len(), 4, "Expected exactly 4 arcs");

        // Property 1: All sweep angles should be PI/2
        for (
            i,
            (
                arc_index,
                ArcGerberPrimitive {
                    sweep_angle, ..
                },
            ),
        ) in arcs.iter().enumerate()
        {
            assert!(
                (sweep_angle - FRAC_PI_2).abs() < f64::EPSILON,
                "Arc {} at index {} has sweep angle {} which is not PI/2 (expected {})",
                i,
                arc_index,
                sweep_angle,
                FRAC_PI_2
            );
        }

        // Property 2: All radii should be equal to corner_radius
        for (
            i,
            (
                arc_index,
                ArcGerberPrimitive {
                    radius, ..
                },
            ),
        ) in arcs.iter().enumerate()
        {
            assert_eq!(
                *radius, corner_radius,
                "Arc {} at index {} has radius {} which is not equal to corner_radius {}",
                i, arc_index, radius, corner_radius
            );
        }

        // Property 3: All line widths should be equal to line_width
        for (
            i,
            (
                arc_index,
                ArcGerberPrimitive {
                    width, ..
                },
            ),
        ) in arcs.iter().enumerate()
        {
            assert_eq!(
                *width, line_width,
                "Arc {} at index {} has width {} which is not equal to line_width {}",
                i, arc_index, width, line_width
            );
        }

        // Property 4: All arcs should have Add exposure
        for (
            i,
            (
                arc_index,
                ArcGerberPrimitive {
                    exposure, ..
                },
            ),
        ) in arcs.iter().enumerate()
        {
            assert!(
                matches!(*exposure, Exposure::Add),
                "Arc {} at index {} has exposure {:?} which is not Add",
                i,
                arc_index,
                exposure
            );
        }

        // Property 5: Centers should match expected positions
        for (
            center_index,
            (
                arc_index,
                ArcGerberPrimitive {
                    center, ..
                },
            ),
        ) in arcs.iter().enumerate()
        {
            let expected_center = expected_centers[center_index];
            let arc_center = (center.x, center.y);
            assert_eq!(
                arc_center, expected_center,
                "Arc {} at index {} has center {:?} which is not equal to expected {:?}",
                center_index, arc_index, arc_center, expected_center
            );
        }

        // Display start angles for each arc to document the pattern
        println!("Arc start angles (in radians):");
        for (
            i,
            (
                arc_index,
                ArcGerberPrimitive {
                    start_angle, ..
                },
            ),
        ) in arcs.iter().enumerate()
        {
            // Convert to degrees for more readable output
            let degrees = start_angle.to_degrees();
            println!(
                "Arc {}, index: {}, start_angle = {} rad ({}°)",
                i, arc_index, start_angle, degrees
            );
        }

        // Optionally, verify the specific pattern of start angles that was observed
        // This is kept separate as it's more of a documentation of the observed pattern
        // rather than an enforced property of the API
        let expected_start_angles = [FRAC_PI_2, PI, -FRAC_PI_2, 0.0];
        let angle_names = ["PI", "-PI/2", "0", "PI/2"]; // For better error messages

        for (
            idx,
            (
                (
                    arc_idx,
                    ArcGerberPrimitive {
                        start_angle, ..
                    },
                ),
                angle_name,
            ),
        ) in arcs
            .iter()
            .zip(angle_names.iter())
            .enumerate()
        {
            assert!(
                (start_angle - expected_start_angles[idx]).abs() < f64::EPSILON,
                "Arc at index {} has start_angle {} which doesn't match expected {} ({})",
                arc_idx,
                start_angle,
                angle_name,
                expected_start_angles[idx]
            );
        }
    }
}

#[cfg(test)]
mod circle_aperture_tests {
    use std::f64::consts::PI;

    use gerber_types::{
        Aperture, ApertureDefinition, Circle, Command, CoordinateFormat, CoordinateMode, CoordinateNumber, Coordinates,
        DCode, ExtendedCode, FunctionCode, Operation, Unit, ZeroOmission,
    };
    use nalgebra::Point2;

    use crate::ArcGerberPrimitive;
    use crate::testing::dump_gerber_source;
    use crate::types::Exposure;
    use crate::{GerberLayer, GerberPrimitive};

    #[test]
    fn test_circle_with_hole_rendering() {
        // Given: A circle aperture with a hole
        let outer_diameter = 2.5;
        let hole_diameter = 0.5;
        let center = Point2::new(0.0_f64, 0.0_f64);

        // Create an aperture definition that would be parsed from the Gerber file
        let aperture = Aperture::Circle(Circle {
            diameter: outer_diameter,
            hole_diameter: Some(hole_diameter),
        });

        let format = CoordinateFormat::new(ZeroOmission::Leading, CoordinateMode::Absolute, 2, 4);

        // Create commands that would define and use this aperture
        let commands = vec![
            // Set unit to millimeters
            Command::ExtendedCode(ExtendedCode::Unit(Unit::Millimeters)),
            Command::ExtendedCode(ExtendedCode::ApertureDefinition(ApertureDefinition::new(11, aperture))),
            Command::FunctionCode(FunctionCode::DCode(DCode::SelectAperture(11))),
            Command::FunctionCode(FunctionCode::DCode(DCode::Operation(Operation::Flash(Some(
                Coordinates::new(
                    CoordinateNumber::try_from(center.x).unwrap(),
                    CoordinateNumber::try_from(center.y).unwrap(),
                    format,
                ),
            ))))),
        ];

        // and
        dump_gerber_source(&commands);

        // When
        let layer = GerberLayer::new(commands);
        let primitives = layer.primitives();

        // Then
        assert_eq!(primitives.len(), 1);

        match &primitives[0] {
            GerberPrimitive::Arc(ArcGerberPrimitive {
                center: c,
                radius,
                width,
                start_angle,
                sweep_angle,
                exposure,
            }) => {
                assert_eq!(*c, center);

                // For correct rendering with StrokeKind::Middle
                // The radius should be midway between outer and inner radius
                let expected_radius = (outer_diameter / 2.0 + hole_diameter / 2.0) / 2.0;

                assert!(
                    (radius - expected_radius).abs() < f64::EPSILON,
                    "Radius should be midway between outer and inner radii ({}), got {}",
                    expected_radius,
                    radius
                );

                // Width should be the difference between outer and inner radius
                let expected_width = outer_diameter / 2.0 - hole_diameter / 2.0;
                assert!(
                    (width - expected_width).abs() < f64::EPSILON,
                    "Width should equal the difference between outer and inner radii ({}), got {}",
                    expected_width,
                    width
                );

                assert_eq!(*start_angle, 0.0);
                assert!(
                    (sweep_angle.abs() - 2.0 * PI).abs() < f64::EPSILON,
                    "Sweep angle should be 2π radians (full circle)"
                );
                assert_eq!(*exposure, Exposure::Add);
            }
            _ => panic!("Expected an Arc primitive for circle with hole"),
        }
    }
}

#[cfg(test)]
mod bounding_box_arc_tests {
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

    use rstest::rstest;

    use super::*;

    // Helper function to create a test arc
    fn create_arc_primitive(
        center_x: f64,
        center_y: f64,
        radius: f64,
        width: f64,
        start_angle: f64,
        sweep_angle: f64,
    ) -> GerberPrimitive {
        GerberPrimitive::Arc(ArcGerberPrimitive {
            center: Point2::new(center_x, center_y),
            radius,
            width,
            start_angle,
            sweep_angle,
            exposure: Exposure::Add,
        })
    }

    // This test is more result-orientated, requires no use of sin/cos/tan/PI/etc.
    #[test]
    pub fn test_full_circle() {
        // given
        let arc_primitive = ArcGerberPrimitive {
            center: Default::default(),
            radius: 100.0,
            width: 1.0,
            start_angle: 0.0_f64.to_radians(),
            sweep_angle: 0.0_f64.to_radians(),
            exposure: Exposure::Add,
        };

        // when
        let bbox = arc_primitive.bounding_box();

        // then
        println!("bbox: {:?}", bbox);
        // should be the same with as the diameter of the circle + half of the stroke width.
        assert_eq!(bbox.min, Point2::new(-100.5, -100.5));
        assert_eq!(bbox.max, Point2::new(100.5, 100.5));
    }

    // Test for full circles (behavior orientated)
    #[rstest]
    #[case(0.0, 0.0, 100.0, 0.0, 0.0)] // start = 0, sweep = 0 (special case for full circle)
    #[case(0.0, 0.0, 100.0, 0.0, 2.0 * PI)] // start = 0, sweep = 2π
    #[case(10.0, 5.0, 100.0, 0.0, 0.0)] // start = 0, sweep = 0 (special case for full circle)
    #[case(10.0, 5.0, 100.0, 0.0, 2.0 * PI)] // start = 0, sweep = 2π
    fn test_full_circle_bounds(
        #[case] center_y: f64,
        #[case] center_x: f64,
        #[case] radius: f64,
        #[case] start_angle: f64,
        #[case] sweep_angle: f64,
    ) {
        // Setup

        let width = 0.5;

        let arc = create_arc_primitive(center_x, center_y, radius, width, start_angle, sweep_angle);
        let primitives = vec![arc];

        let bbox = GerberLayer::calculate_bounding_box(&primitives);

        // For a full circle, the bounds should be center +/- (radius + half_width)
        let half_width = width / 2.0;

        // Verify the bounding box is approximately correct
        assert!(
            (bbox.min.x - (center_x - radius - half_width)).abs() < 1.0,
            "min.x should be approximately {}, got {}",
            center_x - radius - half_width,
            bbox.min.x
        );
        assert!(
            (bbox.min.y - (center_y - radius - half_width)).abs() < 1.0,
            "min.y should be approximately {}, got {}",
            center_y - radius - half_width,
            bbox.min.y
        );
        assert!(
            (bbox.max.x - (center_x + radius + half_width)).abs() < 1.0,
            "max.x should be approximately {}, got {}",
            center_x + radius + half_width,
            bbox.max.x
        );
        assert!(
            (bbox.max.y - (center_y + radius + half_width)).abs() < 1.0,
            "max.y should be approximately {}, got {}",
            center_y + radius + half_width,
            bbox.max.y
        );
    }

    // bbox should be the same as the stroke width, centered on the center
    #[rstest]
    #[case(0.0, 0.0, BoundingBox { min: Point2::new(-0.5, -0.5), max: Point2::new(0.5, 0.5)})]
    #[case(10.0, 10.0, BoundingBox { min: Point2::new(9.5, 9.5), max: Point2::new(10.5, 10.5)})]
    pub fn test_full_circle_zero_radius(
        #[case] center_y: f64,
        #[case] center_x: f64,
        #[case] expected_bbox: BoundingBox,
    ) {
        // given
        let arc_primitive = ArcGerberPrimitive {
            center: Point2::new(center_x, center_y),
            radius: 0.0,
            width: 1.0,
            start_angle: 0.0_f64.to_radians(),
            sweep_angle: 0.0_f64.to_radians(),
            exposure: Exposure::Add,
        };

        // when
        let bbox = arc_primitive.bounding_box();

        // then
        println!("bbox: {:?}, expected: {:?}", bbox, expected_bbox);
        assert_eq!(bbox.min, expected_bbox.min);
        assert_eq!(bbox.max, expected_bbox.max);
    }

    // Test for partial arcs
    #[rstest]
    #[case(0.0, FRAC_PI_2)] // 0° to 90°
    #[case(FRAC_PI_2, FRAC_PI_2)] // 90° to 180°
    #[case(PI, FRAC_PI_2)] // 180° to 270°
    #[case(PI + FRAC_PI_2, FRAC_PI_2)] // 270° to 360°
    fn test_quarter_arc_bounds(#[case] start_angle: f64, #[case] sweep_angle: f64) {
        // Setup
        let center_x = 5.0;
        let center_y = 5.0;
        let radius = 10.0;
        let width = 0.5;

        let arc = create_arc_primitive(center_x, center_y, radius, width, start_angle, sweep_angle);
        let primitives = vec![arc];

        // Execute
        let bbox = GerberLayer::calculate_bounding_box(&primitives);

        // Verify the bounding box contains the center point plus the arc
        let half_width = width / 2.0;
        let total_radius = radius + half_width;

        // The bounds shouldn't exceed center +/- (radius + half_width) in any direction
        assert!(bbox.min.x >= center_x - total_radius - 0.1);
        assert!(bbox.min.y >= center_y - total_radius - 0.1);
        assert!(bbox.max.x <= center_x + total_radius + 0.1);
        assert!(bbox.max.y <= center_y + total_radius + 0.1);

        // Verify the bounds contain the start and end points of the arc
        let start_x = center_x + radius * start_angle.cos();
        let start_y = center_y + radius * start_angle.sin();
        let end_x = center_x + radius * (start_angle + sweep_angle).cos();
        let end_y = center_y + radius * (start_angle + sweep_angle).sin();

        assert!(bbox.min.x <= start_x + 0.1);
        assert!(bbox.min.y <= start_y + 0.1);
        assert!(bbox.max.x >= start_x - 0.1);
        assert!(bbox.max.y >= start_y - 0.1);

        assert!(bbox.min.x <= end_x + 0.1);
        assert!(bbox.min.y <= end_y + 0.1);
        assert!(bbox.max.x >= end_x - 0.1);
        assert!(bbox.max.y >= end_y - 0.1);

        // The bounds should contain the center point, but only because they would naturally
        assert!(bbox.min.x <= center_x);
        assert!(bbox.min.y <= center_y);
        assert!(bbox.max.x >= center_x);
        assert!(bbox.max.y >= center_y);
    }

    // Test for negative sweeps (clockwise arcs)
    #[rstest]
    #[case(FRAC_PI_4, -FRAC_PI_4)] // Small negative sweep
    #[case(FRAC_PI_2, -FRAC_PI_2)] // Quarter negative sweep
    #[case(PI, -PI)] // Half negative sweep
    fn test_negative_sweep_arc_bounds(#[case] start_angle: f64, #[case] sweep_angle: f64) {
        // Setup
        let center_x = 5.0;
        let center_y = 5.0;
        let radius = 10.0;
        let width = 0.5;

        let arc = create_arc_primitive(center_x, center_y, radius, width, start_angle, sweep_angle);
        let primitives = vec![arc];

        // Execute
        let bbox = GerberLayer::calculate_bounding_box(&primitives);

        // Same verification as for positive sweeps
        let half_width = width / 2.0;
        let total_radius = radius + half_width;

        // The bounds shouldn't exceed center +/- (radius + half_width) in any direction
        assert!(bbox.min.x >= center_x - total_radius - 0.1);
        assert!(bbox.min.y >= center_y - total_radius - 0.1);
        assert!(bbox.max.x <= center_x + total_radius + 0.1);
        assert!(bbox.max.y <= center_y + total_radius + 0.1);

        // Verify the bounds contain the start and end points of the arc
        let start_x = center_x + radius * start_angle.cos();
        let start_y = center_y + radius * start_angle.sin();
        let end_x = center_x + radius * (start_angle + sweep_angle).cos();
        let end_y = center_y + radius * (start_angle + sweep_angle).sin();

        assert!(bbox.min.x <= start_x + 0.1);
        assert!(bbox.min.y <= start_y + 0.1);
        assert!(bbox.max.x >= start_x - 0.1);
        assert!(bbox.max.y >= start_y - 0.1);

        assert!(bbox.min.x <= end_x + 0.1);
        assert!(bbox.min.y <= end_y + 0.1);
        assert!(bbox.max.x >= end_x - 0.1);
        assert!(bbox.max.y >= end_y - 0.1);
    }

    // Test with offset center
    #[test]
    fn test_arc_offset_center() {
        // Test with a non-origin center
        let center_x = 15.0;
        let center_y = -10.0;
        let radius = 5.0;
        let width = 0.3;
        let start_angle = 0.0;
        let sweep_angle = FRAC_PI_2; // 90° sweep

        let arc = create_arc_primitive(center_x, center_y, radius, width, start_angle, sweep_angle);
        let primitives = vec![arc];

        let bbox = GerberLayer::calculate_bounding_box(&primitives);

        // Verify the bounds for offset center
        let half_width = width / 2.0;

        // The bounds must include at least the start and end points
        let start_x = center_x + radius * start_angle.cos();
        let start_y = center_y + radius * start_angle.sin();
        let end_x = center_x + radius * (start_angle + sweep_angle).cos();
        let end_y = center_y + radius * (start_angle + sweep_angle).sin();

        assert!(bbox.min.x <= start_x + 0.1);
        assert!(bbox.min.y <= start_y + 0.1);
        assert!(bbox.max.x >= start_x - 0.1);
        assert!(bbox.max.y >= start_y - 0.1);

        assert!(bbox.min.x <= end_x + 0.1);
        assert!(bbox.min.y <= end_y + 0.1);
        assert!(bbox.max.x >= end_x - 0.1);
        assert!(bbox.max.y >= end_y - 0.1);

        // For a 90° arc in the first quadrant, we expect:
        assert!(bbox.min.x >= center_x - half_width - 0.1); // min X should be near center
        assert!(bbox.min.y >= center_y - half_width - 0.1); // min Y should be near center
        assert!(bbox.max.x <= center_x + radius + half_width + 0.1); // max X should extend to right
        assert!(bbox.max.y <= center_y + radius + half_width + 0.1); // max Y should extend upward
    }
}
