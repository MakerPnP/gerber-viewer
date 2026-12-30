//! The final image, i.e. what would be on the photographic film.
//!
//! Spec 2.3 "The stream of the graphical objects creates the final image by superimposing the objects on the plane in the
//! order of the stream, with dark polarity objects darkening the plane and clear ones erasing all dark areas under them."
//!
//! All geometry is snapped to a single integer grid when curves are flattened, and stays on it until the image is
//! complete, so rounding errors do not accumulate as objects are combined.

use std::collections::HashMap;
use std::f64::consts::{FRAC_1_SQRT_2, FRAC_PI_2, FRAC_PI_4, PI};
use std::sync::Arc;

use gerber_types::{Polarity, Unit};
use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay::{Overlay, ShapeType};
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::i_float::int::point::IntPoint;
use log::warn;
use nalgebra::{Point2, Vector2};

use crate::geometry::{BoundingBox, flatten_arc_interior, flatten_circle, flatten_contour};
#[cfg(feature = "egui")]
use crate::image_mesh::{ImageMesh, MeshOptions};
use crate::layer::{GerberPrimitive, MoireGerberPrimitive, ThermalGerberPrimitive, WithBoundingBox};
use crate::objects::{
    ArcGeometry, ArcStroke, ContourSegment, DrawStroke, FlashAperture, GraphicalObject, ObjectShape, ObjectTransform,
    Pen,
};
use crate::types::Exposure;

const MILLIMETERS_PER_INCH: f64 = 25.4;

/// Settings used when a [`GerberImage`] is created.
#[derive(Debug, Clone)]
pub struct ImageOptions {
    /// Curves are replaced with straight lines, this is the maximum distance between the two.
    ///
    /// Always in millimeters, regardless of the units used by the gerber file.
    pub curve_tolerance: f64,
}

impl ImageOptions {
    pub(crate) fn curve_tolerance_in(&self, unit: Unit) -> f64 {
        match unit {
            Unit::Millimeters => self.curve_tolerance,
            Unit::Inches => self.curve_tolerance / MILLIMETERS_PER_INCH,
        }
    }
}

impl Default for ImageOptions {
    fn default() -> Self {
        Self {
            curve_tolerance: 0.001,
        }
    }
}

/// The result of combining all the objects in a gerber file.
///
/// Consists of filled shapes which do not overlap each other. Coordinates are in gerber units, and do not include the
/// [`GerberImageTransform`](crate::GerberImageTransform).
#[derive(Debug, Clone)]
pub struct GerberImage {
    shapes: Vec<ImageShape>,
    bounding_box: BoundingBox,
    /// true when there weren't any objects that have an area, as opposed to everything having been cleared.
    is_blank: bool,
    #[cfg(feature = "egui")]
    unit: Unit,
    /// Created when needed
    #[cfg(feature = "egui")]
    mesh: std::sync::OnceLock<Arc<ImageMesh>>,
}

/// A single filled area, with zero or more holes.
#[derive(Debug, Clone, PartialEq)]
pub struct ImageShape {
    /// The first contour is always the outer one
    contours: Vec<Vec<Point2<f64>>>,
    bounding_box: BoundingBox,
}

impl ImageShape {
    /// Counter-clockwise, the first vertex is not repeated at the end.
    pub fn outer(&self) -> &[Point2<f64>] {
        &self.contours[0]
    }

    /// Clockwise, the first vertex is not repeated at the end.
    pub fn holes(&self) -> &[Vec<Point2<f64>>] {
        &self.contours[1..]
    }

    /// The outer contour, followed by the holes.
    ///
    /// The directions are such that the shape can be filled using either the non-zero or the even-odd fill rule.
    pub fn contours(&self) -> &[Vec<Point2<f64>>] {
        &self.contours
    }

    pub fn bounding_box(&self) -> &BoundingBox {
        &self.bounding_box
    }

    /// The filled area, i.e. excluding the holes.
    pub fn area(&self) -> f64 {
        self.contours
            .iter()
            .map(|contour| signed_area(contour))
            .sum()
    }

    /// Returns true if the point is in the filled area, i.e. not in a hole.
    pub fn contains(&self, point: Point2<f64>) -> bool {
        if !self.bounding_box.contains(point) {
            return false;
        }

        self.contours
            .iter()
            .fold(false, |inside, contour| inside ^ is_inside_contour(contour, point))
    }
}

impl GerberImage {
    pub fn shapes(&self) -> &[ImageShape] {
        &self.shapes
    }

    /// Returns true if there's nothing to draw; Either there was nothing in the gerber file or everything was cleared.
    pub fn is_empty(&self) -> bool {
        self.shapes.is_empty()
    }

    #[cfg(feature = "egui")]
    pub(crate) fn mesh(&self) -> &ImageMesh {
        if let Some(mesh) = self.mesh.get() {
            return mesh;
        }

        let units_per_millimeter = match self.unit {
            Unit::Millimeters => 1.0,
            Unit::Inches => 1.0 / MILLIMETERS_PER_INCH,
        };
        // Must not be created inside `get_or_init`. While a rayon thread waits for its own work, it can start another task
        // that needs this same mesh, which would then wait forever.  At worst, the mesh is created more than once.
        let mesh = Arc::new(ImageMesh::new(self, MeshOptions {
            max_thickness: 1.0 * units_per_millimeter,
            min_thickness: 0.005 * units_per_millimeter,
        }));
        self.mesh.get_or_init(|| mesh)
    }

    pub(crate) fn is_blank(&self) -> bool {
        self.is_blank
    }

    /// Bounds of the filled areas. Things that have been cleared are not included.
    pub fn bounding_box(&self) -> &BoundingBox {
        &self.bounding_box
    }

    /// The total filled area, in square gerber units.
    pub fn area(&self) -> f64 {
        self.shapes
            .iter()
            .map(ImageShape::area)
            .sum()
    }

    /// Returns true if the point is in a filled area.
    pub fn contains(&self, point: Point2<f64>) -> bool {
        self.shapes
            .iter()
            .any(|shape| shape.contains(point))
    }

    #[profiling::function]
    pub(crate) fn from_objects(objects: &[GraphicalObject], unit: Unit, options: &ImageOptions) -> Self {
        let extents: Vec<f64> = objects
            .iter()
            .map(object_extent)
            .collect();

        let grid = Grid::for_extents(unit, &extents);
        let mut tracer = ObjectTracer {
            grid,
            tolerance: options.curve_tolerance_in(unit),
            flashes: HashMap::new(),
        };

        let mut film = Film::default();
        let mut is_blank = true;

        let objects: Vec<&GraphicalObject> = objects
            .iter()
            .zip(extents)
            .filter_map(|(object, extent)| {
                if !extent.is_finite() {
                    warn!("Ignoring object with invalid coordinates. object: {:?}", object);
                    return None;
                }
                Some(object)
            })
            .collect();

        for connected in objects.chunk_by(|a, b| is_connected(a, b, &grid)) {
            let contours = tracer.trace(connected);
            is_blank &= contours.is_empty();
            film.expose(connected[0].polarity, contours);
        }

        Self::from_film(film, &grid, is_blank, unit)
    }

    fn from_film(film: Film, grid: &Grid, is_blank: bool, #[allow(unused)] unit: Unit) -> Self {
        let mut bounding_box = BoundingBox::default();

        let shapes = film
            .develop()
            .into_iter()
            .map(|contours| {
                let contours: Vec<Vec<_>> = contours
                    .into_iter()
                    .map(|contour| {
                        contour
                            .into_iter()
                            .map(|point| grid.to_point(point))
                            .collect()
                    })
                    .collect();

                let shape = ImageShape {
                    bounding_box: BoundingBox::from_points(&contours[0]),
                    contours,
                };
                bounding_box.expand(&shape.bounding_box);
                shape
            })
            .collect();

        Self {
            shapes,
            bounding_box,
            is_blank,
            #[cfg(feature = "egui")]
            unit,
            #[cfg(feature = "egui")]
            mesh: Default::default(),
        }
    }
}

fn signed_area(contour: &[Point2<f64>]) -> f64 {
    let Some(origin) = contour.first() else { return 0.0 };

    // relative to the first vertex, for precision.
    contour
        .windows(2)
        .map(|edge| (edge[0] - origin).perp(&(edge[1] - origin)))
        .sum::<f64>()
        / 2.0
}

fn is_inside_contour(contour: &[Point2<f64>], point: Point2<f64>) -> bool {
    let mut inside = false;
    let Some(mut previous) = contour.last() else {
        return false;
    };

    for vertex in contour {
        if (vertex.y > point.y) != (previous.y > point.y) {
            let x = (previous.x - vertex.x) * (point.y - vertex.y) / (previous.y - vertex.y) + vertex.x;
            if point.x < x {
                inside = !inside;
            }
        }
        previous = vertex;
    }
    inside
}

type GridPoint = IntPoint<i32>;
type GridContour = Vec<GridPoint>;

#[derive(Debug, Clone, Copy)]
struct Grid {
    scale: f64,
}

impl Grid {
    /// The polygon operations require coordinates that are less than 2^30, this leaves some headroom.
    const LIMIT: f64 = (1 << 29) as f64;

    /// Decimal steps are used so that coordinates in gerber files, which are also decimal, are always exactly on the grid.
    fn new(unit: Unit, extent: f64) -> Self {
        let mut scale = match unit {
            // 1 nanometer, allows for coordinates up to 536mm from the origin.
            Unit::Millimeters => 1e6,
            // 2.54 nanometers, allows for coordinates up to 53 inches from the origin.
            Unit::Inches => 1e7,
        };

        while extent * scale > Self::LIMIT {
            scale /= 10.0;
        }

        Self {
            scale,
        }
    }

    /// * `extents` see [`object_extent`]
    fn for_extents(unit: Unit, extents: &[f64]) -> Self {
        let extent = extents
            .iter()
            .copied()
            .filter(|extent| extent.is_finite())
            .fold(0.0, f64::max);

        Self::new(unit, extent)
    }

    fn snap(&self, point: Point2<f64>) -> GridPoint {
        GridPoint::new(
            (point.x * self.scale).round() as i32,
            (point.y * self.scale).round() as i32,
        )
    }

    fn to_point(self, point: GridPoint) -> Point2<f64> {
        Point2::new(point.x as f64 / self.scale, point.y as f64 / self.scale)
    }
}

/// The maximum distance from 0,0, may be slightly over-estimated. Not finite if any of the coordinates aren't.
fn object_extent(object: &GraphicalObject) -> f64 {
    fn distance(point: Point2<f64>) -> f64 {
        point.x.hypot(point.y)
    }
    fn largest(distances: impl IntoIterator<Item = f64>) -> f64 {
        // `f64::max` ignores NaN
        distances
            .into_iter()
            .fold(0.0, |largest, distance| match distance.is_finite() {
                true => distance.max(largest),
                false => f64::INFINITY,
            })
    }

    let shape_extent = match &object.shape {
        ObjectShape::Flash(aperture) => largest(
            aperture
                .primitives
                .iter()
                .flat_map(|primitive| {
                    primitive
                        .bounding_box()
                        .vertices()
                        .into_iter()
                        .map(distance)
                }),
        ),
        ObjectShape::Draw(draw) => largest([draw.start, draw.end].map(distance)) + draw.pen.largest_width(),
        ObjectShape::Arc(stroke) => distance(stroke.arc.center) + stroke.arc.radius + stroke.pen.largest_width(),
        ObjectShape::Region(contours) => largest(contours.iter().flat_map(|contour| {
            contour
                .segments
                .iter()
                .map(|segment| match segment {
                    ContourSegment::Arc {
                        arc,
                        end,
                    } => largest([distance(arc.center) + arc.radius, distance(*end)]),
                    _ => distance(segment.end()),
                })
                .chain([distance(contour.start)])
        })),
    };

    distance(Point2::from(*object.transform.translation())) + shape_extent * object.transform.scale()
}

/// The photo-sensitive material.
///
/// The order of objects only matters when the polarity changes, so instead of applying each object to the film as they are
/// received, which would be extremely slow, consecutive objects that have the same polarity are applied together.
#[derive(Default)]
struct Film {
    shapes: Vec<Vec<GridContour>>,
    dark: Vec<GridContour>,
    clear: Vec<GridContour>,
}

impl Film {
    /// Contours *must* have a winding number of at least 1 for their filled area, and 0 elsewhere.
    fn expose(&mut self, polarity: Polarity, contours: impl IntoIterator<Item = GridContour>) {
        match polarity {
            Polarity::Dark => {
                if !self.clear.is_empty() {
                    self.apply();
                }
                self.dark.extend(contours);
            }
            Polarity::Clear => {
                // there might not be anything to clear yet
                if !self.shapes.is_empty() || !self.dark.is_empty() {
                    self.clear.extend(contours);
                }
            }
        }
    }

    fn apply(&mut self) {
        if self.dark.is_empty() && self.clear.is_empty() {
            return;
        }

        let capacity = self
            .shapes
            .iter()
            .flatten()
            .chain(&self.dark)
            .chain(&self.clear)
            .map(Vec::len)
            .sum();

        let mut overlay = Overlay::<i32>::new(capacity);
        overlay.add_source(&self.shapes, ShapeType::Subject);
        overlay.add_source(&self.dark, ShapeType::Subject);
        overlay.add_source(&self.clear, ShapeType::Clip);

        self.shapes = overlay.overlay(OverlayRule::Difference, FillRule::NonZero);
        self.dark.clear();
        self.clear.clear();
    }

    fn develop(mut self) -> Vec<Vec<GridContour>> {
        self.apply();

        for contours in &mut self.shapes {
            let mut is_outer = true;
            contours.retain(|contour| std::mem::take(&mut is_outer) || !is_rounding_error(contour));
        }
        self.shapes
    }
}

fn add(a: GridPoint, b: GridPoint) -> GridPoint {
    GridPoint::new(a.x + b.x, a.y + b.y)
}

fn subtract(a: GridPoint, b: GridPoint) -> GridPoint {
    GridPoint::new(a.x - b.x, a.y - b.y)
}

/// Part of a path that's drawn using a circle.
struct PathSegment {
    start: GridPoint,
    end: GridPoint,
    /// From the path to its right side, when looking from the start to the end.
    right: GridPoint,
    right_angle: f64,
}

impl PathSegment {
    /// The start and end must be different.
    fn new(start: GridPoint, end: GridPoint, radius: f64, grid: &Grid) -> Self {
        let direction = Vector2::new(end.x as f64 - start.x as f64, end.y as f64 - start.y as f64);
        let right = Vector2::new(direction.y, -direction.x) * (radius / direction.x.hypot(direction.y));

        Self {
            start,
            end,
            right: grid.snap(Point2::from(right)),
            right_angle: direction.y.atan2(direction.x) - FRAC_PI_2,
        }
    }

    /// The change in direction, in the range -PI..PI, positive when turning left.
    fn turn(&self, next: &Self) -> f64 {
        (next.right_angle - self.right_angle + PI).rem_euclid(2.0 * PI) - PI
    }
}

/// Returns true if `b` continues where `a` ended, using the same circular pen.
fn is_connected(a: &GraphicalObject, b: &GraphicalObject, grid: &Grid) -> bool {
    let (ObjectShape::Draw(draw_a), ObjectShape::Draw(draw_b)) = (&a.shape, &b.shape) else {
        return false;
    };
    let draw_a = draw_a.transformed(&a.transform);
    let draw_b = draw_b.transformed(&b.transform);

    matches!(draw_a.pen, Pen::Circle { .. })
        && a.polarity == b.polarity
        && draw_a.pen == draw_b.pen
        && grid.snap(draw_a.end) == grid.snap(draw_b.start)
}

/// Creates images of individual objects, using the same process and precision that's used to create the final image.
#[derive(Debug)]
pub(crate) struct ObjectImager {
    grid: Grid,
    tolerance: f64,
    unit: Unit,
}

impl ObjectImager {
    /// * `objects` all of the objects in the final image.
    /// * `curve_tolerance` in gerber units.
    pub fn new(objects: &[GraphicalObject], unit: Unit, curve_tolerance: f64) -> Self {
        let extents: Vec<f64> = objects
            .iter()
            .map(object_extent)
            .collect();

        Self {
            grid: Grid::for_extents(unit, &extents),
            tolerance: curve_tolerance,
            unit,
        }
    }

    /// In gerber units.
    pub fn curve_tolerance(&self) -> f64 {
        self.tolerance
    }

    /// The area which is affected by the object, regardless of its polarity.
    pub fn object_image(&self, object: &GraphicalObject) -> GerberImage {
        self.create_image(|tracer| match object_extent(object).is_finite() {
            true => tracer.trace(&[object]),
            // see `GerberImage::from_objects`
            false => Vec::new(),
        })
    }

    /// The area which is affected by a single primitive of an aperture, regardless of its exposure.
    pub fn primitive_image(&self, primitive: &GerberPrimitive, transform: &ObjectTransform) -> GerberImage {
        self.create_image(|tracer| tracer.trace_primitive(&primitive.transformed(transform)))
    }

    fn create_image(&self, trace: impl FnOnce(&mut ObjectTracer) -> Vec<GridContour>) -> GerberImage {
        let mut tracer = ObjectTracer {
            grid: self.grid,
            tolerance: self.tolerance,
            flashes: HashMap::new(),
        };
        let contours = trace(&mut tracer);
        let is_blank = contours.is_empty();

        let mut film = Film::default();
        film.expose(Polarity::Dark, contours);
        GerberImage::from_film(film, &self.grid, is_blank, self.unit)
    }
}

/// Converts objects into contours, which are suitable for [`Film::expose`].
struct ObjectTracer {
    grid: Grid,
    tolerance: f64,
    /// Most files flash the same few apertures many times.
    flashes: HashMap<(*const FlashAperture, [u64; 4]), Vec<GridContour>>,
}

impl ObjectTracer {
    /// Either a single object, or multiple that are connected, see [`is_connected`].
    fn trace(&mut self, connected: &[&GraphicalObject]) -> Vec<GridContour> {
        let object = connected[0];
        let transform = &object.transform;

        match &object.shape {
            ObjectShape::Flash(aperture) => {
                let position = self
                    .grid
                    .snap(Point2::from(*transform.translation()));

                self.trace_aperture(aperture, transform)
                    .iter()
                    .map(|contour| {
                        contour
                            .iter()
                            .map(|point| GridPoint::new(point.x + position.x, point.y + position.y))
                            .collect()
                    })
                    .collect()
            }
            ObjectShape::Draw(draw) => {
                let draw = draw.transformed(transform);
                match draw.pen {
                    Pen::Circle {
                        diameter,
                    } => {
                        let draws = connected
                            .iter()
                            .filter_map(|object| match &object.shape {
                                ObjectShape::Draw(draw) => Some(draw.transformed(&object.transform)),
                                _ => None,
                            });
                        self.trace_draws(draws, diameter)
                            .into_iter()
                            .collect()
                    }
                    Pen::Rectangle {
                        half_width,
                        half_height,
                    } => {
                        let path = [draw.start, draw.end].map(|point| self.grid.snap(point));
                        self.trace_swept_rectangle(&path, half_width, half_height)
                    }
                }
            }
            ObjectShape::Arc(stroke) => {
                let ArcStroke {
                    arc,
                    pen,
                } = stroke.transformed(transform);
                match pen {
                    Pen::Circle {
                        diameter,
                    } => self.trace_arc(&arc, diameter),
                    Pen::Rectangle {
                        half_width,
                        half_height,
                    } => {
                        let path: Vec<_> = self
                            .flatten_arc(arc.radius, arc.start_angle, arc.turn_angle())
                            .into_iter()
                            .map(self.offset_from(arc.center))
                            .collect();
                        self.trace_swept_rectangle(&path, half_width, half_height)
                    }
                }
            }
            ObjectShape::Region(contours) => contours
                .iter()
                .flat_map(|contour| {
                    let vertices = flatten_contour(&contour.transformed(transform), self.tolerance);
                    self.trace_outline(vertices)
                })
                .collect(),
        }
    }

    /// The result is relative to the flash position.
    fn trace_aperture(&mut self, aperture: &Arc<FlashAperture>, transform: &ObjectTransform) -> &[GridContour] {
        let linear = transform.linear();
        let key = (Arc::as_ptr(aperture), [
            linear.m11.to_bits(),
            linear.m12.to_bits(),
            linear.m21.to_bits(),
            linear.m22.to_bits(),
        ]);

        if !self.flashes.contains_key(&key) {
            let transform = transform.without_translation();
            let mut film = Film::default();

            for primitive in &aperture.primitives {
                let polarity = match primitive.exposure() {
                    Exposure::Add => Polarity::Dark,
                    Exposure::CutOut => Polarity::Clear,
                };
                film.expose(polarity, self.trace_primitive(&primitive.transformed(&transform)));
            }

            if let Some(diameter) = aperture.hole_diameter {
                let radius = diameter / 2.0 * transform.scale();
                film.expose(Polarity::Clear, self.trace_circle(Point2::origin(), radius));
            }

            let contours = film
                .develop()
                .into_iter()
                .flatten()
                .collect();
            self.flashes.insert(key, contours);
        }

        &self.flashes[&key]
    }

    fn trace_primitive(&self, primitive: &GerberPrimitive) -> Vec<GridContour> {
        match primitive {
            GerberPrimitive::Circle(circle) => self
                .trace_circle(circle.center, circle.diameter / 2.0)
                .into_iter()
                .collect(),
            GerberPrimitive::Rectangle(rectangle) => {
                let min = rectangle.origin;
                let max = min + Vector2::new(rectangle.width, rectangle.height);
                self.trace_outline(vec![min, Point2::new(max.x, min.y), max, Point2::new(min.x, max.y)])
            }
            GerberPrimitive::Ring(ring) => self.trace_ring(ring.center, ring.radius, ring.width),
            GerberPrimitive::Thermal(thermal) => self.trace_thermal(thermal),
            GerberPrimitive::Moire(moire) => self.trace_moire(moire),
            GerberPrimitive::Polygon(polygon) => self.trace_outline(
                polygon
                    .vertices
                    .iter()
                    .map(|vertex| polygon.center + vertex.coords)
                    .collect(),
            ),
        }
    }

    /// Offsets are snapped separately from the center, so that everything drawn using the same circle at the same position
    /// has identical vertices.
    fn offset_from(&self, center: Point2<f64>) -> impl Fn(Vector2<f64>) -> GridPoint + '_ {
        let center = self.grid.snap(center);
        move |offset| {
            let offset = self.grid.snap(Point2::from(offset));
            GridPoint::new(center.x + offset.x, center.y + offset.y)
        }
    }

    fn trace_circle(&self, center: Point2<f64>, radius: f64) -> Option<GridContour> {
        if radius <= 0.0 {
            return None;
        }
        let contour = flatten_circle(radius, self.tolerance)
            .into_iter()
            .map(self.offset_from(center))
            .collect();

        counter_clockwise(contour)
    }

    fn trace_ring(&self, center: Point2<f64>, radius: f64, width: f64) -> Vec<GridContour> {
        self.trace_annulus(center, radius + width / 2.0, radius - width / 2.0)
    }

    /// There's no hole if the inner radius is 0, or less.
    fn trace_annulus(&self, center: Point2<f64>, outer_radius: f64, inner_radius: f64) -> Vec<GridContour> {
        let outer = self.trace_circle(center, outer_radius);
        let inner = self
            .trace_circle(center, inner_radius)
            .map(|mut contour| {
                contour.reverse();
                contour
            });

        outer.into_iter().chain(inner).collect()
    }

    /// Four separate contours, one between each of the gaps.
    fn trace_thermal(&self, thermal: &ThermalGerberPrimitive) -> Vec<GridContour> {
        let ThermalGerberPrimitive {
            center,
            outer_radius,
            inner_radius,
            gap,
            rotation,
            ..
        } = *thermal;

        if gap <= 0.0 {
            return self.trace_annulus(center, outer_radius, inner_radius);
        }

        // Where the edges of two gaps cross. The inner circle disappears when it doesn't reach this.
        let corner_radius = gap * FRAC_1_SQRT_2;

        (0..4)
            .filter_map(|quadrant| {
                let start_angle = rotation + quadrant as f64 * FRAC_PI_2;
                let edge = |radius: f64| {
                    let gap_angle = thermal.gap_angle(radius);
                    self.flatten_arc(radius, start_angle + gap_angle, FRAC_PI_2 - 2.0 * gap_angle)
                };
                let inner = match inner_radius > corner_radius {
                    true => edge(inner_radius),
                    false => vec![to_vertex(start_angle + FRAC_PI_4, corner_radius)],
                };

                let contour = edge(outer_radius)
                    .into_iter()
                    .chain(inner.into_iter().rev())
                    .map(self.offset_from(center))
                    .collect();
                counter_clockwise(contour)
            })
            .collect()
    }

    fn trace_moire(&self, moire: &MoireGerberPrimitive) -> Vec<GridContour> {
        let rings = moire
            .rings()
            .flat_map(|(outer_radius, inner_radius)| self.trace_annulus(moire.center, outer_radius, inner_radius));

        let crosshair = moire
            .crosshair()
            .into_iter()
            .flat_map(|(length, thickness)| {
                [0.0, FRAC_PI_2].map(|angle| {
                    let along = to_vertex(moire.rotation + angle, length / 2.0);
                    let across = to_vertex(moire.rotation + angle + FRAC_PI_2, thickness / 2.0);
                    let corners = [-along - across, along - across, along + across, across - along];
                    counter_clockwise(
                        corners
                            .map(self.offset_from(moire.center))
                            .to_vec(),
                    )
                })
            })
            .flatten();

        rings.chain(crosshair).collect()
    }

    /// Includes both ends of the arc. The vertices are relative to the center.
    fn flatten_arc(&self, radius: f64, start_angle: f64, sweep_angle: f64) -> Vec<Vector2<f64>> {
        [to_vertex(start_angle, radius)]
            .into_iter()
            .chain(flatten_arc_interior(radius, start_angle, sweep_angle, self.tolerance))
            .chain([to_vertex(start_angle + sweep_angle, radius)])
            .collect()
    }

    /// Each draw must start where the previous one ended, and use a circular pen with the same diameter.
    ///
    /// Creating a single outline, instead of one for each draw, results in far fewer edges to combine: files can contain
    /// curves, and copper pours, that consist of many thousands of tiny draws.
    fn trace_draws(&self, draws: impl IntoIterator<Item = DrawStroke>, diameter: f64) -> Option<GridContour> {
        let mut draws = draws.into_iter();
        let first = draws.next()?;
        let radius = diameter / 2.0;
        if radius <= 0.0 {
            return None;
        }

        let mut path = vec![self.grid.snap(first.start), self.grid.snap(first.end)];
        path.extend(draws.map(|draw| self.grid.snap(draw.end)));
        path.dedup();

        if let [point] = path[..] {
            return self.trace_circle(self.grid.to_point(point), radius);
        }

        let segments: Vec<PathSegment> = path
            .windows(2)
            .map(|points| PathSegment::new(points[0], points[1], radius, &self.grid))
            .collect();

        Some(self.trace_segments(&segments, radius))
    }

    /// The outline goes along the right side of the path, around its end, back along the other side and around its start.
    ///
    /// It takes a shortcut on the inside of each corner, where it crosses itself. This only ever increases the winding number
    /// of areas that are filled, so it doesn't cause holes, even if the path crosses itself, reverses, or has segments that
    /// are shorter than the radius.
    fn trace_segments(&self, segments: &[PathSegment], radius: f64) -> GridContour {
        let around = |center: GridPoint, start_angle: f64, sweep_angle: f64| {
            let vertices = match sweep_angle > 0.0 {
                true => flatten_arc_interior(radius, start_angle, sweep_angle, self.tolerance),
                false => vec![],
            };
            vertices
                .into_iter()
                .map(move |vertex| add(center, self.grid.snap(Point2::from(vertex))))
        };

        let mut contour = GridContour::new();

        for (index, segment) in segments.iter().enumerate() {
            contour.push(add(segment.start, segment.right));
            contour.push(add(segment.end, segment.right));

            let sweep_angle = match segments.get(index + 1) {
                Some(next) => segment.turn(next),
                None => PI,
            };
            contour.extend(around(segment.end, segment.right_angle, sweep_angle));
        }

        for (index, segment) in segments.iter().enumerate().rev() {
            contour.push(subtract(segment.end, segment.right));
            contour.push(subtract(segment.start, segment.right));

            let sweep_angle = match index {
                0 => PI,
                _ => -segments[index - 1].turn(segment),
            };
            contour.extend(around(segment.start, segment.right_angle + PI, sweep_angle));
        }

        contour
    }

    /// Everything that's covered when a rectangle is moved along a path. Creates an overlapping contour for each segment.
    ///
    /// Spec 8.2.3 "The rectangle is not automatically rotated to align with the line being stroked."
    fn trace_swept_rectangle(
        &self,
        path: &[GridPoint],
        half_width: Vector2<f64>,
        half_height: Vector2<f64>,
    ) -> Vec<GridContour> {
        // Offsets are snapped separately, so that the contours have identical vertices where they meet.
        let corner = half_width + half_height;
        let adjacent_corner = half_width - half_height;
        let corners =
            [corner, adjacent_corner, -corner, -adjacent_corner].map(|offset| self.grid.snap(Point2::from(offset)));

        path.windows(2)
            .filter_map(|segment| {
                let vertices = segment
                    .iter()
                    .flat_map(|center| corners.map(|corner| add(*center, corner)))
                    .collect();
                convex_hull(vertices)
            })
            .collect()
    }

    fn trace_arc(&self, arc: &ArcGeometry, width: f64) -> Vec<GridContour> {
        if width <= 0.0 {
            return vec![];
        }
        if arc.is_full_circle() {
            return self.trace_ring(arc.center, arc.radius, width);
        }

        // Everything between the start and end angles, which is within `half_width` of the arc.
        let half_width = width / 2.0;
        let edge = |radius: f64| self.flatten_arc(radius, arc.start_angle, arc.sweep_angle);

        let inner_radius = arc.radius - half_width;
        let inner: Vec<_> = match inner_radius > 0.0 {
            true => edge(inner_radius),
            false => vec![Vector2::new(0.0, 0.0)],
        };
        let sector = edge(arc.radius + half_width)
            .into_iter()
            .chain(inner.into_iter().rev())
            .map(self.offset_from(arc.center))
            .collect();

        // Everything else that is within `half_width` of the arc is covered by the circles at either end.
        let caps = [arc.start_angle, arc.end_angle()]
            .into_iter()
            .filter_map(|angle| self.trace_circle(arc.center + to_vertex(angle, arc.radius), half_width));

        counter_clockwise(sector)
            .into_iter()
            .chain(caps)
            .collect()
    }

    /// The outline may be in any direction, and may have holes made using cut-ins.
    fn trace_outline(&self, vertices: Vec<Point2<f64>>) -> Vec<GridContour> {
        let contour: GridContour = vertices
            .into_iter()
            .map(|vertex| self.grid.snap(vertex))
            .collect();

        if contour.len() < 3 {
            return vec![];
        }

        if contour.len() == 3 {
            return counter_clockwise(contour)
                .into_iter()
                .collect();
        }

        Overlay::<i32>::from_subj(&contour)
            .overlay(OverlayRule::Subject, FillRule::EvenOdd)
            .into_iter()
            .flatten()
            .collect()
    }
}

fn to_vertex(angle: f64, radius: f64) -> Vector2<f64> {
    Vector2::new(angle.cos(), angle.sin()) * radius
}

/// The positions where edges cross are rounded to the grid, which can result in holes that are narrower than the grid.
fn is_rounding_error(hole: &GridContour) -> bool {
    const MIN_WIDTH: f64 = 2.0;

    let Some(mut previous) = hole.last() else {
        return true;
    };
    let mut double_area = 0_i128;
    let mut perimeter = 0.0;

    for vertex in hole {
        double_area += (previous.x as i64 * vertex.y as i64 - vertex.x as i64 * previous.y as i64) as i128;
        perimeter += (vertex.x as f64 - previous.x as f64).hypot(vertex.y as f64 - previous.y as f64);
        previous = vertex;
    }

    (double_area.abs() as f64) < MIN_WIDTH * perimeter
}

/// The vertices of the result are counter-clockwise. Returns `None` if there's no area.
fn convex_hull(mut points: Vec<GridPoint>) -> Option<GridContour> {
    fn is_left_turn(a: GridPoint, b: GridPoint, c: GridPoint) -> bool {
        let cross = |ux: i64, uy: i64, vx: i64, vy: i64| ux as i128 * vy as i128 - uy as i128 * vx as i128;
        cross(
            b.x as i64 - a.x as i64,
            b.y as i64 - a.y as i64,
            c.x as i64 - b.x as i64,
            c.y as i64 - b.y as i64,
        ) > 0
    }
    // From one end to the other, excluding the last point.
    fn half_hull(points: impl Iterator<Item = GridPoint>) -> GridContour {
        let mut hull = GridContour::new();
        for point in points {
            while hull.len() >= 2 && !is_left_turn(hull[hull.len() - 2], hull[hull.len() - 1], point) {
                hull.pop();
            }
            hull.push(point);
        }
        hull.pop();
        hull
    }

    points.sort_unstable_by_key(|point| (point.x, point.y));
    points.dedup();

    let mut hull = half_hull(points.iter().copied());
    hull.extend(half_hull(points.iter().rev().copied()));

    (hull.len() >= 3).then_some(hull)
}

/// Returns `None` if the contour doesn't have an area.
fn counter_clockwise(mut contour: GridContour) -> Option<GridContour> {
    let mut previous = contour.last()?;
    let mut area = 0_i128;

    for vertex in &contour {
        area += (previous.x as i64 * vertex.y as i64 - vertex.x as i64 * previous.y as i64) as i128;
        previous = vertex;
    }

    if area == 0 {
        return None;
    }
    if area < 0 {
        contour.reverse();
    }
    Some(contour)
}

#[cfg(test)]
mod path_tests {
    use rand::rngs::SmallRng;
    use rand::{RngExt, SeedableRng};
    use rstest::rstest;

    use super::*;

    fn tracer() -> ObjectTracer {
        ObjectTracer {
            grid: Grid::new(Unit::Millimeters, 100.0),
            tolerance: 0.001,
            flashes: HashMap::new(),
        }
    }

    fn area(shapes: &[Vec<GridContour>], grid: &Grid) -> f64 {
        shapes
            .iter()
            .flatten()
            .map(|contour| {
                let contour: Vec<_> = contour
                    .iter()
                    .map(|point| grid.to_point(*point))
                    .collect();
                signed_area(&contour)
            })
            .sum()
    }

    /// A path must cover the same area as its individual segments do.
    fn assert_matches_segments(points: &[(f64, f64)], width: f64) {
        let tracer = tracer();
        let draws: Vec<_> = points
            .windows(2)
            .map(|points| DrawStroke {
                start: Point2::new(points[0].0, points[0].1),
                end: Point2::new(points[1].0, points[1].1),
                pen: Pen::Circle {
                    diameter: width,
                },
            })
            .collect();

        let develop = |contours: Vec<GridContour>| {
            let mut film = Film::default();
            film.expose(Polarity::Dark, contours);
            film.develop()
        };
        let joined = develop(
            tracer
                .trace_draws(draws.iter().copied(), width)
                .into_iter()
                .collect(),
        );
        let separate = develop(
            draws
                .iter()
                .filter_map(|draw| tracer.trace_draws([*draw], width))
                .collect(),
        );

        let mut overlay = Overlay::<i32>::new(0);
        overlay.add_source(&joined, ShapeType::Subject);
        overlay.add_source(&separate, ShapeType::Clip);
        let difference = overlay.overlay(OverlayRule::Xor, FillRule::NonZero);

        // Due to rounding, and circles being approximated. Equivalent to the outline being off by a few nanometers.
        let length: f64 = draws
            .iter()
            .map(|draw| {
                (draw.end - draw.start)
                    .x
                    .hypot((draw.end - draw.start).y)
                    + width
            })
            .sum();
        let tolerance = length * 5e-6;
        let difference = area(&difference, &tracer.grid);
        assert!(
            difference <= tolerance,
            "difference: {}, tolerance: {}, points: {:?}",
            difference,
            tolerance,
            points
        );

        let hole_count = |shapes: &[Vec<GridContour>]| {
            shapes
                .iter()
                .map(|contours| contours.len() - 1)
                .sum::<usize>()
        };
        assert_eq!(hole_count(&joined), hole_count(&separate), "points: {:?}", points);
    }

    #[rstest]
    #[case::straight(&[(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)])]
    #[case::left(&[(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)])]
    #[case::right(&[(0.0, 0.0), (2.0, 0.0), (2.0, -2.0)])]
    #[case::sharp(&[(0.0, 0.0), (2.0, 0.0), (0.0, 0.1)])]
    #[case::reversed(&[(0.0, 0.0), (2.0, 0.0), (1.0, 0.0)])]
    #[case::reversed_diagonal(&[(0.0, 0.0), (2.0, 1.7), (0.0, 0.0)])]
    #[case::square(&[(0.0, 0.0), (3.0, 0.0), (3.0, 3.0), (0.0, 3.0), (0.0, 0.0)])]
    #[case::crossing(&[(0.0, 0.0), (3.0, 0.0), (3.0, 3.0), (1.0, 3.0), (1.0, -3.0)])]
    #[case::loop_smaller_than_width(&[(0.0, 0.0), (0.2, 0.0), (0.2, 0.2), (0.0, 0.2), (0.0, 0.0)])]
    #[case::segments_shorter_than_width(&[(0.0, 0.0), (0.1, 0.0), (0.1, 0.1), (0.2, 0.1), (0.2, -2.0)])]
    #[case::repeated_points(&[(0.0, 0.0), (0.0, 0.0), (1.0, 0.0), (1.0, 0.0), (1.0, 1.0)])]
    #[case::dot(&[(1.0, 1.0), (1.0, 1.0), (1.0, 1.0)])]
    fn test_path_matches_segments(#[case] points: &[(f64, f64)]) {
        assert_matches_segments(points, 1.0);
    }

    /// i.e. how files that do not use arcs draw curves
    #[rstest]
    #[case::clearance(0.6, 0.1, 0.2)]
    #[case::tight(0.15, 0.02, 0.25)]
    #[case::tiny_segments(1.0, 0.013, 0.4)]
    fn test_curves_match_segments(#[case] radius: f64, #[case] segment_length: f64, #[case] width: f64) {
        let segment_count = (2.0 * PI * radius / segment_length).ceil();

        for start_angle in 0..20 {
            let points: Vec<_> = (0..=segment_count as usize)
                .map(|index| {
                    let angle = start_angle as f64 + 2.0 * PI * index as f64 / segment_count;
                    (radius * angle.cos(), radius * angle.sin())
                })
                .collect();
            assert_matches_segments(&points, width);
        }
    }

    #[rstest]
    #[case::short_segments(0.05)]
    #[case::medium_segments(0.3)]
    #[case::long_segments(1.5)]
    fn test_random_curves_match_segments(#[case] max_segment_length: f64) {
        let mut rng = SmallRng::seed_from_u64(1);

        for _ in 0..50 {
            let max_turn = rng.random_range(0.01..1.0);
            let (mut x, mut y, mut direction) = (0.0_f64, 0.0_f64, 0.0_f64);
            let points: Vec<_> = (0..60)
                .map(|_| {
                    direction += rng.random_range(-max_turn..max_turn);
                    let length = rng.random_range(0.01..max_segment_length);
                    x += direction.cos() * length;
                    y += direction.sin() * length;
                    (x, y)
                })
                .collect();
            assert_matches_segments(&points, rng.random_range(0.05..1.0));
        }
    }

    #[rstest]
    #[case::short_segments(0.3)]
    #[case::medium_segments(2.0)]
    #[case::long_segments(20.0)]
    fn test_random_paths_match_segments(#[case] size: f64) {
        let mut rng = SmallRng::seed_from_u64(1);

        for _ in 0..50 {
            let points: Vec<_> = (0..30)
                .map(|_| (rng.random_range(0.0..size), rng.random_range(0.0..size)))
                .collect();
            assert_matches_segments(&points, 1.0);
        }
    }
}

/// Compares the image with the painter's algorithm: the last object which covers a point determines if it's dark or clear.
///
/// The objects are evaluated using their exact definitions, i.e. without flattening or polygon operations.
#[cfg(all(test, feature = "parser"))]
mod painters_algorithm_tests {
    use std::io::BufReader;
    use std::path::{Path, PathBuf};

    use gerber_types::{
        Aperture, ApertureDefinition, ApertureMacro, Command, ExtendedCode, MacroDecimal, MoirePrimitive,
    };
    use nalgebra::Matrix2;
    use rand::rngs::SmallRng;
    use rand::{RngExt, SeedableRng};

    use super::*;
    use crate::interpreter::{build_objects, find_unit};

    fn distance(a: Point2<f64>, b: Point2<f64>) -> f64 {
        (a.x - b.x).hypot(a.y - b.y)
    }

    fn arc_covers(arc: &ArcGeometry, half_width: f64, point: Point2<f64>) -> bool {
        (distance(arc.center, point) - arc.radius).abs() <= half_width && is_in_sector(arc, point)
    }

    /// Between the start and end of the arc, as seen from its center.
    fn is_in_sector(arc: &ArcGeometry, point: Point2<f64>) -> bool {
        let angle = (point.y - arc.center.y).atan2(point.x - arc.center.x);
        let turned = (angle - arc.start_angle) * arc.sweep_angle.signum();
        arc.is_full_circle() || turned.rem_euclid(std::f64::consts::TAU) <= arc.sweep_angle.abs()
    }

    /// Converts to coordinates where the sides of the rectangle are at -1 and 1.
    fn to_rectangle(offset: Vector2<f64>, half_width: Vector2<f64>, half_height: Vector2<f64>) -> Vector2<f64> {
        Vector2::new(
            offset.dot(&half_width) / half_width.dot(&half_width),
            offset.dot(&half_height) / half_height.dot(&half_height),
        )
    }

    /// Returns true if any part of the line, from `start` to `start + direction`, is in a rectangle around 0,0.
    fn line_reaches_rectangle(start: Vector2<f64>, direction: Vector2<f64>) -> bool {
        let (mut first, mut last) = (0.0_f64, 1.0_f64);
        for (start, direction) in [(start.x, direction.x), (start.y, direction.y)] {
            if direction == 0.0 {
                if start.abs() > 1.0 {
                    return false;
                }
                continue;
            }
            let (a, b) = ((-1.0 - start) / direction, (1.0 - start) / direction);
            first = first.max(a.min(b));
            last = last.min(a.max(b));
        }
        first <= last
    }

    /// The rectangle is symmetrical, so it covers the point from a position on the arc if, and only if, the arc crosses a
    /// rectangle around the point.
    fn arc_reaches_rectangle(
        arc: &ArcGeometry,
        point: Point2<f64>,
        half_width: Vector2<f64>,
        half_height: Vector2<f64>,
    ) -> bool {
        // either one end is in the rectangle
        let starts_inside = {
            let start = arc.center + Vector2::new(arc.start_angle.cos(), arc.start_angle.sin()) * arc.radius;
            let offset = to_rectangle(start - point, half_width, half_height);
            offset.x.abs().max(offset.y.abs()) <= 1.0
        };
        // or it crosses one of the sides
        let crosses_side = |middle: Vector2<f64>, half_side: Vector2<f64>| {
            let from_center = point + middle - arc.center;
            // solve |from_center + half_side * t| = radius
            let a = half_side.dot(&half_side);
            let b = 2.0 * from_center.dot(&half_side);
            let c = from_center.dot(&from_center) - arc.radius * arc.radius;
            let discriminant = b * b - 4.0 * a * c;

            discriminant >= 0.0
                && [-1.0, 1.0].into_iter().any(|sign| {
                    let t = (-b + sign * discriminant.sqrt()) / (2.0 * a);
                    t.abs() <= 1.0 && is_in_sector(arc, point + middle + half_side * t)
                })
        };

        starts_inside
            || crosses_side(half_width, half_height)
            || crosses_side(-half_width, half_height)
            || crosses_side(half_height, half_width)
            || crosses_side(-half_height, half_width)
    }

    fn primitive_covers(primitive: &GerberPrimitive, point: Point2<f64>) -> bool {
        let unrotated = |center: Point2<f64>, rotation: f64| {
            let offset = point - center;
            let (sin, cos) = rotation.sin_cos();
            (offset.x * cos + offset.y * sin, offset.y * cos - offset.x * sin)
        };

        match primitive {
            GerberPrimitive::Circle(circle) => distance(circle.center, point) <= circle.diameter / 2.0,
            GerberPrimitive::Rectangle(rectangle) => {
                let offset = point - rectangle.origin;
                (0.0..=rectangle.width).contains(&offset.x) && (0.0..=rectangle.height).contains(&offset.y)
            }
            GerberPrimitive::Ring(ring) => (distance(ring.center, point) - ring.radius).abs() <= ring.width / 2.0,
            GerberPrimitive::Moire(moire) => {
                let (x, y) = unrotated(moire.center, moire.rotation);
                let is_in_ring = (0..moire.max_rings).any(|index| {
                    let outer = moire.outer_radius - index as f64 * (moire.ring_thickness + moire.gap);
                    outer > 0.0 && (outer - moire.ring_thickness..=outer).contains(&x.hypot(y))
                });
                let is_in_crosshair = x.abs().max(y.abs()) <= moire.crosshair_length / 2.0
                    && x.abs().min(y.abs()) <= moire.crosshair_thickness / 2.0;

                is_in_ring || is_in_crosshair
            }
            GerberPrimitive::Thermal(thermal) => {
                let (x, y) = unrotated(thermal.center, thermal.rotation);

                (thermal.inner_radius..=thermal.outer_radius).contains(&x.hypot(y))
                    && x.abs().min(y.abs()) >= thermal.gap / 2.0
            }
            GerberPrimitive::Polygon(polygon) => is_inside_contour(&polygon.vertices, point - polygon.center.coords),
        }
    }

    fn covers(object: &GraphicalObject, point: Point2<f64>) -> bool {
        let m = object.transform.linear();
        let determinant = m.m11 * m.m22 - m.m12 * m.m21;
        let inverse = Matrix2::new(m.m22, -m.m12, -m.m21, m.m11) / determinant;
        let point = Point2::from(inverse * (point.coords - object.transform.translation()));

        let is_without_width = match &object.shape {
            ObjectShape::Draw(draw) => draw.pen.largest_width() == 0.0,
            ObjectShape::Arc(stroke) => stroke.pen.largest_width() == 0.0,
            _ => false,
        };
        if is_without_width {
            return false;
        }

        match &object.shape {
            ObjectShape::Flash(aperture) => {
                let is_hole = aperture
                    .hole_diameter
                    .is_some_and(|diameter| distance(Point2::origin(), point) < diameter / 2.0);
                let last = aperture
                    .primitives
                    .iter()
                    .rfind(|primitive| primitive_covers(primitive, point));

                !is_hole && last.is_some_and(|primitive| primitive.exposure() == Exposure::Add)
            }
            ObjectShape::Draw(draw) => {
                let direction = draw.end - draw.start;
                let diameter = match draw.pen {
                    Pen::Circle {
                        diameter,
                    } => diameter,
                    Pen::Rectangle {
                        half_width,
                        half_height,
                    } => {
                        let start = to_rectangle(point - draw.start, half_width, half_height);
                        let direction = to_rectangle(direction, half_width, half_height);
                        return line_reaches_rectangle(start, -direction);
                    }
                };
                let length_squared = direction.dot(&direction);
                let progress = match length_squared > 0.0 {
                    true => ((point - draw.start).dot(&direction) / length_squared).clamp(0.0, 1.0),
                    false => 0.0,
                };
                distance(draw.start + direction * progress, point) <= diameter / 2.0
            }
            ObjectShape::Arc(stroke) => {
                let arc = &stroke.arc;
                let diameter = match stroke.pen {
                    Pen::Circle {
                        diameter,
                    } => diameter,
                    Pen::Rectangle {
                        half_width,
                        half_height,
                    } => return arc_reaches_rectangle(arc, point, half_width, half_height),
                };
                let half_width = diameter / 2.0;
                let is_near_end = |angle: f64| {
                    let end = arc.center + Vector2::new(angle.cos(), angle.sin()) * arc.radius;
                    distance(end, point) <= half_width
                };
                arc_covers(arc, half_width, point) || is_near_end(arc.start_angle) || is_near_end(arc.end_angle())
            }
            ObjectShape::Region(contours) => contours
                .iter()
                .any(|contour| is_inside_contour(&flatten_contour(contour, 1e-5), point)),
        }
    }

    fn object_bounds(object: &GraphicalObject) -> BoundingBox {
        let around = |points: Vec<Point2<f64>>, margin: f64| {
            let mut bounds = BoundingBox::from_points(&points);
            bounds.min -= Vector2::new(margin, margin);
            bounds.max += Vector2::new(margin, margin);
            bounds
        };
        let (points, margin) = match &object.shape {
            ObjectShape::Flash(aperture) => (
                aperture
                    .primitives
                    .iter()
                    .flat_map(|primitive| primitive.bounding_box().vertices())
                    .collect(),
                0.0,
            ),
            ObjectShape::Draw(draw) => (vec![draw.start, draw.end], draw.pen.largest_width()),
            ObjectShape::Arc(stroke) => (vec![stroke.arc.center], stroke.arc.radius + stroke.pen.largest_width()),
            ObjectShape::Region(contours) => (
                contours
                    .iter()
                    .flat_map(|contour| flatten_contour(contour, 1e-3))
                    .collect(),
                0.01,
            ),
        };
        let corners: Vec<_> = around(points, margin)
            .vertices()
            .into_iter()
            .map(|point| object.transform.apply(point))
            .collect();
        around(corners, 0.01)
    }

    fn compare_file(path: &Path, sample_count: usize) -> usize {
        let file = std::fs::File::open(path).unwrap();
        let doc = gerber_parser::parse(BufReader::new(file)).unwrap_or_else(|(doc, _)| doc);
        compare(&path.display().to_string(), &doc.into_commands(), sample_count)
    }

    /// Returns the number of points which were compared
    fn compare(name: &str, commands: &[Command], sample_count: usize) -> usize {
        let unit = find_unit(commands);
        let objects = build_objects(commands);
        let image = GerberImage::from_objects(&objects, unit, &ImageOptions::default());

        let bounded: Vec<_> = objects
            .iter()
            .map(|object| (object_bounds(object), object))
            // some objects don't have an area, e.g. when a macro can't be evaluated
            .filter(|(bounds, _)| bounds.width().is_finite() && bounds.width() >= 0.0)
            .collect();
        if bounded.is_empty() {
            return 0;
        }

        // Slightly more than the curve tolerance.
        let margin = match unit {
            Unit::Millimeters => 0.0015,
            Unit::Inches => 0.0015 / MILLIMETERS_PER_INCH,
        };

        let mut rng = SmallRng::seed_from_u64(1);
        let mut compared = 0;

        for _ in 0..sample_count {
            // Pick points near objects, otherwise most of them would be in the empty areas.
            let (bounds, _) = &bounded[rng.random_range(0..bounded.len())];
            let point = Point2::new(
                rng.random_range(bounds.min.x..=bounds.max.x),
                rng.random_range(bounds.min.y..=bounds.max.y),
            );

            let candidates: Vec<_> = bounded
                .iter()
                .rev()
                .filter(|(bounds, _)| {
                    (bounds.min.x..=bounds.max.x).contains(&point.x) && (bounds.min.y..=bounds.max.y).contains(&point.y)
                })
                .map(|(_, object)| *object)
                .collect();
            let is_dark = |point: Point2<f64>| {
                candidates
                    .iter()
                    .find(|object| covers(object, point))
                    .is_some_and(|object| object.polarity == Polarity::Dark)
            };

            // Points that are on an edge could go either way.
            let expected = is_dark(point);
            let is_near_edge = (0..8).any(|index| {
                let (sin, cos) = (index as f64 * std::f64::consts::FRAC_PI_4).sin_cos();
                is_dark(point + Vector2::new(cos, sin) * margin) != expected
            });
            if is_near_edge {
                continue;
            }

            assert_eq!(image.contains(point), expected, "{}, point: {}", name, point);
            compared += 1;
        }
        compared
    }

    /// The parser doesn't support this primitive, so it can't be in the files of the demo.
    #[test]
    fn test_moire_matches_painters_algorithm() {
        let value = MacroDecimal::Value;
        // diameter, ring thickness, gap, max rings, crosshair thickness, crosshair length, angle
        for (diameter, ring, gap, max_rings, thickness, length, angle) in [
            (5.0, 0.5, 0.5, 2, 0.1, 6.0, 0.0),
            (5.0, 0.5, 0.5, 2, 0.3, 6.0, 30.0),
            (5.0, 0.7, 0.3, 100, 0.1, 4.0, 45.0),
            (5.0, 0.7, 0.0, 2, 0.5, 1.0, -10.0),
            (5.0, 0.2, 0.05, 4, 0.0, 6.0, 0.0),
        ] {
            let moire = MoirePrimitive::new()
                .centered_at((value(1.0), value(2.0)))
                .with_diameter(value(diameter))
                .with_ring_thickness(value(ring))
                .with_gap(value(gap))
                .with_rings_max(max_rings)
                .with_cross_thickness(value(thickness))
                .with_cross_length(value(length))
                .with_angle(value(angle));

            let source = "%FSLAX26Y26*%\n%MOMM*%\n%ADD10C,1*%\nD10*\n%LMY*%\n%LR20*%\n%LS1.5*%\nX3000000Y0D03*\nM02*\n";
            let commands: Vec<Command> = gerber_parser::parse(BufReader::new(source.as_bytes()))
                .unwrap()
                .into_commands()
                .into_iter()
                .flat_map(|command| match command {
                    Command::ExtendedCode(ExtendedCode::ApertureDefinition(_)) => vec![
                        Command::ExtendedCode(ExtendedCode::ApertureMacro(
                            ApertureMacro::new("MOIRE").add_content(moire.clone()),
                        )),
                        Command::ExtendedCode(ExtendedCode::ApertureDefinition(ApertureDefinition::new(
                            10,
                            Aperture::Macro("MOIRE".to_string(), None),
                        ))),
                    ],
                    command => vec![command],
                })
                .collect();

            assert!(compare(&format!("{moire:?}"), &commands, 5_000) > 4_000);
        }
    }

    /// Set `GERBER_TEST_DIR` to test other files, e.g. `GERBER_TEST_DIR=/path/to/gerbers cargo test painters`
    #[test]
    fn test_image_matches_painters_algorithm() {
        let directory = std::env::var_os("GERBER_TEST_DIR")
            .map(PathBuf::from)
            .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("demo/assets"));

        let paths: Vec<_> = std::fs::read_dir(directory)
            .unwrap()
            .map(|entry| entry.unwrap().path())
            .filter(|path| {
                path.is_file()
                    && path
                        .extension()
                        .is_some_and(|extension| extension != "dip")
            })
            .collect();

        let compared: usize = std::thread::scope(|scope| {
            let threads: Vec<_> = paths
                .iter()
                .map(|path| scope.spawn(|| compare_file(path, 2_000)))
                .collect();
            threads
                .into_iter()
                .map(|thread| thread.join().unwrap())
                .sum()
        });

        println!("files: {}, points: {}", paths.len(), compared);
        assert!(compared > 10_000);
    }
}
