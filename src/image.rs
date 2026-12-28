//! The final image, i.e. what would be on the photographic film.
//!
//! Spec 2.3 "The stream of the graphical objects creates the final image by superimposing the objects on the plane in the
//! order of the stream, with dark polarity objects darkening the plane and clear ones erasing all dark areas under them."
//!
//! All geometry is snapped to a single integer grid when curves are flattened, and stays on it until the image is
//! complete, so rounding errors do not accumulate as objects are combined.

use std::collections::HashMap;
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
use crate::layer::{GerberPrimitive, WithBoundingBox};
use crate::objects::{ArcStroke, DrawStroke, FlashAperture, GraphicalObject, ObjectShape, ObjectTransform};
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
        let BoundingBox {
            min,
            max,
        } = &self.bounding_box;

        if point.x < min.x || point.x > max.x || point.y < min.y || point.y > max.y {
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
        self.mesh.get_or_init(|| {
            let units_per_millimeter = match self.unit {
                Unit::Millimeters => 1.0,
                Unit::Inches => 1.0 / MILLIMETERS_PER_INCH,
            };
            Arc::new(ImageMesh::new(self, MeshOptions {
                max_thickness: 1.0 * units_per_millimeter,
                min_thickness: 0.005 * units_per_millimeter,
            }))
        })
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

        let extent = extents
            .iter()
            .copied()
            .filter(|extent| extent.is_finite())
            .fold(0.0, f64::max);

        let mut tracer = ObjectTracer {
            grid: Grid::new(unit, extent),
            tolerance: options.curve_tolerance_in(unit),
            flashes: HashMap::new(),
        };

        let mut film = Film::default();
        let mut is_blank = true;

        for (object, extent) in objects.iter().zip(extents) {
            if !extent.is_finite() {
                warn!("Ignoring object with invalid coordinates. object: {:?}", object);
                continue;
            }
            let contours = tracer.trace(object);
            is_blank &= contours.is_empty();
            film.expose(object.polarity, contours);
        }

        Self::from_film(film, &tracer.grid, is_blank, unit)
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

#[derive(Debug)]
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

    fn snap(&self, point: Point2<f64>) -> GridPoint {
        GridPoint::new(
            (point.x * self.scale).round() as i32,
            (point.y * self.scale).round() as i32,
        )
    }

    fn to_point(&self, point: GridPoint) -> Point2<f64> {
        Point2::new(point.x as f64 / self.scale, point.y as f64 / self.scale)
    }
}

/// The maximum distance on either axis from 0,0, may be over-estimated.
fn object_extent(object: &GraphicalObject) -> f64 {
    fn point_extent(point: Point2<f64>) -> f64 {
        // unlike `f64::max`, this propagates NaN
        point.x.abs() + point.y.abs()
    }

    let shape_extent = match &object.shape {
        ObjectShape::Flash(aperture) => aperture
            .primitives
            .iter()
            .map(|primitive| {
                let bounding_box = primitive.bounding_box();
                point_extent(bounding_box.min) + point_extent(bounding_box.max)
            })
            .fold(0.0, |a, b| if a > b { a } else { b }),
        ObjectShape::Draw(draw) => point_extent(draw.start) + point_extent(draw.end) + draw.width,
        ObjectShape::Arc(stroke) => point_extent(stroke.arc.center) + stroke.arc.radius + stroke.width,
        ObjectShape::Region(contours) => {
            contours
            .iter()
            .flat_map(|contour| {
                contour
                    .segments
                    .iter()
                    .map(|segment| point_extent(segment.end()))
                    .chain([point_extent(contour.start)])
            })
            .fold(0.0, |a, b| if a > b { a } else { b })
            // an arc can go beyond its end points
            * 4.0
        }
    };

    point_extent(Point2::from(*object.transform.translation())) + shape_extent * object.transform.scale()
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
    /// Contours *must* have a winding number of 1 for their filled area, and 0 elsewhere.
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
        self.shapes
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
    fn trace(&mut self, object: &GraphicalObject) -> Vec<GridContour> {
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
            ObjectShape::Draw(draw) => self
                .trace_draw(&draw.transformed(transform))
                .into_iter()
                .collect(),
            ObjectShape::Arc(arc) => self.trace_arc(&arc.transformed(transform)),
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
            GerberPrimitive::Line(line) => self
                .trace_draw(&DrawStroke {
                    start: line.start,
                    end: line.end,
                    width: line.width,
                })
                .into_iter()
                .collect(),
            // The only arcs used by apertures are rings
            GerberPrimitive::Arc(arc) => self.trace_ring(arc.center, arc.radius, arc.width),
            GerberPrimitive::Polygon(polygon) => self.trace_outline(
                polygon
                    .geometry
                    .relative_vertices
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
        let outer = self.trace_circle(center, radius + width / 2.0);
        let inner = self
            .trace_circle(center, radius - width / 2.0)
            .map(|mut contour| {
                contour.reverse();
                contour
            });

        outer.into_iter().chain(inner).collect()
    }

    fn trace_draw(&self, draw: &DrawStroke) -> Option<GridContour> {
        use std::f64::consts::{FRAC_PI_2, PI};

        let radius = draw.width / 2.0;
        if radius <= 0.0 {
            return None;
        }
        if self.grid.snap(draw.start) == self.grid.snap(draw.end) {
            return self.trace_circle(draw.start, radius);
        }

        let direction = draw.end - draw.start;
        let right_angle = direction.y.atan2(direction.x) - FRAC_PI_2;
        let right = Vector2::new(direction.y, -direction.x) * (radius / direction.x.hypot(direction.y));

        let end_cap = [right]
            .into_iter()
            .chain(flatten_arc_interior(radius, right_angle, PI, self.tolerance))
            .chain([-right])
            .map(self.offset_from(draw.end));
        let start_cap = [-right]
            .into_iter()
            .chain(flatten_arc_interior(radius, right_angle + PI, PI, self.tolerance))
            .chain([right])
            .map(self.offset_from(draw.start));

        counter_clockwise(end_cap.chain(start_cap).collect())
    }

    fn trace_arc(&self, stroke: &ArcStroke) -> Vec<GridContour> {
        let ArcStroke {
            arc,
            width,
        } = stroke;

        if *width <= 0.0 {
            return vec![];
        }
        if arc.is_full_circle() {
            return self.trace_ring(arc.center, arc.radius, *width);
        }

        // Everything between the start and end angles, which is within `half_width` of the arc.
        let half_width = width / 2.0;
        let to_vertex = |angle: f64, radius: f64| Vector2::new(angle.cos(), angle.sin()) * radius;
        let edge = |radius: f64| {
            [to_vertex(arc.start_angle, radius)]
                .into_iter()
                .chain(flatten_arc_interior(
                    radius,
                    arc.start_angle,
                    arc.sweep_angle,
                    self.tolerance,
                ))
                .chain([to_vertex(arc.end_angle(), radius)])
        };

        let inner_radius = arc.radius - half_width;
        let inner: Vec<_> = match inner_radius > 0.0 {
            true => edge(inner_radius).collect(),
            false => vec![Vector2::new(0.0, 0.0)],
        };
        let sector = edge(arc.radius + half_width)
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

/// Compares the image with the painter's algorithm: the last object which covers a point determines if it's dark or clear.
///
/// The objects are evaluated using their exact definitions, i.e. without flattening or polygon operations.
#[cfg(all(test, feature = "parser"))]
mod painters_algorithm_tests {
    use std::io::BufReader;
    use std::path::{Path, PathBuf};

    use nalgebra::Matrix2;
    use rand::rngs::SmallRng;
    use rand::{RngExt, SeedableRng};

    use super::*;
    use crate::interpreter::{build_objects, find_unit};
    use crate::objects::ArcGeometry;

    fn distance(a: Point2<f64>, b: Point2<f64>) -> f64 {
        (a.x - b.x).hypot(a.y - b.y)
    }

    fn arc_covers(arc: &ArcGeometry, half_width: f64, point: Point2<f64>) -> bool {
        if (distance(arc.center, point) - arc.radius).abs() > half_width {
            return false;
        }
        let angle = (point.y - arc.center.y).atan2(point.x - arc.center.x);
        let turned = (angle - arc.start_angle) * arc.sweep_angle.signum();
        arc.is_full_circle() || turned.rem_euclid(std::f64::consts::TAU) <= arc.sweep_angle.abs()
    }

    fn primitive_covers(primitive: &GerberPrimitive, point: Point2<f64>) -> bool {
        match primitive {
            GerberPrimitive::Circle(circle) => distance(circle.center, point) <= circle.diameter / 2.0,
            GerberPrimitive::Rectangle(rectangle) => {
                let offset = point - rectangle.origin;
                (0.0..=rectangle.width).contains(&offset.x) && (0.0..=rectangle.height).contains(&offset.y)
            }
            GerberPrimitive::Arc(ring) => (distance(ring.center, point) - ring.radius).abs() <= ring.width / 2.0,
            GerberPrimitive::Polygon(polygon) => {
                is_inside_contour(&polygon.geometry.relative_vertices, point - polygon.center.coords)
            }
            GerberPrimitive::Line(_) => unreachable!("not used by apertures"),
        }
    }

    fn covers(object: &GraphicalObject, point: Point2<f64>) -> bool {
        let m = object.transform.linear();
        let determinant = m.m11 * m.m22 - m.m12 * m.m21;
        let inverse = Matrix2::new(m.m22, -m.m12, -m.m21, m.m11) / determinant;
        let point = Point2::from(inverse * (point.coords - object.transform.translation()));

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
                let length_squared = direction.dot(&direction);
                let progress = match length_squared > 0.0 {
                    true => ((point - draw.start).dot(&direction) / length_squared).clamp(0.0, 1.0),
                    false => 0.0,
                };
                draw.width > 0.0 && distance(draw.start + direction * progress, point) <= draw.width / 2.0
            }
            ObjectShape::Arc(stroke) => {
                let half_width = stroke.width / 2.0;
                let arc = &stroke.arc;
                let is_near_end = |angle: f64| {
                    let end = arc.center + Vector2::new(angle.cos(), angle.sin()) * arc.radius;
                    distance(end, point) <= half_width
                };
                stroke.width > 0.0
                    && (arc_covers(arc, half_width, point)
                        || is_near_end(arc.start_angle)
                        || is_near_end(arc.end_angle()))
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
            ObjectShape::Draw(draw) => (vec![draw.start, draw.end], draw.width),
            ObjectShape::Arc(stroke) => (vec![stroke.arc.center], stroke.arc.radius + stroke.width),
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

    /// Returns the number of points which were compared
    fn compare(path: &Path, sample_count: usize) -> usize {
        let file = std::fs::File::open(path).unwrap();
        let doc = gerber_parser::parse(BufReader::new(file)).unwrap_or_else(|(doc, _)| doc);
        let commands = doc.into_commands();
        let unit = find_unit(&commands);
        let objects = build_objects(&commands);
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

            assert_eq!(image.contains(point), expected, "file: {:?}, point: {}", path, point);
            compared += 1;
        }
        compared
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
                .map(|path| scope.spawn(|| compare(path, 2_000)))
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
