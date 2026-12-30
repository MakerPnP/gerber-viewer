use std::f64::consts::FRAC_PI_2;
use std::ops::Add;
use std::sync::{Arc, OnceLock};

use gerber_types::{Aperture, ApertureMacro, Command, ExtendedCode, ImageRotation, Polarity};
use nalgebra::{Point2, Vector2};

use super::GerberImageTransform;
use crate::geometry::BoundingBox;
use crate::image::{GerberImage, ImageOptions};
use crate::inspect::{GerberObject, HitTest, ObjectKinds, PolarityFilter, create_gerber_objects};
use crate::interpreter::{build_objects, find_unit};
use crate::objects::{GraphicalObject, ObjectTransform};
use crate::types::Exposure;

/// What to include in [`GerberLayer::bounding_box`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum BoundingBoxMode {
    /// Includes [zero-size objects](GerberObject::is_zero_size), except for clear ones, regardless of whether they're shown.
    ///
    /// Use this to fit a layer in a view, since things like the outline of a board can be zero-size.
    #[default]
    All,
    /// Only the final [`image`](GerberLayer::image).
    VisibleOnly,
}

#[derive(Clone, Debug)]
pub struct GerberLayer {
    commands: Vec<Command>,
    image: GerberImage,
    /// See [`BoundingBoxMode::All`]
    bounding_box: BoundingBox,

    image_transform: GerberImageTransform,

    /// in gerber units
    curve_tolerance: f64,
    /// Created when needed
    objects: OnceLock<Arc<[GerberObject]>>,
    /// Indexes of the dark ones, so that the objects are only created when there are any.
    zero_size_objects: Arc<[usize]>,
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
        let curve_tolerance = image_options.curve_tolerance_in(unit);
        let objects = build_objects(&commands);
        let image = GerberImage::from_objects(&objects, unit, image_options);

        let zero_size_objects: Arc<[usize]> = objects
            .iter()
            .enumerate()
            .filter(|(_, object)| object.polarity == Polarity::Dark && object.is_zero_size())
            .map(|(index, _)| index)
            .collect();
        let bounding_box = match image.is_blank() {
            // Nothing has an area, but it still needs to be located. e.g. regions that only have a single line.
            true => objects_bounding_box(&objects, curve_tolerance),
            false => {
                let mut bounding_box = image.bounding_box().clone();
                for index in zero_size_objects.iter() {
                    bounding_box.expand(&objects[*index].bounding_box(curve_tolerance));
                }
                bounding_box
            }
        };
        let image_transform = GerberLayer::build_image_transform(&commands);

        Self {
            commands,
            image,
            bounding_box,
            image_transform,
            curve_tolerance,
            objects: OnceLock::new(),
            zero_size_objects,
        }
    }

    /// It's possible to have a gerber file with no primitives. Layers that only have zero-size objects are not empty.
    pub fn is_empty(&self) -> bool {
        self.bounding_box.is_empty()
    }

    /// Bounds of the final [`image`](Self::image), and optionally the zero-size objects. Things that have been cleared are not
    /// included.
    ///
    /// This is [empty](BoundingBox::is_empty) when there's nothing to include, see also
    /// [`try_bounding_box`](Self::try_bounding_box).
    pub fn bounding_box(&self, mode: BoundingBoxMode) -> &BoundingBox {
        match mode {
            BoundingBoxMode::All => &self.bounding_box,
            BoundingBoxMode::VisibleOnly => self.image.bounding_box(),
        }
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

    /// Like [`bounding_box`](Self::bounding_box), but returns `None` when it's empty.
    pub fn try_bounding_box(&self, mode: BoundingBoxMode) -> Option<&BoundingBox> {
        Some(self.bounding_box(mode)).filter(|bounding_box| !bounding_box.is_empty())
    }

    /// The commands used to create the layer.
    pub fn commands(&self) -> &[Command] {
        &self.commands
    }

    /// The individual objects that were combined to create the [`image`](Self::image), in the order they were drawn.
    ///
    /// These are only created when needed, so the first call takes longer.
    pub fn objects(&self) -> &[GerberObject] {
        self.objects.get_or_init(|| {
            let objects = build_objects(&self.commands);
            create_gerber_objects(objects, find_unit(&self.commands), self.curve_tolerance)
        })
    }

    /// The dark objects which are [zero-size](GerberObject::is_zero_size), in the order they were drawn.
    ///
    /// They're not part of the [`image`](Self::image), but renderers can optionally show them, using a width of their choice.
    /// See [`GerberObject::path`].
    pub fn zero_size_objects(&self) -> impl DoubleEndedIterator<Item = &GerberObject> + Clone {
        self.zero_size_objects
            .iter()
            .map(|index| &self.objects()[*index])
    }

    /// Find the objects that drew, or cleared, a position on the film. The last object to be drawn is returned first.
    ///
    /// Objects do not affect the areas inside their holes, so they are not found there.
    ///
    /// * `position` is in the same coordinates as the [`image`](Self::image), when using egui see
    ///   `GerberRenderer::screen_to_gerber_coordinates`.
    /// * `kinds` e.g. `ObjectKinds::ALL` or `ObjectKinds::FLASHES | ObjectKinds::REGIONS`.
    ///
    /// * `hit_test` use [`HitTest::EXACT`] to only find objects which affect the position, or a minimum width to make thin
    ///   and zero-size objects easier to find. Zero-size objects are returned first, since they're shown on top.
    ///
    /// The first object found using `ObjectKinds::ALL`, `PolarityFilter::All` and `HitTest::EXACT` decides if the position is
    /// dark or clear.
    pub fn objects_at(
        &self,
        position: Point2<f64>,
        kinds: ObjectKinds,
        polarity: PolarityFilter,
        hit_test: HitTest,
    ) -> impl Iterator<Item = &GerberObject> {
        let zero_size_objects = self
            .zero_size_objects()
            .rev()
            .filter(move |_| hit_test.include_zero_size);
        let other_objects = self
            .objects()
            .iter()
            .rev()
            .filter(|object| !object.is_zero_size());

        zero_size_objects
            .chain(other_objects)
            .filter(move |object| {
                kinds.contains(object.kind())
                    && polarity.matches(object.polarity())
                    && object.is_near(position, hit_test.minimum_width)
            })
    }

    /// Find the definition of an aperture, see [`GerberObject::aperture_code`].
    pub fn aperture(&self, code: i32) -> Option<&Aperture> {
        self.commands
            .iter()
            .find_map(|command| match command {
                Command::ExtendedCode(ExtendedCode::ApertureDefinition(definition)) if definition.code == code => {
                    Some(&definition.aperture)
                }
                _ => None,
            })
    }

    /// Find the definition of a macro, which is used by [`Aperture::Macro`].
    pub fn aperture_macro(&self, name: &str) -> Option<&ApertureMacro> {
        self.commands
            .iter()
            .find_map(|command| match command {
                Command::ExtendedCode(ExtendedCode::ApertureMacro(aperture_macro)) if aperture_macro.name == name => {
                    Some(aperture_macro)
                }
                _ => None,
            })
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

impl WithBoundingBox for RingGerberPrimitive {
    fn bounding_box(&self) -> BoundingBox {
        let extent = self.radius + self.width / 2.0;
        let extent = Vector2::new(extent, extent);
        BoundingBox {
            min: self.center - extent,
            max: self.center + extent,
        }
    }
}

impl WithBoundingBox for ThermalGerberPrimitive {
    fn bounding_box(&self) -> BoundingBox {
        // There's a gap every 90 degrees, so the extent is the same in every direction. If a gap is on the axis then the
        // furthest point is on the edge of the gap, not on the circle.
        let half_gap_angle = self.gap_angle(self.outer_radius);
        let from_axis = self.rotation.rem_euclid(FRAC_PI_2);
        let from_nearest_axis = from_axis.min(FRAC_PI_2 - from_axis);
        let extent = self.outer_radius
            * (half_gap_angle - from_nearest_axis)
                .max(0.0)
                .cos();

        let extent = Vector2::new(extent, extent);
        BoundingBox {
            min: self.center - extent,
            max: self.center + extent,
        }
    }
}

impl WithBoundingBox for MoireGerberPrimitive {
    fn bounding_box(&self) -> BoundingBox {
        let rings_extent = self
            .rings()
            .next()
            .map_or(0.0, |(outer_radius, _)| outer_radius);

        // Both lines have the same size, so the extent is the same in every direction.
        let (sin, cos) = self.rotation.sin_cos();
        let (long, short) = (sin.abs().max(cos.abs()), sin.abs().min(cos.abs()));
        let (length, thickness) = self.crosshair().unwrap_or((0.0, 0.0));
        let crosshair_extent = [length * long + thickness * short, length * short + thickness * long]
            .into_iter()
            .fold(0.0, f64::max)
            / 2.0;

        let extent = rings_extent.max(crosshair_extent);
        let extent = Vector2::new(extent, extent);
        BoundingBox {
            min: self.center - extent,
            max: self.center + extent,
        }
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

impl WithBoundingBox for PolygonGerberPrimitive {
    fn bounding_box(&self) -> BoundingBox {
        let Self {
            center,
            vertices,
            ..
        } = self;

        let center: Vector2<f64> = center.coords;

        let points = vertices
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
            GerberPrimitive::Ring(primitive) => primitive.bounding_box(),
            GerberPrimitive::Thermal(primitive) => primitive.bounding_box(),
            GerberPrimitive::Moire(primitive) => primitive.bounding_box(),
            GerberPrimitive::Rectangle(primitive) => primitive.bounding_box(),
            GerberPrimitive::Polygon(primitive) => primitive.bounding_box(),
        }
    }
}

/// The bounds of everything that's drawn, even if it has no area.
fn objects_bounding_box(objects: &[GraphicalObject], curve_tolerance: f64) -> BoundingBox {
    objects
        .iter()
        .fold(BoundingBox::default(), |mut bounding_box, object| {
            bounding_box.expand(&object.bounding_box(curve_tolerance));
            bounding_box
        })
}

#[derive(Debug, Clone)]
pub(crate) enum GerberPrimitive {
    Circle(CircleGerberPrimitive),
    Rectangle(RectangleGerberPrimitive),
    Ring(RingGerberPrimitive),
    Thermal(ThermalGerberPrimitive),
    Moire(MoireGerberPrimitive),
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
pub(crate) struct PolygonGerberPrimitive {
    pub center: Point2<f64>,
    pub exposure: Exposure,
    /// Relative to center
    pub vertices: Vec<Point2<f64>>,
}

/// A ring
#[derive(Debug, Clone)]
pub(crate) struct RingGerberPrimitive {
    pub center: Point2<f64>,
    /// To the middle of the stroke
    pub radius: f64,
    pub width: f64,
    pub exposure: Exposure,
}

/// A ring with four gaps, which aren't part of the primitive, so they don't erase anything.
///
/// The gap is always less than `outer_radius * sqrt(2)`, otherwise there would be nothing left.
#[derive(Debug, Clone)]
pub(crate) struct ThermalGerberPrimitive {
    pub center: Point2<f64>,
    pub outer_radius: f64,
    pub inner_radius: f64,
    /// Width of the gaps
    pub gap: f64,
    /// In radians, the gaps are on the X and Y axes when there's no rotation.
    pub rotation: f64,
    pub exposure: Exposure,
}

impl ThermalGerberPrimitive {
    /// The angle between the middle and the edge of a gap, on a circle around the center.
    pub fn gap_angle(&self, radius: f64) -> f64 {
        (self.gap / 2.0 / radius).asin()
    }
}

/// Concentric rings, with a crosshair on top.
#[derive(Debug, Clone)]
pub(crate) struct MoireGerberPrimitive {
    pub center: Point2<f64>,
    /// Of the outer ring
    pub outer_radius: f64,
    pub ring_thickness: f64,
    /// Between the rings
    pub gap: f64,
    pub max_rings: u32,
    pub crosshair_thickness: f64,
    pub crosshair_length: f64,
    /// In radians, the crosshair is on the X and Y axes when there's no rotation.
    pub rotation: f64,
    pub exposure: Exposure,
}

impl MoireGerberPrimitive {
    /// The outer and inner radius of each ring, the outer one is first. The inner radius is 0 when the ring is a disc.
    pub fn rings(&self) -> impl Iterator<Item = (f64, f64)> + '_ {
        // Rings that touch each other are a single ring
        let (count, thickness) = match self.gap > 0.0 {
            true => (self.max_rings, self.ring_thickness),
            false => (self.max_rings.min(1), self.ring_thickness * self.max_rings as f64),
        };

        (0..count)
            .map(move |index| self.outer_radius - index as f64 * (thickness + self.gap))
            .take_while(move |outer_radius| *outer_radius > 0.0 && thickness > 0.0)
            .map(move |outer_radius| (outer_radius, (outer_radius - thickness).max(0.0)))
    }

    /// The length and thickness of both lines, if there is a crosshair.
    pub fn crosshair(&self) -> Option<(f64, f64)> {
        (self.crosshair_length > 0.0 && self.crosshair_thickness > 0.0)
            .then_some((self.crosshair_length, self.crosshair_thickness))
    }
}

impl GerberPrimitive {
    pub fn exposure(&self) -> Exposure {
        match self {
            GerberPrimitive::Circle(primitive) => primitive.exposure,
            GerberPrimitive::Rectangle(primitive) => primitive.exposure,
            GerberPrimitive::Ring(primitive) => primitive.exposure,
            GerberPrimitive::Thermal(primitive) => primitive.exposure,
            GerberPrimitive::Moire(primitive) => primitive.exposure,
            GerberPrimitive::Polygon(primitive) => primitive.exposure,
        }
    }

    pub fn transformed(&self, transform: &ObjectTransform) -> Self {
        let scale = transform.scale();

        match self {
            GerberPrimitive::Circle(circle) => GerberPrimitive::Circle(CircleGerberPrimitive {
                center: transform.apply(circle.center),
                diameter: circle.diameter * scale,
                exposure: circle.exposure,
            }),
            GerberPrimitive::Ring(ring) => GerberPrimitive::Ring(RingGerberPrimitive {
                center: transform.apply(ring.center),
                radius: ring.radius * scale,
                width: ring.width * scale,
                exposure: ring.exposure,
            }),
            // Thermals and moirés are symmetrical, so mirroring only affects the angle.
            GerberPrimitive::Thermal(thermal) => GerberPrimitive::Thermal(ThermalGerberPrimitive {
                center: transform.apply(thermal.center),
                outer_radius: thermal.outer_radius * scale,
                inner_radius: thermal.inner_radius * scale,
                gap: thermal.gap * scale,
                rotation: transform.apply_to_angle(thermal.rotation),
                exposure: thermal.exposure,
            }),
            GerberPrimitive::Moire(moire) => GerberPrimitive::Moire(MoireGerberPrimitive {
                center: transform.apply(moire.center),
                outer_radius: moire.outer_radius * scale,
                ring_thickness: moire.ring_thickness * scale,
                gap: moire.gap * scale,
                max_rings: moire.max_rings,
                crosshair_thickness: moire.crosshair_thickness * scale,
                crosshair_length: moire.crosshair_length * scale,
                rotation: transform.apply_to_angle(moire.rotation),
                exposure: moire.exposure,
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

                GerberPrimitive::Polygon(PolygonGerberPrimitive {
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

                GerberPrimitive::Polygon(PolygonGerberPrimitive {
                    center: transform.apply(polygon.center),
                    vertices: polygon
                        .vertices
                        .iter()
                        .map(|vertex| linear.apply(*vertex))
                        .collect(),
                    exposure: polygon.exposure,
                })
            }
        }
    }
}
