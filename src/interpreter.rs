//! Converts gerber commands into an ordered stream of graphical objects.

use std::collections::{HashMap, HashSet};
use std::f64::consts::PI;
use std::sync::Arc;

use gerber_types::{
    Aperture, ApertureBlock, ApertureDefinition, ApertureMacro, Command, CoordinateOffset, Coordinates, DCode,
    ExtendedCode, FunctionCode, GCode, InterpolationMode, Operation, Polarity, QuadrantMode, StepAndRepeat, Unit,
};
use log::{debug, error, info, trace, warn};
use nalgebra::{Point2, Vector2};

use crate::ToVector;
use crate::layer::{
    CircleGerberPrimitive, GerberPrimitive, PolygonGerberPrimitive, RectangleGerberPrimitive, RingGerberPrimitive,
};
use crate::macros::build_macro_primitives;
use crate::objects::{
    ApertureTransformation, ArcGeometry, ArcStroke, Contour, ContourSegment, DrawStroke, FlashAperture,
    GraphicalObject, ObjectShape, ObjectSource, ObjectTransform, Pen,
};
use crate::types::Exposure;

/// The unit used by the gerber file, defaults to millimeters if it wasn't specified.
pub(crate) fn find_unit(commands: &[Command]) -> Unit {
    commands
        .iter()
        .find_map(|command| match command {
            Command::ExtendedCode(ExtendedCode::Unit(unit)) => Some(*unit),
            _ => None,
        })
        .unwrap_or(Unit::Millimeters)
}

pub(crate) fn build_objects(commands: &[Command]) -> Vec<GraphicalObject> {
    let mut interpreter = Interpreter::new(collect_flash_apertures(commands));

    for (index, command) in commands.iter().enumerate() {
        interpreter.process(index, command);
    }

    interpreter.finish(commands.len())
}

#[derive(Debug, Clone)]
enum LocalAperture {
    /// Creates a single object when flashed.
    ///
    /// * `pen` is only available for apertures that can be used to create draws and arcs.
    ///   Spec 2.3 "The solid circle standard aperture is the only aperture allowed for creating draw or arc objects.
    ///   Other standard apertures or macro apertures that fortuitously have a circular shape are not allowed."
    ///   Spec 8.2.3 (deprecated) "This was only allowed with the solid rectangle standard aperture. Other standard
    ///   apertures or macro apertures that fortuitously have a rectangular shape are not allowed."
    Flash {
        code: i32,
        aperture: Arc<FlashAperture>,
        pen: Option<Pen>,
    },
    /// Creates multiple objects when flashed.
    Block(Arc<Vec<GraphicalObject>>),
}

/// These are collected up-front, so that files which use apertures and macros before they're defined can be displayed.
fn collect_flash_apertures(commands: &[Command]) -> HashMap<i32, LocalAperture> {
    let macro_definitions: HashMap<&str, &ApertureMacro> = commands
        .iter()
        .filter_map(|command| match command {
            Command::ExtendedCode(ExtendedCode::ApertureMacro(macro_def)) => Some((macro_def.name.as_str(), macro_def)),
            _ => None,
        })
        .collect();

    let mut apertures = HashMap::new();

    for command in commands {
        let Command::ExtendedCode(ExtendedCode::ApertureDefinition(ApertureDefinition {
            code,
            aperture,
        })) = command
        else {
            continue;
        };

        let mut hole_diameter = None;
        let mut macro_content_indexes = Vec::new();
        let mut pen = None;

        let primitives = match aperture {
            Aperture::Macro(macro_name, args) => {
                let Some(macro_def) = macro_definitions.get(macro_name.as_str()) else {
                    error!(
                        "Aperture definition references unknown macro. macro_name: {}",
                        macro_name
                    );
                    continue;
                };
                debug!(
                    "building macro. code: {}, macro_name: {}, args: {:?}",
                    code, macro_name, args
                );

                let (indexes, primitives) = build_macro_primitives(macro_def, args)
                    .into_iter()
                    .unzip();
                macro_content_indexes = indexes;
                primitives
            }
            Aperture::Circle(circle) => {
                pen = Some(Pen::Circle {
                    diameter: circle.diameter,
                });
                vec![build_circle_primitive(circle.diameter, circle.hole_diameter)]
            }
            Aperture::Rectangle(rect) => {
                hole_diameter = rect.hole_diameter;
                if hole_diameter.is_none() {
                    pen = Some(Pen::rectangle(rect.x, rect.y));
                }
                vec![build_rectangle_primitive(rect.x, rect.y)]
            }
            Aperture::Obround(rect) => {
                hole_diameter = rect.hole_diameter;
                build_obround_primitives(rect.x, rect.y)
            }
            Aperture::Polygon(polygon) => {
                hole_diameter = polygon.hole_diameter;
                vec![build_polygon_primitive(
                    polygon.diameter,
                    polygon.vertices as usize,
                    polygon.rotation.unwrap_or(0.0),
                )]
            }
        };

        apertures.insert(*code, LocalAperture::Flash {
            code: *code,
            aperture: Arc::new(FlashAperture {
                primitives,
                macro_content_indexes,
                hole_diameter,
                is_zero_size: matches!(aperture, Aperture::Circle(circle) if circle.diameter == 0.0),
            }),
            pen,
        });
    }

    info!("macros: {:?}", macro_definitions.len());
    debug!("aperture codes: {:?}", apertures.keys());
    info!("apertures: {:?}", apertures.len());

    apertures
}

fn build_circle_primitive(diameter: f64, hole_diameter: Option<f64>) -> GerberPrimitive {
    let center = Point2::new(0.0, 0.0);

    let Some(hole_diameter) = hole_diameter else {
        return GerberPrimitive::Circle(CircleGerberPrimitive {
            center,
            diameter,
            exposure: Exposure::Add,
        });
    };

    let outer_radius = diameter / 2.0;
    let inner_radius = hole_diameter / 2.0;

    GerberPrimitive::Ring(RingGerberPrimitive {
        center,
        // Mid radius should be the center of where we want our stroke
        radius: (outer_radius + inner_radius) / 2.0,
        // The width should be exactly (outer_radius - inner_radius)
        width: outer_radius - inner_radius,
        exposure: Exposure::Add,
    })
}

/// * `origin` is the center.
fn build_rectangle_primitive(width: f64, height: f64) -> GerberPrimitive {
    GerberPrimitive::Rectangle(RectangleGerberPrimitive {
        origin: Point2::new(-(width / 2.0), -(height / 2.0)),
        width,
        height,
        exposure: Exposure::Add,
    })
}

/// A rectangle for the center part, and a circle at each end of the longest dimension.
fn build_obround_primitives(width: f64, height: f64) -> Vec<GerberPrimitive> {
    let diameter = width.min(height);

    let (rectangle, offset) = if width > height {
        let length = width - height;
        (
            build_rectangle_primitive(length, height),
            Vector2::new(length / 2.0, 0.0),
        )
    } else {
        let length = height - width;
        (
            build_rectangle_primitive(width, length),
            Vector2::new(0.0, length / 2.0),
        )
    };

    let circle = |center: Vector2<f64>| {
        GerberPrimitive::Circle(CircleGerberPrimitive {
            center: Point2::from(center),
            diameter,
            exposure: Exposure::Add,
        })
    };

    vec![rectangle, circle(offset), circle(-offset)]
}

/// * `rotation` in degrees, counter-clockwise.
fn build_polygon_primitive(diameter: f64, vertices_count: usize, rotation: f64) -> GerberPrimitive {
    let radius = diameter / 2.0;
    let (sin_rot, cos_rot) = rotation.to_radians().sin_cos();

    // starting at angle 0 and moving counterclockwise
    let vertices = (0..vertices_count)
        .map(|index| {
            let (sin, cos) = ((2.0 * PI * index as f64) / vertices_count as f64).sin_cos();
            let (x, y) = (radius * cos, radius * sin);
            Point2::new(x * cos_rot - y * sin_rot, x * sin_rot + y * cos_rot)
        })
        .collect();

    GerberPrimitive::Polygon(PolygonGerberPrimitive {
        center: Point2::new(0.0, 0.0),
        vertices,
        exposure: Exposure::Add,
    })
}

/// Objects created while a block is open are added to the block instead of the image.
///
/// The commands in a block are only processed once.
/// Spec 4.12 "Note that a block contains the graphical objects, not the Gerber source code. The graphical objects in each
/// copy are always identical, even if the graphics state is modified during the SR statement."
struct OpenBlock {
    kind: BlockKind,
    /// Index of the command which opened the block
    command_index: usize,
    objects: Vec<GraphicalObject>,
    initial_position: Point2<f64>,
}

enum BlockKind {
    Aperture {
        code: i32,
        initial_aperture: Option<LocalAperture>,
        initial_interpolation_mode: InterpolationMode,
        initial_quadrant_mode: QuadrantMode,
    },
    StepAndRepeat {
        repeat_x: u32,
        repeat_y: u32,
        distance_x: f64,
        distance_y: f64,
    },
}

struct Interpreter {
    apertures: HashMap<i32, LocalAperture>,
    objects: Vec<GraphicalObject>,
    open_blocks: Vec<OpenBlock>,

    // graphics state
    current_position: Point2<f64>,
    current_aperture: Option<LocalAperture>,
    interpolation_mode: InterpolationMode,
    quadrant_mode: QuadrantMode,
    polarity: Polarity,
    transformation: ApertureTransformation,

    current_region: Option<RegionBuilder>,

    aperture_selection_errors: HashSet<i32>,
}

impl Interpreter {
    fn new(apertures: HashMap<i32, LocalAperture>) -> Self {
        Self {
            apertures,
            objects: Vec::new(),
            open_blocks: Vec::new(),
            current_position: Point2::new(0.0, 0.0),
            current_aperture: None,
            interpolation_mode: InterpolationMode::Linear,
            quadrant_mode: QuadrantMode::Single,
            polarity: Polarity::Dark,
            transformation: ApertureTransformation::default(),
            current_region: None,
            aperture_selection_errors: HashSet::new(),
        }
    }

    fn process(&mut self, index: usize, command: &Command) {
        trace!(
            "index: {}, current_position: {}, open_blocks: {}",
            index,
            self.current_position,
            self.open_blocks.len()
        );

        match command {
            Command::ExtendedCode(code) => match code {
                ExtendedCode::ApertureBlock(ApertureBlock::Open {
                    code,
                }) => self.open_block(index, BlockKind::Aperture {
                    code: *code,
                    initial_aperture: self.current_aperture.clone(),
                    initial_interpolation_mode: self.interpolation_mode,
                    initial_quadrant_mode: self.quadrant_mode,
                }),
                ExtendedCode::ApertureBlock(ApertureBlock::Close) => self.close_aperture_block(index),
                ExtendedCode::StepAndRepeat(StepAndRepeat::Open {
                    repeat_x,
                    repeat_y,
                    distance_x,
                    distance_y,
                }) => {
                    if self.is_step_and_repeat_open() {
                        // Spec 8.3 deprecated, terminates the current SR statement and starts a new one.
                        warn!("Step repeat open without matching close. index: {}", index);
                        self.close_step_and_repeat(index);
                    }
                    self.open_block(index, BlockKind::StepAndRepeat {
                        repeat_x: *repeat_x,
                        repeat_y: *repeat_y,
                        distance_x: *distance_x,
                        distance_y: *distance_y,
                    })
                }
                ExtendedCode::StepAndRepeat(StepAndRepeat::Close) => self.close_step_and_repeat(index),
                ExtendedCode::LoadPolarity(polarity) => self.polarity = *polarity,
                ExtendedCode::LoadMirroring(mirroring) => self.transformation.mirroring = *mirroring,
                ExtendedCode::LoadRotation(rotation) => self.transformation.rotation = rotation.rotation,
                ExtendedCode::LoadScaling(scaling) => self.transformation.scale = scaling.scale,
                _ => {}
            },
            Command::FunctionCode(FunctionCode::GCode(code)) => match code {
                GCode::InterpolationMode(mode) => self.interpolation_mode = *mode,
                GCode::QuadrantMode(mode) => self.quadrant_mode = *mode,
                // G36 - Begin Region
                GCode::RegionMode(true) => self.current_region = Some(RegionBuilder::new(index)),
                // G37 - End Region
                GCode::RegionMode(false) => {
                    if let Some(region) = self.current_region.take() {
                        self.add_region(region, index);
                    }
                }
                _ => {}
            },
            Command::FunctionCode(FunctionCode::DCode(code)) => match code {
                DCode::SelectAperture(code) => {
                    self.current_aperture = self.apertures.get(code).cloned();
                    if self.current_aperture.is_none() {
                        self.aperture_selection_errors
                            .insert(*code);
                    }
                }
                DCode::Operation(Operation::Move(coords)) => {
                    self.current_position = self.resolve_position(coords);
                    if let Some(region) = &mut self.current_region {
                        region.finish_contour(index);
                    }
                }
                DCode::Operation(Operation::Interpolate(coords, offset)) => self.interpolate(coords, offset, index),
                DCode::Operation(Operation::Flash(coords, ..)) => self.flash(coords, index),
            },
            _ => {}
        }
    }

    fn finish(mut self, index: usize) -> Vec<GraphicalObject> {
        while let Some(block) = self.open_blocks.last() {
            match block.kind {
                BlockKind::Aperture {
                    code, ..
                } => {
                    error!("Aperture block open without matching close. code: {}", code);
                    self.open_blocks.pop();
                }
                BlockKind::StepAndRepeat {
                    ..
                } => {
                    // Spec 8.3 deprecated, "an SR statement at the end of a file is not closed".
                    warn!("Step repeat not closed at the end of the file");
                    self.close_step_and_repeat(index);
                }
            }
        }

        if !self
            .aperture_selection_errors
            .is_empty()
        {
            error!(
                "Selecting some apertures failed; Check gerber file content and parser errors. aperture_codes: {:?}",
                self.aperture_selection_errors
            );
        }

        info!("objects: {:?}", self.objects.len());
        self.objects
    }

    fn current_objects(&mut self) -> &mut Vec<GraphicalObject> {
        match self.open_blocks.last_mut() {
            Some(block) => &mut block.objects,
            None => &mut self.objects,
        }
    }

    fn resolve_position(&self, coords: &Option<Coordinates>) -> Point2<f64> {
        // coordinates are modal
        let x = coords
            .as_ref()
            .and_then(|coords| coords.x)
            .map_or(self.current_position.x, |x| x.into());
        let y = coords
            .as_ref()
            .and_then(|coords| coords.y)
            .map_or(self.current_position.y, |y| y.into());

        Point2::new(x, y)
    }

    //
    // Operations
    //

    fn interpolate(&mut self, coords: &Option<Coordinates>, offset: &Option<CoordinateOffset>, index: usize) {
        let start = self.current_position;
        let end = self.resolve_position(coords);
        self.current_position = end;

        let arc = offset.as_ref().and_then(|offset| {
            // I and J, relative to the start position
            let offset = Vector2::new(offset.x.map_or(0.0, |x| x.into()), offset.y.map_or(0.0, |y| y.into()));
            ArcGeometry::from_interpolation(start, end, offset, self.interpolation_mode, self.quadrant_mode)
        });

        if let Some(region) = &mut self.current_region {
            region.push(start, match arc {
                Some(arc) => ContourSegment::Arc {
                    end,
                    arc,
                },
                None => ContourSegment::Line {
                    end,
                },
            });
            return;
        }

        let (code, pen) = match &self.current_aperture {
            Some(LocalAperture::Flash {
                code,
                pen: Some(pen),
                ..
            }) => {
                let transform = self
                    .transformation
                    .to_flash_transform(Point2::origin());
                (*code, pen.transformed(&transform))
            }
            Some(aperture) => {
                warn!("Unsupported aperture for plotting. aperture: {:?}", aperture);
                return;
            }
            None => {
                error!("No aperture selected for plotting");
                return;
            }
        };

        let shape = match (self.interpolation_mode, arc) {
            (InterpolationMode::Linear, _) => ObjectShape::Draw(DrawStroke {
                start,
                end,
                pen,
            }),
            (_, Some(arc)) => ObjectShape::Arc(ArcStroke {
                arc,
                pen,
            }),
            (_, None) => {
                warn!("Circular plotting requires an offset");
                return;
            }
        };

        self.add_untransformed_object(shape, Some(code), index);
    }

    fn flash(&mut self, coords: &Option<Coordinates>, index: usize) {
        if self.current_region.is_some() {
            warn!("Flash operation found within region - ignoring");
            return;
        }
        self.current_position = self.resolve_position(coords);

        let position = self.current_position;
        let transformation = self.transformation;
        let polarity = self.polarity;

        match self.current_aperture.clone() {
            Some(LocalAperture::Flash {
                code,
                aperture,
                ..
            }) => self
                .current_objects()
                .push(GraphicalObject {
                    polarity,
                    transform: transformation.to_flash_transform(position),
                    shape: ObjectShape::Flash(aperture),
                    source: ObjectSource {
                        command_index: index,
                        aperture_code: Some(code),
                        transformation,
                        placed_by: Vec::new(),
                    },
                }),
            Some(LocalAperture::Block(objects)) => self.current_objects().extend(
                objects
                    .iter()
                    .map(|object| object.replicate(position, &transformation, polarity, index)),
            ),
            None => {
                error!("No aperture selected for flashing");
            }
        }
    }

    fn add_region(&mut self, mut region: RegionBuilder, index: usize) {
        region.finish_contour(index);

        if !region.contours.is_empty() {
            self.add_untransformed_object(ObjectShape::Region(Arc::new(region.contours)), None, region.start_index);
        }
    }

    /// Spec 4.9.1 "As the current aperture does not affect regions, the mirror/rotate/scale parameters do not affect the
    /// region either." The same applies to the path of draws and arcs, only their pen is affected.
    fn add_untransformed_object(&mut self, shape: ObjectShape, aperture_code: Option<i32>, index: usize) {
        let polarity = self.polarity;
        self.current_objects()
            .push(GraphicalObject {
                polarity,
                transform: ObjectTransform::identity(),
                shape,
                source: ObjectSource {
                    command_index: index,
                    aperture_code,
                    transformation: ApertureTransformation::default(),
                    placed_by: Vec::new(),
                },
            });
    }

    //
    // Blocks
    //

    fn open_block(&mut self, index: usize, kind: BlockKind) {
        self.open_blocks.push(OpenBlock {
            kind,
            command_index: index,
            objects: Vec::new(),
            initial_position: self.current_position,
        });
    }

    fn is_step_and_repeat_open(&self) -> bool {
        matches!(
            self.open_blocks.last(),
            Some(OpenBlock {
                kind: BlockKind::StepAndRepeat { .. },
                ..
            })
        )
    }

    fn close_aperture_block(&mut self, index: usize) {
        if self.is_step_and_repeat_open() {
            warn!(
                "Step repeat not closed at the end of the aperture block. index: {}",
                index
            );
            self.close_step_and_repeat(index);
        }

        let Some(OpenBlock {
            kind:
                BlockKind::Aperture {
                    code,
                    initial_aperture,
                    initial_interpolation_mode,
                    initial_quadrant_mode,
                },
            objects,
            initial_position,
            ..
        }) = self.open_blocks.pop()
        else {
            error!("Aperture block close without matching open. index: {}", index);
            return;
        };

        self.apertures
            .insert(code, LocalAperture::Block(Arc::new(objects)));

        // The gerber spec says: "After an AB statemen[t] the graphics state remains as it is at the end of the AB
        // definition, except for the current point, which is undefined. (Gerber has no stack of graphics states.)"
        // but let's be consistent by resetting the plot state to what it was when the block started.
        // We could just not do this, which might be more 'compliant', but inconsistent.
        //
        // The object transformation parameters (LP, LM, LR and LS) do remain as they were at the end of the block.
        self.current_position = initial_position;
        self.current_aperture = initial_aperture;
        self.interpolation_mode = initial_interpolation_mode;
        self.quadrant_mode = initial_quadrant_mode;
    }

    fn close_step_and_repeat(&mut self, index: usize) {
        if !self.is_step_and_repeat_open() {
            error!("Step repeat close without matching open. index: {}", index);
            return;
        }
        let Some(OpenBlock {
            kind:
                BlockKind::StepAndRepeat {
                    repeat_x,
                    repeat_y,
                    distance_x,
                    distance_y,
                },
            objects,
            initial_position,
            command_index,
        }) = self.open_blocks.pop()
        else {
            unreachable!()
        };

        // The gerber spec says "The current point is undefined after an SR statement."
        // but let's be consistent by resetting the position to the position when the block started.
        self.current_position = initial_position;

        // Spec 4.12 "the step order affects the image; the correct step order must therefore be respected: step the
        // complete block first in Y and then in X."
        for x in 0..repeat_x {
            for y in 0..repeat_y {
                let step = Point2::new(distance_x * x as f64, distance_y * y as f64);
                let transformation = ApertureTransformation::default();

                self.current_objects().extend(
                    objects
                        .iter()
                        .map(|object| object.replicate(step, &transformation, Polarity::Dark, command_index)),
                );
            }
        }
    }
}

/// Collects the contours between G36 and G37
struct RegionBuilder {
    /// Index of the command which started the region
    start_index: usize,
    contours: Vec<Contour>,
    current: Option<Contour>,
}

impl RegionBuilder {
    fn new(start_index: usize) -> Self {
        Self {
            start_index,
            contours: Vec::new(),
            current: None,
        }
    }

    fn push(&mut self, start: Point2<f64>, segment: ContourSegment) {
        self.current
            .get_or_insert_with(|| Contour {
                start,
                segments: Vec::new(),
            })
            .segments
            .push(segment);
    }

    fn finish_contour(&mut self, index: usize) {
        let Some(contour) = self.current.take() else { return };

        // SPEC-ISSUE: closed-vs-unclosed-regions - EasyEDA v6.5.48 does not close regions properly
        let last = contour
            .segments
            .last()
            .map(ContourSegment::end);
        if last != Some(contour.start) {
            warn!(
                "Unclosed region detected. end_index: {}, first: {:?}, last: {:?}",
                index,
                contour.start.to_vector(),
                last
            );
        }

        self.contours.push(contour);
    }
}
