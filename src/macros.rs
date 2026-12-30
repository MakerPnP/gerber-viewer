//! Conversion of aperture macros into primitives

use std::f64::consts::FRAC_1_SQRT_2;

use gerber_types::{ApertureMacro, MacroContent, MacroDecimal, VariableDefinition};
use log::{error, trace, warn};
use nalgebra::Point2;

use crate::expressions::{
    ExpressionEvaluationError, MacroContext, evaluate_expression, macro_boolean_to_bool, macro_decimal_pair_to_f64,
    macro_decimal_to_f64, macro_integer_to_u32,
};
use crate::layer::{
    CircleGerberPrimitive, GerberPrimitive, MoireGerberPrimitive, PolygonGerberPrimitive, ThermalGerberPrimitive,
};
use crate::types::Exposure;

/// Returns the primitives, in order, relative to the macro's origin.
///
/// Each one has the index of the macro's content that it was created from, since not all content results in a primitive.
pub(crate) fn build_macro_primitives(
    macro_def: &ApertureMacro,
    args: &Option<Vec<MacroDecimal>>,
) -> Vec<(usize, GerberPrimitive)> {
    let mut macro_context = MacroContext::default();

    //
    // populate the macro_context from the args.
    //
    if let Some(args) = args {
        for (index, arg) in args.iter().enumerate() {
            let arg_number = (index + 1) as u32;

            match arg {
                MacroDecimal::Value(value) => {
                    macro_context
                        .put(arg_number, *value)
                        .inspect_err(|error| {
                            error!("Error setting variable {}: {}", arg_number, error);
                        })
                        .ok();
                }
                MacroDecimal::Variable(variable) => {
                    macro_context
                        .put(arg_number, macro_context.get(variable))
                        .inspect_err(|error| {
                            error!("Error setting variable {}: {}", arg_number, error);
                        })
                        .ok();
                }
                MacroDecimal::Expression(expression) => {
                    evaluate_expression(&expression, &macro_context)
                        .map(|value| {
                            macro_context
                                .put(arg_number, value)
                                .inspect_err(|error| {
                                    error!("Error setting variable {}: {}", arg_number, error);
                                })
                                .ok();
                        })
                        .inspect_err(|error| {
                            error!("Error evaluating expression {}: {}", expression, error);
                        })
                        .ok();
                }
            }
        }
    }

    trace!("initial macro_context: {:?}", macro_context);

    let mut primitives = vec![];

    for (index, content) in macro_def.content.iter().enumerate() {
        trace!("macro_content: {:?}", content);

        match process_content(content, &mut macro_context) {
            Err(cause) => {
                error!("Error processing macro content: {:?}, cause: {}", content, cause);
            }
            Ok(Some(primitive)) => primitives.push((index, primitive)),
            Ok(None) => {}
        }
    }
    trace!("final macro_context: {:?}", macro_context);
    trace!("macro primitives: {:?}", primitives);

    primitives
}

fn process_content(
    content: &MacroContent,
    macro_context: &mut MacroContext,
) -> Result<Option<GerberPrimitive>, ExpressionEvaluationError> {
    match content {
        MacroContent::Circle(circle) => {
            let diameter = macro_decimal_to_f64(&circle.diameter, macro_context)?;
            let (center_x, center_y) = macro_decimal_pair_to_f64(&circle.center, macro_context)?;

            // Get rotation angle and convert to radians
            let rotation_radians = if let Some(angle) = &circle.angle {
                macro_decimal_to_f64(angle, macro_context)? * std::f64::consts::PI / 180.0
            } else {
                0.0
            };

            // Apply rotation to center coordinates around macro origin (0,0)
            let (sin_theta, cos_theta) = rotation_radians.sin_cos();
            let rotated_x = center_x * cos_theta - center_y * sin_theta;
            let rotated_y = center_x * sin_theta + center_y * cos_theta;

            Ok(Some(GerberPrimitive::Circle(CircleGerberPrimitive {
                center: Point2::new(rotated_x, rotated_y),
                diameter,
                exposure: macro_boolean_to_bool(&circle.exposure, macro_context)?.into(),
            })))
        }
        MacroContent::VectorLine(vector_line) => {
            // Get parameters
            let (start_x, start_y) = macro_decimal_pair_to_f64(&vector_line.start, macro_context)?;
            let (end_x, end_y) = macro_decimal_pair_to_f64(&vector_line.end, macro_context)?;
            let width = macro_decimal_to_f64(&vector_line.width, macro_context)?;
            let rotation_angle = macro_decimal_to_f64(&vector_line.angle, macro_context)?;
            let rotation_radians = rotation_angle.to_radians();
            let (sin_theta, cos_theta) = rotation_radians.sin_cos();

            // Rotate start and end points
            let rotated_start_x = start_x * cos_theta - start_y * sin_theta;
            let rotated_start_y = start_x * sin_theta + start_y * cos_theta;
            let rotated_end_x = end_x * cos_theta - end_y * sin_theta;
            let rotated_end_y = end_x * sin_theta + end_y * cos_theta;

            // Calculate direction vector
            let dx = rotated_end_x - rotated_start_x;
            let dy = rotated_end_y - rotated_start_y;
            let length = (dx * dx + dy * dy).sqrt();

            if length == 0.0 {
                return Ok(None);
            }

            // Calculate perpendicular direction
            let ux = dx / length;
            let uy = dy / length;
            let perp_x = -uy;
            let perp_y = ux;

            // Calculate width offsets
            let half_width = width / 2.0;
            let hw_perp_x = perp_x * half_width;
            let hw_perp_y = perp_y * half_width;

            // Calculate corners in absolute coordinates
            let corners = [
                (rotated_start_x - hw_perp_x, rotated_start_y - hw_perp_y),
                (rotated_start_x + hw_perp_x, rotated_start_y + hw_perp_y),
                (rotated_end_x + hw_perp_x, rotated_end_y + hw_perp_y),
                (rotated_end_x - hw_perp_x, rotated_end_y - hw_perp_y),
            ];

            // Calculate center point
            let center_x = (rotated_start_x + rotated_end_x) / 2.0;
            let center_y = (rotated_start_y + rotated_end_y) / 2.0;

            // Convert to relative vertices
            let vertices = corners
                .iter()
                .map(|&(x, y)| Point2::new(x - center_x, y - center_y))
                .collect();

            Ok(Some(GerberPrimitive::Polygon(PolygonGerberPrimitive {
                center: Point2::new(center_x, center_y),
                vertices,
                exposure: macro_boolean_to_bool(&vector_line.exposure, macro_context)?.into(),
            })))
        }
        MacroContent::CenterLine(center_line) => {
            // Get parameters
            let (center_x, center_y) = macro_decimal_pair_to_f64(&center_line.center, macro_context)?;
            let (length, width) = macro_decimal_pair_to_f64(&center_line.dimensions, macro_context)?;
            let rotation_angle = macro_decimal_to_f64(&center_line.angle, macro_context)?;
            let rotation_radians = rotation_angle.to_radians();
            let (sin_theta, cos_theta) = rotation_radians.sin_cos();

            // Calculate half dimensions
            let half_length = length / 2.0;
            let half_width = width / 2.0;

            // Define unrotated vertices relative to center
            let unrotated_vertices = [
                Point2::new(half_length, half_width),
                Point2::new(-half_length, half_width),
                Point2::new(-half_length, -half_width),
                Point2::new(half_length, -half_width),
            ];

            // Rotate each vertex relative to the center
            let vertices = unrotated_vertices
                .iter()
                .map(|pos| {
                    let x = pos.x * cos_theta - pos.y * sin_theta;
                    let y = pos.x * sin_theta + pos.y * cos_theta;
                    Point2::new(x, y)
                })
                .collect();

            // Rotation is around the macro origin (0,0), not the center of the line
            let rotated_center_x = center_x * cos_theta - center_y * sin_theta;
            let rotated_center_y = center_x * sin_theta + center_y * cos_theta;

            Ok(Some(GerberPrimitive::Polygon(PolygonGerberPrimitive {
                center: Point2::new(rotated_center_x, rotated_center_y),
                vertices,
                exposure: macro_boolean_to_bool(&center_line.exposure, macro_context)?.into(),
            })))
        }
        MacroContent::Outline(outline) => {
            // Need at least 3 points to form a polygon
            if outline.points.len() < 3 {
                warn!("Outline with less than 3 points. outline: {:?}", outline);
                return Ok(None);
            }

            // Get vertices - points are already relative to (0,0)
            let mut vertices: Vec<Point2<f64>> = outline
                .points
                .iter()
                .filter_map(|point| {
                    macro_decimal_pair_to_f64(point, macro_context)
                        .map(|(x, y)| Point2::new(x, y))
                        .inspect_err(|err| {
                            error!("Error building vertex: {}", err);
                        })
                        .ok()
                })
                .collect::<Vec<_>>();

            // Get rotation angle and convert to radians
            let rotation_degrees = macro_decimal_to_f64(&outline.angle, macro_context)?;
            let rotation_radians = rotation_degrees * std::f64::consts::PI / 180.0;

            // If there's rotation, apply it to all vertices around (0,0)
            if rotation_radians != 0.0 {
                let (sin_theta, cos_theta) = rotation_radians.sin_cos();
                vertices = vertices
                    .into_iter()
                    .map(|position| {
                        let rotated_x = position.x * cos_theta - position.y * sin_theta;
                        let rotated_y = position.x * sin_theta + position.y * cos_theta;
                        Point2::new(rotated_x, rotated_y)
                    })
                    .collect();
            }

            Ok(Some(GerberPrimitive::Polygon(PolygonGerberPrimitive {
                center: Point2::new(0.0, 0.0), // The flash operation will move this to final position
                vertices,
                exposure: macro_boolean_to_bool(&outline.exposure, macro_context)?.into(),
            })))
        }
        MacroContent::Polygon(polygon) => {
            let center = macro_decimal_pair_to_f64(&polygon.center, macro_context)?;

            let vertices_count = macro_integer_to_u32(&polygon.vertices, macro_context)? as usize;
            let diameter = macro_decimal_to_f64(&polygon.diameter, macro_context)?;
            let rotation_degrees = macro_decimal_to_f64(&polygon.angle, macro_context)?;
            let rotation_radians = rotation_degrees * std::f64::consts::PI / 180.0;

            // First generate vertices around (0,0)
            let radius = diameter / 2.0;
            let mut vertices = Vec::with_capacity(vertices_count);
            for i in 0..vertices_count {
                let angle = (2.0 * std::f64::consts::PI * i as f64) / vertices_count as f64;
                let x = radius * angle.cos();
                let y = radius * angle.sin();

                // Apply rotation around macro origin (0,0)
                let (sin_theta, cos_theta) = rotation_radians.sin_cos();
                let rotated_x = x * cos_theta - y * sin_theta;
                let rotated_y = x * sin_theta + y * cos_theta;

                vertices.push(Point2::new(rotated_x, rotated_y));
            }

            // Rotate center point around macro origin
            let (sin_theta, cos_theta) = rotation_radians.sin_cos();
            let rotated_center_x = center.0 * cos_theta - center.1 * sin_theta;
            let rotated_center_y = center.0 * sin_theta + center.1 * cos_theta;

            Ok(Some(GerberPrimitive::Polygon(PolygonGerberPrimitive {
                center: Point2::new(rotated_center_x, rotated_center_y),
                vertices,
                exposure: macro_boolean_to_bool(&polygon.exposure, macro_context)?.into(),
            })))
        }
        MacroContent::Moire(moire) => {
            let center = macro_decimal_pair_to_f64(&moire.center, macro_context)?;
            let diameter = macro_decimal_to_f64(&moire.diameter, macro_context)?;
            let ring_thickness = macro_decimal_to_f64(&moire.ring_thickness, macro_context)?;
            let gap = macro_decimal_to_f64(&moire.gap, macro_context)?;
            let crosshair_thickness = macro_decimal_to_f64(&moire.cross_hair_thickness, macro_context)?;
            let crosshair_length = macro_decimal_to_f64(&moire.cross_hair_length, macro_context)?;
            let rotation_radians = macro_decimal_to_f64(&moire.angle, macro_context)?.to_radians();

            let is_valid = [diameter, ring_thickness, gap, crosshair_thickness, crosshair_length]
                .iter()
                .all(|value| *value >= 0.0);
            if !is_valid {
                warn!(
                    "Invalid moiré. diameter: {}, ring thickness: {}, gap: {}, crosshair thickness: {}, crosshair length: {}",
                    diameter, ring_thickness, gap, crosshair_thickness, crosshair_length
                );
                return Ok(None);
            }

            Ok(Some(GerberPrimitive::Moire(MoireGerberPrimitive {
                center: rotate_around_origin(center, rotation_radians),
                outer_radius: diameter / 2.0,
                ring_thickness,
                gap,
                max_rings: moire.max_rings,
                crosshair_thickness,
                crosshair_length,
                rotation: rotation_radians,
                // Spec 8.2.6 "Exposure is always on!"
                exposure: Exposure::Add,
            })))
        }
        MacroContent::Thermal(thermal) => {
            let center = macro_decimal_pair_to_f64(&thermal.center, macro_context)?;
            let outer_diameter = macro_decimal_to_f64(&thermal.outer_diameter, macro_context)?;
            let inner_diameter = macro_decimal_to_f64(&thermal.inner_diameter, macro_context)?;
            let gap = macro_decimal_to_f64(&thermal.gap, macro_context)?;
            let rotation_radians = macro_decimal_to_f64(&thermal.angle, macro_context)?.to_radians();

            let is_valid = inner_diameter >= 0.0
                && outer_diameter > inner_diameter
                && gap >= 0.0
                && gap < outer_diameter * FRAC_1_SQRT_2;
            if !is_valid {
                warn!(
                    "Invalid thermal. outer diameter: {}, inner diameter: {}, gap: {}",
                    outer_diameter, inner_diameter, gap
                );
                return Ok(None);
            }

            Ok(Some(GerberPrimitive::Thermal(ThermalGerberPrimitive {
                center: rotate_around_origin(center, rotation_radians),
                outer_radius: outer_diameter / 2.0,
                inner_radius: inner_diameter / 2.0,
                gap,
                rotation: rotation_radians,
                // Spec 4.5.1.8 "Exposure is always on"
                exposure: Exposure::Add,
            })))
        }
        MacroContent::VariableDefinition(VariableDefinition {
            number,
            expression,
        }) => {
            let result = evaluate_expression(&expression, macro_context);
            match result {
                Ok(value) => {
                    macro_context
                        .put(*number, value)
                        .inspect_err(|error| {
                            error!("Error setting variable {}: {}", number, error);
                        })
                        .ok();
                }
                Err(cause) => {
                    error!("Error evaluating expression {}: {}", expression, cause);
                }
            };
            Ok(None)
        }
        MacroContent::Comment(_) => {
            // Nothing to do
            Ok(None)
        }
    }
}

/// The rotation of a primitive is around the macro origin (0,0), not the center of the primitive.
fn rotate_around_origin((x, y): (f64, f64), radians: f64) -> Point2<f64> {
    let (sin, cos) = radians.sin_cos();
    Point2::new(x * cos - y * sin, x * sin + y * cos)
}
