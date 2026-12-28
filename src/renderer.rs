use std::sync::Arc;

use egui::Painter;
use egui::epaint::emath::Align2;
use egui::epaint::{
    Color32, ColorMode, FontId, Mesh, PathShape, PathStroke, Pos2, Rect, Shape, Stroke, StrokeKind, Vec2, Vertex,
};
use nalgebra::{Matrix2, Matrix3, Point2, Vector2};

use crate::geometry::{GerberTransform, Matrix3Pos2Ext, Matrix3TransformExt};
use crate::image_mesh::{MeshTile, MeshVertex};
use crate::layer::GerberPrimitive;
use crate::{
    ArcGerberPrimitive, CircleGerberPrimitive, LineGerberPrimitive, Matrix3ScalingExt, PolygonGerberPrimitive,
    RectangleGerberPrimitive, WithBoundingBox,
};
use crate::{GerberLayer, ViewState, color};

macro_rules! draw_bbox {
    ($primitive:ident, $configuration:ident, $painter:ident, $color:ident, $view:ident, $transform_matrix:ident) => {
        #[cfg(feature = "egui")]
        if $configuration.use_shape_bboxes {
            let bbox_rect: Rect = $primitive.bounding_box().into();

            let center = bbox_rect.center();
            let screen_center = Pos2::new(center.x, -center.y);
            let hw = bbox_rect.width() / 2.0;
            let hh = bbox_rect.height() / 2.0;

            // Define corners in local space (centered)
            let corners = [
                Pos2::new(-hw, -hh),
                Pos2::new(hw, -hh),
                Pos2::new(hw, hh),
                Pos2::new(-hw, hh),
            ];

            let points: Vec<Pos2> = corners
                .iter()
                .map(|corner| {
                    ($view.translation
                        + $transform_matrix.transform_pos2(screen_center + (*corner).to_vec2()) * $view.scale)
                        .to_pos2()
                })
                .collect();

            $painter.add(Shape::Path(PathShape {
                points,
                closed: true,
                fill: Color32::TRANSPARENT,
                stroke: PathStroke {
                    width: 1.0,
                    color: ColorMode::Solid($color),
                    kind: StrokeKind::Middle,
                },
            }));
        }
    };
}

#[derive(Debug, Clone)]
pub struct RenderConfiguration {
    /// Gives each shape a unique color.
    ///
    /// This draws the individual shapes used to create the image, instead of the image itself. Areas that are cleared are
    /// drawn in black.
    pub use_unique_shape_colors: bool,
    /// Draws the shape number in the center of the shape.
    pub use_shape_numbering: bool,
    /// Draws the vertex number at the start of each line.
    pub use_vertex_numbering: bool,
    /// Draws a bounding box for each shape,
    pub use_shape_bboxes: bool,
}

impl Default for RenderConfiguration {
    fn default() -> Self {
        Self {
            use_unique_shape_colors: false,
            use_shape_numbering: false,
            use_vertex_numbering: false,
            use_shape_bboxes: false,
        }
    }
}

pub struct GerberRenderer<'a> {
    configuration: &'a RenderConfiguration,
    view: ViewState,

    layer: &'a GerberLayer,

    transform_matrix: Matrix3<f64>,
    transform_scaling: Vector2<f64>,
}

impl<'a> GerberRenderer<'a> {
    pub fn new(
        configuration: &'a RenderConfiguration,
        view: ViewState,
        transform: &GerberTransform,
        layer: &'a GerberLayer,
    ) -> Self {
        let render_transform_matrix = transform.to_matrix();
        let image_transform_matrix = layer.image_transform().to_matrix();

        let transform_matrix = image_transform_matrix * render_transform_matrix;

        // computing the transform_scaling from the matrix is expensive, so we cache it
        let transform_scaling = transform_matrix.get_scaling_factors();

        Self {
            configuration,
            view,
            layer,
            transform_matrix,
            transform_scaling,
        }
    }

    /// converts gerber to screen coordinates, using the renderer transforms.
    /// coordinates are in gerber units.
    pub fn gerber_to_screen_coordinates(&self, position: &Point2<f64>) -> Pos2 {
        let position = Pos2::new(position.x as f32, -(position.y as f32));

        (self.view.translation
            + self
                .transform_matrix
                .transform_pos2(position)
                * self.view.scale)
            .to_pos2()
    }

    #[profiling::function]
    pub fn paint_layer(&self, painter: &egui::Painter, base_color: Color32) {
        let RenderConfiguration {
            use_unique_shape_colors,
            use_shape_numbering,
            use_vertex_numbering,
            use_shape_bboxes,
        } = *self.configuration;

        if use_unique_shape_colors {
            self.paint_primitives(painter, base_color, true);
            return;
        }

        self.paint_image(painter, base_color);

        if use_shape_numbering || use_vertex_numbering || use_shape_bboxes {
            self.paint_primitives(painter, base_color, false);
        }
    }

    /// Paint the final image.
    ///
    /// Areas that aren't filled are not painted, so whatever is behind the layer remains visible.
    #[profiling::function]
    fn paint_image(&self, painter: &egui::Painter, color: Color32) {
        let feathering = painter
            .ctx()
            .tessellation_options(|options| match options.feathering {
                true => options.feathering_size_in_pixels,
                false => 0.0,
            })
            / painter.ctx().pixels_per_point();

        let mesh_painter = MeshPainter::new(&self.transform_matrix, &self.view, feathering, color);
        let clip_rect = painter.clip_rect();

        painter.extend(
            self.layer
                .image()
                .mesh()
                .tiles
                .iter()
                .filter(|tile| {
                    mesh_painter
                        .screen_rect(tile)
                        .intersects(clip_rect)
                })
                .map(|tile| Shape::Mesh(Arc::new(mesh_painter.build_mesh(tile)))),
        );
    }

    /// Paint the individual primitives, for debugging.
    ///
    /// * `paint_fill` use false to only paint things like numbers and bounding boxes.
    fn paint_primitives(&self, painter: &egui::Painter, base_color: Color32, paint_fill: bool) {
        for (index, primitive) in self
            .layer
            .primitives()
            .iter()
            .enumerate()
        {
            let color = match self
                .configuration
                .use_unique_shape_colors
            {
                true => color::generate_pastel_color(index as u64),
                false => base_color,
            };

            let shape_number = match self.configuration.use_shape_numbering {
                true => Some(index),
                false => None,
            };

            match primitive {
                GerberPrimitive::Circle(circle) => circle.render(
                    painter,
                    &self.view,
                    &self.transform_matrix,
                    &self.transform_scaling,
                    color,
                    paint_fill,
                    shape_number,
                    self.configuration,
                ),
                GerberPrimitive::Rectangle(rect) => rect.render(
                    painter,
                    &self.view,
                    &self.transform_matrix,
                    &self.transform_scaling,
                    color,
                    paint_fill,
                    shape_number,
                    self.configuration,
                ),
                GerberPrimitive::Line(line) => line.render(
                    painter,
                    &self.view,
                    &self.transform_matrix,
                    &self.transform_scaling,
                    color,
                    paint_fill,
                    shape_number,
                    self.configuration,
                ),
                GerberPrimitive::Arc(arc) => arc.render(
                    painter,
                    &self.view,
                    &self.transform_matrix,
                    &self.transform_scaling,
                    color,
                    paint_fill,
                    shape_number,
                    self.configuration,
                ),
                GerberPrimitive::Polygon(polygon) => polygon.render(
                    painter,
                    &self.view,
                    &self.transform_matrix,
                    &self.transform_scaling,
                    color,
                    paint_fill,
                    shape_number,
                    self.configuration,
                ),
            }
        }
    }
}

/// Converts tiles of the image to something which epaint can draw.
struct MeshPainter {
    /// Gerber coordinates to screen coordinates.
    linear: Matrix2<f64>,
    translation: Vector2<f64>,
    /// Like `linear`, but without scaling.
    normal_transform: Matrix2<f32>,
    scale: f32,
    /// The width of the area, in points, where the color fades from opaque to transparent. 0.0 = disabled.
    feathering: f32,
    color: Color32,
}

impl MeshPainter {
    fn new(matrix: &Matrix3<f64>, view: &ViewState, feathering: f32, color: Color32) -> Self {
        let view_scale = view.scale as f64;

        // The Y axis of the screen is inverted
        #[rustfmt::skip]
        let linear = Matrix2::new(
            matrix.m11, matrix.m12,
            -matrix.m21, -matrix.m22,
        ) * view_scale;
        let translation = Vector2::new(
            view.translation.x as f64 + matrix.m13 * view_scale,
            view.translation.y as f64 - matrix.m23 * view_scale,
        );

        let scale = (linear.m11 * linear.m22 - linear.m12 * linear.m21)
            .abs()
            .sqrt();

        Self {
            linear,
            translation,
            normal_transform: (linear / scale).map(|value| value as f32),
            scale: scale as f32,
            feathering,
            color,
        }
    }

    fn to_screen(&self, position: Point2<f64>) -> Vector2<f64> {
        self.linear * position.coords + self.translation
    }

    fn screen_rect(&self, tile: &MeshTile) -> Rect {
        let points = tile
            .bounding_box
            .vertices()
            .into_iter()
            .map(|vertex| {
                let position = self.to_screen(vertex);
                Pos2::new(position.x as f32, position.y as f32)
            })
            .collect::<Vec<_>>();

        Rect::from_points(&points).expand(self.feathering)
    }

    fn build_mesh(&self, tile: &MeshTile) -> Mesh {
        let origin = self
            .to_screen(tile.origin)
            .map(|value| value as f32);
        let linear = self.linear.map(|value| value as f32);

        let vertices = tile
            .vertices
            .iter()
            .map(|vertex| {
                let (offset, opacity) = self.edge_offset_and_opacity(vertex);
                let position = origin + linear * vertex.position + self.normal_transform * vertex.normal * offset;

                Vertex {
                    pos: Pos2::new(position.x, position.y),
                    uv: egui::epaint::WHITE_UV,
                    color: match opacity {
                        1.0 => self.color,
                        0.0 => Color32::TRANSPARENT,
                        opacity => self.color.gamma_multiply(opacity),
                    },
                }
            })
            .collect();

        Mesh {
            vertices,
            indices: tile.indices.clone(),
            texture_id: egui::TextureId::default(),
        }
    }

    /// Edges are smoothed by fading from opaque to transparent, half of which is inside of the filled area.
    ///
    /// When the area is thinner than that then the opaque parts meet in the middle and the opacity is reduced so that the
    /// average brightness is the same as that of a thinner line.
    fn edge_offset_and_opacity(&self, vertex: &MeshVertex) -> (f32, f32) {
        let half = self.feathering / 2.0;
        if vertex.is_outside {
            return (half, 0.0);
        }

        let half_thickness = vertex.thickness * self.scale / 2.0;
        let half_triangle_thickness = vertex.triangle_thickness * self.scale / 2.0;

        let opacity = match half_triangle_thickness < half {
            true => 2.0 * half_triangle_thickness / (half_triangle_thickness + half),
            false => 1.0,
        };
        (-half_thickness.min(half), opacity)
    }
}

trait Renderable {
    fn render(
        &self,
        painter: &Painter,
        view: &ViewState,
        transform_matrix: &Matrix3<f64>,
        transform_scaling: &Vector2<f64>,
        color: Color32,
        paint_fill: bool,
        shape_number: Option<usize>,
        configuration: &RenderConfiguration,
    );
}

impl Renderable for CircleGerberPrimitive {
    #[cfg_attr(feature = "profile-renderables", profiling::function)]
    fn render(
        &self,
        painter: &Painter,
        view: &ViewState,
        transform_matrix: &Matrix3<f64>,
        transform_scaling: &Vector2<f64>,
        color: Color32,
        paint_fill: bool,
        shape_number: Option<usize>,
        configuration: &RenderConfiguration,
    ) {
        let Self {
            center,
            diameter,
            exposure,
        } = self;

        let color = exposure.to_color(&color);

        let screen_center = Pos2::new(center.x as f32, -(center.y as f32));

        let center = view.translation.to_pos2() + transform_matrix.transform_pos2(screen_center) * view.scale;

        let diameter = *diameter * transform_scaling.x;

        let radius = (diameter as f32 / 2.0) * view.scale;
        if paint_fill {
            painter.circle(center, radius, color, Stroke::NONE);
        }

        draw_bbox!(self, configuration, painter, color, view, transform_matrix);
        draw_shape_number(
            painter,
            view,
            transform_matrix,
            ShapeNumberPosition::Transformed(center),
            shape_number,
        );
    }
}

impl Renderable for RectangleGerberPrimitive {
    #[cfg_attr(feature = "profile-renderables", profiling::function)]
    fn render(
        &self,
        painter: &Painter,
        view: &ViewState,
        transform_matrix: &Matrix3<f64>,
        transform_scaling: &Vector2<f64>,
        color: Color32,
        paint_fill: bool,
        shape_number: Option<usize>,
        configuration: &RenderConfiguration,
    ) {
        let Self {
            origin,
            width,
            height,
            exposure,
        } = self;

        let color = exposure.to_color(&color);

        // Calculate center-based position
        let screen_center = Pos2::new(
            origin.x as f32 + *width as f32 / 2.0,     // Add half width to get center
            -(origin.y as f32 + *height as f32 / 2.0), // Flip Y and add half height
        );
        let center = (view.translation + transform_matrix.transform_pos2(screen_center) * view.scale).to_pos2();

        if paint_fill {
            let is_axis_aligned = transform_matrix.is_axis_aligned();

            if is_axis_aligned {
                // Fast-path: axis-aligned rectangle (mirroring allowed, since mirroring across axis doesn't affect axis-alignment)
                // Determine if width/height should be swapped
                let mut width = *width as f32;
                let mut height = *height as f32;

                let should_swap = transform_matrix.is_90_or_270_rotation();
                if should_swap {
                    std::mem::swap(&mut width, &mut height);
                }

                width *= transform_scaling.x as f32;
                height *= transform_scaling.y as f32;

                let size = Vec2::new(width, height) * view.scale;

                let top_left = center - size / 2.0; // Calculate top-left from center

                painter.rect(
                    Rect::from_min_size(top_left, size),
                    0.0,
                    color,
                    Stroke::NONE,
                    StrokeKind::Middle,
                );
            } else {
                // Arbitrary rotation: draw as polygon
                let hw = *width as f32 / 2.0;
                let hh = *height as f32 / 2.0;

                // Define corners in local space (centered)
                let corners = [
                    Pos2::new(-hw, -hh),
                    Pos2::new(hw, -hh),
                    Pos2::new(hw, hh),
                    Pos2::new(-hw, hh),
                ];

                let screen_corners: Vec<Pos2> = corners
                    .iter()
                    .map(|corner| {
                        (view.translation
                            + transform_matrix.transform_pos2(screen_center + (*corner).to_vec2()) * view.scale)
                            .to_pos2()
                    })
                    .collect();

                painter.add(Shape::convex_polygon(screen_corners, color, Stroke::NONE));
            }
        }

        draw_bbox!(self, configuration, painter, color, view, transform_matrix);
        draw_shape_number(
            painter,
            view,
            transform_matrix,
            ShapeNumberPosition::Transformed(center),
            shape_number,
        );
    }
}

impl Renderable for LineGerberPrimitive {
    #[cfg_attr(feature = "profile-renderables", profiling::function)]
    fn render(
        &self,
        painter: &Painter,
        view: &ViewState,
        transform_matrix: &Matrix3<f64>,
        _transform_scaling: &Vector2<f64>,
        color: Color32,
        paint_fill: bool,
        shape_number: Option<usize>,
        configuration: &RenderConfiguration,
    ) {
        let Self {
            start,
            end,
            width,
            exposure,
        } = self;
        let color = exposure.to_color(&color);

        let start_position = Pos2::new(start.x as f32, -(start.y as f32));
        let end_position = Pos2::new(end.x as f32, -(end.y as f32));

        let transformed_start_position =
            (view.translation + transform_matrix.transform_pos2(start_position) * view.scale).to_pos2();
        let transformed_end_position =
            (view.translation + transform_matrix.transform_pos2(end_position) * view.scale).to_pos2();

        if paint_fill {
            painter.line_segment(
                [transformed_start_position, transformed_end_position],
                Stroke::new((*width as f32) * view.scale, color),
            );
            // Draw circles at either end of the line.
            let radius = (*width as f32 / 2.0) * view.scale;
            painter.circle(transformed_start_position, radius, color, Stroke::NONE);
            painter.circle(transformed_end_position, radius, color, Stroke::NONE);
        }

        draw_bbox!(self, configuration, painter, color, view, transform_matrix);

        if shape_number.is_some() {
            let screen_center = (transformed_start_position + transformed_end_position.to_vec2()) / 2.0;
            draw_shape_number(
                painter,
                view,
                transform_matrix,
                ShapeNumberPosition::Transformed(screen_center),
                shape_number,
            );
        }
    }
}

impl Renderable for ArcGerberPrimitive {
    #[cfg_attr(feature = "profile-renderables", profiling::function)]
    fn render(
        &self,
        painter: &Painter,
        view: &ViewState,
        transform_matrix: &Matrix3<f64>,
        _transform_scaling: &Vector2<f64>,
        color: Color32,
        paint_fill: bool,
        shape_number: Option<usize>,
        configuration: &RenderConfiguration,
    ) {
        let Self {
            center,
            width,
            exposure,
            ..
        } = self;
        let color = exposure.to_color(&color);
        let screen_center = Pos2::new(center.x as f32, -(center.y as f32));

        let points = self
            .generate_points()
            .iter()
            .map(|p| {
                let local = Vec2::new(p.x as f32, -p.y as f32);
                let position =
                    (view.translation + transform_matrix.transform_pos2(screen_center + local) * view.scale).to_pos2();
                position
            })
            .collect::<Vec<_>>();

        let steps = points.len();

        let center_point = points[steps / 2];

        if paint_fill {
            painter.add(Shape::Path(PathShape {
                points,
                closed: self.is_full_circle(),
                fill: Color32::TRANSPARENT,
                stroke: PathStroke {
                    width: *width as f32 * view.scale,
                    color: ColorMode::Solid(color),
                    kind: StrokeKind::Middle,
                },
            }));
        }

        draw_bbox!(self, configuration, painter, color, view, transform_matrix);

        // draw the shape number at the center of the arc, not at the origin of the arc, which for arcs with a
        // large radius but small sweep could be way off the screen.
        draw_shape_number(
            painter,
            view,
            transform_matrix,
            ShapeNumberPosition::Transformed(center_point),
            shape_number,
        );
    }
}

impl Renderable for PolygonGerberPrimitive {
    #[cfg_attr(feature = "profile-renderables", profiling::function)]
    fn render(
        &self,
        painter: &Painter,
        view: &ViewState,
        transform_matrix: &Matrix3<f64>,
        _transform_scaling: &Vector2<f64>,
        color: Color32,
        paint_fill: bool,
        shape_number: Option<usize>,
        configuration: &RenderConfiguration,
    ) {
        let Self {
            center,
            exposure,
            geometry,
        } = self;
        let color = exposure.to_color(&color);

        let screen_center = Pos2::new(center.x as f32, -(center.y as f32));

        if !paint_fill {
            // only the overlays are required
        } else if geometry.is_convex {
            // Direct convex rendering
            let screen_vertices: Vec<Pos2> = geometry
                .relative_vertices
                .iter()
                .map(|v| {
                    let local = Vec2::new(v.x as f32, -v.y as f32);
                    let position = (view.translation
                        + transform_matrix.transform_pos2(screen_center + local) * view.scale)
                        .to_pos2();
                    position
                })
                .collect();

            painter.add(Shape::convex_polygon(screen_vertices, color, Stroke::NONE));
        } else if let Some(tess) = &geometry.tessellation {
            // Transform tessellated geometry
            let vertices: Vec<Vertex> = tess
                .vertices
                .iter()
                .map(|[x, y]| {
                    let local = Vec2::new(*x, -*y); // Flip Y just like convex path
                    let position = (view.translation
                        + transform_matrix.transform_pos2(screen_center + local) * view.scale)
                        .to_pos2();
                    Vertex {
                        pos: position,
                        uv: egui::epaint::WHITE_UV,
                        color,
                    }
                })
                .collect();

            painter.add(Shape::Mesh(Arc::new(Mesh {
                vertices,
                indices: tess.indices.clone(),
                texture_id: egui::TextureId::default(),
            })));
        }

        if configuration.use_vertex_numbering {
            let debug_vertices: Vec<Pos2> = geometry
                .relative_vertices
                .iter()
                .map(|v| {
                    let local = Vec2::new(v.x as f32, -v.y as f32);
                    let position = (view.translation
                        + transform_matrix.transform_pos2(screen_center + local) * view.scale)
                        .to_pos2();
                    position
                })
                .collect();

            for (i, pos) in debug_vertices.iter().enumerate() {
                painter.text(
                    *pos,
                    Align2::CENTER_CENTER,
                    format!("{}", i),
                    FontId::monospace(10.0),
                    Color32::RED,
                );
            }
        }

        draw_bbox!(self, configuration, painter, color, view, transform_matrix);

        draw_shape_number(
            painter,
            view,
            transform_matrix,
            ShapeNumberPosition::Untransformed(screen_center),
            shape_number,
        );
    }
}

fn draw_shape_number(
    painter: &Painter,
    view: &ViewState,
    transform_matrix: &Matrix3<f64>,
    position: ShapeNumberPosition,
    shape_number: Option<usize>,
) {
    let Some(shape_number) = shape_number else { return };

    let position = match position {
        ShapeNumberPosition::Transformed(position) => position,
        ShapeNumberPosition::Untransformed(position) => {
            (view.translation + transform_matrix.transform_pos2(position) * view.scale).to_pos2()
        }
    };
    painter.text(
        position,
        Align2::CENTER_CENTER,
        format!("{}", shape_number),
        FontId::monospace(16.0),
        Color32::GREEN,
    );
}

enum ShapeNumberPosition {
    Transformed(Pos2),
    Untransformed(Pos2),
}

#[cfg(all(test, feature = "parser"))]
mod image_tests {
    use egui::epaint::{ClippedPrimitive, Primitive};
    use egui::{Context, LayerId, RawInput};
    use rstest::rstest;

    use super::*;

    const RING: &str =
        "%FSLAX26Y26*%\n%MOMM*%\n%ADD10C,10*%\n%ADD11C,6*%\nD10*\nX0Y0D03*\n%LPC*%\nD11*\nX0Y0D03*\nM02*\n";
    const COLOR: Color32 = Color32::RED;

    fn build_layer(source: &str) -> GerberLayer {
        let doc = gerber_parser::parse(std::io::BufReader::new(source.as_bytes())).unwrap();
        GerberLayer::new(doc.into_commands())
    }

    fn view() -> ViewState {
        ViewState {
            translation: Vec2::new(200.0, 200.0),
            scale: 20.0,
            ..ViewState::default()
        }
    }

    fn paint(renderer: &GerberRenderer) -> Vec<ClippedPrimitive> {
        let context = Context::default();
        let input = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::splat(400.0))),
            ..RawInput::default()
        };
        let mut output = context.run_ui(input, |ui| {
            let painter = ui
                .ctx()
                .layer_painter(LayerId::background());
            renderer.paint_layer(&painter, COLOR);
        });
        output.textures_delta.clear();
        context.tessellate(output.shapes, 1.0)
    }

    /// Returns the color of the topmost triangle at the position, for triangles which have a single color.
    fn color_at(primitives: &[ClippedPrimitive], position: Pos2) -> Option<Color32> {
        let mut result = None;
        for primitive in primitives {
            let Primitive::Mesh(mesh) = &primitive.primitive else {
                continue;
            };

            for triangle in mesh.indices.chunks_exact(3) {
                let [a, b, c] = [triangle[0], triangle[1], triangle[2]].map(|index| mesh.vertices[index as usize]);
                let side = |from: Pos2, to: Pos2| {
                    let (edge, offset) = (to - from, position - from);
                    edge.x * offset.y - edge.y * offset.x
                };
                let sides = [side(a.pos, b.pos), side(b.pos, c.pos), side(c.pos, a.pos)];
                let is_inside = sides.iter().all(|side| *side > 0.0) || sides.iter().all(|side| *side < 0.0);
                if is_inside && a.color == b.color && b.color == c.color {
                    result = Some(a.color);
                }
            }
        }
        result
    }

    #[test]
    fn test_cleared_areas_are_not_painted() {
        let layer = build_layer(RING);
        let configuration = RenderConfiguration::default();
        let renderer = GerberRenderer::new(&configuration, view(), &GerberTransform::default(), &layer);

        let primitives = paint(&renderer);

        let color_at = |x, y| color_at(&primitives, renderer.gerber_to_screen_coordinates(&Point2::new(x, y)));
        assert_eq!(color_at(4.03, 0.02), Some(COLOR));
        assert_eq!(color_at(-0.02, -4.03), Some(COLOR));
        // not black, since that would hide other layers
        assert_eq!(color_at(0.01, 0.02), None);
        assert_eq!(color_at(5.5, 0.0), None);
    }

    #[test]
    fn test_unique_colors_shows_cleared_areas_in_black() {
        let layer = build_layer(RING);
        let configuration = RenderConfiguration {
            use_unique_shape_colors: true,
            ..RenderConfiguration::default()
        };
        let renderer = GerberRenderer::new(&configuration, view(), &GerberTransform::default(), &layer);

        let primitives = paint(&renderer);

        let position = renderer.gerber_to_screen_coordinates(&Point2::new(0.01, 0.02));
        assert_eq!(color_at(&primitives, position), Some(Color32::BLACK));
    }

    #[test]
    fn test_tiles_outside_of_the_viewport_are_not_painted() {
        let layer = build_layer(RING);
        let configuration = RenderConfiguration::default();
        let view = ViewState {
            translation: Vec2::new(-500.0, 200.0),
            ..view()
        };
        let renderer = GerberRenderer::new(&configuration, view, &GerberTransform::default(), &layer);

        assert!(paint(&renderer).is_empty());
    }

    #[rstest]
    #[case(0.0, [false, false], "")]
    #[case(0.5, [false, false], "")]
    #[case(0.5, [true, false], "")]
    #[case(-2.0, [true, true], "%MIA1B0*%\n%SFA2B1*%\n")]
    fn test_image_uses_the_same_coordinates_as_the_renderer(
        #[case] rotation: f32,
        #[case] mirroring: [bool; 2],
        #[case] image_transform: &str,
    ) {
        let layer = build_layer(&RING.replace("%MOMM*%\n", &format!("%MOMM*%\n{image_transform}")));
        let transform = GerberTransform {
            rotation,
            mirroring: mirroring.into(),
            origin: Vector2::new(3.0, 4.0),
            offset: Vector2::new(-1.0, 2.0),
            scale: 1.5,
        };
        let configuration = RenderConfiguration::default();
        let renderer = GerberRenderer::new(&configuration, view(), &transform, &layer);
        let mesh_painter = MeshPainter::new(&renderer.transform_matrix, &renderer.view, 1.0, COLOR);

        for point in [Point2::new(0.0, 0.0), Point2::new(5.0, 0.0), Point2::new(-3.0, 7.0)] {
            let expected = renderer.gerber_to_screen_coordinates(&point);
            let position = mesh_painter.to_screen(point);

            assert!((position.x as f32 - expected.x).abs() < 0.01);
            assert!((position.y as f32 - expected.y).abs() < 0.01);
        }
    }
}
