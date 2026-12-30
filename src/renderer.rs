use std::sync::Arc;

use egui::epaint::{Color32, Mesh, Pos2, Rect, Shape, Stroke, Vertex};
use nalgebra::{Matrix2, Matrix3, Point2, Vector2};

use crate::geometry::GerberTransform;
use crate::image_mesh::{MeshTile, MeshVertex};
use crate::{GerberImage, GerberLayer, GerberObject, ObjectKind, ViewState};

/// When drawing contours, vertices that are closer together than this are skipped. In points.
const MIN_CONTOUR_SEGMENT_LENGTH: f32 = 0.5;

/// Length of the segment that replaces a sharp corner of a contour, see [`cut_off_sharp_corners`]. In points.
const MIN_CORNER_LENGTH: f32 = 0.01;

/// The diameter of the dot for a flash of a zero-size aperture, relative to the width of a zero-size line.
const ZERO_SIZE_FLASH_SCALE: f32 = 3.0;

#[derive(Debug, Clone)]
pub struct RenderConfiguration {
    /// Draws the contours of the final image as lines, instead of filling the areas.
    pub show_contours: bool,
    /// Width of the lines used to draw contours, in points, regardless of the zoom level.
    pub contour_width: f32,
    /// Areas that are thinner than this are drawn using this width, so that they remain visible regardless of the zoom
    /// level. In points.
    ///
    /// When it's 0.0 areas that are thinner than a pixel fade, according to how thin they are.
    ///
    /// Only affects what's visible, not the image itself. Areas that are thicker than 1mm are never affected.
    pub minimum_width: f32,
    /// Shows objects that were drawn using a zero-size aperture, some EDA tools use them for things like outlines.
    ///
    /// This is a viewing aid, the gerber spec (2024.05) says that zero-size objects do not affect the image and are not
    /// visualized.
    ///
    /// Lines and arcs are drawn on top of the image using the minimum width, or 1.0 if there isn't one. Flashes are drawn
    /// as a slightly larger dot.
    pub show_zero_size_objects: bool,
}

impl Default for RenderConfiguration {
    fn default() -> Self {
        Self {
            show_contours: false,
            contour_width: 1.0,
            minimum_width: 1.0,
            show_zero_size_objects: false,
        }
    }
}

/// See [`GerberRenderer::paint_object`]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HighlightStyle {
    pub fill: Color32,
    /// The width is in points, regardless of the zoom level.
    pub outline: Stroke,
}

impl Default for HighlightStyle {
    /// A white outline, filled using a transparent light gray.
    fn default() -> Self {
        Self {
            fill: Color32::from_rgba_unmultiplied(211, 211, 211, 128),
            outline: Stroke::new(1.5, Color32::WHITE),
        }
    }
}

pub struct GerberRenderer<'a> {
    configuration: &'a RenderConfiguration,
    layer: &'a GerberLayer,
    transform: ScreenTransform,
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

        Self {
            configuration,
            layer,
            transform: ScreenTransform::new(&transform_matrix, &view),
        }
    }

    /// converts gerber to screen coordinates, using the renderer transforms.
    /// coordinates are in gerber units.
    pub fn gerber_to_screen_coordinates(&self, position: &Point2<f64>) -> Pos2 {
        self.transform.to_screen_pos(*position)
    }

    /// The opposite of [`gerber_to_screen_coordinates`](Self::gerber_to_screen_coordinates), use this to find the position
    /// for [`GerberLayer::objects_at`].
    ///
    /// Returns `None` if the layer isn't visible, e.g. when the scale is 0.
    pub fn screen_to_gerber_coordinates(&self, position: Pos2) -> Option<Point2<f64>> {
        self.transform.to_gerber(position)
    }

    /// Converts a distance on the screen, use this to find the minimum width for [`HitTest`](crate::HitTest).
    ///
    /// Returns `None` if the layer isn't visible, e.g. when the scale is 0.
    pub fn points_to_gerber_units(&self, points: f32) -> Option<f64> {
        let scale = self.transform.scale();
        (scale > 0.0 && scale.is_finite()).then(|| points as f64 / scale)
    }

    #[profiling::function]
    pub fn paint_layer(&self, painter: &egui::Painter, base_color: Color32) {
        let image = self.layer.image();

        match self.configuration.show_contours {
            true => self.paint_contours(
                painter,
                image,
                Stroke::new(self.configuration.contour_width, base_color),
            ),
            false => self.paint_filled(painter, image, base_color),
        }

        if self
            .configuration
            .show_zero_size_objects
        {
            self.paint_zero_size_objects(
                painter,
                self.layer.zero_size_objects(),
                Stroke::new(self.zero_size_width(), base_color),
            );
        }
    }

    /// The width used for objects that don't have one.
    fn zero_size_width(&self) -> f32 {
        match self.configuration.show_contours {
            true => self.configuration.contour_width,
            false if self.configuration.minimum_width > 0.0 => self.configuration.minimum_width,
            false => 1.0,
        }
    }

    #[profiling::function]
    fn paint_zero_size_objects<'o>(
        &self,
        painter: &egui::Painter,
        objects: impl Iterator<Item = &'o GerberObject> + Clone,
        stroke: Stroke,
    ) {
        for (is_flash, width) in [(false, stroke.width), (true, stroke.width * ZERO_SIZE_FLASH_SCALE)] {
            self.paint_paths(
                painter,
                objects
                    .clone()
                    .filter(|object| (object.kind() == ObjectKind::Flash) == is_flash)
                    .map(|object| self.simplify_path(&object.path())),
                Stroke::new(width, stroke.color),
                Shape::line,
            );
        }
    }

    /// Highlight an object, by painting the entire area it affects on top of the layer.
    ///
    /// Zero-size objects have no area, so their path is painted using the color of the outline.
    ///
    /// * `object` must be from the same layer.
    #[profiling::function]
    pub fn paint_object(&self, painter: &egui::Painter, object: &GerberObject, style: &HighlightStyle) {
        if object.is_zero_size() {
            let width = self.zero_size_width() + style.outline.width;
            self.paint_zero_size_objects(
                painter,
                std::iter::once(object),
                Stroke::new(width, style.outline.color),
            );
            return;
        }

        self.paint_filled(painter, object.image(), style.fill);
        self.paint_contours(painter, object.image(), style.outline);
    }

    /// Areas that aren't filled are not painted, so whatever is behind the layer remains visible.
    #[profiling::function]
    fn paint_filled(&self, painter: &egui::Painter, image: &GerberImage, color: Color32) {
        let feathering = painter
            .ctx()
            .tessellation_options(|options| match options.feathering {
                true => options.feathering_size_in_pixels,
                false => 0.0,
            })
            / painter.ctx().pixels_per_point();

        let mesh_painter = MeshPainter::new(self.transform, feathering, self.configuration.minimum_width, color);
        let clip_rect = painter.clip_rect();

        painter.extend(
            image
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

    #[profiling::function]
    fn paint_contours(&self, painter: &egui::Painter, image: &GerberImage, stroke: Stroke) {
        self.paint_paths(
            painter,
            image
                .shapes()
                .iter()
                .flat_map(|shape| shape.contours())
                .map(|contour| self.simplify_contour(contour)),
            stroke,
            |points, stroke| Shape::closed_line(cut_off_sharp_corners(&points), stroke),
        );
    }

    /// Paints the paths which are visible. Paths that only have a single point are too small for a line, so they're painted
    /// as a dot.
    fn paint_paths(
        &self,
        painter: &egui::Painter,
        paths: impl Iterator<Item = Vec<Pos2>>,
        stroke: Stroke,
        create_line: impl Fn(Vec<Pos2>, Stroke) -> Shape,
    ) {
        // lines are centered on the path, and have smoothed edges
        let clip_rect = painter
            .clip_rect()
            .expand(stroke.width + 1.0);

        painter.extend(
            paths
                .filter(|points| Rect::from_points(points).intersects(clip_rect))
                .map(|points| match points[..] {
                    [point] => Shape::circle_filled(point, stroke.width / 2.0, stroke.color),
                    _ => create_line(points, stroke),
                }),
        );
    }

    fn simplify_contour(&self, contour: &[Point2<f64>]) -> Vec<Pos2> {
        let mut points = self.simplify_path(contour);

        // The contour is closed, so the last vertex is followed by the first one
        while points.len() > 1 && points[0].distance_sq(points[points.len() - 1]) < MIN_CONTOUR_SEGMENT_LENGTH.powi(2) {
            points.pop();
        }
        points
    }

    /// Images can have a huge number of vertices, when zoomed out most of them are too close together to be visible.
    fn simplify_path(&self, path: &[Point2<f64>]) -> Vec<Pos2> {
        let mut points: Vec<Pos2> = Vec::new();
        for vertex in path {
            let point = self.transform.to_screen_pos(*vertex);
            let is_visible = points
                .last()
                .is_none_or(|last| last.distance_sq(point) >= MIN_CONTOUR_SEGMENT_LENGTH.powi(2));
            if is_visible {
                points.push(point);
            }
        }
        points
    }
}

/// `egui` extends the corners of closed lines until the edges of the line meet, without a limit. When a line almost
/// doubles back that's far away from the corner, and when it does exactly that, there's no such point at all.
///
/// Replaces every corner that's sharper than a right angle with two corners that each have half of the angle, which are
/// so close together that the difference isn't visible. `egui` does the same, but only for lines that are not closed.
///
/// Consecutive points must not be the same.
fn cut_off_sharp_corners(points: &[Pos2]) -> Vec<Pos2> {
    let count = points.len();
    let mut result = Vec::with_capacity(count);

    for (index, &point) in points.iter().enumerate() {
        let incoming = (point - points[(index + count - 1) % count]).normalized();
        let outgoing = (points[(index + 1) % count] - point).normalized();

        if incoming.dot(outgoing) >= 0.0 {
            result.push(point);
            continue;
        }

        // Not calculated from the sum of the directions, which is close to zero when the line doubles back.
        let towards_outgoing = match incoming.rot90().dot(outgoing) >= 0.0 {
            true => incoming.rot90(),
            false => -incoming.rot90(),
        };
        let half_angle = incoming
            .dot(outgoing)
            .clamp(-1.0, 1.0)
            .acos()
            / 2.0;
        let direction = incoming * half_angle.cos() + towards_outgoing * half_angle.sin();

        // The precision of the coordinates is lower when they're far outside of the viewport
        let length = (point.x.abs().max(point.y.abs()) * 1e-6).max(MIN_CORNER_LENGTH);
        result.push(point - direction * (length / 2.0));
        result.push(point + direction * (length / 2.0));
    }
    result
}

/// Converts between gerber and screen coordinates.
#[derive(Debug, Clone, Copy)]
struct ScreenTransform {
    linear: Matrix2<f64>,
    translation: Vector2<f64>,
}

impl ScreenTransform {
    fn new(matrix: &Matrix3<f64>, view: &ViewState) -> Self {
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

        Self {
            linear,
            translation,
        }
    }

    fn to_screen(self, position: Point2<f64>) -> Vector2<f64> {
        self.linear * position.coords + self.translation
    }

    fn to_screen_pos(self, position: Point2<f64>) -> Pos2 {
        let position = self.to_screen(position);
        Pos2::new(position.x as f32, position.y as f32)
    }

    fn to_gerber(self, position: Pos2) -> Option<Point2<f64>> {
        let offset = Vector2::new(position.x as f64, position.y as f64) - self.translation;
        let determinant = self.determinant();
        if determinant == 0.0 || !determinant.is_finite() {
            return None;
        }

        let linear = &self.linear;
        #[rustfmt::skip]
        let inverse = Matrix2::new(
            linear.m22, -linear.m12,
            -linear.m21, linear.m11,
        ) / determinant;
        Some(Point2::from(inverse * offset))
    }

    fn determinant(&self) -> f64 {
        let linear = &self.linear;
        linear.m11 * linear.m22 - linear.m12 * linear.m21
    }

    /// Points per gerber unit.
    fn scale(&self) -> f64 {
        self.determinant().abs().sqrt()
    }
}

/// Converts tiles of the image to something which epaint can draw.
struct MeshPainter {
    transform: ScreenTransform,
    /// Like the transform, but without translation and scaling.
    normal_transform: Matrix2<f32>,
    scale: f32,
    /// The width of the area, in points, where the color fades from opaque to transparent. 0.0 = disabled.
    feathering: f32,
    /// In points, 0.0 = disabled.
    minimum_width: f32,
    color: Color32,
}

impl MeshPainter {
    fn new(transform: ScreenTransform, feathering: f32, minimum_width: f32, color: Color32) -> Self {
        let linear = transform.linear;
        let scale = transform.scale();

        Self {
            transform,
            normal_transform: (linear / scale).map(|value| value as f32),
            scale: scale as f32,
            feathering,
            minimum_width: minimum_width.max(0.0),
            color,
        }
    }

    fn screen_rect(&self, tile: &MeshTile) -> Rect {
        let points = tile
            .bounding_box
            .vertices()
            .into_iter()
            .map(|vertex| self.transform.to_screen_pos(vertex))
            .collect::<Vec<_>>();

        Rect::from_points(&points).expand(self.feathering + self.minimum_width)
    }

    fn build_mesh(&self, tile: &MeshTile) -> Mesh {
        let origin = self
            .transform
            .to_screen(tile.origin)
            .map(|value| value as f32);
        let linear = self
            .transform
            .linear
            .map(|value| value as f32);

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
    ///
    /// Before that, areas that are thinner than the minimum width are expanded, on both sides, until they're not.
    fn edge_offset_and_opacity(&self, vertex: &MeshVertex) -> (f32, f32) {
        let half = self.feathering / 2.0;
        let half_minimum = self.minimum_width / 2.0;
        let half_thickness = vertex.thickness * self.scale / 2.0;
        let expansion = (half_minimum - half_thickness).max(0.0);
        if vertex.is_outside {
            return (expansion + half, 0.0);
        }

        let half_triangle_thickness = (vertex.triangle_thickness * self.scale / 2.0).max(half_minimum);

        let opacity = match half_triangle_thickness < half {
            true => 2.0 * half_triangle_thickness / (half_triangle_thickness + half),
            false => 1.0,
        };
        (
            expansion
                - half_thickness
                    .max(half_minimum)
                    .min(half),
            opacity,
        )
    }
}

#[cfg(all(test, feature = "parser"))]
mod image_tests {
    use egui::epaint::{ClippedPrimitive, Primitive};
    use egui::{Context, LayerId, RawInput, Vec2};
    use rstest::rstest;

    use super::*;
    use crate::BoundingBoxMode;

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
        paint_using(|painter| renderer.paint_layer(painter, COLOR))
    }

    fn paint_using(paint: impl Fn(&egui::Painter)) -> Vec<ClippedPrimitive> {
        let context = Context::default();
        let input = RawInput {
            screen_rect: Some(Rect::from_min_size(Pos2::ZERO, Vec2::splat(400.0))),
            ..RawInput::default()
        };
        let mut output = context.run_ui(input, |ui| {
            let painter = ui
                .ctx()
                .layer_painter(LayerId::background());
            paint(&painter);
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
    fn test_contours() {
        let layer = build_layer(RING);
        let configuration = RenderConfiguration {
            show_contours: true,
            contour_width: 4.0,
            ..RenderConfiguration::default()
        };
        let renderer = GerberRenderer::new(&configuration, view(), &GerberTransform::default(), &layer);

        let primitives = paint(&renderer);

        let color_at = |x, y| color_at(&primitives, renderer.gerber_to_screen_coordinates(&Point2::new(x, y)));
        // the outer contour, and the hole
        assert_eq!(color_at(5.01, 0.02), Some(COLOR));
        assert_eq!(color_at(-0.02, 3.01), Some(COLOR));
        // the areas are not filled
        assert_eq!(color_at(4.03, 0.02), None);
        assert_eq!(color_at(0.01, 0.02), None);
    }

    /// The commands draw something that's on the X axis at 0,0
    #[rstest]
    #[case::line("%ADD10C,0.001*%\nD10*\nX-50000000Y0D02*\nX50000000D01*\n")]
    #[case::end_of_line("%ADD10C,0.001*%\nD10*\nX-50000000Y0D02*\nX0D01*\n")]
    #[case::arc(
        "%ADD10C,0.001*%\nD10*\nG75*\nX0Y-50000000D02*\nG03*\nX0Y-50000000I0J50000000D01*\nX0Y0D02*\nX0Y0I0J50000000D01*\n"
    )]
    #[case::rectangle("%ADD10R,50X0.002*%\nD10*\nX0Y0D03*\n")]
    #[case::circle("%ADD10C,0.001*%\nD10*\nX0Y0D03*\n")]
    #[case::thicker_circle("%ADD10C,0.007*%\nD10*\nX0Y0D03*\n")]
    fn test_minimum_width(#[case] commands: &str, #[values(0.5, 5.0, 100.0)] scale: f32) {
        let layer = build_layer(&format!("%FSLAX26Y26*%\n%MOMM*%\nG01*\n{commands}M02*\n"));
        let configuration = RenderConfiguration {
            minimum_width: 5.0,
            ..RenderConfiguration::default()
        };
        let view = ViewState {
            scale,
            ..view()
        };
        let renderer = GerberRenderer::new(&configuration, view, &GerberTransform::default(), &layer);

        let primitives = paint(&renderer);

        let origin = renderer.gerber_to_screen_coordinates(&Point2::origin());
        let color_at = |offset: f32| color_at(&primitives, origin + Vec2::new(-0.1, offset));
        // 5 points wide, half a point at each edge is fading
        for offset in [-1.7, -0.6, 0.6, 1.7] {
            assert_eq!(color_at(offset), Some(COLOR), "offset: {offset}");
        }
        for offset in [-3.2, 3.2] {
            assert_eq!(color_at(offset), None, "offset: {offset}");
        }
    }

    fn vertices(primitives: &[ClippedPrimitive]) -> Vec<Vertex> {
        primitives
            .iter()
            .flat_map(|primitive| match &primitive.primitive {
                Primitive::Mesh(mesh) => mesh.vertices.clone(),
                _ => vec![],
            })
            .collect()
    }

    fn paint_with_minimum_width(commands: &str, minimum_width: f32) -> Vec<Vertex> {
        let layer = build_layer(&format!("%FSLAX26Y26*%\n%MOMM*%\nG01*\n{commands}M02*\n"));
        let configuration = RenderConfiguration {
            minimum_width,
            ..RenderConfiguration::default()
        };

        vertices(&paint(&GerberRenderer::new(
            &configuration,
            view(),
            &GerberTransform::default(),
            &layer,
        )))
    }

    #[test]
    fn test_minimum_width_does_not_affect_thicker_areas() {
        // 0.5mm = 10 points
        let commands = "%ADD10C,0.5*%\n%ADD11R,5X5*%\nD10*\nX0Y0D02*\nX7000000Y3000000D01*\nD11*\nX-5000000Y0D03*\n";

        let expected = paint_with_minimum_width(commands, 0.0);

        assert!(!expected.is_empty());
        assert_eq!(paint_with_minimum_width(commands, 3.5), expected);
    }

    #[test]
    fn test_thin_areas_fade_without_a_minimum_width() {
        let opacity = |diameter: f64, minimum_width: f32| {
            let commands = format!("%ADD10C,{diameter}*%\nD10*\nX0Y0D02*\nX5000000D01*\n");
            paint_with_minimum_width(&commands, minimum_width)
                .iter()
                .map(|vertex| vertex.color.a())
                .max()
                .unwrap()
        };

        // 0.02 to 0.6 points
        let faded = [0.001, 0.003, 0.01, 0.03].map(|diameter| opacity(diameter, 0.0));
        assert!(faded.is_sorted_by(|a, b| a < b), "{faded:?}");
        assert!(faded[3] < 255, "{faded:?}");

        assert_eq!(
            [0.001, 0.003, 0.01, 0.03].map(|diameter| opacity(diameter, 1.0)),
            [255; 4]
        );
    }

    const ZERO_SIZE_OBJECTS: &str = "%FSLAX26Y26*%\n%MOMM*%\nG75*\nG01*\n%ADD10C,0*%\n%ADD11C,1*%\n\
        D11*\nX8000000Y8000000D03*\nD10*\n\
        X-5000000Y0D02*\nX5000000D01*\n\
        X3000000Y-5000000D02*\nG03*\nX3000000Y-5000000I-3000000J0D01*\nG01*\n\
        X-5000000Y5000000D03*\n\
        %LPC*%\nX-5000000Y4000000D02*\nX5000000D01*\nM02*\n";

    #[rstest]
    #[case::hidden(false, false, 4.0, None)]
    #[case::shown(true, false, 4.0, Some(COLOR))]
    #[case::shown_with_contours(true, true, 0.0, Some(COLOR))]
    fn test_zero_size_objects(
        #[case] show_zero_size_objects: bool,
        #[case] show_contours: bool,
        #[case] minimum_width: f32,
        #[case] expected: Option<Color32>,
    ) {
        assert!(!RenderConfiguration::default().show_zero_size_objects);
        let layer = build_layer(ZERO_SIZE_OBJECTS);
        let configuration = RenderConfiguration {
            show_contours,
            contour_width: 4.0,
            minimum_width,
            show_zero_size_objects,
        };
        let renderer = GerberRenderer::new(&configuration, view(), &GerberTransform::default(), &layer);

        let primitives = paint(&renderer);

        let color_at = |x, y| color_at(&primitives, renderer.gerber_to_screen_coordinates(&Point2::new(x, y)));
        assert_eq!(color_at(1.02, 0.03), expected);
        // the bottom, and the left, of the circle
        assert_eq!(color_at(0.02, -8.02), expected);
        assert_eq!(color_at(-3.02, -5.03), expected);
        // clear lines are never visible
        assert_eq!(color_at(1.02, 4.03), None);

        // flashes are 3 times as wide as lines
        let flash = renderer.gerber_to_screen_coordinates(&Point2::new(-5.0, 5.0));
        let find_color = |offset| self::color_at(&primitives, flash + offset);
        assert_eq!(find_color(Vec2::new(4.0, 0.3)), expected);
        assert_eq!(find_color(Vec2::new(8.0, 0.0)), None);
    }

    /// Zero-size objects don't have an area to highlight
    #[rstest]
    #[case::line(1, (1.02, 0.03))]
    #[case::arc(2, (0.02, -8.02))]
    #[case::flash(3, (-5.01, 5.02))]
    fn test_highlight_zero_size_object(#[case] index: usize, #[case] position: (f64, f64)) {
        let layer = build_layer(ZERO_SIZE_OBJECTS);
        let configuration = RenderConfiguration::default();
        let renderer = GerberRenderer::new(&configuration, view(), &GerberTransform::default(), &layer);
        let style = HighlightStyle {
            outline: Stroke::new(3.0, Color32::WHITE),
            ..HighlightStyle::default()
        };

        let primitives = paint_using(|painter| renderer.paint_object(painter, &layer.objects()[index], &style));

        let position = renderer.gerber_to_screen_coordinates(&Point2::new(position.0, position.1));
        assert_eq!(color_at(&primitives, position), Some(Color32::WHITE));
        // the other objects are not highlighted
        let other = renderer.gerber_to_screen_coordinates(&Point2::new(8.02, 8.03));
        assert_eq!(color_at(&primitives, other), None);
    }

    /// Everything that's visible can be found, using the same width.
    #[test]
    fn test_points_to_gerber_units() {
        let layer = build_layer(ZERO_SIZE_OBJECTS);
        let configuration = RenderConfiguration::default();
        let transform = GerberTransform {
            rotation: 0.5,
            scale: 2.0,
            ..GerberTransform::default()
        };
        let renderer = GerberRenderer::new(&configuration, view(), &transform, &layer);

        let distance = renderer
            .points_to_gerber_units(6.0)
            .unwrap();

        let position = |x| renderer.gerber_to_screen_coordinates(&Point2::new(x, 0.0));
        assert!((position(0.0).distance(position(distance)) - 6.0).abs() < 1e-3);

        let hidden = ViewState {
            scale: 0.0,
            ..view()
        };
        let renderer = GerberRenderer::new(&configuration, hidden, &transform, &layer);
        assert_eq!(renderer.points_to_gerber_units(6.0), None);
    }

    /// Contours that are too small to be drawn as a line
    #[test]
    fn test_contour_of_tiny_flash() {
        let layer = build_layer("%FSLAX26Y26*%\n%MOMM*%\n%ADD10C,0.001*%\nD10*\nX0Y0D03*\nM02*\n");
        let configuration = RenderConfiguration {
            show_contours: true,
            contour_width: 4.0,
            ..RenderConfiguration::default()
        };
        let renderer = GerberRenderer::new(&configuration, view(), &GerberTransform::default(), &layer);

        let primitives = paint(&renderer);

        let origin = renderer.gerber_to_screen_coordinates(&Point2::origin());
        assert_eq!(color_at(&primitives, origin + Vec2::new(0.3, 0.2)), Some(COLOR));
        assert_eq!(color_at(&primitives, origin + Vec2::new(6.0, 0.0)), None);
    }

    #[rstest]
    #[case::right_angle([1.0, 1.0], 3)]
    #[case::sharp_left([0.5, 0.2], 4)]
    #[case::sharp_right([0.5, -0.2], 4)]
    #[case::doubles_back([0.5, 0.0], 4)]
    fn test_sharp_corners(#[case] end: [f32; 2], #[case] expected_minimum: usize) {
        // near to, and far from, the viewport
        for (scale, tolerance) in [(1.0, 0.01), (300.0, 0.01), (1_000_000.0, 2.0)] {
            let points = [[0.0, 0.0], [1.0, 0.0], end].map(|[x, y]| Pos2::new(x, y) * scale);

            let result = cut_off_sharp_corners(&points);

            assert!(result.len() >= expected_minimum, "{result:?}");
            for (index, point) in result.iter().enumerate() {
                assert!(
                    points
                        .iter()
                        .any(|corner| corner.distance(*point) <= tolerance),
                    "{result:?}"
                );

                // a little more than a right angle is allowed, since coordinates are rounded
                let incoming = *point - result[(index + result.len() - 1) % result.len()];
                let outgoing = result[(index + 1) % result.len()] - *point;
                assert!(
                    incoming
                        .normalized()
                        .dot(outgoing.normalized())
                        > -0.2,
                    "{result:?}"
                );
            }
        }
    }

    /// `egui` doesn't limit how far the corners of closed lines stick out, which made spikes when contours doubled back.
    #[rstest]
    // thinner than the minimum length of a segment, so the contour is reduced to a line that doubles back.
    #[case::thin_rectangle("%ADD10R,10X0.02*%\n%ADD11R,0.02X10*%\nD10*\nX0Y0D03*\nD11*\nX20000000Y0D03*\n")]
    // a needle, the tip is sharp regardless of the zoom level.
    #[case::needle("G36*\nX0Y0D02*\nX10000000Y100000D01*\nX0Y200000D01*\nX0Y0D01*\nG37*\n")]
    fn test_contours_do_not_have_spikes(#[case] commands: &str, #[values(0.3, 1.0, 5.0, 19.7, 150.0)] scale: f32) {
        let layer = build_layer(&format!("%FSLAX26Y26*%\n%MOMM*%\n%LR30*%\nG01*\n{commands}M02*\n"));

        assert_contours_do_not_have_spikes(&layer, scale);
    }

    #[rstest]
    fn test_contours_of_demo_do_not_have_spikes(#[values(0.2, 0.5, 1.0, 2.0, 5.0)] scale: f32) {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("demo/assets/demo.gbr");
        let source = std::fs::read_to_string(path).unwrap();

        assert_contours_do_not_have_spikes(&build_layer(&source), scale);
    }

    fn assert_contours_do_not_have_spikes(layer: &GerberLayer, scale: f32) {
        let configuration = RenderConfiguration {
            show_contours: true,
            ..RenderConfiguration::default()
        };
        let view = ViewState {
            scale,
            ..view()
        };
        let renderer = GerberRenderer::new(&configuration, view, &GerberTransform::default(), layer);
        let bounding_box = layer.bounding_box(BoundingBoxMode::VisibleOnly);
        // the line is centered on the contour, with smoothed edges.
        let expected = Rect::from_two_pos(
            renderer.gerber_to_screen_coordinates(&bounding_box.min),
            renderer.gerber_to_screen_coordinates(&bounding_box.max),
        )
        .expand((configuration.contour_width + 1.0) * 1.5);

        let primitives = paint(&renderer);

        let mut vertex_count = 0;
        for primitive in &primitives {
            let Primitive::Mesh(mesh) = &primitive.primitive else {
                continue;
            };
            for vertex in &mesh.vertices {
                assert!(
                    expected.contains(vertex.pos),
                    "vertex: {}, expected: {}",
                    vertex.pos,
                    expected
                );
                vertex_count += 1;
            }
        }
        assert!(vertex_count > 0);
    }

    #[test]
    fn test_contours_outside_of_the_viewport_are_not_painted() {
        let layer = build_layer(RING);
        let configuration = RenderConfiguration {
            show_contours: true,
            ..RenderConfiguration::default()
        };
        let view = ViewState {
            translation: Vec2::new(-500.0, 200.0),
            ..view()
        };
        let renderer = GerberRenderer::new(&configuration, view, &GerberTransform::default(), &layer);

        assert!(paint(&renderer).is_empty());
    }

    /// Everything the object affects is highlighted, even if it's an object that cleared the film.
    #[test]
    fn test_highlighted_object() {
        let layer = build_layer(RING);
        let configuration = RenderConfiguration::default();
        let renderer = GerberRenderer::new(&configuration, view(), &GerberTransform::default(), &layer);
        let style = HighlightStyle {
            fill: Color32::GREEN,
            outline: Stroke::new(4.0, Color32::WHITE),
        };

        let primitives = paint_using(|painter| {
            renderer.paint_layer(painter, COLOR);
            renderer.paint_object(painter, &layer.objects()[1], &style);
        });

        let color_at = |x, y| color_at(&primitives, renderer.gerber_to_screen_coordinates(&Point2::new(x, y)));
        assert_eq!(color_at(0.01, 0.02), Some(Color32::GREEN));
        assert_eq!(color_at(3.01, 0.02), Some(Color32::WHITE));
        assert_eq!(color_at(4.03, 0.02), Some(COLOR));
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
    fn test_screen_coordinates(#[case] rotation: f32, #[case] mirroring: [bool; 2], #[case] image_transform: &str) {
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
        let matrix = layer.image_transform().to_matrix() * transform.to_matrix();

        for point in [Point2::new(0.0, 0.0), Point2::new(5.0, 0.0), Point2::new(-3.0, 7.0)] {
            // without inverting the Y axis of the screen
            let transformed = matrix * point.to_homogeneous();
            let expected = view().gerber_to_screen_coords(Point2::new(transformed.x, transformed.y));

            let position = renderer.gerber_to_screen_coordinates(&point);
            assert!(
                position.distance(expected) < 0.01,
                "position: {}, expected: {}",
                position,
                expected
            );

            let round_trip = renderer
                .screen_to_gerber_coordinates(position)
                .unwrap();
            assert!(
                (round_trip - point).amax() < 0.0001,
                "round_trip: {}, point: {}",
                round_trip,
                point
            );
        }
    }

    #[test]
    fn test_screen_coordinates_when_nothing_is_visible() {
        let layer = build_layer(RING);
        let configuration = RenderConfiguration::default();
        let transform = GerberTransform {
            scale: 0.0,
            ..GerberTransform::default()
        };
        let renderer = GerberRenderer::new(&configuration, view(), &transform, &layer);

        assert_eq!(renderer.screen_to_gerber_coordinates(Pos2::new(1.0, 2.0)), None);
    }
}
