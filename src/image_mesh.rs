//! Triangulated version of a [`GerberImage`], for fast rendering.
//!
//! The mesh only depends on the image, everything that depends on the view is handled when painting.

use log::error;
use lyon::math::point;
use lyon::path::{EndpointId, IdEvent};
use lyon::tessellation::{BuffersBuilder, FillOptions, FillTessellator, FillVertex, VertexBuffers, VertexSource};
use nalgebra::{Point2, Vector2};
use rayon::prelude::*;

use crate::GerberImage;
use crate::geometry::BoundingBox;
use crate::image::ImageShape;

/// Splitting the mesh allows the parts which are not visible to be skipped.
const TRIANGLES_PER_TILE: usize = 4096;

/// Lyon merges things that are closer to each other than fixed distances, which are suitable for pixels but are much too
/// large for millimeters and inches.
const TESSELLATION_SCALE: f64 = 10_000.0;

/// Smaller pieces of work aren't worth handing over to another CPU core.
const MIN_VERTICES_PER_TASK: usize = 256;

/// Corners are extended by at most this much.
const MAX_MITER: f64 = 2.0;

#[derive(Debug)]
pub(crate) struct ImageMesh {
    pub tiles: Vec<MeshTile>,
}

#[derive(Debug)]
pub(crate) struct MeshTile {
    pub bounding_box: BoundingBox,
    /// Vertices are relative to the origin, for precision.
    pub origin: Point2<f64>,
    pub vertices: Vec<MeshVertex>,
    pub indices: Vec<u32>,
}

/// To be able to smooth the edges of the image there's a pair of vertices for every vertex of a contour, they have the same
/// position but have to be moved in opposite directions, by an amount that depends on the size of a pixel.
#[derive(Debug, Clone, Copy)]
pub(crate) struct MeshVertex {
    pub position: Vector2<f32>,
    /// Points away from the filled area.
    pub normal: Vector2<f32>,
    /// The thickness of the filled area at this vertex, infinite if it's not worth knowing.
    pub thickness: f32,
    /// The thickness of the filled area for the whole triangle, used to determine the opacity.
    ///
    /// Triangles can be very long, if this was specific to the vertex then the reduced opacity of a thin area would affect
    /// thick areas on the other end of the triangle.
    pub triangle_thickness: f32,
    /// true = fully transparent.
    pub is_outside: bool,
}

/// Dimensions depend on the unit used by the gerber file.
#[derive(Debug, Clone, Copy)]
pub(crate) struct MeshOptions {
    /// Thickness is only calculated up to this value.
    ///
    /// Only areas that are thinner than a pixel need special treatment, so this determines how far it's possible to zoom out.
    pub max_thickness: f64,
    /// Features smaller than this are the result of rounding, except when it's the distance between opposite edges.
    pub min_thickness: f64,
}

struct ContourVertex {
    position: Point2<f64>,
    normal: Vector2<f64>,
    thickness: f64,
}

impl ImageMesh {
    #[profiling::function]
    pub fn new(image: &GerberImage, options: MeshOptions) -> Self {
        let mut vertices: Vec<ContourVertex> = Vec::new();
        // Indices refer to a pair of vertices: `index * 2` = inside, `index * 2 + 1` = outside
        let mut triangles: Vec<[u32; 3]> = Vec::new();

        let mut tessellator = FillTessellator::new();

        for shape in image.shapes() {
            let first_index = vertices.len() as u32;

            for contour in shape.contours() {
                let contour_index = vertices.len() as u32;
                let count = contour.len();

                for index in 0..count {
                    let previous = contour[(index + count - 1) % count];
                    let next = contour[(index + 1) % count];

                    vertices.push(ContourVertex {
                        position: contour[index],
                        normal: outward_normal(previous, contour[index], next),
                        thickness: f64::INFINITY,
                    });

                    let a = contour_index + index as u32;
                    let b = contour_index + ((index + 1) % count) as u32;
                    triangles.push([a * 2, a * 2 + 1, b * 2]);
                    triangles.push([b * 2, a * 2 + 1, b * 2 + 1]);
                }
            }

            triangles.extend(
                tessellate_shape(&mut tessellator, shape)
                    .into_iter()
                    .map(|triangle| triangle.map(|index| (first_index + index) * 2)),
            );
        }

        calculate_thickness(image, &mut vertices, options);

        Self {
            tiles: build_tiles(image.bounding_box(), &vertices, &triangles),
        }
    }
}

/// The filled area is on the left of the contour.
fn outward_normal(previous: Point2<f64>, vertex: Point2<f64>, next: Point2<f64>) -> Vector2<f64> {
    let right_of = |edge: Vector2<f64>| Vector2::new(edge.y, -edge.x) / edge.x.hypot(edge.y);

    let sum = right_of(vertex - previous) + right_of(next - vertex);
    let length = sum.x.hypot(sum.y);
    if length.is_nan() || length <= 1e-9 {
        // a spike
        return right_of(next - vertex);
    }

    sum / length * (2.0 / length).min(MAX_MITER)
}

/// Returned indices are relative to the first vertex of the shape
fn tessellate_shape(tessellator: &mut FillTessellator, shape: &ImageShape) -> Vec<[u32; 3]> {
    let origin = shape.outer()[0];

    let mut positions = Vec::new();
    let mut events = Vec::new();

    for contour in shape.contours() {
        let first = EndpointId(positions.len() as u32);
        positions.extend(contour.iter().map(|vertex| {
            let offset = (vertex - origin) * TESSELLATION_SCALE;
            point(offset.x as f32, offset.y as f32)
        }));
        let last = EndpointId(positions.len() as u32 - 1);

        events.push(IdEvent::Begin {
            at: first,
        });
        events.extend((first.0..last.0).map(|index| IdEvent::Line {
            from: EndpointId(index),
            to: EndpointId(index + 1),
        }));
        events.push(IdEvent::End {
            last,
            first,
            close: true,
        });
    }

    let mut geometry: VertexBuffers<u32, u32> = VertexBuffers::new();
    let no_control_points: &[lyon::math::Point] = &[];

    let result = tessellator.tessellate_with_ids(
        events,
        &(positions.as_slice(), no_control_points),
        None,
        &FillOptions::default(),
        &mut BuffersBuilder::new(&mut geometry, |vertex: FillVertex| {
            // The contours of a shape do not intersect, so normally every vertex originates from one of the contours. When a
            // contour touches itself then there are multiple sources, one of which can be somewhere along an edge.
            let mut nearest = 0;
            for source in vertex.sources() {
                match source {
                    VertexSource::Endpoint {
                        id,
                    } => return id.0,
                    // Due to lyon's lower precision it's possible that contours which nearly touch each other do intersect, in
                    // which case one of the ends of the edges is close enough.
                    VertexSource::Edge {
                        from,
                        to,
                        t,
                    } => nearest = if t < 0.5 { from.0 } else { to.0 },
                }
            }
            nearest
        }),
    );
    if let Err(error) = result {
        error!("Unable to tessellate shape. error: {:?}, position: {}", error, origin);
        return vec![];
    }

    geometry
        .indices
        .chunks_exact(3)
        .map(|triangle| {
            [
                geometry.vertices[triangle[0] as usize],
                geometry.vertices[triangle[1] as usize],
                geometry.vertices[triangle[2] as usize],
            ]
        })
        .collect()
}

/// For each cell, the edges that pass through it.
struct EdgeGrid {
    origin: Point2<f64>,
    cell_size: f64,
    columns: usize,
    rows: usize,
    /// Range of `edges` for each cell
    starts: Vec<u32>,
    edges: Vec<[Point2<f64>; 2]>,
}

impl EdgeGrid {
    const MAX_CELLS: f64 = 1_000_000.0;

    fn new(image: &GerberImage, cell_size: f64) -> Self {
        let bounding_box = image.bounding_box();
        let (width, height) = (bounding_box.width(), bounding_box.height());

        let cell_size = cell_size.max((width * height / Self::MAX_CELLS).sqrt());
        let columns = (width / cell_size) as usize + 1;
        let rows = (height / cell_size) as usize + 1;

        let mut grid = Self {
            origin: bounding_box.min,
            cell_size,
            columns,
            rows,
            starts: vec![0; columns * rows + 1],
            edges: Vec::new(),
        };

        let edges = || {
            image
                .shapes()
                .iter()
                .flat_map(ImageShape::contours)
                .flat_map(|contour| {
                    let next = contour.iter().cycle().skip(1);
                    contour
                        .iter()
                        .zip(next)
                        .map(|(a, b)| [*a, *b])
                })
        };

        // Count the edges per cell, then place them.
        let mut counts = vec![0_u32; columns * rows];
        for edge in edges() {
            grid.for_each_cell(edge, |cell| counts[cell] += 1);
        }
        for (cell, count) in counts.iter().enumerate() {
            grid.starts[cell + 1] = grid.starts[cell] + count;
        }

        let mut positions = grid.starts.clone();
        let mut placed = vec![[Point2::origin(); 2]; grid.starts[columns * rows] as usize];
        for edge in edges() {
            grid.for_each_cell(edge, |cell| {
                placed[positions[cell] as usize] = edge;
                positions[cell] += 1;
            });
        }
        grid.edges = placed;
        grid
    }

    fn column(&self, x: f64) -> usize {
        (((x - self.origin.x) / self.cell_size) as usize).min(self.columns - 1)
    }

    fn row(&self, y: f64) -> usize {
        (((y - self.origin.y) / self.cell_size) as usize).min(self.rows - 1)
    }

    fn for_each_cell(&self, [a, b]: [Point2<f64>; 2], mut callback: impl FnMut(usize)) {
        let (bottom, top) = if a.y <= b.y { (a, b) } else { (b, a) };
        let (first_row, last_row) = (self.row(bottom.y), self.row(top.y));

        for row in first_row..=last_row {
            // the part of the edge that's in this row
            let x_at = |y: f64| match top.y > bottom.y {
                true => bottom.x + (top.x - bottom.x) * ((y - bottom.y) / (top.y - bottom.y)).clamp(0.0, 1.0),
                false => bottom.x,
            };
            let (mut x1, mut x2) = match first_row == last_row {
                true => (a.x, b.x),
                false => {
                    let row_y = self.origin.y + row as f64 * self.cell_size;
                    (x_at(row_y), x_at(row_y + self.cell_size))
                }
            };
            if x1 > x2 {
                std::mem::swap(&mut x1, &mut x2);
            }
            for column in self.column(x1)..=self.column(x2) {
                callback(row * self.columns + column);
            }
        }
    }

    /// Calls the callback for the edges in the square ring of cells which are `distance` cells away.
    fn for_each_edge_at(&self, position: Point2<f64>, distance: usize, mut callback: impl FnMut(&[Point2<f64>; 2])) {
        let (column, row) = (self.column(position.x) as isize, self.row(position.y) as isize);
        let distance = distance as isize;

        for y in row - distance..=row + distance {
            if y < 0 || y >= self.rows as isize {
                continue;
            }
            let is_full_row = (y - row).abs() == distance;
            let step = if is_full_row || distance == 0 { 1 } else { distance * 2 };

            for x in (column - distance..=column + distance).step_by(step as usize) {
                if x < 0 || x >= self.columns as isize {
                    continue;
                }
                let cell = y as usize * self.columns + x as usize;
                self.edges[self.starts[cell] as usize..self.starts[cell + 1] as usize]
                    .iter()
                    .for_each(&mut callback);
            }
        }
    }
}

/// The thickness is the diameter of the largest circle that touches the vertex, and fits in the filled area.
fn calculate_thickness(image: &GerberImage, vertices: &mut [ContourVertex], options: MeshOptions) {
    if vertices.is_empty() {
        return;
    }
    let grid = EdgeGrid::new(image, options.max_thickness / 4.0);

    vertices
        .par_iter_mut()
        .with_min_len(MIN_VERTICES_PER_TASK)
        .for_each(|vertex| {
            let position = vertex.position;
            let inward = -vertex.normal / vertex.normal.x.hypot(vertex.normal.y);
            let (circle_position, circle_direction) = ([position.x, position.y], [inward.x, inward.y]);
            let mut radius = options.max_thickness / 2.0;

            // Edges that are further away than the diameter can't touch the circle.
            for distance in 0.. {
                if (distance as f64 - 1.0) * grid.cell_size > radius * 2.0 {
                    break;
                }
                grid.for_each_edge_at(position, distance, |edge| {
                    if let Some(edge_radius) =
                        touching_circle_radius(circle_position, circle_direction, edge, options.min_thickness)
                    {
                        radius = radius.min(edge_radius);
                    }
                });
            }

            if radius * 2.0 < options.max_thickness {
                vertex.thickness = radius * 2.0;
            }
        });
}

/// Radius of the circle that touches both the position, with its center in the direction of `inward`, and the edge.
///
/// This is called for millions of edges per layer. `nalgebra` is avoided on purpose, since it's around 8 times slower than
/// plain arithmetic in debug builds.
fn touching_circle_radius(
    [x, y]: [f64; 2],
    [inward_x, inward_y]: [f64; 2],
    [a, b]: &[Point2<f64>; 2],
    min_thickness: f64,
) -> Option<f64> {
    let (a_x, a_y, b_x, b_y) = (a.x, a.y, b.x, b.y);
    let mut radius = f64::INFINITY;

    let (edge_x, edge_y) = (b_x - a_x, b_y - a_y);
    let length = edge_x.hypot(edge_y);
    let (edge_inward_x, edge_inward_y) = (-edge_y / length, edge_x / length);
    let alignment = inward_x * edge_inward_x + inward_y * edge_inward_y;
    // Not facing the same way as the vertex, so there's a side, or the end, of a thin area between them.
    let is_opposite = alignment < 0.1;

    for (offset_x, offset_y) in [(a_x - x, a_y - y), (b_x - x, b_y - y)] {
        let distance_squared = offset_x * offset_x + offset_y * offset_y;
        if distance_squared < min_thickness * min_thickness && !is_opposite {
            // connected to the vertex, or close enough to be considered as such.
            return None;
        }
        let projection = offset_x * inward_x + offset_y * inward_y;
        if projection > 0.0 {
            radius = radius.min(distance_squared / (2.0 * projection));
        }
    }

    // The circle can also touch the edge somewhere between the ends.
    //
    // This only matters for long edges. Short edges are usually part of a flattened curve, only their ends are on the curve so
    // using anything between the ends would under-estimate the radius.
    let distance = (x - a_x) * edge_inward_x + (y - a_y) * edge_inward_y;
    let denominator = 1.0 - alignment;

    if distance > 0.0 && denominator > 1e-12 {
        let candidate = distance / denominator;
        let (center_x, center_y) = (x + inward_x * candidate, y + inward_y * candidate);
        let progress = ((center_x - a_x) * edge_x + (center_y - a_y) * edge_y) / length;
        let is_large_enough = is_opposite || candidate * 2.0 > min_thickness;
        if is_large_enough && length > candidate && (0.0..=length).contains(&progress) {
            radius = radius.min(candidate);
        }
    }

    radius.is_finite().then_some(radius)
}

/// Allows most vertices to be shared by triangles that have a similar thickness.
fn round_thickness(thickness: f64) -> f32 {
    const STEPS: f64 = 4.0;
    ((thickness.log2() * STEPS).round() / STEPS).exp2() as f32
}

fn build_tiles(bounding_box: &BoundingBox, vertices: &[ContourVertex], triangles: &[[u32; 3]]) -> Vec<MeshTile> {
    if triangles.is_empty() {
        return vec![];
    }

    let position = |index: u32| vertices[index as usize / 2].position;

    // Use tiles that are roughly square
    let (width, height) = (bounding_box.width(), bounding_box.height());
    let tile_count = (triangles.len() as f64 / TRIANGLES_PER_TILE as f64).ceil();
    let tile_size = (width * height / tile_count).sqrt();
    let columns = (width / tile_size).ceil().max(1.0) as usize;
    let rows = (height / tile_size).ceil().max(1.0) as usize;

    let mut tile_triangles: Vec<Vec<[u32; 3]>> = vec![Vec::new(); columns * rows];
    for triangle in triangles {
        let [a, b, c] = triangle.map(position);
        let center = (a.coords + b.coords + c.coords) / 3.0 - bounding_box.min.coords;
        let column = ((center.x / tile_size) as usize).min(columns - 1);
        let row = ((center.y / tile_size) as usize).min(rows - 1);
        tile_triangles[row * columns + column].push(*triangle);
    }

    // The tile that last used a vertex, with which triangle thickness, and the index of the vertex in that tile.
    let mut used_by: Vec<(u32, f32, u32)> = vec![(u32::MAX, 0.0, 0); vertices.len() * 2];

    tile_triangles
        .into_iter()
        .enumerate()
        .filter(|(_, triangles)| !triangles.is_empty())
        .map(|(tile_index, triangles)| {
            let origin = position(triangles[0][0]);
            let mut tile = MeshTile {
                bounding_box: BoundingBox::default(),
                origin,
                vertices: Vec::new(),
                indices: Vec::with_capacity(triangles.len() * 3),
            };

            let indices = triangles
                .into_iter()
                .flat_map(|triangle| {
                    let thickness = triangle
                        .map(|index| vertices[index as usize / 2].thickness)
                        .into_iter()
                        .fold(0.0, f64::max);
                    triangle.map(|index| (index, round_thickness(thickness)))
                });

            for (index, triangle_thickness) in indices {
                let (used_by_tile, used_thickness, tile_vertex_index) = &mut used_by[index as usize];
                if *used_by_tile != tile_index as u32 || *used_thickness != triangle_thickness {
                    *used_by_tile = tile_index as u32;
                    *used_thickness = triangle_thickness;
                    *tile_vertex_index = tile.vertices.len() as u32;

                    let vertex = &vertices[index as usize / 2];
                    tile.bounding_box.expand(&BoundingBox {
                        min: vertex.position,
                        max: vertex.position,
                    });
                    let relative = vertex.position - origin;
                    tile.vertices.push(MeshVertex {
                        position: Vector2::new(relative.x as f32, relative.y as f32),
                        normal: Vector2::new(vertex.normal.x as f32, vertex.normal.y as f32),
                        thickness: vertex.thickness as f32,
                        triangle_thickness,
                        is_outside: index % 2 == 1,
                    });
                }
                tile.indices.push(*tile_vertex_index);
            }
            tile
        })
        .collect()
}

#[cfg(test)]
mod tests {
    #[cfg(feature = "parser")]
    use std::sync::{Arc, mpsc};
    #[cfg(feature = "parser")]
    use std::time::{Duration, Instant};

    use rstest::rstest;

    use super::*;
    use crate::GerberLayer;

    const OPTIONS: MeshOptions = MeshOptions {
        max_thickness: 1.0,
        min_thickness: 0.005,
    };

    #[cfg(feature = "parser")]
    fn parse(source: &str) -> GerberLayer {
        let doc = gerber_parser::parse(std::io::BufReader::new(source.as_bytes())).unwrap();
        GerberLayer::new(doc.into_commands())
    }

    fn mesh_area(mesh: &ImageMesh) -> f64 {
        mesh.tiles
            .iter()
            .flat_map(|tile| {
                tile.indices
                    .chunks_exact(3)
                    .map(|triangle| {
                        let [a, b, c] = [triangle[0], triangle[1], triangle[2]].map(|index| {
                            tile.vertices[index as usize]
                                .position
                                .map(f64::from)
                        });
                        (b - a).perp(&(c - a)).abs() / 2.0
                    })
            })
            .sum()
    }

    /// The triangles that are used to smooth the edges don't have an area until they're drawn.
    #[cfg(feature = "parser")]
    #[test]
    fn test_mesh_area_matches_image() {
        let directory = std::env::var_os("GERBER_TEST_DIR")
            .map(std::path::PathBuf::from)
            .unwrap_or_else(|| std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("demo/assets"));

        let mut count = 0;
        for entry in std::fs::read_dir(directory).unwrap() {
            let path = entry.unwrap().path();
            if !path.is_file()
                || path
                    .extension()
                    .is_none_or(|extension| extension == "dip")
            {
                continue;
            }
            let reader = std::io::BufReader::new(std::fs::File::open(&path).unwrap());
            let doc = gerber_parser::parse(reader).unwrap_or_else(|(doc, _)| doc);
            let layer = GerberLayer::new(doc.into_commands());

            let expected = layer.image().area();
            let area = mesh_area(layer.image().mesh());
            assert!(
                (area - expected).abs() <= expected * 1e-4,
                "path: {:?}, area: {}, expected: {}",
                path,
                area,
                expected
            );
            count += 1;
        }
        assert!(count > 10);
    }

    /// Lyon's fixed distances are too large for details of this size, see [`TESSELLATION_SCALE`].
    #[cfg(feature = "parser")]
    #[rstest]
    #[case::thin_ring_mm("MM", "%ADD10C,0.1X0.096*%\nD10*\nX0Y0D03*\n")]
    #[case::thin_ring_inch("IN", "%ADD10C,0.004X0.0038*%\nD10*\nX0Y0D03*\n")]
    #[case::fan_mm(
        "MM",
        "%ADD10C,0.1*%\nD10*\nG01*\nX0Y0D02*\nX1000000Y0D01*\nX0Y0D02*\nX1000000Y101000D01*\nX0Y0D02*\nX990000Y203000D01*\nX0Y0D02*\nX970000Y307000D01*\n"
    )]
    #[case::fan_inch(
        "IN",
        "%ADD10C,0.004*%\nD10*\nG01*\nX0Y0D02*\nX40000Y0D01*\nX0Y0D02*\nX40000Y4040D01*\nX0Y0D02*\nX39600Y8120D01*\nX0Y0D02*\nX38800Y12280D01*\n"
    )]
    fn test_mesh_area_of_small_details(#[case] unit: &str, #[case] body: &str) {
        let layer = parse(&format!("%FSLAX26Y26*%\n%MO{unit}*%\n{body}M02*\n"));

        let expected = layer.image().area();
        let area = mesh_area(layer.image().mesh());
        assert!(expected > 0.0);
        assert!(
            (area - expected).abs() <= expected * 1e-4,
            "area: {}, expected: {}",
            area,
            expected
        );
    }

    #[cfg(feature = "parser")]
    #[rstest]
    #[case::draw("%ADD10C,0.2*%\nD10*\nX0Y0D02*\nX5000000Y3000000D01*\n", 0.2)]
    #[case::circle("%ADD10C,0.5*%\nD10*\nX0Y0D03*\n", 0.5)]
    #[case::ring("%ADD10C,5X4.4*%\nD10*\nX0Y0D03*\n", 0.3)]
    #[case::large("%ADD10R,5X5*%\nD10*\nX0Y0D03*\n", f32::INFINITY)]
    fn test_thickness(#[case] body: &str, #[case] expected: f32) {
        let layer = parse(&format!("%FSLAX26Y26*%\n%MOMM*%\nG01*\n{body}M02*\n"));
        let mesh = ImageMesh::new(layer.image(), OPTIONS);

        for vertex in &mesh.tiles[0].vertices {
            assert!(
                vertex.thickness == expected || (vertex.thickness - expected).abs() < expected * 0.05,
                "thickness: {}, expected: {}",
                vertex.thickness,
                expected
            );
        }
    }

    /// Thinner than [`MeshOptions::min_thickness`]
    #[cfg(feature = "parser")]
    #[rstest]
    #[case::draw("%ADD10C,0.001*%\nD10*\nX0Y0D02*\nX5000000Y3000000D01*\n", 0.001)]
    #[case::draws(
        "%ADD10C,0.001*%\nD10*\nX0Y0D02*\nX5000000D01*\nY3000000D01*\nX0D01*\nY0D01*\n",
        0.001
    )]
    #[case::circle("%ADD10C,0.001*%\nD10*\nX0Y0D03*\n", 0.001)]
    #[case::rectangle("%ADD10R,5X0.002*%\nD10*\nX0Y0D03*\n", 0.002)]
    fn test_thickness_of_very_thin_areas(#[case] body: &str, #[case] expected: f32) {
        let layer = parse(&format!("%FSLAX26Y26*%\n%MOMM*%\nG01*\n{body}M02*\n"));
        let mesh = ImageMesh::new(layer.image(), OPTIONS);

        for vertex in &mesh.tiles[0].vertices {
            assert!(
                (expected * 0.5..=expected * 2.0).contains(&vertex.thickness),
                "thickness: {}, expected: {}",
                vertex.thickness,
                expected
            );
        }
    }

    /// While a rayon thread waits for its own work it can start other tasks, which can be for the same layer.
    #[cfg(feature = "parser")]
    #[test]
    fn test_prepare_the_same_layer_in_multiple_tasks() {
        const TASKS: usize = 4;

        let flashes = (0..200)
            .map(|index| format!("X{}Y{}D03*\n", index % 50 * 1_000_000, index / 50 * 1_000_000))
            .collect::<String>();
        let layer = parse(&format!("%FSLAX26Y26*%\n%MOMM*%\n%ADD10C,0.5*%\nD10*\n{flashes}M02*\n"));
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(2)
            .build()
            .unwrap();

        let started = Instant::now();
        pool.install(|| layer.clone().prepare_for_rendering());
        let duration = started.elapsed();

        for _ in 0..50 {
            // The clone hasn't been prepared.
            let layer = Arc::new(layer.clone());
            let (sender, receiver) = mpsc::channel();

            for index in 0..TASKS {
                let (layer, sender) = (layer.clone(), sender.clone());
                pool.spawn(move || {
                    layer.prepare_for_rendering();
                    sender.send(()).unwrap();
                });
                if index == 0 {
                    // The other tasks have to arrive when all the threads are busy with the first one.
                    std::thread::sleep(duration / 2);
                }
            }
            for _ in 0..TASKS {
                receiver
                    .recv_timeout(Duration::from_secs(20))
                    .expect("should not deadlock");
            }
        }
    }

    #[test]
    fn test_empty_image() {
        let layer = GerberLayer::new(vec![]);
        assert!(layer.image().mesh().tiles.is_empty());
    }
}
