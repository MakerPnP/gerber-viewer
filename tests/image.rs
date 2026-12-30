//! Tests for the final image, all expectations are derived from the gerber spec (2024.05), not from the implementation.
#![cfg(feature = "parser")]

use std::f64::consts::PI;
use std::io::BufReader;

use gerber_viewer::gerber_parser::parse;
use gerber_viewer::gerber_types::{
    Aperture, ApertureDefinition, ApertureMacro, Command, ExtendedCode, MacroDecimal, MoirePrimitive,
};
use gerber_viewer::{BoundingBox, BoundingBoxMode, GerberImage, GerberLayer, GerberObject, ImageOptions};
use nalgebra::Point2;
use rstest::rstest;

const HEADER: &str = "%FSLAX36Y36*%\n%MOMM*%\nG75*\nG01*\n";

fn build_layer(body: &str) -> GerberLayer {
    let source = format!("{HEADER}{body}M02*\n");
    let doc = parse(BufReader::new(source.as_bytes())).expect("should parse");
    let errors = doc.errors();
    assert!(errors.is_empty(), "errors: {:?}", errors);
    GerberLayer::new(doc.into_commands())
}

fn build_image(body: &str) -> GerberImage {
    build_layer(body).image().clone()
}

#[track_caller]
fn assert_area(image: &GerberImage, expected: f64) {
    let area = image.area();
    assert!(
        (area - expected).abs() < expected * 0.005,
        "area: {}, expected: {}",
        area,
        expected
    );
}

#[track_caller]
fn assert_points(image: &GerberImage, dark: &[(f64, f64)], clear: &[(f64, f64)]) {
    for &(x, y) in dark {
        assert!(image.contains(Point2::new(x, y)), "({}, {}) should be dark", x, y);
    }
    for &(x, y) in clear {
        assert!(!image.contains(Point2::new(x, y)), "({}, {}) should be clear", x, y);
    }
}

#[track_caller]
fn assert_bounding_box(actual: &BoundingBox, min: (f64, f64), max: (f64, f64)) {
    let deviation = [
        actual.min.x - min.0,
        actual.min.y - min.1,
        actual.max.x - max.0,
        actual.max.y - max.1,
    ];
    assert!(
        deviation
            .iter()
            .all(|value| value.abs() < 0.0015),
        "bounding box: {:?}",
        actual
    );
}

//
// Polarity
//

#[test]
fn ring_from_dark_and_clear_circles() {
    let image = build_image("%ADD10C,10*%\n%ADD11C,6*%\nD10*\nX0Y0D03*\n%LPC*%\nD11*\nX0Y0D03*\n");

    assert_eq!(image.shapes().len(), 1);
    assert_eq!(image.shapes()[0].holes().len(), 1);
    assert_area(&image, PI * (25.0 - 9.0));
    assert_points(&image, &[(4.0, 0.0), (0.0, -4.9)], &[
        (0.0, 0.0),
        (2.9, 0.0),
        (5.1, 0.0),
    ]);
    assert_bounding_box(image.bounding_box(), (-5.0, -5.0), (5.0, 5.0));
}

#[test]
fn intersecting_rectangles_become_a_single_shape() {
    let image = build_image("%ADD10R,4X4*%\nD10*\nX0Y0D03*\nX2000000Y2000000D03*\n");

    assert_eq!(image.shapes().len(), 1);
    assert_eq!(image.shapes()[0].outer().len(), 8);
    assert_area(&image, 16.0 + 16.0 - 4.0);
}

#[test]
fn clear_objects_do_not_affect_later_objects() {
    let image = build_image("%ADD10C,2*%\nD10*\n%LPC*%\nX0Y0D03*\n%LPD*%\nX0Y0D03*\n");

    assert_area(&image, PI);
}

/// Spec 4.10.4.6 "Using Polarity to Create Holes"
#[test]
fn spec_example_using_polarity_to_create_holes() {
    let image = build_image(
        "%LPD*%\nG36*\nX25000000Y25000000D02*\nX175000000D01*\nY175000000D01*\nX25000000D01*\nY25000000D01*\nG37*\n\
        %LPC*%\nG36*\nX50000000Y100000000D02*\nG03*\nX50000000Y100000000I50000000J0D01*\nG37*\n\
        %LPD*%\nG01*\nG36*\nX75000000Y75000000D02*\nX125000000D01*\nY125000000D01*\nX75000000D01*\nY75000000D01*\nG37*\n\
        %LPC*%\nG36*\nX115000000Y100000000D02*\nG03*\nX115000000Y100000000I25000000J0D01*\nG37*\n",
    );

    assert_points(&image, &[(30.0, 30.0), (80.0, 80.0), (110.0, 100.0)], &[
        (60.0, 100.0),
        (100.0, 60.0),
        (120.0, 100.0),
        (145.0, 100.0),
    ]);
    // the last circle, with a radius of 25, is centered at 140,100 and thus overlaps the small square by 10.
    assert_eq!(image.shapes().len(), 2);
}

#[test]
fn everything_cleared() {
    let layer = build_layer("%ADD10C,2*%\n%ADD11C,3*%\nD10*\nX0Y0D03*\n%LPC*%\nD11*\nX0Y0D03*\n");

    assert!(layer.image().is_empty());
    assert_eq!(layer.image().area(), 0.0);
    for mode in [BoundingBoxMode::All, BoundingBoxMode::VisibleOnly] {
        assert!(layer.try_bounding_box(mode).is_none());
        assert!(layer.bounding_box(mode).is_empty());
    }
}

#[test]
fn bounding_box_excludes_cleared_areas() {
    let layer = build_layer("%ADD10R,10X10*%\nD10*\nX0Y0D03*\n%LPC*%\nX5000000Y0D03*\n");

    for mode in [BoundingBoxMode::All, BoundingBoxMode::VisibleOnly] {
        assert_bounding_box(layer.bounding_box(mode), (-5.0, -5.0), (0.0, 5.0));
    }
}

/// The image is 2x2, at 0,0.
#[rstest]
#[case::line("X-5000000Y0D02*\nX3000000Y4000000D01*\n", (-5.0, -1.0), (3.0, 4.0))]
#[case::arc("G03*\nX5000000Y0D02*\nX5000000Y0I-5000000J0D01*\n", (-5.0, -5.0), (5.0, 5.0))]
#[case::flash("X7000000Y-8000000D03*\n", (-1.0, -8.0), (7.0, 1.0))]
#[case::inside_the_image("X500000Y0D03*\n", (-1.0, -1.0), (1.0, 1.0))]
// clear zero-size objects are never shown
#[case::clear("%LPC*%\nX7000000Y-8000000D03*\n", (-1.0, -1.0), (1.0, 1.0))]
// everything else was cleared
#[case::cleared_image("X7000000Y-8000000D03*\nX8000000D03*\n%LPC*%\nD12*\nX0Y0D03*\n", (7.0, -8.0), (8.0, -8.0))]
fn bounding_box_can_include_zero_size_objects(
    #[case] commands: &str,
    #[case] min: (f64, f64),
    #[case] max: (f64, f64),
) {
    let layer = build_layer(&format!(
        "%ADD10C,0*%\n%ADD11R,2X2*%\n%ADD12R,9X9*%\nD11*\nX0Y0D03*\nD10*\n{commands}"
    ));

    assert_eq!(BoundingBoxMode::default(), BoundingBoxMode::All);
    assert_bounding_box(layer.bounding_box(BoundingBoxMode::All), min, max);
    assert!(!layer.is_empty());

    match layer.image().is_empty() {
        true => assert!(
            layer
                .try_bounding_box(BoundingBoxMode::VisibleOnly)
                .is_none()
        ),
        false => assert_bounding_box(
            layer.bounding_box(BoundingBoxMode::VisibleOnly),
            (-1.0, -1.0),
            (1.0, 1.0),
        ),
    }
}

/// Some files only use zero-width apertures, e.g. for outlines.
#[rstest]
#[case::draw("X1000000Y2000000D02*\nX5000000Y3000000D01*\n", (1.0, 2.0), (5.0, 3.0))]
#[case::draws("X1000000Y2000000D02*\nX5000000D01*\nX3000000Y-4000000D01*\n", (1.0, -4.0), (5.0, 2.0))]
#[case::flashes("X1000000Y2000000D03*\nX5000000Y3000000D03*\n", (1.0, 2.0), (5.0, 3.0))]
#[case::region("G36*\nX1000000Y2000000D02*\nX5000000Y3000000D01*\nX1000000Y2000000D01*\nG37*\n", (1.0, 2.0), (5.0, 3.0))]
// a quarter of a circle, centered at 0,0
#[case::arc("G03*\nX5000000Y0D02*\nX0Y5000000I-5000000J0D01*\n", (0.0, 0.0), (5.0, 5.0))]
// goes the long way around, so it includes the extremes of the circle
#[case::long_arc("G02*\nX3000000Y4000000D02*\nX-3000000Y4000000I-3000000J-4000000D01*\n", (-5.0, -5.0), (5.0, 4.0))]
#[case::full_circle("G03*\nX6000000Y0D02*\nX6000000Y0I-5000000J0D01*\n", (-4.0, -5.0), (6.0, 5.0))]
#[case::block("%SRX2Y1I10J0*%\nX1000000Y2000000D02*\nX5000000Y3000000D01*\n%SR*%\n", (1.0, 2.0), (15.0, 3.0))]
fn objects_without_an_area_have_a_bounding_box_but_no_image(
    #[case] commands: &str,
    #[case] min: (f64, f64),
    #[case] max: (f64, f64),
) {
    let layer = build_layer(&format!("%ADD10C,0*%\nD10*\n{commands}"));

    assert!(layer.image().is_empty());
    assert_bounding_box(
        layer
            .try_bounding_box(BoundingBoxMode::All)
            .unwrap(),
        min,
        max,
    );
    assert!(
        layer
            .try_bounding_box(BoundingBoxMode::VisibleOnly)
            .is_none()
    );
}

/// They're not part of the image, but renderers can optionally show them.
#[test]
fn zero_size_objects() {
    let layer = build_layer(
        "%ADD10C,0*%\n%ADD11C,1*%\n\
        D11*\nX0Y0D02*\nX5000000D01*\n\
        D10*\nX0Y1000000D02*\nX5000000Y2000000D01*\n\
        X2000000Y0D02*\nG03*\nX0Y2000000I-2000000J0D01*\nG01*\n\
        X0Y0D03*\n\
        %LPC*%\nX0Y3000000D02*\nX5000000D01*\n",
    );

    let paths: Vec<_> = layer
        .zero_size_objects()
        .map(GerberObject::path)
        .collect();
    let [line, arc, flash] = &paths[..] else {
        panic!("unexpected paths: {paths:?}");
    };

    assert_eq!(line, &[Point2::new(0.0, 1.0), Point2::new(5.0, 2.0)]);
    assert_eq!(flash, &[Point2::new(0.0, 0.0)]);

    let distance = |a: Point2<f64>, b: Point2<f64>| (a.x - b.x).hypot(a.y - b.y);
    assert!(arc.len() > 10);
    assert!(distance(arc[0], Point2::new(2.0, 0.0)) < 1e-9);
    assert!(distance(arc[arc.len() - 1], Point2::new(0.0, 2.0)) < 1e-9);
    assert!(
        arc.iter()
            .all(|point| (distance(*point, Point2::origin()) - 2.0).abs() < 1e-9)
    );

    // only the line with a width
    assert_area(layer.image(), 5.0 + PI * 0.25);
}

/// Spec 4.3.3 "Zero-size Apertures", they're only allowed for standard circle apertures.
#[rstest]
#[case::circle("C,0", 2)]
#[case::rectangle("R,0X0", 0)]
#[case::obround("O,0X0", 0)]
#[case::polygon("P,0X4", 0)]
#[case::macro_aperture("DOT", 0)]
#[case::thin_circle("C,0.000001", 0)]
fn only_circles_can_be_zero_size(#[case] aperture: &str, #[case] expected_count: usize) {
    let layer = build_layer(&format!(
        "%AMDOT*\n1,1,0,0,0*%\n%ADD10{aperture}*%\nD10*\nX0Y0D02*\nX5000000D01*\nX0Y0D03*\n"
    ));

    assert_eq!(layer.zero_size_objects().count(), expected_count);
    let actual_count = layer
        .objects()
        .iter()
        .filter(|object| object.is_zero_size())
        .count();
    assert_eq!(actual_count, expected_count);
}

/// The path has the transformations of the block, and its polarity.
#[test]
fn zero_size_objects_in_blocks() {
    let layer = build_layer(
        "%ADD10C,0*%\n%ABD12*%\nD10*\nX1000000Y0D02*\nX3000000D01*\n%AB*%\n\
        D12*\n%LR90*%\nX10000000Y0D03*\n%LPC*%\nX20000000D03*\n",
    );

    let paths: Vec<_> = layer
        .zero_size_objects()
        .map(GerberObject::path)
        .collect();

    assert_eq!(paths, [[Point2::new(10.0, 1.0), Point2::new(10.0, 3.0)]]);
}

//
// Macros and holes
//

/// Spec 4.5.2 "Exposure off only acts on primitives within the same macro definition. The hole does not clear objects in
/// the final image. The hole is transparent. Objects under holes remain visible."
#[test]
fn macro_holes_are_transparent() {
    let image = build_image(
        "%AMSquareWithHole*\n21,1,10,10,0,0,0*\n1,0,5,0,0*%\n%ADD10SquareWithHole*%\n%ADD11C,1*%\n\
        D11*\nX-6000000Y0D02*\nX6000000D01*\nD10*\nX0Y0D03*\n",
    );

    assert_points(&image, &[(0.0, 0.0), (4.0, 4.0), (5.9, 0.0)], &[
        (0.0, 1.0),
        (0.0, -2.0),
        (5.9, 1.0),
    ]);
}

#[test]
fn macro_primitives_are_processed_in_order() {
    let image =
        build_image("%AMTarget*\n1,0,20,0,0*\n1,1,10,0,0*\n1,0,6,0,0*\n1,1,2,0,0*%\n%ADD10Target*%\nD10*\nX0Y0D03*\n");

    assert_area(&image, PI * (25.0 - 9.0 + 1.0));
}

#[test]
fn macro_flashed_with_clear_polarity() {
    let image = build_image(
        "%AMSquareWithHole*\n21,1,10,10,0,0,0*\n1,0,5,0,0*%\n%ADD10SquareWithHole*%\n%ADD11R,20X20*%\n\
        D11*\nX0Y0D03*\n%LPC*%\nD10*\nX0Y0D03*\n",
    );

    // the hole isn't part of the object, so it does not clear.
    assert_points(&image, &[(0.0, 0.0), (9.0, 9.0)], &[(4.0, 4.0), (0.0, 3.0)]);
}

/// Spec 4.5.1.5 "The primitive is rotated around the origin of the macro definition, i.e. (0, 0) point of macro
/// coordinates."
#[test]
fn macro_center_line_rotates_around_the_macro_origin() {
    let image = build_image("%AMLine*\n21,1,4,1,10,0,90*%\n%ADD10Line*%\nD10*\nX0Y0D03*\n");

    assert_bounding_box(image.bounding_box(), (-0.5, 8.0), (0.5, 12.0));
}

#[rstest]
#[case("C,4X2", PI * 4.0)]
#[case("R,4X6X2", 24.0)]
#[case("O,4X6X2", PI * 4.0 + 8.0)]
#[case("P,4X6X0X2", 6.0 * 3.0_f64.sqrt())]
fn standard_apertures_with_holes(#[case] aperture: &str, #[case] outer_area: f64) {
    let image = build_image(&format!("%ADD10{aperture}*%\nD10*\nX1000000Y0D03*\n"));

    assert_area(&image, outer_area - PI);
    assert_points(&image, &[(1.0, 1.5)], &[(1.0, 0.0), (1.9, 0.0)]);
}

/// The commands are from https://github.com/MakerPnP/gerber-viewer/issues/11
#[rstest]
#[case::deprecated_aperture_select_prefix("G54")]
#[case::no_prefix("")]
fn dot_in_the_hole_of_a_ring(#[case] prefix: &str) {
    let source = format!(
        "%FSLAX26Y26*%\n%MOIN*%\n%ADD15C,0.039370*%\n%ADD19C,0.118110X0.094488*%\n\
        {prefix}D19*\nX538584Y657834D03*\nX10722834Y4253114D03*\n\
        {prefix}D15*\nX10722834Y4253114D03*\nM02*\n"
    );
    let doc = parse(BufReader::new(source.as_bytes())).expect("should parse");
    assert!(doc.errors().is_empty(), "errors: {:?}", doc.errors());
    let image = GerberLayer::new(doc.into_commands())
        .image()
        .clone();

    let circle_area = |diameter: f64| PI * diameter * diameter / 4.0;
    let ring_area = circle_area(0.118110) - circle_area(0.094488);
    assert_eq!(image.shapes().len(), 3);
    assert_area(&image, 2.0 * ring_area + circle_area(0.039370));

    // the hole of the first ring is empty, the hole of the second contains the dot.
    let (x, y) = (10.722834, 4.253114);
    assert_points(&image, &[(x, y), (x + 0.018, y), (x + 0.053, y)], &[
        (0.538584, 0.657834),
        (x + 0.03, y),
    ]);
}

//
// Object transformations
//

#[rstest]
// An 'L' shape
#[case("", (0.0, 0.0), (2.0, 4.0), (1.5, 0.5))]
#[case("%LMX*%\n", (-2.0, 0.0), (0.0, 4.0), (-1.5, 0.5))]
#[case("%LMY*%\n", (0.0, -4.0), (2.0, 0.0), (1.5, -0.5))]
#[case("%LMXY*%\n", (-2.0, -4.0), (0.0, 0.0), (-1.5, -0.5))]
#[case("%LR90*%\n", (-4.0, 0.0), (0.0, 2.0), (-0.5, 1.5))]
#[case("%LS2*%\n", (0.0, 0.0), (4.0, 8.0), (3.0, 1.0))]
// mirroring is performed before rotation
#[case("%LR90*%\n%LMX*%\n", (-4.0, -2.0), (0.0, 0.0), (-0.5, -1.5))]
fn flash_transformations(
    #[case] commands: &str,
    #[case] min: (f64, f64),
    #[case] max: (f64, f64),
    #[case] foot: (f64, f64),
) {
    let offset = |(x, y): (f64, f64)| (x + 10.0, y + 20.0);

    let image = build_image(&format!(
        "%AMELL*\n4,1,6,0,0,2,0,2,1,1,1,1,4,0,4,0,0,0*%\n%ADD10ELL*%\nD10*\n{commands}X10000000Y20000000D03*\n"
    ));

    assert_bounding_box(image.bounding_box(), offset(min), offset(max));
    assert_points(&image, &[offset(foot)], &[]);
}

/// Spec 4.9.1 "Example of the effect on plotting (draws and arcs)"
#[test]
fn scaling_affects_the_width_of_draws_but_not_their_path() {
    let image = build_image("%ADD10C,1*%\nD10*\nX0Y0D02*\nX10000000D01*\n%LS1.5*%\nY20000000D01*\n");

    assert_bounding_box(image.bounding_box(), (-0.5, -0.75), (10.75, 20.75));
}

#[test]
fn transformations_do_not_affect_regions() {
    let image =
        build_image("%LMX*%\n%LR45*%\n%LS3*%\nG36*\nX0Y0D02*\nX2000000D01*\nY1000000D01*\nX0D01*\nY0D01*\nG37*\n");

    assert_bounding_box(image.bounding_box(), (0.0, 0.0), (2.0, 1.0));
}

//
// Draws, arcs and regions
//

#[test]
fn draws_have_round_ends() {
    let image = build_image("%ADD10C,2*%\nD10*\nX0Y0D02*\nX3000000Y4000000D01*\n");

    assert_area(&image, 5.0 * 2.0 + PI);
}

#[rstest]
// counter-clockwise, quarter of a circle with a radius of 10
#[case("G03*\nX10000000Y0D02*\nX0Y10000000I-10000000J0D01*\n", 0.25, (7.07, 7.07), (-7.07, -7.07))]
// clockwise, goes the long way around
#[case("G02*\nX10000000Y0D02*\nX0Y10000000I-10000000J0D01*\n", 0.75, (-7.07, -7.07), (7.07, 7.07))]
fn arcs(#[case] commands: &str, #[case] turns: f64, #[case] dark: (f64, f64), #[case] clear: (f64, f64)) {
    let image = build_image(&format!("%ADD10C,2*%\nD10*\n{commands}"));

    assert_area(&image, 2.0 * PI * 10.0 * 2.0 * turns + PI);
    assert_points(&image, &[dark], &[clear, (0.0, 0.0)]);
}

#[test]
fn full_circle_arc() {
    let image = build_image("%ADD10C,2*%\nD10*\nG03*\nX10000000Y0D02*\nX10000000Y0I-10000000J0D01*\n");

    assert_area(&image, PI * (121.0 - 81.0));
    assert_eq!(image.shapes()[0].holes().len(), 1);
}

/// Angles are in degrees, a sweep of 360 is a full circle.
#[rstest]
#[case::full_circle((0.0, 0.0), 100.0, 1.0, 0.0, 360.0)]
#[case::full_circle_with_offset((5.0, 10.0), 100.0, 0.5, 0.0, 360.0)]
#[case::full_circle_clockwise((5.0, 10.0), 100.0, 0.5, 90.0, -360.0)]
#[case::zero_radius((0.0, 0.0), 0.0, 1.0, 0.0, 360.0)]
#[case::zero_radius_with_offset((10.0, 10.0), 0.0, 1.0, 0.0, 360.0)]
#[case::quarter_1((5.0, 5.0), 10.0, 0.5, 0.0, 90.0)]
#[case::quarter_2((5.0, 5.0), 10.0, 0.5, 90.0, 90.0)]
#[case::quarter_3((5.0, 5.0), 10.0, 0.5, 180.0, 90.0)]
#[case::quarter_4((5.0, 5.0), 10.0, 0.5, 270.0, 90.0)]
#[case::quarter_with_offset((15.0, -10.0), 5.0, 0.3, 0.0, 90.0)]
#[case::clockwise_eighth((5.0, 5.0), 10.0, 0.5, 45.0, -45.0)]
#[case::clockwise_quarter((5.0, 5.0), 10.0, 0.5, 90.0, -90.0)]
#[case::clockwise_half((5.0, 5.0), 10.0, 0.5, 180.0, -180.0)]
#[case::three_quarters((5.0, 5.0), 10.0, 0.5, 45.0, 270.0)]
fn arc_area_position_and_bounding_box(
    #[case] (center_x, center_y): (f64, f64),
    #[case] radius: f64,
    #[case] width: f64,
    #[case] start: f64,
    #[case] sweep: f64,
) {
    let position = |angle: f64, radius: f64| {
        let (sin, cos) = angle.to_radians().sin_cos();
        (center_x + radius * cos, center_y + radius * sin)
    };
    let number = |value: f64| (value * 1_000_000.0).round() as i64;

    let (start_x, start_y) = position(start, radius);
    let (end_x, end_y) = position(start + sweep, radius);
    let image = build_image(&format!(
        "%ADD10C,{width}*%\nD10*\n{direction}*\nX{}Y{}D02*\nX{}Y{}I{}J{}D01*\n",
        number(start_x),
        number(start_y),
        number(end_x),
        number(end_y),
        number(center_x - start_x),
        number(center_y - start_y),
        direction = if sweep > 0.0 { "G03" } else { "G02" },
    ));

    let is_full_circle = sweep.abs() == 360.0;
    let half_width = width / 2.0;
    let round_ends = match is_full_circle && radius > 0.0 {
        true => 0.0,
        false => PI * half_width * half_width,
    };
    assert_eq!(image.shapes().len(), 1);
    assert_area(&image, sweep.abs().to_radians() * radius * width + round_ends);

    // The area is everything within half of the width from the arc.
    let along_the_arc = || (0..=360).map(|step| start + sweep * step as f64 / 360.0);
    for angle in along_the_arc() {
        assert_points(
            &image,
            &[
                position(angle, radius),
                position(angle, radius + half_width * 0.95),
                position(angle, radius - half_width * 0.95),
            ],
            &[position(angle, radius + half_width * 1.05)],
        );
        if radius > 0.0 {
            assert_points(&image, &[], &[position(angle, radius - half_width * 1.05)]);
        }
    }
    if !is_full_circle {
        // opposite the middle of the arc
        assert_points(&image, &[], &[position(start + sweep / 2.0 + 180.0, radius)]);
    }

    let (mut min, mut max) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
    for (x, y) in along_the_arc().map(|angle| position(angle, radius)) {
        min = (min.0.min(x - half_width), min.1.min(y - half_width));
        max = (max.0.max(x + half_width), max.1.max(y + half_width));
    }
    assert_bounding_box(image.bounding_box(), min, max);
}

/// Alternates between lines and arcs, each one starts where the previous one ended.
#[test]
fn rounded_rectangle_outline() {
    let image = build_image(
        "%ADD12C,0.1*%\nD12*\nX5000000Y15000000D02*\n\
        G03*\nX0Y10000000I0J-5000000D01*\nG01*\nY5000000D01*\n\
        G03*\nX5000000Y0I5000000J0D01*\nG01*\nX15000000D01*\n\
        G03*\nX20000000Y5000000I0J5000000D01*\nG01*\nY10000000D01*\n\
        G03*\nX15000000Y15000000I-5000000J0D01*\nG01*\nX5000000D01*\n",
    );

    assert_eq!(image.shapes().len(), 1);
    assert_eq!(image.shapes()[0].holes().len(), 1);
    // the length of the lines, and a full circle, multiplied by the width
    assert_area(&image, (2.0 * 10.0 + 2.0 * 5.0 + 2.0 * PI * 5.0) * 0.1);
    assert_bounding_box(image.bounding_box(), (-0.05, -0.05), (20.05, 15.05));

    // the middle of each line
    assert_points(&image, &[(0.0, 7.5), (10.0, 0.0), (20.0, 7.5), (10.0, 15.0)], &[(
        10.0, 7.5,
    )]);
    // the middle of each corner, the corners of the rectangle itself are not filled.
    for (center, direction, corner) in [
        ((5.0, 5.0), (-1.0, -1.0), (0.0, 0.0)),
        ((15.0, 5.0), (1.0, -1.0), (20.0, 0.0)),
        ((15.0, 10.0), (1.0, 1.0), (20.0, 15.0)),
        ((5.0, 10.0), (-1.0, 1.0), (0.0, 15.0)),
    ] {
        let at = |radius: f64| {
            let offset = radius * std::f64::consts::FRAC_1_SQRT_2;
            (center.0 + direction.0 * offset, center.1 + direction.1 * offset)
        };
        assert_points(&image, &[at(4.96), at(5.0), at(5.04)], &[at(4.94), at(5.06), corner]);
    }
}

/// A stroke that is wider than the arc's diameter must not have a hole.
#[test]
fn arc_with_radius_smaller_than_the_stroke() {
    let image = build_image("%ADD10C,4*%\nD10*\nG03*\nX1000000Y0D02*\nX-1000000Y0I-1000000J0D01*\n");

    assert_eq!(image.shapes().len(), 1);
    assert_eq!(image.shapes()[0].holes().len(), 0);
    assert_bounding_box(image.bounding_box(), (-3.0, -2.0), (3.0, 3.0));
}

#[test]
fn regions_can_contain_arcs() {
    // a semi-circle
    let image = build_image("G36*\nX5000000Y0D02*\nG03*\nX-5000000Y0I-5000000J0D01*\nG01*\nX5000000D01*\nG37*\n");

    assert_area(&image, PI * 25.0 / 2.0);
    assert_bounding_box(image.bounding_box(), (-5.0, 0.0), (5.0, 5.0));
}

/// Spec 4.10.4.7 "A Simple Cut-in"
#[rstest]
#[case("G02*\n")]
#[case("G03*\n")]
fn region_with_a_hole_made_using_a_cut_in(#[case] hole_direction: &str) {
    let image = build_image(&format!(
        "G36*\nX0Y0D02*\nX10000000D01*\nY10000000D01*\nX0D01*\nY5000000D01*\nX3000000D01*\n\
        {hole_direction}X3000000Y5000000I2000000J0D01*\nG01*\nX0D01*\nY0D01*\nG37*\n"
    ));

    assert_eq!(image.shapes().len(), 1);
    assert_area(&image, 100.0 - PI * 4.0);
    assert_points(&image, &[(1.0, 5.0), (8.0, 5.0)], &[(5.0, 5.0), (3.5, 5.0)]);
}

#[test]
fn overlapping_contours_in_a_region_are_combined() {
    // the second contour is in the opposite direction, which is not significant.
    let image = build_image(
        "G36*\nX0Y0D02*\nX4000000D01*\nY4000000D01*\nX0D01*\nY0D01*\n\
        X2000000Y0D02*\nY4000000D01*\nX6000000D01*\nY0D01*\nX2000000D01*\nG37*\n",
    );

    assert_area(&image, 24.0);
}

//
// Thermals, spec 4.5.1.8
//

/// The area of the four pieces, calculated from the exact shape.
fn thermal_area(outer_diameter: f64, inner_diameter: f64, gap: f64) -> f64 {
    let half_gap = gap / 2.0;
    // a quarter of a circle, without the gaps.
    let quarter = |radius: f64| {
        if radius <= half_gap * 2.0_f64.sqrt() {
            return 0.0;
        }
        let angle = PI / 2.0 - 2.0 * (half_gap / radius).asin();
        radius * radius * angle / 2.0 - half_gap * ((radius * radius - half_gap * half_gap).sqrt() - half_gap)
    };
    4.0 * (quarter(outer_diameter / 2.0) - quarter(inner_diameter / 2.0))
}

fn build_thermal(parameters: &str, commands: &str) -> GerberLayer {
    build_layer(&format!(
        "%AMTHERMAL*\n7,{parameters}*%\n%ADD10THERMAL*%\nD10*\n{commands}X0Y0D03*\n"
    ))
}

#[test]
fn thermal() {
    // the example from the spec, but 10x larger.
    let image = build_thermal("0,0,9.5,7.5,1.75,0.0", "")
        .image()
        .clone();

    assert_eq!(image.shapes().len(), 4);
    assert!(
        image
            .shapes()
            .iter()
            .all(|shape| shape.holes().is_empty())
    );
    assert_area(&image, thermal_area(9.5, 7.5, 1.75));
    // the middle of each piece, and of each gap
    assert_points(&image, &[(3.0, 3.0), (-3.0, 3.0), (-3.0, -3.0), (3.0, -3.0)], &[
        (4.25, 0.0),
        (0.0, 4.25),
        (-4.25, 0.0),
        (0.0, -4.25),
        (0.0, 0.0),
        (2.6, 2.6),
        (3.4, 3.4),
    ]);
    // the sides of a gap are parallel
    assert_points(&image, &[(3.8, 0.88), (4.6, 0.88)], &[(3.8, 0.87), (4.6, 0.87)]);
    // the outer circle isn't reached on the axes, because of the gaps.
    let extent = (4.75_f64.powi(2) - 0.875_f64.powi(2)).sqrt();
    assert_bounding_box(image.bounding_box(), (-extent, -extent), (extent, extent));
}

/// "if the (gap thickness)*√2 ≥ (inner diameter) the inner circle disappears. This is not invalid."
#[rstest]
#[case::small_inner_diameter("0,0,10,1,2,0", 1.0)]
#[case::no_inner_diameter("0,0,10,0,2,0", 0.0)]
fn thermal_without_inner_circle(#[case] parameters: &str, #[case] inner_diameter: f64) {
    let image = build_thermal(parameters, "")
        .image()
        .clone();

    assert_eq!(image.shapes().len(), 4);
    assert_area(&image, thermal_area(10.0, inner_diameter, 2.0));
    // the pieces have a square corner
    assert_points(
        &image,
        &[(1.01, 1.01), (-1.01, 1.01), (-1.01, -1.01), (1.01, -1.01)],
        &[(0.99, 0.99), (0.0, 0.0), (3.0, 0.99)],
    );
}

/// "The primitive is rotated around the origin of the macro definition", and "They [the gaps] rotate with the primitive"
#[test]
fn rotated_thermal() {
    let image = build_thermal("20,0,10,6,2,30", "")
        .image()
        .clone();

    assert_eq!(image.shapes().len(), 4);
    assert_area(&image, thermal_area(10.0, 6.0, 2.0));
    let center = (20.0 * 30.0_f64.to_radians().cos(), 10.0);
    let at = |angle: f64| {
        let (sin, cos) = angle.to_radians().sin_cos();
        (center.0 + 4.0 * cos, center.1 + 4.0 * sin)
    };
    assert_points(&image, &[at(75.0), at(165.0), at(255.0), at(345.0)], &[
        at(30.0),
        at(120.0),
        at(210.0),
        at(300.0),
        center,
    ]);
    // none of the gaps are on an axis
    assert_bounding_box(image.bounding_box(), (center.0 - 5.0, 5.0), (center.0 + 5.0, 15.0));
}

/// The bounding box of the object is calculated from the parameters, it must match the image for every angle.
#[rstest]
fn thermal_bounding_box(#[values(0, 5, 11, 12, 30, 45, 80, 89, 90, 135, -10, 725)] angle: i32) {
    let layer = build_thermal(&format!("3,4,10,6,2,{angle}"), "");

    let expected = layer.image().bounding_box();
    assert_bounding_box(
        layer.objects()[0].bounding_box(),
        (expected.min.x, expected.min.y),
        (expected.max.x, expected.max.y),
    );
}

#[test]
fn transformed_thermal() {
    // mirrored, then rotated.
    let image = build_thermal("0,0,10,6,2,20", "%LMX*%\n%LR50*%\n%LS2*%\n")
        .image()
        .clone();

    assert_area(&image, 4.0 * thermal_area(10.0, 6.0, 2.0));
    // the gap at 20 degrees is moved to 160, and then to 210.
    let at = |angle: f64| {
        let (sin, cos) = angle.to_radians().sin_cos();
        (8.0 * cos, 8.0 * sin)
    };
    assert_points(&image, &[at(75.0), at(165.0), at(255.0), at(345.0)], &[
        at(30.0),
        at(120.0),
        at(210.0),
        at(300.0),
    ]);
}

/// The gaps, and the center, aren't part of the thermal, so they don't erase other primitives of the same macro.
#[test]
fn thermal_does_not_erase_other_primitives() {
    let layer = build_layer(
        "%AMTHERMAL*\n21,1,20,1,0,0,0*\n7,0,0,10,6,2,0*%\n%ADD10THERMAL*%\n%ADD11R,30X30*%\nD11*\nX0Y0D03*\n%LPC*%\nD10*\nX0Y0D03*\n",
    );

    let thermal = &layer.objects()[1];
    // in the gap
    let primitives = thermal.macro_primitives_at(Point2::new(4.0, 0.0));
    assert_eq!(primitives.len(), 1);
    assert_eq!(primitives[0].content_index, 0);
    let primitives = thermal.macro_primitives_at(Point2::new(3.0, 3.0));
    assert_eq!(primitives.len(), 1);
    assert_eq!(primitives[0].content_index, 1);

    // cleared by the line, and the thermal, but not by the gaps
    assert_points(layer.image(), &[(4.0, 0.8), (0.0, 4.0), (0.0, 0.8), (2.0, 1.0)], &[
        (0.0, 0.0),
        (4.0, 0.0),
        (9.0, 0.0),
        (3.0, 3.0),
    ]);
    assert_area(layer.image(), 900.0 - 20.0 - thermal_area(10.0, 6.0, 2.0));
}

#[test]
fn thermal_without_gaps_is_a_ring() {
    let image = build_thermal("0,0,10,6,0,30", "")
        .image()
        .clone();

    assert_eq!(image.shapes().len(), 1);
    assert_eq!(image.shapes()[0].holes().len(), 1);
    assert_area(&image, PI * (25.0 - 9.0));
}

#[rstest]
#[case::gap_too_large("0,0,10,6,7.08,0")]
#[case::inner_diameter_too_large("0,0,10,10,1,0")]
#[case::negative_inner_diameter("0,0,10,-1,1,0")]
#[case::negative_gap("0,0,10,6,-1,0")]
fn invalid_thermals_are_ignored(#[case] parameters: &str) {
    assert!(
        build_thermal(parameters, "")
            .image()
            .is_empty()
    );
}

//
// Moirés, spec 8.2.6
//

/// diameter, ring thickness, gap, maximum number of rings, crosshair thickness, crosshair length
type MoireParameters = (f64, f64, f64, u32, f64, f64);

/// The parser doesn't support this primitive, so the macro is added to the commands.
fn build_moire(center: (f64, f64), parameters: MoireParameters, angle: f64) -> GerberLayer {
    let (diameter, ring_thickness, gap, max_rings, crosshair_thickness, crosshair_length) = parameters;
    let value = MacroDecimal::Value;
    let moire = MoirePrimitive::new()
        .centered_at((value(center.0), value(center.1)))
        .with_diameter(value(diameter))
        .with_ring_thickness(value(ring_thickness))
        .with_gap(value(gap))
        .with_rings_max(max_rings)
        .with_cross_thickness(value(crosshair_thickness))
        .with_cross_length(value(crosshair_length))
        .with_angle(value(angle));

    let source = format!("{HEADER}%ADD10C,1*%\nD10*\nX0Y0D03*\nM02*\n");
    let commands = parse(BufReader::new(source.as_bytes()))
        .expect("should parse")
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
    GerberLayer::new(commands)
}

#[test]
fn moire() {
    // the example from the spec
    let layer = build_moire((0.0, 0.0), (5.0, 0.5, 0.5, 2, 0.1, 6.0), 0.0);
    let image = layer.image();

    // the crosshair connects the rings, and divides both of the gaps
    assert_eq!(image.shapes().len(), 1);
    assert_eq!(image.shapes()[0].holes().len(), 8);
    // the parts of the rings which aren't covered by the crosshair have the same shape as a thermal
    let crosshair_area = 2.0 * 6.0 * 0.1 - 0.1 * 0.1;
    assert_area(
        image,
        crosshair_area + thermal_area(5.0, 4.0, 0.1) + thermal_area(3.0, 2.0, 0.1),
    );

    let diagonal = |radius: f64| (radius * 0.5_f64.sqrt(), radius * 0.5_f64.sqrt());
    assert_points(
        image,
        &[
            (0.0, 0.0),
            (2.9, 0.04),
            (-0.04, -2.9),
            (1.75, 0.0),
            diagonal(2.45),
            diagonal(2.05),
            diagonal(1.45),
            diagonal(1.05),
        ],
        &[
            (2.9, 0.06),
            (3.1, 0.0),
            diagonal(2.55),
            diagonal(1.95),
            diagonal(1.55),
            diagonal(0.95),
        ],
    );
    assert_bounding_box(image.bounding_box(), (-3.0, -3.0), (3.0, 3.0));
}

/// "The effective number of rings can be less if the center is reached. If there is not enough space for the inner ring it
/// becomes a full disc."
#[rstest]
#[case::center_is_reached((10.0, 2.0, 1.0, 5, 0.0, 0.0), &[(5.0, 3.0), (2.0, 0.0)])]
#[case::full_disc((8.0, 2.0, 1.0, 5, 0.0, 0.0), &[(4.0, 2.0), (1.0, 0.0)])]
#[case::center_is_in_the_gap((10.0, 2.0, 3.5, 5, 0.0, 0.0), &[(5.0, 3.0)])]
#[case::thick_ring((10.0, 20.0, 1.0, 1, 0.0, 0.0), &[(5.0, 0.0)])]
#[case::maximum((20.0, 1.0, 1.0, 3, 0.0, 0.0), &[(10.0, 9.0), (8.0, 7.0), (6.0, 5.0)])]
#[case::touching_rings((20.0, 1.0, 0.0, 3, 0.0, 0.0), &[(10.0, 7.0)])]
#[case::very_large_maximum((10.0, 2.0, 1.0, u32::MAX, 0.0, 0.0), &[(5.0, 3.0), (2.0, 0.0)])]
#[case::very_large_maximum_without_gap((10.0, 2.0, 0.0, u32::MAX, 0.0, 0.0), &[(5.0, 0.0)])]
// "If the thickness is 0 there are no crosshairs", and "If the length is 0 there are no crosshairs"
#[case::no_crosshair_length((10.0, 2.0, 1.0, 1, 1.0, 0.0), &[(5.0, 3.0)])]
#[case::no_crosshair_thickness((10.0, 2.0, 1.0, 1, 0.0, 20.0), &[(5.0, 3.0)])]
fn moire_rings(#[case] parameters: MoireParameters, #[case] expected_rings: &[(f64, f64)]) {
    let layer = build_moire((0.0, 0.0), parameters, 0.0);
    let image = layer.image();

    assert_eq!(image.shapes().len(), expected_rings.len());
    assert_area(
        image,
        expected_rings
            .iter()
            .map(|(outer, inner)| PI * (outer * outer - inner * inner))
            .sum(),
    );
    let radius = expected_rings[0].0;
    assert_bounding_box(image.bounding_box(), (-radius, -radius), (radius, radius));
}

#[rstest]
#[case::no_rings((10.0, 2.0, 1.0, 0, 1.0, 8.0))]
#[case::no_ring_thickness((10.0, 0.0, 1.0, 3, 1.0, 8.0))]
#[case::no_diameter((0.0, 2.0, 1.0, 3, 1.0, 8.0))]
fn moire_with_only_a_crosshair(#[case] parameters: MoireParameters) {
    let layer = build_moire((0.0, 0.0), parameters, 0.0);

    assert_area(layer.image(), 8.0 + 8.0 - 1.0);
    assert_eq!(layer.image().shapes()[0].outer().len(), 12);
    assert_bounding_box(layer.objects()[0].bounding_box(), (-4.0, -4.0), (4.0, 4.0));
}

/// "The primitive is rotated around the origin of the macro definition"
#[test]
fn rotated_moire() {
    let layer = build_moire((20.0, 0.0), (10.0, 1.0, 1.0, 1, 1.0, 16.0), 30.0);

    let center = (20.0 * 30.0_f64.to_radians().cos(), 10.0);
    let at = |angle: f64| {
        let (sin, cos) = angle.to_radians().sin_cos();
        (center.0 + 7.5 * cos, center.1 + 7.5 * sin)
    };
    assert_points(layer.image(), &[at(30.0), at(120.0), at(210.0), at(300.0), center], &[
        at(0.0),
        at(90.0),
        at(180.0),
        at(270.0),
    ]);
}

/// The bounding box of the object is calculated from the parameters, it must match the image for every angle.
#[rstest]
fn moire_bounding_box(
    #[values(0.0, 10.0, 45.0, 60.0, 90.0, -100.0)] angle: f64,
    #[values((10.0, 1.0, 1.0, 2, 1.0, 16.0), (10.0, 1.0, 1.0, 2, 1.0, 10.2), (10.0, 1.0, 1.0, 2, 5.0, 2.0))]
    parameters: MoireParameters,
) {
    let layer = build_moire((3.0, 4.0), parameters, angle);

    let expected = layer.image().bounding_box();
    assert_bounding_box(
        layer.objects()[0].bounding_box(),
        (expected.min.x, expected.min.y),
        (expected.max.x, expected.max.y),
    );
}

#[rstest]
#[case::diameter((-1.0, 2.0, 1.0, 1, 1.0, 8.0))]
#[case::ring_thickness((10.0, -2.0, 1.0, 1, 1.0, 8.0))]
#[case::gap((10.0, 2.0, -1.0, 1, 1.0, 8.0))]
#[case::crosshair_thickness((10.0, 2.0, 1.0, 1, -1.0, 8.0))]
#[case::crosshair_length((10.0, 2.0, 1.0, 1, 1.0, -8.0))]
fn invalid_moires_are_ignored(#[case] parameters: MoireParameters) {
    assert!(
        build_moire((0.0, 0.0), parameters, 0.0)
            .image()
            .is_empty()
    );
}

//
// Draws and arcs with rectangular apertures, spec 8.2.3
//

/// "If the rectangle aperture is aligned with the line being stroked the result is a draw with line endings which have right
/// angles"
#[rstest]
#[case::horizontal("X10000000Y0D01*\n", (-1.0, -0.5), (11.0, 0.5))]
#[case::horizontal_reversed("X-10000000Y0D01*\n", (-11.0, -0.5), (1.0, 0.5))]
#[case::vertical("X0Y10000000D01*\n", (-1.0, -0.5), (1.0, 10.5))]
// the result is the same as a flash
#[case::zero_length("X0Y0D01*\n", (-1.0, -0.5), (1.0, 0.5))]
fn draw_aligned_with_rectangle(#[case] draw: &str, #[case] min: (f64, f64), #[case] max: (f64, f64)) {
    let layer = build_layer(&format!("%ADD10R,2X1*%\nD10*\nX0Y0D02*\n{draw}"));
    let image = layer.image();

    assert_eq!(image.shapes().len(), 1);
    assert_eq!(image.shapes()[0].outer().len(), 4);
    assert_bounding_box(image.bounding_box(), min, max);
    assert_bounding_box(layer.objects()[0].bounding_box(), min, max);
    assert_area(image, (max.0 - min.0) * (max.1 - min.1));
}

/// "The rectangle is not automatically rotated to align with the line being stroked."
#[rstest]
#[case::up(5.0)]
#[case::down(-5.0)]
fn draw_not_aligned_with_rectangle(#[case] end_y: f64) {
    let layer = build_layer(&format!(
        "%ADD10R,4X3*%\nD10*\nX0Y0D02*\nX12000000Y{}D01*\n",
        (end_y * 1e6) as i32
    ));
    let image = layer.image();

    assert_eq!(image.shapes().len(), 1);
    assert_eq!(image.shapes()[0].outer().len(), 6);
    // the rectangle, moved horizontally and vertically.
    assert_area(image, 4.0 * 3.0 + 12.0 * 3.0 + 5.0 * 4.0);
    assert_bounding_box(
        image.bounding_box(),
        (-2.0, end_y.min(0.0) - 1.5),
        (14.0, end_y.max(0.0) + 1.5),
    );
    // between the corners of both rectangles, and next to it.
    let up = end_y.signum();
    assert_points(
        image,
        &[
            (8.0, 1.05 * up),
            (4.0, 3.95 * up),
            (-1.95, -1.45 * up),
            (13.95, 6.45 * up),
        ],
        &[(8.0, 0.95 * up), (4.0, 4.05 * up), (13.95, 3.4 * up), (-1.95, 1.6 * up)],
    );
}

/// Spec 4.9.1 "The apertures are mirrored/rotated/scaled around the flash point according to the transformation parameters
/// and then used as such in flashes, draws and arcs."
#[rstest]
#[case::rotated("%LR90*%\n", (-0.5, -2.0), (10.5, 2.0), 11.0 * 4.0)]
#[case::scaled("%LS2*%\n", (-4.0, -1.0), (14.0, 1.0), 18.0 * 2.0)]
#[case::rotated_and_scaled("%LR-90*%\n%LS0.5*%\n", (-0.25, -1.0), (10.25, 1.0), 10.5 * 2.0)]
#[case::diagonal("%LR45*%\n", (-1.767767, -1.767767), (11.767767, 1.767767), 4.0 + 10.0 * 3.535534)]
#[case::diagonal_mirrored("%LMX*%\n%LR45*%\n", (-1.767767, -1.767767), (11.767767, 1.767767), 4.0 + 10.0 * 3.535534)]
fn draw_with_transformed_rectangle(
    #[case] commands: &str,
    #[case] min: (f64, f64),
    #[case] max: (f64, f64),
    #[case] area: f64,
) {
    let layer = build_layer(&format!("%ADD10R,4X1*%\nD10*\n{commands}X0Y0D02*\nX10000000Y0D01*\n"));

    assert_bounding_box(layer.image().bounding_box(), min, max);
    assert_bounding_box(layer.objects()[0].bounding_box(), min, max);
    assert_area(layer.image(), area);
}

#[test]
fn draw_with_rectangle_in_a_block() {
    // the path, and the rectangle, are rotated and scaled.
    let image = build_image(
        "%ADD10R,4X1*%\n%ABD12*%\nD10*\nX0Y0D02*\nX10000000Y0D01*\n%AB*%\nD12*\n%LR90*%\n%LS2*%\nX5000000Y5000000D03*\n",
    );

    assert_bounding_box(image.bounding_box(), (4.0, 1.0), (6.0, 29.0));
    assert_area(&image, 2.0 * 28.0);
}

#[test]
fn clear_draw_with_rectangle() {
    let image =
        build_image("%ADD10R,20X20*%\n%ADD11R,2X2*%\nD10*\nX0Y0D03*\n%LPC*%\nD11*\nX-5000000Y0D02*\nX5000000Y0D01*\n");

    assert_eq!(image.shapes()[0].holes().len(), 1);
    assert_area(&image, 400.0 - 12.0 * 2.0);
}

#[rstest]
#[case::counter_clockwise("G03*\n")]
#[case::clockwise("G02*\n")]
fn full_circle_with_rectangle(#[case] direction: &str) {
    let layer = build_layer(&format!(
        "%ADD10R,2X2*%\nD10*\n{direction}X10000000Y0D02*\nX10000000Y0I-10000000J0D01*\n"
    ));
    let image = layer.image();

    assert_eq!(image.shapes().len(), 1);
    assert_eq!(image.shapes()[0].holes().len(), 1);
    // The outer contour is a square with rounded corners. The square covers everything, except for the positions where all
    // of its corners are inside of the circle, which has the same area as a thermal without an inner diameter.
    let hole_area = thermal_area(20.0, 0.0, 2.0);
    assert_area(image, PI * 100.0 + 2.0 * 10.0 * (2.0 + 2.0) + 4.0 - hole_area);
    assert_bounding_box(image.bounding_box(), (-11.0, -11.0), (11.0, 11.0));
    assert_bounding_box(layer.objects()[0].bounding_box(), (-11.0, -11.0), (11.0, 11.0));
    let diagonal = 10.0 * 0.5_f64.sqrt();
    assert_points(
        image,
        &[
            (9.05, 0.0),
            (diagonal + 0.95, diagonal + 0.95),
            (diagonal - 0.95, diagonal - 0.95),
        ],
        &[
            (8.9, 0.0),
            (diagonal + 1.05, diagonal + 1.05),
            (diagonal - 1.05, diagonal - 1.05),
        ],
    );
}

/// The rectangle always covers the center of the arc, so there's no hole.
#[test]
fn full_circle_with_a_rectangle_that_is_larger_than_the_circle() {
    let image = build_image("%ADD10R,6X4*%\nD10*\nG03*\nX1000000Y0D02*\nX1000000Y0I-1000000J0D01*\n");

    assert!(image.shapes()[0].holes().is_empty());
    assert_area(&image, PI + 2.0 * (6.0 + 4.0) + 24.0);
    assert_bounding_box(image.bounding_box(), (-4.0, -3.0), (4.0, 3.0));
}

#[test]
fn arc_with_rectangle() {
    let layer = build_layer("%ADD10R,2X1*%\nD10*\nG03*\nX10000000Y0D02*\nX0Y10000000I-10000000J0D01*\n");

    assert_eq!(layer.image().shapes().len(), 1);
    // the ends are not rotated
    assert_bounding_box(layer.image().bounding_box(), (-1.0, -0.5), (11.0, 10.5));
    assert_bounding_box(layer.objects()[0].bounding_box(), (-1.0, -0.5), (11.0, 10.5));
    assert_points(
        layer.image(),
        &[
            (10.95, -0.45),
            (9.05, -0.45),
            (-0.95, 10.45),
            (-0.95, 9.55),
            (7.07, 7.07),
        ],
        &[(8.9, -0.45), (-0.95, 9.45), (0.0, 0.0), (-7.07, 7.07)],
    );
}

/// "This was only allowed with the solid rectangle standard aperture. Other standard apertures or macro apertures that
/// fortuitously have a rectangular shape are not allowed."
#[rstest]
#[case::rectangle_with_hole("%ADD10R,2X1X0.5*%\n")]
#[case::obround("%ADD10O,2X1*%\n")]
#[case::polygon("%ADD10P,2X4X45*%\n")]
#[case::macro_aperture("%AMBOX*\n21,1,2,1,0,0,0*%\n%ADD10BOX*%\n")]
fn draws_with_unsupported_apertures_are_ignored(#[case] aperture: &str) {
    let image = build_image(&format!(
        "{aperture}D10*\nX0Y0D02*\nX10000000Y0D01*\nG03*\nX0Y10000000I-10000000J0D01*\n"
    ));

    assert!(image.is_empty());
}

//
// Blocks
//

const BLOCK: &str =
    "%ADD10R,10X10*%\n%ADD11R,4X4*%\n%ABD12*%\n%LPD*%\nD10*\nX0Y0D03*\n%LPC*%\nD11*\nX0Y0D03*\n%LPD*%\n%AB*%\n";

#[test]
fn block_with_mixed_polarity() {
    let image = build_image(&format!(
        "{BLOCK}D10*\nX20000000Y0D03*\nD12*\nX20000000Y0D03*\nX40000000Y0D03*\n"
    ));

    // clear objects in a block clear everything beneath them, including objects outside of the block.
    assert_points(&image, &[(16.0, 0.0), (36.0, 0.0)], &[
        (0.0, 0.0),
        (20.0, 0.0),
        (40.0, 0.0),
    ]);
    assert_area(&image, 2.0 * (100.0 - 16.0));
}

/// Spec 4.11 "If the polarity is clear (LPC) then the polarity of all objects in the block is toggled"
#[test]
fn block_flashed_with_clear_polarity_is_toggled() {
    let image = build_image(&format!(
        "{BLOCK}%ADD13R,20X20*%\nD13*\nX0Y0D03*\n%LPC*%\nD12*\nX0Y0D03*\n"
    ));

    assert_points(&image, &[(9.0, 0.0), (0.0, 0.0)], &[(4.0, 0.0), (0.0, 3.0)]);
    assert_area(&image, 400.0 - 100.0 + 16.0);
}

/// Spec 4.11 "This toggle propagates through all nesting levels"
#[test]
fn nested_block_polarity() {
    let image = build_image(&format!(
        "{BLOCK}%ABD14*%\n%LPC*%\nD12*\nX0Y0D03*\n%LPD*%\n%AB*%\n%ADD13R,20X20*%\n\
        D13*\nX0Y0D03*\nX30000000D03*\nD14*\nX0Y0D03*\n%LPC*%\nX30000000D03*\n"
    ));

    // toggled once
    assert_points(&image, &[(9.0, 0.0), (0.0, 0.0)], &[(4.0, 0.0)]);
    // toggled twice
    assert_points(&image, &[(39.0, 0.0), (34.0, 0.0)], &[(30.0, 0.0)]);
}

#[test]
fn block_transformations_include_the_paths_of_draws() {
    let image = build_image(
        "%ADD10C,1*%\n%ABD12*%\nD10*\nX0Y0D02*\nX10000000D01*\n%AB*%\nD12*\n%LR90*%\n%LS2*%\nX5000000Y5000000D03*\n",
    );

    assert_bounding_box(image.bounding_box(), (4.0, 4.0), (6.0, 26.0));
}

/// Spec 4.12 "the step order affects the image; [...] step the complete block first in Y and then in X"
#[test]
fn step_and_repeat_order() {
    // each block clears part of the block to the left and the block below
    let image = build_image(
        "%ADD10R,2X2*%\n%ADD11R,4X4*%\n%SRX2Y2I2J2*%\n%LPC*%\nD11*\nX0Y0D03*\n%LPD*%\nD10*\nX0Y0D03*\n%SR*%\n",
    );

    // The last block is 1,1, which clears everything that was drawn by the others within its reach.
    assert_points(&image, &[(2.0, 2.0)], &[(0.5, 0.5), (2.0, 0.5), (0.5, 2.0)]);
    // 1,0 is drawn after 0,1 so it clears the corner of it.
    assert_points(&image, &[(-0.5, 2.0)], &[]);
}

/// Spec 4.12 "The graphical objects in each copy are always identical, even if the graphics state is modified during the SR
/// statement."
#[test]
fn step_and_repeat_copies_are_identical() {
    // the polarity isn't set at the start of the block
    let image =
        build_image("%ADD10C,4*%\n%ADD11C,2*%\n%SRX3Y1I10J0*%\nD10*\nX0Y0D03*\n%LPC*%\nD11*\nX0Y0D03*\n%SR*%\n");

    assert_eq!(image.shapes().len(), 3);
    assert_area(&image, 3.0 * PI * 3.0);
}

//
// Precision
//

#[test]
fn abutting_shapes_are_merged_without_gaps() {
    let mut body = String::from("%ADD10R,0.1X0.1*%\nD10*\n");
    for x in 0..100 {
        body.push_str(&format!("X{}Y0D03*\n", x * 100_000));
    }
    let image = build_image(&body);

    assert_eq!(image.shapes().len(), 1);
    assert_eq!(image.shapes()[0].contours().len(), 1);
    assert_eq!(image.shapes()[0].outer().len(), 4);
}

#[test]
fn units_and_curve_tolerance() {
    let vertices = |unit: &str, diameter: &str, curve_tolerance: f64| {
        let source = format!("%FSLAX26Y26*%\n%MO{unit}*%\n%ADD10C,{diameter}*%\nD10*\nX0Y0D03*\nM02*\n");
        let commands = parse(BufReader::new(source.as_bytes()))
            .unwrap()
            .into_commands();
        let layer = GerberLayer::with_image_options(commands, &ImageOptions {
            curve_tolerance,
        });
        layer.image().shapes()[0].outer().len()
    };

    // the tolerance is always in millimeters
    assert_eq!(vertices("MM", "25.4", 0.01), vertices("IN", "1.0", 0.01));
    assert!(vertices("MM", "25.4", 0.001) > vertices("MM", "25.4", 0.01));
}

#[test]
fn large_coordinates() {
    let source = "%FSLAX46Y46*%\n%MOMM*%\n%ADD10C,10*%\n%ADD11C,6*%\nD10*\nX5000000000Y-5000000000D03*\n%LPC*%\nD11*\nX5000000000Y-5000000000D03*\nM02*\n";
    let commands = parse(BufReader::new(source.as_bytes()))
        .unwrap()
        .into_commands();
    let image = GerberLayer::new(commands)
        .image()
        .clone();

    assert_area(&image, PI * 16.0);
    assert_bounding_box(image.bounding_box(), (4995.0, -5005.0), (5005.0, -4995.0));
}
