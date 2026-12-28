//! Tests for the final image, all expectations are derived from the gerber spec (2024.05), not from the implementation.
#![cfg(feature = "parser")]

use std::f64::consts::PI;
use std::io::BufReader;

use gerber_viewer::gerber_parser::parse;
use gerber_viewer::{BoundingBox, GerberImage, GerberLayer, ImageOptions};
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
    assert!(layer.try_bounding_box().is_none());
}

#[test]
fn bounding_box_excludes_cleared_areas() {
    let layer = build_layer("%ADD10R,10X10*%\nD10*\nX0Y0D03*\n%LPC*%\nX5000000Y0D03*\n");

    assert_bounding_box(layer.bounding_box(), (-5.0, -5.0), (0.0, 5.0));
}

#[test]
fn zero_width_draws_have_a_bounding_box_but_no_image() {
    let layer = build_layer("%ADD10C,0*%\nD10*\nX0Y0D02*\nX5000000Y3000000D01*\n");

    assert!(layer.image().is_empty());
    assert_bounding_box(layer.try_bounding_box().unwrap(), (0.0, 0.0), (5.0, 3.0));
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
