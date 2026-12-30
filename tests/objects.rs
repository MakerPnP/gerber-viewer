//! Tests for finding out which gerber commands affected a position on the film.
#![cfg(feature = "parser")]

use std::io::BufReader;
use std::path::Path;

use gerber_viewer::gerber_parser::parse;
use gerber_viewer::gerber_types::{Aperture, GerberCode, Mirroring, Polarity};
use gerber_viewer::{
    ApertureTransformation, GerberLayer, GerberObject, HitTest, MacroPrimitive, ObjectDetails, ObjectKind, ObjectKinds,
    PolarityFilter,
};
use nalgebra::Point2;
use rand::rngs::SmallRng;
use rand::{RngExt, SeedableRng};
use rstest::rstest;

const HEADER: &str = "%FSLAX36Y36*%\n%MOMM*%\nG75*\nG01*\n";

/// Everything covers 0,0
///
/// Indexes: 0 = dark flash, 1 = dark line, 2 = clear arc, 3 = dark region, 4 = clear flash, 5 = clear region
const ALL_KINDS: &str = "%ADD10C,10*%\n%ADD11C,4*%\n\
    D10*\nX0Y0D03*\n\
    D11*\nX-5000000Y0D02*\nX5000000D01*\n\
    %LPC*%\nG03*\nX5000000D02*\nX0Y5000000I-5000000J0D01*\nX0Y-5000000D02*\nG01*\n\
    %LPD*%\nG36*\nX-1000000Y-1000000D02*\nX1000000D01*\nY1000000D01*\nX-1000000D01*\nY-1000000D01*\nG37*\n\
    %LPC*%\nD11*\nX0Y0D03*\n\
    G36*\nX-1000000Y-1000000D02*\nX1000000D01*\nY1000000D01*\nX-1000000D01*\nY-1000000D01*\nG37*\n";

fn build_layer(body: &str) -> GerberLayer {
    let source = format!("{HEADER}{body}M02*\n");
    let doc = parse(BufReader::new(source.as_bytes())).expect("should parse");
    let errors = doc.errors();
    assert!(errors.is_empty(), "errors: {:?}", errors);
    GerberLayer::new(doc.into_commands())
}

fn find_all(layer: &GerberLayer, x: f64, y: f64) -> Vec<&GerberObject> {
    layer
        .objects_at(Point2::new(x, y), ObjectKinds::ALL, PolarityFilter::All, HitTest::EXACT)
        .collect()
}

fn indexes(objects: &[&GerberObject]) -> Vec<usize> {
    objects
        .iter()
        .map(|object| object.index())
        .collect()
}

/// The gerber source of a command
fn command_source(layer: &GerberLayer, index: usize) -> String {
    let mut buffer = Vec::new();
    layer.commands()[index]
        .serialize(&mut buffer)
        .unwrap();
    String::from_utf8(buffer)
        .unwrap()
        .trim()
        .to_string()
}

//
// Searching
//

#[rstest]
#[case::all(ObjectKinds::ALL, PolarityFilter::All, &[5, 4, 3, 1, 0])]
#[case::none(ObjectKinds::NONE, PolarityFilter::All, &[])]
#[case::flashes(ObjectKinds::FLASHES, PolarityFilter::All, &[4, 0])]
#[case::lines(ObjectKinds::LINES, PolarityFilter::All, &[1])]
#[case::regions(ObjectKinds::REGIONS, PolarityFilter::All, &[5, 3])]
#[case::combination(ObjectKinds::FLASHES | ObjectKinds::LINES, PolarityFilter::All, &[4, 1, 0])]
#[case::everything_dark(ObjectKinds::ALL, PolarityFilter::Dark, &[3, 1, 0])]
#[case::everything_clear(ObjectKinds::ALL, PolarityFilter::Clear, &[5, 4])]
#[case::clear_flashes(ObjectKinds::FLASHES, PolarityFilter::Clear, &[4])]
#[case::clear_lines(ObjectKinds::LINES, PolarityFilter::Clear, &[])]
fn find_objects_using_filters(
    #[case] kinds: ObjectKinds,
    #[case] polarity: PolarityFilter,
    #[case] expected: &[usize],
) {
    let layer = build_layer(ALL_KINDS);

    let objects: Vec<_> = layer
        .objects_at(Point2::new(0.0, 0.0), kinds, polarity, HitTest::EXACT)
        .collect();

    assert_eq!(indexes(&objects), expected);
}

/// The middle of the arc is at 45 degrees
#[rstest]
#[case(ObjectKinds::ARCS, PolarityFilter::Clear, &[2])]
#[case(ObjectKinds::ARCS, PolarityFilter::Dark, &[])]
#[case(ObjectKinds::ALL, PolarityFilter::All, &[2, 0])]
fn find_arcs(#[case] kinds: ObjectKinds, #[case] polarity: PolarityFilter, #[case] expected: &[usize]) {
    let layer = build_layer(ALL_KINDS);

    let objects: Vec<_> = layer
        .objects_at(Point2::new(3.3, 3.3), kinds, polarity, HitTest::EXACT)
        .collect();

    assert_eq!(indexes(&objects), expected);
}

#[test]
fn combine_object_kinds() {
    let mut kinds = ObjectKinds::NONE;
    kinds.set(ObjectKind::Flash, true);
    kinds |= ObjectKind::Arc.into();
    assert_eq!(kinds, ObjectKinds::FLASHES | ObjectKinds::ARCS);

    kinds.set(ObjectKind::Flash, false);
    assert_eq!(kinds, ObjectKinds::ARCS);
    assert_eq!(format!("{:?}", kinds), "{Arc}");
    assert_eq!(ObjectKinds::default(), ObjectKinds::ALL);
}

/// Spec 4.5.2 "The hole is transparent. Objects under holes remain visible."
#[rstest]
#[case::standard_aperture("%ADD10R,10X10X4*%\n")]
#[case::macro_aperture("%AMHOLE*\n21,1,10,10,0,0,0*\n1,0,4,0,0*%\n%ADD10HOLE*%\n")]
fn objects_are_not_found_in_their_holes(#[case] aperture: &str) {
    let layer = build_layer(&format!("{aperture}%ADD11C,1*%\nD11*\nX0Y0D03*\nD10*\nX0Y0D03*\n"));

    assert_eq!(indexes(&find_all(&layer, 0.0, 0.0)), [0]);
    assert_eq!(indexes(&find_all(&layer, 4.0, 4.0)), [1]);
    assert!(find_all(&layer, 5.1, 0.0).is_empty());
}

/// Everything is on, or crosses, the X axis.
///
/// Indexes: 0 = 1mm line, 1 = 0.01mm line, 2 = zero-size line, 3 = zero-size arc, 4 = zero-size flash, 5 = clear zero-size
/// flash, 6 = zero-size rectangle, which is invalid.
const THIN_OBJECTS: &str = "%ADD10C,1*%\n%ADD11C,0.01*%\n%ADD12C,0*%\n%ADD13R,0X0*%\n\
    D10*\nX0Y-5000000D02*\nY5000000D01*\n\
    D11*\nX10000000Y-5000000D02*\nY5000000D01*\n\
    D12*\nX20000000Y-5000000D02*\nY5000000D01*\n\
    G03*\nX35000000Y0D02*\nX35000000Y0I-5000000J0D01*\nG01*\n\
    X40000000Y0D03*\n\
    %LPC*%\nX50000000Y0D03*\n%LPD*%\n\
    D13*\nX60000000Y0D03*\n";

#[rstest]
// the edge is at 0.5, a minimum width doesn't affect objects that are already wider.
#[case::inside_wide_line(0.49, &[0], &[0], &[0])]
#[case::beside_wide_line(0.51, &[], &[], &[])]
#[case::inside_thin_line(10.004, &[1], &[1], &[1])]
#[case::near_thin_line(10.39, &[], &[1], &[1])]
#[case::beside_thin_line(10.41, &[], &[], &[])]
#[case::near_zero_size_line(20.39, &[], &[], &[2])]
#[case::beside_zero_size_line(20.41, &[], &[], &[])]
#[case::near_zero_size_arc(35.39, &[], &[], &[3])]
#[case::center_of_zero_size_arc(30.0, &[], &[], &[])]
#[case::near_zero_size_flash(39.61, &[], &[], &[4])]
#[case::beside_zero_size_flash(39.59, &[], &[], &[])]
#[case::clear_zero_size_flash(50.0, &[], &[], &[])]
#[case::invalid_zero_size_flash(60.0, &[], &[], &[])]
fn find_thin_and_zero_size_objects(
    #[case] x: f64,
    #[case] exact: &[usize],
    #[case] thin: &[usize],
    #[case] thin_and_zero_size: &[usize],
) {
    let layer = build_layer(THIN_OBJECTS);
    let find = |hit_test| {
        let objects: Vec<_> = layer
            .objects_at(Point2::new(x, 0.0), ObjectKinds::ALL, PolarityFilter::All, hit_test)
            .collect();
        indexes(&objects)
    };

    assert_eq!(HitTest::default(), HitTest::EXACT);
    assert_eq!(find(HitTest::EXACT), exact);
    assert_eq!(
        find(HitTest {
            minimum_width: 0.8,
            include_zero_size: false
        }),
        thin
    );
    assert_eq!(
        find(HitTest {
            minimum_width: 0.8,
            include_zero_size: true
        }),
        thin_and_zero_size
    );
}

/// They're shown on top of the image.
#[test]
fn zero_size_objects_are_found_first() {
    let layer =
        build_layer("%ADD10C,0*%\n%ADD11C,5*%\nD10*\nX0Y0D03*\nX-1000000Y0D02*\nX1000000D01*\nD11*\nX0Y0D03*\n");
    let hit_test = HitTest {
        minimum_width: 0.1,
        include_zero_size: true,
    };
    let find = |kinds, polarity| {
        let objects: Vec<_> = layer
            .objects_at(Point2::origin(), kinds, polarity, hit_test)
            .collect();
        indexes(&objects)
    };

    assert_eq!(find(ObjectKinds::ALL, PolarityFilter::All), [1, 0, 2]);
    assert_eq!(find(ObjectKinds::FLASHES, PolarityFilter::All), [0, 2]);
    assert!(find(ObjectKinds::ALL, PolarityFilter::Clear).is_empty());
}

/// Small flashes and thin regions are easier to find too, holes that are visible still aren't part of the object.
#[test]
fn find_small_flashes_and_regions() {
    let layer = build_layer(
        "%ADD10R,0.1X0.1*%\n%ADD11R,10X10X4*%\nD10*\nX0Y0D03*\n\
        G36*\nX10000000Y0D02*\nX20000000D01*\nY100000D01*\nX10000000D01*\nY0D01*\nG37*\n\
        D11*\nX40000000Y0D03*\n",
    );
    let find = |x, y| {
        let hit_test = HitTest {
            minimum_width: 1.0,
            include_zero_size: false,
        };
        let objects: Vec<_> = layer
            .objects_at(Point2::new(x, y), ObjectKinds::ALL, PolarityFilter::All, hit_test)
            .collect();
        indexes(&objects)
    };

    assert_eq!(find(0.49, 0.0), [0]);
    assert!(find(0.51, 0.0).is_empty());
    assert_eq!(find(15.0, 0.54), [1]);
    assert_eq!(find(15.0, -0.44), [1]);
    assert!(find(15.0, 0.56).is_empty());
    assert_eq!(find(42.01, 0.0), [2]);
    assert!(find(41.99, 0.0).is_empty());
    assert!(find(45.01, 0.0).is_empty());
}

#[test]
fn layer_without_objects() {
    assert!(build_layer("").objects().is_empty());
    assert!(find_all(&build_layer(""), 0.0, 0.0).is_empty());
}

/// The last object that affects a position decides if it's dark or clear, so searching has to agree with the image.
#[test]
fn objects_match_the_image() {
    let directory = Path::new(env!("CARGO_MANIFEST_DIR")).join("demo/assets");
    let paths: Vec<_> = std::fs::read_dir(directory)
        .unwrap()
        .map(|entry| entry.unwrap().path())
        .filter(|path| {
            path.extension()
                .is_some_and(|extension| extension == "gbr")
        })
        .collect();
    assert!(!paths.is_empty());

    let compare = |path: &Path| {
        let file = std::fs::File::open(path).unwrap();
        let doc = parse(BufReader::new(file)).unwrap_or_else(|(doc, _)| doc);
        let layer = GerberLayer::new(doc.into_commands());
        let mut rng = SmallRng::seed_from_u64(1);

        let positions: Vec<_> = layer
            .objects()
            .iter()
            .map(|object| object.bounding_box().clone())
            .filter(|bounds| bounds.width() > 0.0 && bounds.height() > 0.0)
            .collect();
        if positions.is_empty() {
            return 0;
        }

        for _ in 0..500 {
            // near an object, otherwise most positions would be empty
            let bounds = &positions[rng.random_range(0..positions.len())];
            let position = Point2::new(
                rng.random_range(bounds.min.x..=bounds.max.x),
                rng.random_range(bounds.min.y..=bounds.max.y),
            );

            let is_dark = layer
                .objects_at(position, ObjectKinds::ALL, PolarityFilter::All, HitTest::EXACT)
                .next()
                .is_some_and(|object| object.polarity() == Polarity::Dark);

            assert_eq!(
                is_dark,
                layer.image().contains(position),
                "file: {:?}, position: {}",
                path,
                position
            );
        }
        500
    };

    let compared: usize = std::thread::scope(|scope| {
        let threads: Vec<_> = paths
            .iter()
            .map(|path| scope.spawn(|| compare(path)))
            .collect();
        threads
            .into_iter()
            .map(|thread| thread.join().unwrap())
            .sum()
    });
    assert!(compared > 5_000, "compared: {}", compared);
}

//
// Information
//

#[test]
fn commands_and_apertures() {
    let layer = build_layer(ALL_KINDS);

    let actual: Vec<_> = layer
        .objects()
        .iter()
        .map(|object| {
            (
                object.kind(),
                object.polarity(),
                object.aperture_code(),
                command_source(&layer, object.command_index()),
            )
        })
        .collect();

    let expected = [
        (ObjectKind::Flash, Polarity::Dark, Some(10), "X0Y0D03*"),
        (ObjectKind::Line, Polarity::Dark, Some(11), "X5000000D01*"),
        (ObjectKind::Arc, Polarity::Clear, Some(11), "X0Y5000000I-5000000J0D01*"),
        (ObjectKind::Region, Polarity::Dark, None, "G36*"),
        (ObjectKind::Flash, Polarity::Clear, Some(11), "X0Y0D03*"),
        (ObjectKind::Region, Polarity::Clear, None, "G36*"),
    ]
    .map(|(kind, polarity, code, source)| (kind, polarity, code, source.to_string()));
    assert_eq!(actual, expected);

    assert!(matches!(layer.aperture(11), Some(Aperture::Circle(circle)) if circle.diameter == 4.0));
    assert!(layer.aperture(12).is_none());
}

#[test]
fn details() {
    let layer = build_layer(&format!("{ALL_KINDS}%LMX*%\n%LR45*%\n%LS2*%\nX1000000Y2000000D03*\n"));
    let details: Vec<_> = layer
        .objects()
        .iter()
        .map(GerberObject::details)
        .collect();

    assert_eq!(details[1], ObjectDetails::Line {
        start: Point2::new(-5.0, 0.0),
        end: Point2::new(5.0, 0.0),
        width: 4.0,
    });
    let ObjectDetails::Arc {
        start,
        end,
        center,
        radius,
        sweep_angle,
        width,
    } = details[2]
    else {
        panic!("should be an arc: {:?}", details[2]);
    };
    assert!((start - Point2::new(5.0, 0.0)).amax() < 1e-9);
    assert!((end - Point2::new(0.0, 5.0)).amax() < 1e-9);
    assert_eq!((center, radius, width), (Point2::origin(), 5.0, 4.0));
    assert!((sweep_angle - 90.0).abs() < 1e-9);
    assert_eq!(details[3], ObjectDetails::Region {
        contour_count: 1
    });
    assert_eq!(details[6], ObjectDetails::Flash {
        position: Point2::new(1.0, 2.0),
        transformation: ApertureTransformation {
            mirroring: Mirroring::X,
            rotation: 45.0,
            scale: 2.0,
        },
    });
}

#[test]
fn objects_in_blocks() {
    // D12 = a flash in a block, D13 = a rotated copy of that block, which is then repeated twice.
    let layer = build_layer(
        "%ADD10R,1X2*%\n%ABD12*%\nD10*\nX1000000Y0D03*\n%AB*%\n\
        %ABD13*%\nD12*\n%LR90*%\nX0Y0D03*\n%LR0*%\n%AB*%\n\
        %SRX2Y1I20J0*%\nD13*\n%LPC*%\n%LS3*%\nX5000000Y0D03*\n%SR*%\n",
    );

    let objects = layer.objects();
    assert_eq!(objects.len(), 2);

    for (object, x) in objects.iter().zip([5.0, 25.0]) {
        assert_eq!(object.aperture_code(), Some(10));
        assert_eq!(object.polarity(), Polarity::Clear);
        assert_eq!(command_source(&layer, object.command_index()), "X1000000Y0D03*");

        let blocks: Vec<_> = object
            .block_command_indexes()
            .iter()
            .map(|index| command_source(&layer, *index))
            .collect();
        assert_eq!(blocks.len(), 3);
        assert_eq!(blocks[..2], ["X0Y0D03*", "X5000000Y0D03*"]);
        assert!(blocks[2].starts_with("%SRX2Y1"), "{}", blocks[2]);

        // 1,0 is rotated by 90 degrees and scaled by 3
        assert_eq!(object.details(), ObjectDetails::Flash {
            position: Point2::new(x, 3.0),
            transformation: ApertureTransformation {
                mirroring: Mirroring::None,
                rotation: 90.0,
                scale: 3.0,
            },
        });
    }
}

/// The width of a line depends on its direction
#[rstest]
#[case::horizontal("X10000000Y0D01*\n", 1.0)]
#[case::vertical("X0Y10000000D01*\n", 3.0)]
#[case::diagonal("X10000000Y10000000D01*\n", 2.0 * 2.0_f64.sqrt())]
fn details_of_line_with_rectangle(#[case] draw: &str, #[case] expected_width: f64) {
    let layer = build_layer(&format!("%ADD10R,3X1*%\nD10*\nX0Y0D02*\n{draw}"));
    let object = &layer.objects()[0];

    assert_eq!(object.kind(), ObjectKind::Line);
    assert_eq!(object.aperture_code(), Some(10));
    let ObjectDetails::Line {
        width, ..
    } = object.details()
    else {
        panic!("should be a line");
    };
    assert!((width - expected_width).abs() < 1e-9, "width: {width}");
}

#[test]
fn details_of_arc_with_rectangle() {
    let layer = build_layer("%ADD10R,3X4*%\nD10*\nG03*\nX10000000Y0D02*\nX0Y10000000I-10000000J0D01*\n");
    let object = &layer.objects()[0];

    assert_eq!(object.kind(), ObjectKind::Arc);
    let ObjectDetails::Arc {
        radius,
        sweep_angle,
        width,
        ..
    } = object.details()
    else {
        panic!("should be an arc");
    };
    assert_eq!((radius, sweep_angle, width), (10.0, 90.0, 5.0));
}

#[test]
fn primitives_of_macros() {
    // the comment and the variable don't result in a primitive
    let layer = build_layer(
        "%AMTEST*\n0 comment*\n21,1,10,10,0,0,0*\n$1=4*\n1,0,$1,0,0*\n1,1,1,0,0*%\n%ADD10TEST*%\nD10*\n%LS2*%\nX20000000Y0D03*\n",
    );
    let object = &layer.objects()[0];
    let primitives = |x, y| object.macro_primitives_at(Point2::new(x, y));
    let on = |content_index| MacroPrimitive {
        content_index,
        exposure: true,
    };
    let off = |content_index| MacroPrimitive {
        content_index,
        exposure: false,
    };

    assert_eq!(primitives(20.0, 0.0), [on(4), off(3), on(1)]);
    // in the hole, so it's not part of the object.
    assert_eq!(primitives(23.0, 0.0), [off(3), on(1)]);
    assert!(!object.contains(Point2::new(23.0, 0.0)));
    assert_eq!(primitives(29.0, 9.0), [on(1)]);
    assert_eq!(primitives(31.0, 0.0), []);

    let Some(Aperture::Macro(name, _)) = layer.aperture(10) else {
        panic!("should be a macro");
    };
    let content = &layer
        .aperture_macro(name)
        .unwrap()
        .content;
    assert_eq!(content.len(), 5);
}

/// Later objects don't affect the image of an object.
#[test]
fn image_of_a_cleared_object() {
    let layer = build_layer("%ADD10R,2X2*%\n%ADD11C,10*%\nD10*\nX3000000Y0D03*\n%LPC*%\nD11*\nX0Y0D03*\n");

    assert!(layer.image().is_empty());
    let image = layer.objects()[0].image();
    assert!((image.area() - 4.0).abs() < 1e-9);
    assert_eq!(image.bounding_box().min, Point2::new(2.0, -1.0));
}
