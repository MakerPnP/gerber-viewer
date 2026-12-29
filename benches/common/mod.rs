//! Gerber files that are used by the benchmarks.

use std::f64::consts::TAU;
use std::fmt::Write;
use std::io::{BufReader, Cursor};
use std::path::{Path, PathBuf};
use std::time::Duration;

use criterion::Criterion;
use gerber_viewer::gerber_parser::parse;
use gerber_viewer::gerber_types::Command;

/// Paths of additional gerber files, or directories containing `*.gbr` files, in the same format as `PATH`.
const FILES_VARIABLE: &str = "GERBER_BENCH_FILES";

pub struct Input {
    pub name: String,
    pub commands: Vec<Command>,
}

/// Processing a large file can take seconds, so use the fewest samples possible.
pub fn configuration() -> Criterion {
    Criterion::default()
        .sample_size(10)
        .warm_up_time(Duration::from_secs(1))
        .measurement_time(Duration::from_secs(10))
}

pub fn inputs() -> Vec<Input> {
    let demo = Path::new(env!("CARGO_MANIFEST_DIR")).join("demo/assets/demo.gbr");

    let mut inputs = vec![
        parse_input("demo", &std::fs::read(demo).unwrap()),
        parse_input("copper_pour", copper_pour().as_bytes()),
    ];

    for path in additional_files() {
        let name = path
            .file_stem()
            .unwrap()
            .to_string_lossy();
        let source = std::fs::read(&path).unwrap_or_else(|error| panic!("{}: {}", path.display(), error));
        inputs.push(parse_input(&name, &source));
    }

    inputs
}

fn additional_files() -> Vec<PathBuf> {
    let Some(paths) = std::env::var_os(FILES_VARIABLE) else {
        return vec![];
    };

    std::env::split_paths(&paths)
        .flat_map(|path| {
            if !path.is_dir() {
                return vec![path];
            }

            let mut files: Vec<_> = std::fs::read_dir(&path)
                .unwrap()
                .map(|entry| entry.unwrap().path())
                .filter(|path| {
                    path.extension()
                        .is_some_and(|extension| extension.eq_ignore_ascii_case("gbr"))
                })
                .collect();
            files.sort();
            files
        })
        .collect()
}

fn parse_input(name: &str, source: &[u8]) -> Input {
    // Like most viewers, ignore anything that couldn't be parsed.
    let doc = parse(BufReader::new(Cursor::new(source))).unwrap_or_else(|(doc, _error)| doc);

    Input {
        name: name.to_string(),
        commands: doc.into_commands(),
    }
}

/// A copper layer with a pour that is filled using many overlapping lines, instead of regions, as done by some EDA tools.
///
/// The amount of lines, and their size and spacing, are similar to those of a real 4-layer board that was made using
/// DipTrace. The result is always the same, changing it makes the results incomparable with earlier ones.
fn copper_pour() -> String {
    const WIDTH: f64 = 200.0;
    const HEIGHT: f64 = 130.0;
    const LINE_SPACING: f64 = 0.19667;
    const OUTLINE_SEGMENT_LENGTH: f64 = 0.1;
    const COLUMNS: usize = 40;
    const ROWS: usize = 21;

    struct Pad {
        x: f64,
        y: f64,
        clearance_radius: f64,
    }

    // Vary the position and size, so that lines don't meet the clearances in the same way each time.
    let pads: Vec<Pad> = (0..COLUMNS * ROWS)
        .map(|index| {
            let (row, column) = (index / COLUMNS, index % COLUMNS);
            Pad {
                x: (column as f64 + 0.5) * WIDTH / COLUMNS as f64 + (index * 7 % 11) as f64 * 0.1 - 0.5,
                y: (row as f64 + 0.5) * HEIGHT / ROWS as f64 + (index * 5 % 13) as f64 * 0.1 - 0.6,
                clearance_radius: 0.5 + (index * 3 % 8) as f64 * 0.1,
            }
        })
        .collect();

    let mut source = String::from("%FSLAX45Y45*%\n%MOMM*%\n%LPD*%\n%ADD10C,0.2*%\n%ADD11C,0.6*%\nG01*\nD10*\n");
    let mut plot = |x: f64, y: f64, operation: &str| {
        let [x, y] = [x, y].map(|value| (value * 1e5).round() as i64);
        writeln!(source, "X{x}Y{y}{operation}*").unwrap();
    };

    // lines, interrupted by the clearances
    let line_count = (HEIGHT / LINE_SPACING) as usize;
    for index in 0..=line_count {
        let y = index as f64 * LINE_SPACING;

        let mut gaps: Vec<(f64, f64)> = pads
            .iter()
            .filter(|pad| (pad.y - y).abs() < pad.clearance_radius)
            .map(|pad| {
                let half_width = (pad.clearance_radius.powi(2) - (pad.y - y).powi(2)).sqrt();
                (pad.x - half_width, pad.x + half_width)
            })
            .collect();
        gaps.sort_by(|a, b| a.0.total_cmp(&b.0));

        let mut x = 0.0;
        for (gap_start, gap_end) in gaps {
            plot(x, y, "D02");
            plot(gap_start, y, "D01");
            x = gap_end;
        }
        plot(x, y, "D02");
        plot(WIDTH, y, "D01");
    }

    // clearance outlines, arcs are not used by these files.
    for pad in &pads {
        let segment_count = (TAU * pad.clearance_radius / OUTLINE_SEGMENT_LENGTH).ceil() as usize;
        for index in 0..=segment_count {
            let (sin, cos) = (TAU * (index % segment_count) as f64 / segment_count as f64).sin_cos();
            plot(
                pad.x + cos * pad.clearance_radius,
                pad.y + sin * pad.clearance_radius,
                if index == 0 { "D02" } else { "D01" },
            );
        }
    }

    source.push_str("D11*\n");
    for pad in &pads {
        let [x, y] = [pad.x, pad.y].map(|value| (value * 1e5).round() as i64);
        writeln!(source, "X{x}Y{y}D03*").unwrap();
    }
    source.push_str("M02*\n");

    source
}
