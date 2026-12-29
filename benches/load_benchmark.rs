//! Measures how long it takes to create a layer from gerber commands. Parsing the gerber file is not included.

use criterion::{BatchSize, Criterion, criterion_group, criterion_main};
use gerber_viewer::GerberLayer;

mod common;

fn bench_load(c: &mut Criterion) {
    let mut group = c.benchmark_group("load");

    for input in common::inputs() {
        group.bench_function(&input.name, |b| {
            b.iter_batched(|| input.commands.clone(), GerberLayer::new, BatchSize::PerIteration)
        });
    }

    group.finish();
}

criterion_group! {
    name = benches;
    config = common::configuration();
    targets = bench_load
}
criterion_main!(benches);
