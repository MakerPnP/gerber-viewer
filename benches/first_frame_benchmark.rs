//! Measures how long it takes egui to produce the first frame that contains a layer, when the entire layer is visible.
//!
//! Includes everything that happens on the CPU: painting the layer, which prepares it for rendering the first time, and
//! egui's tessellation. Loading the layer and uploading the result to the GPU are not included.

use criterion::{BatchSize, Criterion, criterion_group, criterion_main};
use egui::{Color32, Context, LayerId, Pos2, RawInput, Rect};
use gerber_viewer::{BoundingBoxMode, GerberLayer, GerberRenderer, GerberTransform, RenderConfiguration, ViewState};

mod common;

const VIEWPORT: Rect = Rect {
    min: Pos2::ZERO,
    max: Pos2::new(1920.0, 1080.0),
};

fn draw_frame(context: &Context, view: ViewState, layer: Option<&GerberLayer>) -> Vec<egui::ClippedPrimitive> {
    let input = RawInput {
        screen_rect: Some(VIEWPORT),
        ..RawInput::default()
    };

    let mut output = context.run_ui(input, |ui| {
        if let Some(layer) = layer {
            let painter = ui
                .ctx()
                .layer_painter(LayerId::background());

            GerberRenderer::new(
                &RenderConfiguration::default(),
                view,
                &GerberTransform::default(),
                layer,
            )
            .paint_layer(&painter, Color32::LIGHT_GREEN);
        }
    });
    // there's no GPU to apply these to
    output.textures_delta.clear();

    context.tessellate(output.shapes, output.pixels_per_point)
}

fn bench_first_frame(c: &mut Criterion) {
    // The first frame of a context also loads fonts, etc.
    let context = Context::default();
    draw_frame(&context, ViewState::default(), None);

    let mut group = c.benchmark_group("first_frame");

    for input in common::inputs() {
        // Never painted, so that each clone of it has to be prepared for rendering.
        let layer = GerberLayer::new(input.commands);

        let mut view = ViewState::default();
        view.fit_view(VIEWPORT, layer.bounding_box(BoundingBoxMode::All), 0.9);

        // sanity check, painting something that isn't visible is quick.
        let primitives = draw_frame(&context, view, Some(&layer.clone()));
        assert!(!primitives.is_empty(), "nothing was painted. input: {}", input.name);

        group.bench_function(&input.name, |b| {
            b.iter_batched(
                || layer.clone(),
                |layer| {
                    let primitives = draw_frame(&context, view, Some(&layer));
                    // returned so that the time taken to drop them isn't included
                    (primitives, layer)
                },
                BatchSize::PerIteration,
            )
        });
    }

    group.finish();
}

criterion_group! {
    name = benches;
    config = common::configuration();
    targets = bench_first_frame
}
criterion_main!(benches);
