# Gerber viewer

[![Build status][build-status-badge]][build-status]
[![Crates.io][crates-io-badge]][crates-io]
[![MakerPnP Discord][discord-badge]][discord]

- [Docs (released)](https://docs.rs/gerber-viewer/)

## Overview

A cargo crate for rendering Gerber files.

The demo application also includes 'gerber playground' functionality by allows you to edit the gerber source and view
the changes!

[<img src="assets/demo/screenshots/screenshot_2025-07-25_183557.png" width="800" alt="Demo">](assets/demo/screenshots/screenshot_2025-07-25_183557.png)

## Demo

There is a minimal stand-alone demo app which renders the files in the `demo/assets` folder.

Run it:
```
cd demo
cargo run --release
```

See `demo/src/main.rs` and `demo/Cargo.toml` for details.

Screenshot:

[<img src="assets/makerpnp_gerber_viewer/screenshots/screenshot_2025-07-25_161707.png" width="800" alt="GerberViewer">](assets/demo/screenshots/screenshot_2025-07-25_161707.png)

Red box = Axis aligned bounding box.
Green box = layer bounding box.
Blue cross-hair = Gerber 0,0 origin.
White cross-hair = Viewport center.
Orange line and point = Design offset.
Purple point = Design origin.
Single gerber layer rendered with individual shape coloring, which has since been replaced by highlighting objects.

Video (from a slightly older version):

![recording_2025-07-25_162724.gif](assets/demo/screenshots/recording_2025-07-25_162724.gif)


## Rendering

Currently only egui is supported, but the code could be adapted for other rendering methods, PR's welcome.

Multi-layer rendering is supported, just create multiple `GerberRenderer` instances and call `paint_layer` for each one. 

## Images

The objects in a gerber file are combined to create the final image, as they would be on photographic film, use
`GerberLayer::image()` to access it. The image consists of filled shapes with holes, which do not overlap, and doesn't
depend on egui, so it can be used to draw or export the layer using other methods.

Objects drawn using a zero-size aperture are not part of the image, use `GerberLayer::zero_size_objects()` to access them.
`GerberLayer::bounding_box()` can include them, so that things like board outlines are visible when fitting a layer in a view.

The image supports dark/clear polarity (LP), exposure in macros, and holes in all standard apertures.

## Finding objects

Use `GerberLayer::objects_at()` to find out which gerber commands drew or cleared a position on the film, e.g. to debug a
gerber file. The last object that was drawn is returned first, and the search can be filtered:

```rust
let position = renderer.screen_to_gerber_coordinates(cursor_position)?;

// everything
layer.objects_at(position, ObjectKinds::ALL, PolarityFilter::All, HitTest::EXACT);
// flashes and regions which cleared the position
layer.objects_at(position, ObjectKinds::FLASHES | ObjectKinds::REGIONS, PolarityFilter::Clear, HitTest::EXACT);
// everything, including thin lines and zero-size objects that are up to 3 points away
let hit_test = HitTest {
    minimum_width: renderer.points_to_gerber_units(6.0)?,
    include_zero_size: true,
};
layer.objects_at(position, ObjectKinds::ALL, PolarityFilter::All, hit_test);
```

Each `GerberObject` provides its command, aperture, position, etc. Use `GerberRenderer::paint_object()` to highlight one, or
`GerberObject::image()` to get the area it affects.

## Status

Renders many gerbers files, but not all gerber commands and features are supported yet, see below.  The MakerPnP project
is currently the driving force for upcoming changes.

Current features are likely sufficient for viewing most modern PCB gerber files, the macro support is a key feature.

The list of supported features will be improved as developer time permits, if you'd like to contribute, please see the
[contributing](#Contributing) section below.

### Supported gerber features

| Supported | Feature                              | Notes                               |
|------------|---------------------------------------|---------------------------------------------------------------|
| ✅         | Plot/Move/Flash (D01/D02/D03)        |                                     |
| ✅         | Regions                              |                                     |
| ✅         | Aperture macros (AM)                 |                                     |
| ✅         | Macro variables                      |                                     |
| ✅         | Macro expressions                    |                                     |
| ✅         | Vector Line primitive                |                                     |
| ✅         | Center Line primitive                |                                     |
| ✅         | Obround primitive                    |                                     |
| ✅         | Rectangle primitive                  |                                     |
| ✅         | Circle primitive                     |                                     |
| ✅         | Concave and convex polygon primitive |                                     |
| ✅         | Outline primitive                    |                                     |
| ✅         | Thermal primitive                    |                                     |
| ✅         | Moiré primitive                      | Deprecated since 2021               |
| ✅         | Linear plotting (G01)                |                                     |
| ✅         | Circle apertures with holes          |                                     |
| ✅         | Circular plotting (G02/G03)          |                                     |
| ✅         | Plotting with rectangle apertures    | Deprecated since 2020               |
| ✅         | Step-repeat blocks (SR)              |                                     |
| ✅         | Block aperture (AB)                  | Including nesting                   |
| ✅         | Mirroring/Rotation/Scaling (LM/LR/LS) |                                    |
| ✅         | Polarity (LP)                        | Dark and clear                      |
| ✅         | Exposure                             | Holes in macros are transparent     |

### Other UI/Rendering features

| Supported | Feature                                    |
|-----------|--------------------------------------------|
| ✅         | Rotation of layer with user-defined origin |
| ✅         | Mirroring of layer                         |
| ✅         | X/Y Offset of layer                        |
| ✅         | Contours of the final image                |
| ✅         | Minimum width for thin lines               |
| ✅         | Showing zero-size objects (optional)       |
| ✅         | Finding and highlighting objects           |

### Unsupported deprecated features

| Supported | Feature                        | Notes                 |
|-----------|--------------------------------|-----------------------|
| ❌         | Single quadrant arc mode (G74) | Deprecated since 2021 |
| ❌         | Image polarity (IP)            | Deprecated since 2013 |
| ❌         | Image rotation (IR)            | Deprecated since 2012 |
| ❌         | Load name (LN)                 | Deprecated since 2013 |
| ❌         | Mirror image (MI)              | Deprecated since 2012 |
| ❌         | Offset (OF)                    | Deprecated since 2012 |
| ❌         | Scale factor (SF)              | Deprecated since 2012 |

### Other rendering limitations

* The final image is triangulated the first time it's rendered, which can take a while for large files. Use
  `GerberLayer::prepare_for_rendering` to avoid blocking the UI, e.g. by creating the layer in another thread.

## Cargo Features

* `egui` Adds rendering support using egui.
* `parser` Adds the gerber parser as a re-export. This is helpful so you can depend just on this crate and ensures there
  are no version mismatches between the gerber types, gerber parser and gerber rendering.
* `types` Adds the gerber types as a re-export.  See above.

For the default features, see the [`Cargo.toml`](Cargo.toml)

## Benchmarks

* `load_benchmark` - Creating a `GerberLayer` from gerber commands, excluding parsing.
* `first_frame_benchmark` - Drawing a layer for the first time using egui, excluding loading and the GPU.

Save a baseline before making changes, then compare against it afterwards:

```
cargo bench --bench load_benchmark --bench first_frame_benchmark -- --save-baseline before
cargo bench --bench load_benchmark --bench first_frame_benchmark -- --baseline before
```

To also use your own gerber files, set `GERBER_BENCH_FILES` to a list of files and/or directories containing `*.gbr` files,
using the same separator as `PATH`. Append a filter, e.g. `copper_pour`, to only run some of the benchmarks.

## Background

Uses `gerber-types` for specification of the gerber commands.

Gerber types can be programatically defined, or gerber files can be imported with the `gerber-parser`

This crate is used as core component of the [MakerPnP](https://github.com/MakerPnP/makerpnp) project, here's a screenshot from the MakerPnP gerber viewer showing multi-layer rendering:

[<img src="assets/makerpnp_gerber_viewer/screenshots/gerber_viewer_2025-05-01_221636.png" width="800" alt="GerberViewer">](assets/makerpnp_gerber_viewer/screenshots/gerber_viewer_2025-05-01_221636.png)

## Feedback

If you have gerber files and have rendering issues, please create an issue with screenshots and a gerber file.  If
you're able to create a gerber file with just the elements that have issues that would be preferred.

## Contributing

Use the github issue tracker and pull-requests.  If you're embarking on a large change it's usually a good idea to
open an issue first to state your intention, for bug fixes and small changes just open a PR.

## Related crates

### Gerber Types

A rust crate for definition of gerber types in test.

Crates.io: https://crates.io/crates/gerber-types
Github: https://github.com/MakerPnP/gerber-types

### Gerber Parser

A rust crate for parsing gerber files that uses this crate as a dependency:

Crates.io: https://crates.io/crates/gerber-parser
Github: https://github.com/MakerPnP/gerber-parser

## Related projects

For a list of other projects that use this crate you can check the github 'dependents' page.

https://github.com/MakerPnP/gerber-types/network/dependents

## Authors

* Dominic Clifton - Original author and maintainer. (https://ko-fi.com/dominicclifton)

## Contact / Community

See the github issue tracker or join the [MakerPnP discord server](https://discord.gg/ffwj5rKZuf).

## License

Available under APACHE *or* MIT licenses, the same as the gerber-types crate.

* [APACHE](LICENSE-APACHE)
* [MIT](LICENSE-MIT)

<!-- Badges -->

[build-status]: https://github.com/makerpnp/gerber-viewer/actions/workflows/ci.yml
[build-status-badge]: https://github.com/makerpnp/gerber-viewer/workflows/CI/badge.svg
[crates-io]: https://crates.io/crates/gerber-viewer
[crates-io-badge]: https://img.shields.io/crates/v/gerber-viewer.svg
[discord]: https://discord.gg/ffwj5rKZuf
[discord-badge]: https://img.shields.io/discord/1255867192503832688?label=MakerPnP%20discord&color=%2332c955 
