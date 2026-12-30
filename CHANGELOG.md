# Changelog

This project follows semantic versioning.

Possible log types:

- `[added]` for new features.
- `[changed]` for changes in existing functionality.
- `[deprecated]` for once-stable features removed in upcoming releases.
- `[removed]` for deprecated features removed in this release.
- `[fixed]` for any bug fixes.
- `[security]` to invite users to upgrade in case of vulnerabilities.

### Unreleased

- [added] Added `GerberImage`, the final image of a layer, with polarity (LP) and macro exposure taken into account. See
  `GerberLayer::image`.
- [added] Added `GerberLayer::prepare_for_rendering`, so that the UI isn't blocked when a layer is first rendered.
- [added] Added `GerberLayer::with_image_options`, to specify the tolerance used when curves are converted to lines.
- [added] Support for object mirroring, rotation and scaling (LM, LR, LS).
- [added] Support for draws and arcs with rectangle apertures (deprecated).
- [added] Support for thermal macro primitives.
- [added] Support for the deprecated moiré macro primitive.
- [added] Find the gerber commands that drew or cleared a position, using `GerberLayer::objects_at`. Can be filtered by the
  kind of object and by polarity, and `HitTest` can make thin lines easier to find. See `GerberObject` for the available
  information.
- [added] Added `GerberRenderer::paint_object`, to highlight an object.
- [added] Added `GerberRenderer::screen_to_gerber_coordinates` and `GerberRenderer::points_to_gerber_units`.
- [added] Added `RenderConfiguration::show_contours`, to draw the contours of the final image instead of filling it.
- [added] Added `RenderConfiguration::minimum_width`, areas that are thinner than this are drawn using this width, so that
  they remain visible regardless of the zoom level. The default is 1 point.
- [added] Added `GerberLayer::zero_size_objects`, `GerberObject::is_zero_size` and `GerberObject::path`, for renderers that
  need to show objects which are drawn using a zero-size aperture. They're not part of the image.
- [added] Added `RenderConfiguration::show_zero_size_objects`, to show objects which are drawn using a zero-size aperture.
  Off by default, since they're not part of the image.
- [changed] `GerberRenderer` now draws the final image, so clear objects and macro exposure are rendered correctly.
- [changed] `GerberLayer::bounding_box` and `GerberLayer::try_bounding_box` exclude areas that have been cleared, and have a
  new `BoundingBoxMode` parameter to specify if zero-size objects are included.
- [fixed] `ViewState::fit_view` no longer results in an unusable scale when the bounding box is empty, or has no size.
- [changed] Update `gerber_parser`, which now supports files that don't have one command per line, single digit G-codes,
  unicode escapes, macros with a single letter name and more of the deprecated macro primitives. This is a breaking change
  for users of the re-exported crate, since `GerberParserErrorWithContext::line` is replaced by `context`.
- [removed] The debug options in `RenderConfiguration`: `use_unique_shape_colors`, `use_shape_numbering`,
  `use_vertex_numbering` and `use_shape_bboxes`. Find and highlight objects instead.
- [removed] The `profile-renderables` cargo feature, since individual primitives are no longer rendered.
- [removed] `GerberPolygon` and `PolygonGeometry`, which were only used internally.
- [fixed] Center-line macro primitives are now rotated around the macro origin, as per the spec, instead of their center.
- [fixed] Arcs in regions are no longer replaced with a straight line.
- [fixed] Step-repeat blocks and block apertures now use the graphics state from when they were defined.

### v0.9.0 (2026-12-28)

- [changed] Support egui 0.37.0
- [changed] Bump other dependencies.

### v0.8.0 (2026-08-27)

- [changed] Support egui 0.36.0
- [changed] Bump other dependencies.

### v0.7.0 (2026-06-29)

- [changed] Support egui 0.35.0

### v0.6.1 (2026-06-23)

- [fixed] Fix mouse wheen zooming caused by an egui 0.34.0 removal of `raw_scroll_delta`.

### v0.6.0 (2026-06-22)

- [changed] Support egui 0.34.0

### v0.5.0 (2025-12-19)

- [changed] Change the `GerberViewer` API (Migration: use `new` instead of `default`, just move some of the arguments from `paint_layer` to `new`)
- [added] Added `gerber_to_screen_coordinates`. This allows you to draw on top or below the layer at the correct screen coordinates.
  The original use-case of this is to allow panel-unit numbers to be drawn on top of a panel outline gerber.
- [changed] Bump gerber-parser, gerber-types, egui and other dependencies.

### v0.4.4 (2025-07-25)

- [changed] Handle viewport relocation.
- [changed] Demo app now shows one window for each file.
- [changed] Bump gerber-parser.
- [added] Added feature that allows the user to edit the source for each demo and see the changes.

### v0.4.3 (2025-07-21)

- [fixed] Fix missing scale from circles.
- [fixed] Fix incorrect scaling on axis-aligned rectangles when an offset was used. 

### v0.4.2 (2025-07-21)

- [fixed] Fix not applying transform to axis-aligned rectangles. 

### v0.4.1 (2025-07-17)

- [changed] Add support for unclosed regions, as found in some EasyEDA generated files. SPEC-ISSUE: closed-vs-unclosed-regions
- [changed] Using rust 2024 edition.

### v0.4.0 (2025-07-14)

- [changed] Support egui 0.32.0
- [changed] Minimum rust version is now 1.85.0.

### v0.3.0 (2025-07-11)

- [changed] Bump gerber-types and gerber-parser.

### v0.2.0 (2025-07-10)

- [added] Support for legacy/deprecated gerber commands: MI, SF, OF, IR, and AS.
  This is a breaking change because you must use the `GerberLayer::image_transform` method.
  Refer to the commit that updated `demo/src/main.rs` and make the corresponding changes to your app.
- [changed] bumped gerber-types and gerber-parser dependencies, the former added new types which may result
  in compilation errors due to additional enum variants.

### v0.1.0 (2025-06-30)

Initial release.
