# QuickLookStep

Preview STEP, 3MF, and saved FreeCAD models on Apple Silicon Macs using Finder’s Quick Look panel, Finder thumbnails, or the standalone viewer. Select a model and press the spacebar in Finder. Drag another file into the app window to replace the open model.

QuickLookStep 1.6.1 uses the Rust STEPfast core, Open CASCADE Technology 7.8.1, and SceneKit. STEPfast reads supported geometry and colors, and uses OCCT to tessellate more general boundary representations. The FreeCAD reader displays saved shapes. A preview can report partial geometry or approximate appearance. Bitmap textures, PMI annotations, and FreeCAD feature recomputation are outside the viewer’s current coverage.

## Install

The app requires Apple Silicon and declares macOS 14.6 as its minimum deployment target. Install from the [QuickLookStep releases](https://github.com/johnboiles/quick-look-step/releases) or with Homebrew.

```sh
brew install --cask johnboiles/tap/quicklookstep
```

Open QuickLookStep once to register the extensions. If Finder previews or thumbnails are disabled, enable both QuickLookStep extensions in System Settings. On Sonoma, look under Privacy & Security → Extensions → Quick Look. On newer systems, look under General → Login Items & Extensions.

## Build and test

Use an Apple Silicon Mac with full Xcode selected, Rust 1.88 or newer, Python 3.11 or newer, CMake, and Ninja. Start in the repository root and use a checkout path without commas. The initial build downloads the pinned OCCT 7.8.1 archive and the locked Rust dependencies. The native build verifies the archive, applies the checked-in AP242 patch, and compiles the static OCCT toolkits with up to two jobs.

```sh
make test app
```

The tests exercise the C interface through authored STEP, 3MF, and FCStd fixtures, including saved-shape placement, per-vertex colors, unsupported features, and partial previews. The unsigned development app is written to `build/Build/Products/Release/QuickLookStep.app`.

To reuse a locally built provider, supply its absolute path. This skips the OCCT compilation and runs the same Rust tests and app build.

```sh
make test app STEPFAST_BRIDGE=/absolute/path/to/libstepfast_occt.dylib
```

For the corresponding OCCT sources and instructions for relinking the distributed native provider, download `stepfast-fresh-fcstd-source-relink.tar.gz` from the [1.6.1 release](https://github.com/johnboiles/quick-look-step/releases/tag/release/v1.6.1). The kit includes the official OCCT source archive, our patch, bridge source, compiled static libraries, headers, license notices, and `REBUILD.txt`.

## Licenses

QuickLookStep and STEPfast use the MIT license. The native provider includes OCCT under LGPL 2.1 with the [Open CASCADE exception](vendor/stepfast/patches/occt-7.8.1/ap242-invisible-item/OCCT_LGPL_EXCEPTION.txt). Bundled dependency notices accompany the app. [Third-party notices](QuickLookStep/QuickLookStep/STEPfast-ThirdPartyNotices.txt)
