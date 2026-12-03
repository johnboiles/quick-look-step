# macOS Apple Silicon build. Override STEPFAST_BRIDGE to reuse a built provider.
CORE := vendor/stepfast
NATIVE := $(CORE)/third_party/occt-static
PATCH := $(CORE)/patches/occt-7.8.1/ap242-invisible-item
STEPFAST_BRIDGE ?= $(abspath $(NATIVE)/libstepfast_occt.dylib)
export STEPFAST_PREBUILT_OCCT_BRIDGE := $(abspath $(STEPFAST_BRIDGE))
export QUICKISH_FCSTD_TEST_PROVIDER := $(STEPFAST_PREBUILT_OCCT_BRIDGE)
export SDKROOT := $(shell xcrun --sdk macosx --show-sdk-path)
export MACOSX_DEPLOYMENT_TARGET := 14.6
CARGO_TARGET_DIR ?= target
export CARGO_TARGET_DIR
export CMAKE_POLICY_VERSION_MINIMUM := 3.5

.DEFAULT_GOAL := app
.PHONY: app ffi test

$(CORE)/third_party/patch-applied.json: $(PATCH)/manifest.json $(PATCH)/select.patch
	python3 $(CORE)/tools/setup_occt.py
	python3 $(CORE)/tools/apply_occt_patches.py apply \
	  --source $(CORE)/third_party/OCCT-7_8_1 \
	  --archive $(CORE)/third_party/occt-7.8.1.tar.gz --report "$@"

$(abspath $(NATIVE)/libstepfast_occt.dylib): $(CORE)/third_party/patch-applied.json $(CORE)/native/stepfast.cpp $(CORE)/native/stepfast.h $(CORE)/tools/build_occt_static.sh
	bash $(CORE)/tools/build_occt_static.sh configure
	bash $(CORE)/tools/build_occt_static.sh build
	bash $(CORE)/tools/build_occt_static.sh link

ffi: $(STEPFAST_BRIDGE)
	cargo build --locked --release -p stepfast_ffi
	cp "$(CARGO_TARGET_DIR)/release/libstepfast_ffi.a" QuickLookStep/libstepfast_ffi.a
	cp "$(STEPFAST_PREBUILT_OCCT_BRIDGE)" QuickLookStep/libstepfast_occt.dylib

test: $(STEPFAST_BRIDGE)
	cargo test --locked --release -p stepfast_ffi --tests -- --include-ignored

app: ffi
	xcodebuild -project QuickLookStep/QuickLookStep.xcodeproj -scheme QuickLookStep \
	  -configuration Release -destination 'generic/platform=macOS' \
	  -derivedDataPath build ARCHS=arm64 CODE_SIGNING_ALLOWED=NO build
