#!/usr/bin/env bash
#
# Build the macOS (Apple Silicon) desktop binary and the PC emulator app, and
# package them as the release assets. Run this ON a Mac: GitHub-hosted macOS runners are not available to the
# project's organization, so the Linux and Windows assets come from CI
# (.github/workflows/release.yml) and the macOS asset is produced here.
#
#   ./tools/mac-release.sh v0.1.0            # build + package (writes the .tar.gz)
#   ./tools/mac-release.sh v0.1.0 --upload   # also upload it to the GitHub Release
#
# It builds from a fresh clone of the tag so the asset matches the published
# source exactly. Requires git and Xcode's command-line tools; installs rustup
# and the pinned toolchain on first use. --upload additionally needs an
# authenticated `gh` with write access to the release.

set -euo pipefail

TAG="${1:?usage: mac-release.sh <tag> [--upload]}"
UPLOAD="${2:-}"
REPO="OpenHamShack/hypervisor"
TARGET="aarch64-apple-darwin"
ASSET="OpenHamShack-hypervisor-${TAG}-${TARGET}.tar.gz"
EMU_ASSET="OpenHamShack-emulator-${TAG}-${TARGET}.zip"

export DEVELOPER_DIR="${DEVELOPER_DIR:-/Applications/Xcode.app/Contents/Developer}"
export PATH="$HOME/.cargo/bin:$PATH"

if ! command -v rustup >/dev/null 2>&1; then
  echo ">> installing rustup (first run)"
  curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal --default-toolchain none
  export PATH="$HOME/.cargo/bin:$PATH"
fi

OUTDIR="$PWD"
WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

echo ">> cloning $REPO @ $TAG"
git clone --quiet --depth 1 --branch "$TAG" "https://github.com/${REPO}" "$WORK/src"

echo ">> building (rust-toolchain.toml pins the compiler)"
# Keep the operator's home path out of the binary. Two sources bake it in:
#  - rustc stamps registry crate paths (~/.cargo/registry/...) into panic
#    strings; --remap-path-prefix rewrites those.
#  - the app bakes CARGO_MANIFEST_DIR (an env! expansion remap does NOT touch)
#    as its default tools root; building under $WORK (a mktemp dir, no username)
#    keeps that clean on its own.
export RUSTFLAGS="--remap-path-prefix=$HOME=/build ${RUSTFLAGS:-}"
( cd "$WORK/src/desktop" && rustup show && cargo build --release --locked -p icom-hv-desktop )
( cd "$WORK/src" && cargo build --release --locked -p emulator )

# Guard: refuse to ship a binary that still carries a home path.
for bin in "$WORK/src/desktop/target/release/icom-hv-desktop" "$WORK/src/target/release/ohs-emulator"; do
  if strings -a "$bin" | grep -aqE "/Users/|/home/[a-z]"; then
    echo "ERROR: build-host path leaked into $bin; not packaging." >&2
    strings -a "$bin" | grep -aE "/Users/|/home/[a-z]" | sort -u >&2
    exit 1
  fi
done

echo ">> packaging $ASSET"
cd "$WORK/src"
cp desktop/target/release/icom-hv-desktop icom-hv-desktop
file icom-hv-desktop
tar czf "$OLDPWD/$ASSET" icom-hv-desktop README.md LICENSE ATTRIBUTION.md DISCLAIMER.md
cd "$OLDPWD"
shasum -a 256 "$ASSET"
ls -l "$ASSET"

# The emulator ships as an .app so it opens from Finder like any Mac app.
# Ad-hoc signed only (Apple Silicon will not run an unsigned binary at all);
# not notarised, so Gatekeeper still asks on first launch (README).
echo ">> packaging $EMU_ASSET"
APP="$WORK/emu/OHS Emulator.app"
mkdir -p "$APP/Contents/MacOS"
cp "$WORK/src/target/release/ohs-emulator" "$APP/Contents/MacOS/"
VERSION="${TAG#v}"
cat > "$APP/Contents/Info.plist" <<PLIST
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
<key>CFBundleExecutable</key><string>ohs-emulator</string>
<key>CFBundleIdentifier</key><string>com.openhamshack.emulator</string>
<key>CFBundleName</key><string>OHS Emulator</string>
<key>CFBundlePackageType</key><string>APPL</string>
<key>CFBundleShortVersionString</key><string>${VERSION}</string>
<key>CFBundleVersion</key><string>${VERSION}</string>
<key>LSMinimumSystemVersion</key><string>11.0</string>
<key>NSHighResolutionCapable</key><true/>
</dict></plist>
PLIST
codesign -s - --force "$APP"
cp "$WORK/src/apps/emulator/README.md" "$WORK/emu/EMULATOR.md"
cp "$WORK/src/README.md" "$WORK/src/LICENSE" "$WORK/src/ATTRIBUTION.md" "$WORK/src/DISCLAIMER.md" "$WORK/emu/"
( cd "$WORK/emu" && ditto -c -k --sequesterRsrc . "$OUTDIR/$EMU_ASSET" )
shasum -a 256 "$EMU_ASSET"
ls -l "$EMU_ASSET"

if [ "$UPLOAD" = "--upload" ]; then
  echo ">> uploading to the $TAG release"
  gh release upload "$TAG" "$ASSET" "$EMU_ASSET" --repo "$REPO" --clobber
  echo ">> done: attached $ASSET and $EMU_ASSET to $TAG"
else
  echo ">> built $ASSET and $EMU_ASSET (re-run with --upload to attach them to the release)"
fi
