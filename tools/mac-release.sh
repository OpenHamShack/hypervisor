#!/usr/bin/env bash
#
# Build the macOS (Apple Silicon) desktop binary and package it as the release
# asset. Run this ON a Mac: GitHub-hosted macOS runners are not available to the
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

export DEVELOPER_DIR="${DEVELOPER_DIR:-/Applications/Xcode.app/Contents/Developer}"
export PATH="$HOME/.cargo/bin:$PATH"

if ! command -v rustup >/dev/null 2>&1; then
  echo ">> installing rustup (first run)"
  curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal --default-toolchain none
  export PATH="$HOME/.cargo/bin:$PATH"
fi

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

# Guard: refuse to ship a binary that still carries a home path.
if strings -a "$WORK/src/desktop/target/release/icom-hv-desktop" | grep -aqE "/Users/|/home/[a-z]"; then
  echo "ERROR: build-host path leaked into the binary; not packaging." >&2
  strings -a "$WORK/src/desktop/target/release/icom-hv-desktop" | grep -aE "/Users/|/home/[a-z]" | sort -u >&2
  exit 1
fi

echo ">> packaging $ASSET"
cd "$WORK/src"
cp desktop/target/release/icom-hv-desktop icom-hv-desktop
file icom-hv-desktop
tar czf "$OLDPWD/$ASSET" icom-hv-desktop README.md LICENSE ATTRIBUTION.md DISCLAIMER.md
cd "$OLDPWD"
shasum -a 256 "$ASSET"
ls -l "$ASSET"

if [ "$UPLOAD" = "--upload" ]; then
  echo ">> uploading to the $TAG release"
  gh release upload "$TAG" "$ASSET" --repo "$REPO" --clobber
  echo ">> done: attached $ASSET to $TAG"
else
  echo ">> built $ASSET (re-run with --upload to attach it to the release)"
fi
