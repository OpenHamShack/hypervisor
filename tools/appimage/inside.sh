#!/bin/bash
# The half of tools/appimage/build.sh that runs inside the old-userland
# container: install the toolchain, build ohs-emulator from the source tarball
# at /in/src.tar, and leave the stripped binary and a linking survey in /out.
# Run only by build.sh, which decides the image, mounts and limits.
#
# The source is unpacked to /build inside the container, never bind-mounted
# from the host, so the only paths the compiler ever sees are /build, /cargo
# and /rustup; --remap-path-prefix then rewrites even those, so a panic
# message names "./apps/emulator/src/..." and not where anyone's checkout was.
set -euo pipefail

# The pinned rustup-init (a bootstrapper only; the toolchain it fetches is
# rust-toolchain.toml's). Its sha256 is the one static.rust-lang.org
# publishes beside it.
RUSTUP_VERSION=1.29.4
RUSTUP_SHA256=dd881cd289f588cae10e098b675fe77e2dc66cba7246a2ef2381f33a0f363c13

export DEBIAN_FRONTEND=noninteractive
# Packages from snapshot.debian.org at the image's own date (the image ships
# those lines, commented out), not deb.debian.org: bullseye is past its LTS
# and the live mirror is already dropping its security pool (404s, December
# 2026), and a snapshot never changes, so the same image digest always gets
# the same compiler and headers. Valid-Until is off because a snapshot's
# Release file has, by design, expired.
sed -i -e '/^deb /d' -e 's/^# *deb /deb /' /etc/apt/sources.list
echo 'Acquire::Check-Valid-Until "false";' >/etc/apt/apt.conf.d/99snapshot
# pkg-config and libasound2-dev are the only system libraries the build
# links: cpal's ALSA backend (alsa-sys). Everything graphical - X11,
# Wayland, xkbcommon, EGL/GL - is opened at run time by name (x11-dl,
# wayland-sys's dlopen, xkbcommon-dl, glutin), so it needs no -dev package
# here and leaves no NEEDED entry in the binary.
apt-get update -qq
apt-get install -y -qq --no-install-recommends \
    ca-certificates curl gcc libc6-dev pkg-config libasound2-dev binutils >/dev/null

export RUSTUP_HOME=/rustup CARGO_HOME=/cargo PATH=/cargo/bin:$PATH
mkdir -p /build
tar -C /build -xf /in/src.tar
cd /build
# The toolchain the rest of the tree is pinned to, so this binary is built by
# the same compiler as every other build of it. Its host tools need only
# glibc 2.17, well under the container's, so the pin costs nothing here.
toolchain=$(sed -n 's/^channel *= *"\(.*\)"/\1/p' rust-toolchain.toml)
if ! [ -x /cargo/bin/rustup ]; then
    curl -sSfo /tmp/rustup-init \
        "https://static.rust-lang.org/rustup/archive/$RUSTUP_VERSION/x86_64-unknown-linux-gnu/rustup-init"
    echo "$RUSTUP_SHA256  /tmp/rustup-init" | sha256sum -c --quiet
    chmod +x /tmp/rustup-init
    /tmp/rustup-init -y -q --no-modify-path --profile minimal --default-toolchain none
fi
# RUSTUP_TOOLCHAIN overrides rust-toolchain.toml's targets and components
# (a bare-metal aarch64 target and llvm-tools for the board images), which
# this build has no use for: the same rustc, minimal profile only.
export RUSTUP_TOOLCHAIN=$toolchain
rustup toolchain install --no-self-update --profile minimal "$toolchain"

export RUSTFLAGS="--remap-path-prefix=/build=. --remap-path-prefix=/cargo/registry/src=crates --remap-path-prefix=/cargo=cargo --remap-path-prefix=/target=target"
export CARGO_TARGET_DIR=/target
cargo build --locked --release -q -p emulator
strip -o /out/ohs-emulator /target/release/ohs-emulator

{
    echo "built in: $(. /etc/os-release && echo "$PRETTY_NAME"), $(ldd --version | head -1)"
    echo "rustc: $(rustc --version)"
    echo "--- NEEDED (readelf -d)"
    readelf -d /out/ohs-emulator | sed -n 's/.*(NEEDED).*\[\(.*\)\]/\1/p'
    echo "--- ldd"
    ldd /out/ohs-emulator
    echo "--- libraries opened by name at run time (strings)"
    strings /out/ohs-emulator | grep -oE 'lib[A-Za-z0-9_+-]+\.so(\.[0-9]+)*' | sort -u
} >/out/survey.txt
