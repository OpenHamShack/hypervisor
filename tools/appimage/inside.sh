#!/bin/bash
# The half of tools/appimage/build.sh that runs inside the old-userland
# container: install the toolchain, build ohs-emulator from the source tarball
# at /in/src.tar, and leave the stripped binary and a linking survey in /out.
# Run only by build.sh, which decides the image, mounts, limits and $RUST_TARGET.
#
# The source is unpacked to /build inside the container, never bind-mounted
# from the host, so the only paths the compiler ever sees are /build, /cargo
# and /rustup; --remap-path-prefix then rewrites even those, so a panic
# message names "./apps/emulator/src/..." and not where anyone's checkout was.
#
# Cross or native is decided by comparing $RUST_TARGET with this
# container's own architecture, not assumed: build.sh always asks for a
# debian:bullseye image of the host's own architecture (podman/docker
# resolve that tag to whichever arch the daemon is), so this script runs
# natively on an aarch64 host or runner (GitHub's ubuntu-24.04-arm, say)
# and only cross-compiles when asked for an architecture other than its
# own - on x86_64 for aarch64, Debian's multiarch gives us that target's
# ALSA headers and the cross linker without needing qemu-user to execute
# a single instruction of the other architecture's code.
set -euo pipefail

target=${RUST_TARGET:-x86_64-unknown-linux-gnu}
case $(uname -m) in
x86_64) host_target=x86_64-unknown-linux-gnu ;;
aarch64) host_target=aarch64-unknown-linux-gnu ;;
*) echo "inside.sh: unsupported container architecture $(uname -m)" >&2; exit 1 ;;
esac
cross=0
[ "$target" != "$host_target" ] && cross=1

# The pinned rustup-init (a bootstrapper only; the toolchain it fetches is
# rust-toolchain.toml's). Its sha256 is the one static.rust-lang.org
# publishes beside it (rustup-init.sha256), one per host architecture -
# this is the bootstrapper for the container's own arch, not $target's.
RUSTUP_VERSION=1.29.4
RUSTUP_SHA256_X86_64=dd881cd289f588cae10e098b675fe77e2dc66cba7246a2ef2381f33a0f363c13
RUSTUP_SHA256_AARCH64=62688ed6e38d7331725d3d7d6029811188350be85d74f07f6edf22929a8a9125
case $host_target in
x86_64-unknown-linux-gnu) RUSTUP_SHA256=$RUSTUP_SHA256_X86_64 ;;
aarch64-unknown-linux-gnu) RUSTUP_SHA256=$RUSTUP_SHA256_AARCH64 ;;
esac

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
#
# Cross-compiling (target != this container's own architecture) adds
# Debian's multiarch: the arm64 libasound2-dev package puts the aarch64
# ALSA headers and .so symlink next to the amd64 ones (same paths, foreign
# arch), and gcc-aarch64-linux-gnu is the cross compiler and linker. Both
# come from the same snapshot as everything else, so they are exactly as
# reproducible as the native build.
dpkg --add-architecture arm64 2>/dev/null || true
apt-get update -qq
apt-get install -y -qq --no-install-recommends \
    ca-certificates curl gcc libc6-dev pkg-config libasound2-dev binutils >/dev/null
if [ "$cross" = 1 ]; then
    apt-get install -y -qq --no-install-recommends \
        gcc-aarch64-linux-gnu libc6-dev-arm64-cross "libasound2-dev:arm64" >/dev/null
fi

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
# this build has no use for: the same rustc, minimal profile only. The
# host's own target always comes with rustc; a cross target (the glibc
# one, not rust-toolchain.toml's bare-metal one above) is added on top.
export RUSTUP_TOOLCHAIN=$toolchain
rustup toolchain install --no-self-update --profile minimal "$toolchain"
[ "$cross" = 1 ] && rustup target add --toolchain "$toolchain" "$target"

export RUSTFLAGS="--remap-path-prefix=/build=. --remap-path-prefix=/cargo/registry/src=crates --remap-path-prefix=/cargo=cargo --remap-path-prefix=/target=target"
export CARGO_TARGET_DIR=/target
if [ "$cross" = 1 ]; then
    # gcc's target triple has no vendor field; Debian's cross packages name
    # the compiler and pkg-config's search paths that way regardless.
    gnu_triple=$(echo "$target" | sed 's/-unknown-/-/')
    export CARGO_TARGET_AARCH64_UNKNOWN_LINUX_GNU_LINKER="$gnu_triple-gcc"
    export CC_aarch64_unknown_linux_gnu="$gnu_triple-gcc"
    export AR_aarch64_unknown_linux_gnu="$gnu_triple-ar"
    # alsa-sys asks pkg-config for the target's libasound, not the host's.
    export PKG_CONFIG_ALLOW_CROSS=1
    export PKG_CONFIG_PATH="/usr/lib/$gnu_triple/pkgconfig"
    export PKG_CONFIG_LIBDIR="/usr/lib/$gnu_triple/pkgconfig"
fi
cargo build --locked --release -q -p emulator --target "$target"
built=/target/$target/release/ohs-emulator
if [ "$cross" = 1 ]; then
    "$gnu_triple-strip" -o /out/ohs-emulator "$built"
else
    strip -o /out/ohs-emulator "$built"
fi

{
    echo "built in: $(. /etc/os-release && echo "$PRETTY_NAME"), $(ldd --version | head -1)"
    echo "rustc: $(rustc --version)"
    echo "target: $target"
    echo "--- NEEDED (readelf -d)"
    readelf -d /out/ohs-emulator | sed -n 's/.*(NEEDED).*\[\(.*\)\]/\1/p'
    if [ "$cross" = 0 ]; then
        echo "--- ldd"
        ldd /out/ohs-emulator
    fi
    echo "--- libraries opened by name at run time (strings)"
    strings /out/ohs-emulator | grep -oE 'lib[A-Za-z0-9_+-]+\.so(\.[0-9]+)*' | sort -u
} >/out/survey.txt
