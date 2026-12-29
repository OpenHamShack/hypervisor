#!/bin/bash
# Build the PC emulator (apps/emulator) for Linux as one AppImage that runs on
# ordinary distributions, not only new ones:
#
#   tools/appimage/build.sh [OUTDIR]        (default target/appimage)
#
# Writes OUTDIR/ohs-emulator-<version>-x86_64.AppImage. Needs podman or
# docker (CONTAINER=docker to choose), curl, python3, binutils and git; no
# Rust on the host. Scratch - caches, the downloaded tools, the AppDir - goes
# in APPIMAGE_WORK (default target/appimage-work, which git ignores); a few
# GB once the cargo caches fill, so point it at a roomy disk if target/ is not.
#
# Why a container. A binary needs the newest glibc symbol version it was
# linked against, so the old tarball built on Ubuntu 24.04 needed glibc 2.39
# and failed on Ubuntu 22.04, Mint 21 and Debian 12. Built against Debian 11's
# glibc 2.31 it references nothing newer, and glibc keeps old symbol versions
# for ever, so the one binary runs on Debian 11, Ubuntu 22.04 and everything
# since. Debian 11 (bullseye) is the oldest userland the pinned toolchain and
# eframe/winit/cpal build on without patching (their only build-time system
# library is ALSA's), and it is the floor this release line set. The last step
# below refuses any binary that has crept above GLIBC_FLOOR, so a dependency
# that starts calling a newer glibc function fails the build rather than a
# user's first launch.
#
# Bullseye's LTS ended in August 2026, so inside.sh installs its packages
# from snapshot.debian.org at the pinned image's date, which never changes.
#
# Memory: the container is capped with --memory (cargo's LTO link peaks at a
# few GB). A host-side `systemd-run --scope` would not help - rootless podman
# starts the container under conmon in a cgroup of its own - and the minimal
# image has no systemd inside, so podman's own limit is the one that bites.
set -euo pipefail

root=$(cd "$(dirname "$0")/../.." && pwd)
out=$(mkdir -p "${1:-$root/target/appimage}" && cd "${1:-$root/target/appimage}" && pwd)
work=${APPIMAGE_WORK:-$root/target/appimage-work}
engine=${CONTAINER:-$(command -v podman >/dev/null && echo podman || echo docker)}
mkdir -p "$work/tools" "$work/cache/cargo" "$work/cache/rustup" "$work/cache/target" "$work/bin"

IMAGE=docker.io/library/debian:bullseye@sha256:c0a2ad73611131275b0e9a2e7544cfe3725f4268d4085d8c6f61fdd55aef7917
GLIBC_FLOOR=2.31

# appimagetool packs the AppDir; the runtime is the small ELF it puts in
# front of the squashfs, the only part of either that ships. AppImageKit,
# which used to provide both, is marked obsolete upstream; its successors are
# AppImage/appimagetool and AppImage/type2-runtime. The type-2 runtime is
# static (musl, libfuse 3 inside), so unlike AppImageKit's it needs no
# libfuse2 on the user's machine. appimagetool would otherwise download the
# runtime itself, unpinned, on every build; --runtime-file stops that. The
# sha256s are the digests GitHub publishes for these release assets.
TOOL_URL=https://github.com/AppImage/appimagetool/releases/download/1.9.1/appimagetool-x86_64.AppImage
TOOL_SHA256=ed4ce84f0d9caff66f50bcca6ff6f35aae54ce8135408b3fa33abfc3cb384eb0
RUNTIME_URL=https://github.com/AppImage/type2-runtime/releases/download/20251108/runtime-x86_64
RUNTIME_SHA256=2fca8b443c92510f1483a883f60061ad09b46b978b2631c807cd873a47ec260d

fetch() {  # url sha256 file
    if ! echo "$2  $3" | sha256sum -c --quiet >/dev/null 2>&1; then
        curl -sSfLo "$3.part" "$1"
        echo "$2  $3.part" | sha256sum -c --quiet ||
            { echo "build.sh: $1 does not match its pinned sha256" >&2; rm -f "$3.part"; exit 1; }
        mv "$3.part" "$3"
    fi
}
fetch "$TOOL_URL" "$TOOL_SHA256" "$work/tools/appimagetool"
fetch "$RUNTIME_URL" "$RUNTIME_SHA256" "$work/tools/runtime-x86_64"
chmod +x "$work/tools/appimagetool"

# The committed tree only, as tools/public_assemble.sh does it: an edit not
# yet committed is not in the release, and nothing untracked (private/,
# target/) can be. Copied in rather than mounted, so no host path reaches the
# compiler.
version=$(sed -n 's/^version *= *"\(.*\)"/\1/p' "$root/Cargo.toml" | head -1)
commit=$(git -C "$root" rev-parse --short HEAD)
if [ -n "$(git -C "$root" status --porcelain --untracked-files=no)" ]; then
    echo "build.sh: uncommitted changes are NOT in this build (HEAD $commit is)" >&2
fi
git -C "$root" archive --format=tar -o "$work/src.tar" HEAD
rm -f "$work/bin/ohs-emulator" "$work/bin/survey.txt"

echo "build.sh: building $commit in $IMAGE" >&2
"$engine" run --rm --memory=16g --memory-swap=16g \
    -v "$work/src.tar:/in/src.tar:ro" \
    -v "$root/tools/appimage/inside.sh:/in/inside.sh:ro" \
    -v "$work/cache/cargo:/cargo" -v "$work/cache/rustup:/rustup" -v "$work/cache/target:/target" \
    -v "$work/bin:/out" \
    "$IMAGE" bash /in/inside.sh
bin=$work/bin/ohs-emulator
rm -f "$work/src.tar"

# Gates. Each refuses to package rather than warn, because the AppImage is
# the public download.
#  - No host path: everything was built under /build and
#    remapped, so a match means the remap broke or a path came in some other
#    way (an env!() of a host variable, say): a home folder on Linux or
#    macOS, which is where a checkout and its cargo caches usually live.
if strings "$bin" | grep -E '/home/|/Users/' >&2; then
    echo "build.sh: the binary names a host path (above); refusing to package" >&2; exit 1
fi
#  - Only the unbranded bodies (tools/emu_bodies_check.py explains both forms
#    a branded one could take).
python3 "$root/tools/emu_bodies_check.py" "$bin" "$root"/apps/emulator/assets/*-plain.ihvm
#  - The glibc floor this whole script exists for.
glibc=$(objdump -T "$bin" | grep -oE 'GLIBC_[0-9]+(\.[0-9]+)+' | sed 's/GLIBC_//' | sort -uV | tail -1)
if [ "$(printf '%s\n%s\n' "$glibc" "$GLIBC_FLOOR" | sort -V | tail -1)" != "$GLIBC_FLOOR" ]; then
    echo "build.sh: the binary needs glibc $glibc, above the $GLIBC_FLOOR floor; refusing to package" >&2
    exit 1
fi
echo "newest glibc symbol: GLIBC_$glibc" >>"$work/bin/survey.txt"

# The AppDir. Nothing but our own binary goes in usr/lib: not libc, not
# libGL/EGL, X11, Wayland or xkbcommon (opened at run time and they must be
# the host's, to match its kernel, display server and GPU driver - AppImages
# that carry their own are the ones that break on real driver stacks), and
# not libasound.so.2 either. ALSA's library is in the base system of every
# desktop distribution, its ABI has been stable since 2002, and it loads
# plugins (PulseAudio's and PipeWire's ALSA bridges) and reads config from
# the host; a bundled copy built for another distribution's paths can find
# neither, and then plays nothing. The binary's NEEDED list is in
# survey.txt beside the AppImage.
appdir=$work/AppDir
rm -rf "$appdir"
mkdir -p "$appdir/usr/bin"
cp "$bin" "$appdir/usr/bin/ohs-emulator"
cp "$root/tools/appimage/AppRun" "$appdir/AppRun"
cp "$root/tools/appimage/ohs-emulator.desktop" "$appdir/"
cp "$root/tools/appimage/ohs-emulator.png" "$appdir/"
chmod +x "$appdir/AppRun" "$appdir/usr/bin/ohs-emulator"

name=ohs-emulator-$version-x86_64.AppImage
rm -f "$out/$name"
# --appimage-extract-and-run: appimagetool is itself an AppImage, and a
# container or CI runner may have no FUSE.
ARCH=x86_64 "$work/tools/appimagetool" --appimage-extract-and-run --no-appstream \
    --runtime-file "$work/tools/runtime-x86_64" "$appdir" "$out/$name" >&2
rm -rf "$appdir"
# The binary inside is the one the gates passed, byte for byte.
(cd "$work" && rm -rf squashfs-root && "$out/$name" --appimage-extract usr/bin/ohs-emulator >/dev/null)
cmp "$work/squashfs-root/usr/bin/ohs-emulator" "$bin" ||
    { echo "build.sh: the packed binary is not the checked one" >&2; rm -f "$out/$name"; exit 1; }
rm -rf "$work/squashfs-root"
cp "$work/bin/survey.txt" "$out/survey.txt"
ls -l "$out/$name"
