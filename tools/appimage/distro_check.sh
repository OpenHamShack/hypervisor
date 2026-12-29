#!/bin/bash
# Run a built AppImage on other distributions, each in a throwaway container:
#
#   distro_check.sh APPIMAGE FIRMWARE.zip OUTDIR DISTRO...
#
# DISTRO is one of debian11 ubuntu2204 debian12 fedora, or `host` for this
# machine itself (run without the container, so through FUSE as a
# double-click would). Each run is tools/appimage/run_check.sh: the IC-705
# imported from the Icom update file in a fresh settings folder, an LCD
# picture and a whole-window picture, in OUTDIR as DISTRO-lcd.png,
# DISTRO-window.png and DISTRO.log. Look at the pictures; the script only
# says whether they were written.
#
# Each container gets the libraries a desktop install of that distribution
# already has - X, Mesa's OpenGL (llvmpipe, there being no GPU), ALSA - and
# nothing the AppImage might quietly lean on: no Rust, no -dev packages.
# There is no FUSE in a container, so the AppImage unpacks itself
# (APPIMAGE_EXTRACT_AND_RUN), which runs the same binary the same way.
set -euo pipefail
app=$(readlink -f "$1") firmware=$(readlink -f "$2") out=$(mkdir -p "$3" && cd "$3" && pwd)
shift 3
here=$(cd "$(dirname "$0")" && pwd)
engine=${CONTAINER:-$(command -v podman >/dev/null && echo podman || echo docker)}

# The build image (Debian 11, the glibc floor), pinned and installed from
# its own snapshot as tools/appimage/inside.sh explains: the live mirror has
# dropped bullseye's security pool.
DEBIAN11=docker.io/library/debian:bullseye@sha256:c0a2ad73611131275b0e9a2e7544cfe3725f4268d4085d8c6f61fdd55aef7917
SNAPSHOT="sed -i -e '/^deb /d' -e 's/^# *deb /deb /' /etc/apt/sources.list && echo 'Acquire::Check-Valid-Until \"false\";' >/etc/apt/apt.conf.d/99snapshot && "
APT="apt-get update -qq && DEBIAN_FRONTEND=noninteractive apt-get install -y -qq --no-install-recommends \
    xvfb libasound2 libgl1 libegl1 libgl1-mesa-dri libx11-6 libx11-xcb1 libxcursor1 libxi6 libxrandr2 \
    libxkbcommon0 libxkbcommon-x11-0 >/dev/null"
DNF="dnf install -y -q xorg-x11-server-Xvfb alsa-lib mesa-libGL mesa-libEGL mesa-dri-drivers libX11 \
    libX11-xcb libXcursor libXi libXrandr libxkbcommon libxkbcommon-x11 findutils diffutils >/dev/null"

for distro in "$@"; do
    case $distro in
    host)
        TMPDIR=${TMPDIR:-$out} sh "$here/run_check.sh" "$app" "$firmware" "$out" host
        continue ;;
    debian11) image=$DEBIAN11 setup="$SNAPSHOT$APT" ;;
    ubuntu2204) image=docker.io/library/ubuntu:22.04 setup=$APT ;;
    debian12) image=docker.io/library/debian:12 setup=$APT ;;
    fedora) image=registry.fedoraproject.org/fedora:latest setup=$DNF ;;
    *) echo "distro_check.sh: unknown distro $distro" >&2; exit 2 ;;
    esac
    "$engine" run --rm --name "ohs-appimage-check-$distro-$$" --memory=8g \
        -e APPIMAGE_EXTRACT_AND_RUN=1 \
        -v "$app:/app/ohs-emulator.AppImage:ro" -v "$firmware:/fw/firmware.zip:ro" \
        -v "$here/run_check.sh:/check/run_check.sh:ro" -v "$out:/out" \
        "$image" sh -c "$setup && . /etc/os-release && echo \"\$PRETTY_NAME, \$(ldd --version 2>/dev/null | head -1)\" >/out/$distro.os &&
            sh /check/run_check.sh /app/ohs-emulator.AppImage /fw/firmware.zip /out $distro"
    cat "$out/$distro.os"
done
