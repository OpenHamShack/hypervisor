#!/bin/sh
# Build the pinned, unmodified system emulator. No icom-emu/GPL sources are
# copied into our models. The archive and extracted source remain ignored.
set -eu
here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
archive=${ICOM_QEMU_ARCHIVE:-"$here/qemu-v11.1.1.tar.gz"}
jobs=${CARGO_BUILD_JOBS:-16}
[ "$jobs" -ge 1 ] && [ "$jobs" -le 16 ] || jobs=16
if [ ! -d "$here/qemu-src" ]; then
    tar --no-same-owner -C "$here" -xzf "$archive" > "$here/extract.log" 2>&1
fi
mkdir -p "$here/qemu-src/build" "$here/bin"
# Debian's minimal Python has no wheel distribution. Install the bundled
# qemu.qmp wheel directly (no build isolation, dependency resolution or network).
py=${ICOM_QEMU_PYTHON:-python3}
"$py" -m venv --system-site-packages "$here/bin/python-env"
wheel=$("$py" - "$here/bin" <<'PY'
import os, sys, zipfile
from pathlib import Path
explicit = os.getenv("ICOM_QEMU_WHEEL")
if explicit:
    print(Path(explicit).resolve())
    sys.exit()
for source in (Path.home()/".cache/pip/http-v2").rglob("*.body"):
    if not zipfile.is_zipfile(source):
        continue
    with zipfile.ZipFile(source) as archive:
        metadata = next((n for n in archive.namelist()
                         if n.startswith("wheel-") and n.endswith(".dist-info/METADATA")), None)
        if metadata:
            name = metadata.split("/")[0].removesuffix(".dist-info") + "-py3-none-any.whl"
            target = Path(sys.argv[1])/name
            target.write_bytes(source.read_bytes())
            print(target)
            sys.exit()
sys.exit("Offline build needs wheel>=0.34.2: set ICOM_QEMU_WHEEL to a local wheel file")
PY
)
"$py" -m pip --python "$here/bin/python-env/bin/python3" install \
    --no-index --no-deps "$wheel" "$here/qemu-src/python/wheels/qemu_qmp-0.0.6-py3-none-any.whl" \
    > "$here/python.log" 2>&1
cd "$here/qemu-src/build"
nice -n 10 ../configure --python="$here/bin/python-env/bin/python3" \
    --target-list=aarch64-softmmu --disable-docs \
    --disable-guest-agent --disable-tools --disable-user --disable-werror \
    --disable-download > "$here/configure.log" 2>&1
nice -n 10 make -j"$jobs" qemu-system-aarch64 > "$here/build.log" 2>&1
cp qemu-system-aarch64 "$here/bin/qemu-system-aarch64"
version=$("$here/bin/qemu-system-aarch64" --version | head -1)
case "$version" in
    "QEMU emulator version 11.1.1"*) ;;
    *) echo "setup: expected QEMU 11.1.1, got $version" >&2; exit 1 ;;
esac
echo "$version"
# The installed binary has no build-directory dependency for Pi -kernel boots.
cd "$here"
"$py" - "$here/qemu-src/build" <<'PY'
from pathlib import Path
import shutil, sys
path = Path(sys.argv[1])
assert path.name == "build" and path.parent.name == "qemu-src" and not path.is_symlink()
shutil.rmtree(path)
PY
