#!/bin/sh
# One headless run of a built AppImage, as a user would start it, on whatever
# machine this runs on: tools/appimage/distro_check.sh runs it in each test
# distribution's container, and on the host for the native check.
#
#   run_check.sh APPIMAGE FIRMWARE.zip OUTDIR NAME
#
# Starts its own Xvfb, gives the app an empty settings folder naming only
# the radio (the IC-705, the one radio that comes up without POWER) and the
# Icom update file - a user's first start - and runs it twice: once for the LCD after 45 guest seconds, once
# for the whole window in the radio view, the 3D body as drawn by the host's
# OpenGL (Mesa's llvmpipe in a container). Writes NAME-lcd.png,
# NAME-window.png and NAME.log to OUTDIR, and ends with one line saying
# where settings.json was written: it must be the scratch XDG_CONFIG_HOME,
# never inside the image.
#
# POSIX sh, not bash: the containers' base images differ in what they carry.
set -eu
app=$1 firmware=$2 out=$3 name=$4
mkdir -p "$out"
work=$(mktemp -d)
log=$out/$name.log
: >"$log"

display=:$((90 + $$ % 9))
Xvfb "$display" -screen 0 1280x900x24 -nolisten tcp >>"$log" 2>&1 &
xvfb=$!
trap 'kill $xvfb 2>/dev/null; rm -rf "$work"' EXIT
# Xvfb is ready when its socket is; bounded, never an open-ended wait.
n=0
while [ ! -S "/tmp/.X11-unix/X${display#:}" ] && [ $n -lt 50 ]; do sleep 0.2; n=$((n + 1)); done

export DISPLAY=$display XDG_CONFIG_HOME=$work/config
mkdir -p "$XDG_CONFIG_HOME/ohs-emulator"
printf '{"radio": "ic705", "flash_path": "%s", "speed": "fastest", "muted": true, "view": "screen"}\n' \
    "$firmware" >"$XDG_CONFIG_HOME/ohs-emulator/settings.json"
cp "$XDG_CONFIG_HOME/ohs-emulator/settings.json" "$work/seed.json"

echo "== $name: lcd" >>"$log"
"$app" --start --lcd-snapshot "$out/$name-lcd.png" --after 45 >>"$log" 2>&1 || echo "lcd run exit $?" >>"$log"
echo "== $name: window" >>"$log"
"$app" --start --view radio --window-snapshot "$out/$name-window.png" --after 45 >>"$log" 2>&1 ||
    echo "window run exit $?" >>"$log"

# Where the app wrote: settings.json beside the imported firmware it keeps.
found=$(find "$XDG_CONFIG_HOME" -type f | sed "s|$work|\$SCRATCH|" | sort | tr '\n' ' ')
echo "files under XDG_CONFIG_HOME: $found" | tee -a "$log"
if cmp -s "$work/seed.json" "$XDG_CONFIG_HOME/ohs-emulator/settings.json"; then
    echo "settings.json: NOT rewritten by the app" | tee -a "$log"
else
    echo "settings.json: rewritten by the app in XDG_CONFIG_HOME" | tee -a "$log"
fi
for f in lcd window; do
    if [ -s "$out/$name-$f.png" ]; then echo "$name $f: written"; else echo "$name $f: MISSING"; fi
done
