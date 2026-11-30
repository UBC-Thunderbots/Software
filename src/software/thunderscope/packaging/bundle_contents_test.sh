#!/bin/sh
# Smoke test for a generated Thunderscope bundle archive.
set -eu

archive="$1"
entries="$TEST_TMPDIR/entries"
tar -tzf "$archive" > "$entries"

case "$(basename "$archive")" in
    *macos*)
        launcher="Thunderscope.app/Contents/MacOS/Thunderscope"
        runfiles="Thunderscope.app/Contents/Resources/Thunderscope.runfiles"
        ;;
    *)
        launcher="thunderscope/launcher"
        runfiles="thunderscope/Thunderscope.runfiles"
        ;;
esac

for path in \
    "$launcher" \
    "$runfiles/_repo_mapping" \
    "$runfiles/_main/software/thunderscope/thunderscope_main" \
    "$runfiles/_main/software/thunderscope/thunderscope-logo.png" \
    "$runfiles/_main/software/unix_full_system" \
    "$runfiles/_main/software/er_force_simulator_main" \
    "$runfiles/_main/software/thunderscope/binary_context_managers/gamecontroller" \
    "$runfiles/_main/software/autoref/autoref_java" \
    "$runfiles/rules_python+/python/runfiles/runfiles.py"
do
    grep -qx "$path" "$entries" || {
        echo "Missing from bundle: $path" >&2
        exit 1
    }
done

case "$(basename "$archive")" in
    *macos*)
        extra_paths="Thunderscope.app/Contents/Resources/Thunderscope.icns"
        ;;
    *)
        extra_paths="thunderscope/install-linux.sh
thunderscope/usr/share/applications/thunderscope.desktop
thunderscope/usr/share/icons/hicolor/256x256/apps/thunderscope.png"
        ;;
esac

for path in $extra_paths; do
    grep -qx "$path" "$entries" || {
        echo "Missing from bundle: $path" >&2
        exit 1
    }
done

# The app must not ship symlinks into the build machine's output base.
if tar -tvzf "$archive" | grep ' -> /'; then
    echo "Bundle contains an absolute symlink" >&2
    exit 1
fi

echo "Bundle contents OK: $archive"
