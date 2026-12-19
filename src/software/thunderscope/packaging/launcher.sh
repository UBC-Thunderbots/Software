#!/bin/sh
# Thunderscope bundle launcher.
set -eu

_here=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
if [ -d "$_here/../Resources/Thunderscope.runfiles" ]; then
    _resources=$(CDPATH= cd -- "$_here/../Resources" && pwd)
elif [ -d "$_here/Thunderscope.runfiles" ]; then
    _resources=$_here
else
    echo "Thunderscope: bundled runfiles not found next to launcher" >&2
    exit 1
fi

_runfiles="$_resources/Thunderscope.runfiles"
export RUNFILES_DIR="$_runfiles"
export JAVA_RUNFILES="$_runfiles"
cd "$_runfiles/_main"
exec "$_resources/python3" \
    "$_runfiles/_main/software/thunderscope/thunderscope_main" "$@"
