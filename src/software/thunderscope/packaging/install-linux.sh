#!/bin/sh
# Install an XDG desktop entry and icon for an extracted Thunderscope bundle.
set -eu

_bundle=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
_data=${XDG_DATA_HOME:-"$HOME/.local/share"}
_apps="$_data/applications"
_icons="$_data/icons/hicolor/256x256/apps"

mkdir -p "$_apps" "$_icons"
cp "$_bundle/usr/share/icons/hicolor/256x256/apps/thunderscope.png" \
    "$_icons/thunderscope.png"

# Escape sed replacement metacharacters in the bundle path.
_escape_sed() {
    printf '%s' "$1" | sed 's|[\\&|]|\\&|g'
}
_bundle_escaped=$(_escape_sed "$_bundle")

sed -e "s|@BUNDLE_DIR@|$_bundle_escaped|g" \
    "$_bundle/usr/share/applications/thunderscope.desktop" \
    > "$_apps/thunderscope.desktop"
chmod 0644 "$_apps/thunderscope.desktop" "$_icons/thunderscope.png"

if command -v update-desktop-database >/dev/null 2>&1; then
    update-desktop-database "$_apps" || true
fi
if command -v gtk-update-icon-cache >/dev/null 2>&1; then
    gtk-update-icon-cache -q -f "$_data/icons/hicolor" || true
fi

echo "Installed Thunderscope desktop entry to $_apps/thunderscope.desktop"
