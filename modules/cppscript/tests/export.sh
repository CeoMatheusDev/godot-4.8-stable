#!/usr/bin/env bash
set -euo pipefail
module_dir="$(cd "$(dirname "$0")/.." && pwd)"
engine="$(realpath "${1:-$module_dir/../../bin/godot.linuxbsd.editor.x86_64}")"
work="$(mktemp -d)"
trap 'rm -rf "$work"' EXIT
mkdir -p "$work/project" "$work/data" "$work/config" "$work/cache"
cp "$module_dir/tests/project/"{player.cpp,constants.hpp} "$work/project/"
cp "$module_dir/tests/export_check.gd" "$work/project/check.gd"
cat > "$work/project/project.godot" <<EOF
config_version=5
[application]
config/name="CppScript export test"
[cppscript]
compiler/include_path="$module_dir/include"
EOF
cat > "$work/project/export_presets.cfg" <<'EOF'
[preset.0]
name="Linux"
platform="Linux"
runnable=true
export_filter="all_resources"
include_filter=""
exclude_filter=""
[preset.0.options]
binary_format/architecture="x86_64"
EOF
export XDG_DATA_HOME="$work/data" XDG_CONFIG_HOME="$work/config" XDG_CACHE_HOME="$work/cache"
"$engine" --headless --editor --path "$work/project" --import --quit > "$work/import.log" 2>&1
"$engine" --headless --path "$work/project" --export-pack Linux "$work/game.pck" > "$work/export.log" 2>&1
test -s "$work/game.pck"
cd "$work"
# No compiler is available on PATH during the packaged run.
PATH=/nonexistent "$engine" --headless --main-pack "$work/game.pck" --script res://check.gd
