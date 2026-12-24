#!/usr/bin/env bash
set -euo pipefail
module_dir="$(cd "$(dirname "$0")/.." && pwd)"
engine="${1:-$module_dir/../../bin/godot.linuxbsd.editor.x86_64}"
engine="$(realpath "$engine")"
project="$(mktemp -d)"
trap 'rm -rf "$project"' EXIT
cp "$module_dir"/tests/project/* "$project/"
cat > "$project/project.godot" <<EOF
config_version=5
[application]
config/name="CppScript integration test"
[cppscript]
compiler/include_path="$module_dir/include"
EOF
export XDG_DATA_HOME="$project/data" XDG_CONFIG_HOME="$project/config" XDG_CACHE_HOME="$project/cache"
"$engine" --headless --path "$project" --script res://run.gd
