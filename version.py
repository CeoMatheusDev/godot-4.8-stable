# Wasp Engine branding.
#
# Compatibility note: `short_name` deliberately stays "godot". It is not a
# display name; it drives on-disk compatibility surfaces that existing Godot
# 4.x projects, editor settings, saves and tooling depend on:
# - the per-user data/config/cache directories (`godot/app_userdata/...`)
# - `OS.get_godot_dir_name()` and the generated `GODOT_VERSION_SHORT_NAME`
# - engine detection in `methods.py` (`is_engine`)
# Changing it to "wasp" would orphan existing user:// saves and editor
# settings and break Godot projects opened in Wasp. The user-visible engine
# name is `name` below (surfaced as `GODOT_VERSION_NAME`/`VERSION_NAME`).
short_name = "godot"
name = "Wasp Engine"
major = 4
minor = 8
patch = 0
status = "stable"
module_config = ""
website = "https://github.com/CeoMatheusDev/godot-4.8-stable"
docs = "4.8"
