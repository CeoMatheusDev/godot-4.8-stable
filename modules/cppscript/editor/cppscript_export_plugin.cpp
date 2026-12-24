/**************************************************************************/
/*  cppscript_export_plugin.cpp                                           */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/
/* Copyright (c) 2014-present Godot Engine contributors (see AUTHORS.md). */
/* Copyright (c) 2007-2014 Juan Linietsky, Ariel Manzur.                  */
/*                                                                        */
/* Permission is hereby granted, free of charge, to any person obtaining  */
/* a copy of this software and associated documentation files (the        */
/* "Software"), to deal in the Software without restriction, including    */
/* without limitation the rights to use, copy, modify, merge, publish,    */
/* distribute, sublicense, and/or sell copies of the Software, and to     */
/* permit persons to whom the Software is furnished to do so, subject to  */
/* the following conditions:                                              */
/*                                                                        */
/* The above copyright notice and this permission notice shall be         */
/* included in all copies or substantial portions of the Software.        */
/*                                                                        */
/* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,        */
/* EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF     */
/* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. */
/* IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY   */
/* CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,   */
/* TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE      */
/* SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.                 */
/**************************************************************************/

#include "cppscript_export_plugin.h"

#include "../cppscript_compiler.h"

#include "core/config/project_settings.h"
#include "core/io/file_access.h"
#include "core/os/os.h"

namespace {

// Maps an engine OS name (e.g. "Windows", "macOS", "FreeBSD") to the CppScript target family.
String cppscript_target_family(const String &p_os_name) {
	const String os = p_os_name.to_lower();
	if (os.contains("linux") || os.contains("bsd")) {
		return "linux";
	}
	if (os.contains("windows")) {
		return "windows";
	}
	if (os.contains("macos") || os.contains("osx")) {
		return "macos";
	}
	if (os.contains("android")) {
		return "android";
	}
	if (os.contains("ios")) {
		return "ios";
	}
	if (os.contains("web")) {
		return "web";
	}
	return os;
}

} // namespace

void CppScriptExportPlugin::_export_file(const String &p_path, const String &p_type, const HashSet<String> &p_features) {
	if (p_path.get_extension().to_lower() != "cpp") {
		return;
	}
	String source = FileAccess::get_file_as_string(p_path);
	if (!source.contains("CPPSCRIPT_CLASS(")) {
		return;
	}

	Ref<EditorExportPlatform> platform = get_export_platform();
	const String target_family = platform.is_valid() ? cppscript_target_family(platform->get_os_name()) : String();
	const String host_family = cppscript_target_family(OS::get_singleton()->get_name());
	const bool cross = !target_family.is_empty() && target_family != host_family;

	// cppscript/export/enable_all_targets: false keeps the old warn-and-skip
	// behavior for cross targets; true (the default) cross-compiles with the
	// toolchain configured in the project settings.
	bool allow_all = true;
	if (ProjectSettings::get_singleton()->has_setting("cppscript/export/enable_all_targets")) {
		allow_all = (bool)ProjectSettings::get_singleton()->get_setting("cppscript/export/enable_all_targets", true);
	}

	CppScriptCompileResult result;
	if (cross) {
		if (!allow_all) {
			if (platform.is_valid()) {
				platform->add_message(EditorExportPlatform::EXPORT_MESSAGE_WARNING, "CppScript", vformat("%s was not embedded in this %s export: cross-compilation is disabled (cppscript/export/enable_all_targets). Enable it and point 'cppscript/compiler/compiler_path' at a %s cross compiler, or export for the host platform.", p_path, target_family, target_family));
			}
			return;
		}
		// Guard against silently embedding a host binary: the configured
		// compiler must look like a cross toolchain for the target. The editor
		// Tool menu presets set these names for the common toolchains.
		const String compiler = String(ProjectSettings::get_singleton()->get_setting("cppscript/compiler/compiler_path", String("g++"))).to_lower();
		bool looks_cross = false;
		if (target_family == "windows") {
			looks_cross = compiler.contains("mingw");
		} else if (target_family == "web") {
			looks_cross = compiler.contains("em++") || compiler.contains("emscripten");
		} else if (target_family == "android") {
			looks_cross = compiler.contains("android");
		} else if (target_family == "macos" || target_family == "ios") {
			looks_cross = compiler.contains("apple") || compiler.contains("darwin");
		} else if (target_family == "linux") {
			looks_cross = compiler.contains("linux-gnu") || compiler.contains("linux-musl");
		}
		if (!looks_cross) {
			if (platform.is_valid()) {
				platform->add_message(EditorExportPlatform::EXPORT_MESSAGE_ERROR, "CppScript", vformat("%s cannot be embedded in a %s export: 'cppscript/compiler/compiler_path' is '%s', which does not look like a %s cross compiler, so the compiled library would not load on the target. Point it at a %s cross toolchain (the editor Tool menu has CppScript toolchain presets), or export for the host platform.", p_path, target_family, compiler, target_family, target_family));
			}
			return;
		}
		result = CppScriptCompiler::compile_for_target(source, p_path, target_family);
		if (!result.success) {
			if (platform.is_valid()) {
				platform->add_message(EditorExportPlatform::EXPORT_MESSAGE_ERROR, "CppScript", vformat("Cannot cross-compile %s for %s: %s", p_path, target_family, result.error));
			}
			return;
		}
	} else {
		result = CppScriptCompiler::compile(source, p_path, false);
		if (!result.success) {
			if (platform.is_valid()) {
				platform->add_message(EditorExportPlatform::EXPORT_MESSAGE_ERROR, "CppScript", vformat("Cannot compile %s: %s", p_path, result.error));
			}
			return;
		}
	}

	Error err;
	Vector<uint8_t> binary = FileAccess::get_file_as_bytes(result.output_path, &err);
	if (err != OK || binary.is_empty()) {
		if (platform.is_valid()) {
			platform->add_message(EditorExportPlatform::EXPORT_MESSAGE_ERROR, "CppScript", vformat("Cannot read compiled library for %s.", p_path));
		}
		return;
	}
	add_file(p_path + ".cppscript.bin", binary, false);
}
