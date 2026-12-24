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
	// Without a toolchain for the target, the library is built for the host, so it can only be
	// embedded when the export target is the host. Otherwise it would be a binary that cannot load.
	// export/enable_all_targets: true reports an error, false skips the file with a warning.
	bool allow_all = true;
	if (ProjectSettings::get_singleton()->has_setting("cppscript/export/enable_all_targets")) {
		allow_all = (bool)ProjectSettings::get_singleton()->get_setting("cppscript/export/enable_all_targets", true);
	}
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
	if (!target_family.is_empty() && target_family != host_family) {
		if (platform.is_valid()) {
			const String message = vformat("%s is built for %s and cannot be embedded in a %s export. Export for the host platform or provide a cross toolchain.", p_path, host_family, target_family);
			platform->add_message(allow_all ? EditorExportPlatform::EXPORT_MESSAGE_ERROR : EditorExportPlatform::EXPORT_MESSAGE_WARNING, "CppScript", message);
		}
		return;
	}

	CppScriptCompileResult result = CppScriptCompiler::compile(source, p_path, false);
	if (!result.success) {
		if (platform.is_valid()) {
			platform->add_message(EditorExportPlatform::EXPORT_MESSAGE_ERROR, "CppScript", vformat("Cannot compile %s: %s", p_path, result.error));
		}
		return;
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
