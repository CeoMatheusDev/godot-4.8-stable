/**************************************************************************/
/*  cppscript_editor_plugin.cpp                                           */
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

#include "cppscript_editor_plugin.h"

#include "../cppscript_compiler.h"

#include "core/config/project_settings.h"
#include "core/io/dir_access.h"
#include "core/io/file_access.h"
#include "core/object/callable_mp.h"
#include "core/os/os.h"
#include "core/string/print_string.h"
#include "main/performance.h"

namespace {
const char *MONITOR_LAST_COMPILE_MS = "cppscript/last_compile_ms";
const char *MONITOR_FAILED_COMPILES = "cppscript/failed_compiles";
} //namespace

CppScriptEditorPlugin::CppScriptEditorPlugin() {
	add_tool_menu_item("Clear CppScript Cache", callable_mp(this, &CppScriptEditorPlugin::_clear_compiler_cache));
	add_tool_menu_item("Show CppScript Build Log", callable_mp(this, &CppScriptEditorPlugin::_show_build_log));
	add_tool_menu_item("Check CppScript Toolchain", callable_mp(this, &CppScriptEditorPlugin::_check_toolchain));
	// Toolchain presets: set compiler_path + target_platform for the common
	// host/cross toolchains (the names match what the export plugin expects).
	add_tool_menu_item("CppScript Toolchain Preset: Linux (native)", callable_mp(this, &CppScriptEditorPlugin::_apply_toolchain_preset).bind("g++", "linux"));
	add_tool_menu_item("CppScript Toolchain Preset: Windows (MinGW-w64)", callable_mp(this, &CppScriptEditorPlugin::_apply_toolchain_preset).bind("x86_64-w64-mingw32-g++", "windows"));
	add_tool_menu_item("CppScript Toolchain Preset: macOS (native)", callable_mp(this, &CppScriptEditorPlugin::_apply_toolchain_preset).bind("clang++", "macos"));
	add_tool_menu_item("CppScript Toolchain Preset: Android (NDK)", callable_mp(this, &CppScriptEditorPlugin::_apply_toolchain_preset).bind("aarch64-linux-android-clang++", "android"));
	add_tool_menu_item("CppScript Toolchain Preset: Web (Emscripten)", callable_mp(this, &CppScriptEditorPlugin::_apply_toolchain_preset).bind("em++", "web"));

	// Every compile writes a uniquely named library so a loaded one is never overwritten, which
	// means the cache directory grows with every edit. Bound it here (loaded libraries and the
	// current manifest are never touched) instead of waiting for the user to clear the cache.
	const int pruned = CppScriptCompiler::prune_cache();
	if (pruned > 0) {
		print_verbose(vformat("CppScript: pruned %d superseded cache file(s).", pruned));
	}

	// Shown in the Debugger > Monitors tab as custom monitors.
	if (Performance *performance = Performance::get_singleton()) {
		performance->add_custom_monitor(MONITOR_LAST_COMPILE_MS, callable_mp_static(&CppScriptCompiler::monitor_last_compile_ms), Vector<Variant>());
		performance->add_custom_monitor(MONITOR_FAILED_COMPILES, callable_mp_static(&CppScriptCompiler::monitor_failed_compiles), Vector<Variant>());
	}
}

CppScriptEditorPlugin::~CppScriptEditorPlugin() {
	if (Performance *performance = Performance::get_singleton()) {
		performance->remove_custom_monitor(MONITOR_LAST_COMPILE_MS);
		performance->remove_custom_monitor(MONITOR_FAILED_COMPILES);
	}
	remove_tool_menu_item("Clear CppScript Cache");
	remove_tool_menu_item("Show CppScript Build Log");
	remove_tool_menu_item("Check CppScript Toolchain");
	remove_tool_menu_item("CppScript Toolchain Preset: Linux (native)");
	remove_tool_menu_item("CppScript Toolchain Preset: Windows (MinGW-w64)");
	remove_tool_menu_item("CppScript Toolchain Preset: macOS (native)");
	remove_tool_menu_item("CppScript Toolchain Preset: Android (NDK)");
	remove_tool_menu_item("CppScript Toolchain Preset: Web (Emscripten)");
}

void CppScriptEditorPlugin::_clear_compiler_cache() {
	int removed = CppScriptCompiler::clear_cache();
	if (removed < 0) {
		ERR_PRINT("CppScript: could not locate the compiler cache directory.");
		return;
	}
	print_line(vformat("CppScript: removed %d cache files; loaded libraries were preserved.", removed));
}

void CppScriptEditorPlugin::_show_build_log() {
	const CppScriptBuildStats stats = CppScriptCompiler::get_build_stats();
	const double average_ms = stats.requests > 0 ? (double)stats.total_duration_usec / 1000.0 / (double)stats.requests : 0.0;
	print_line("CppScript build log");
	print_line(vformat("  requests: %s, cache hits: %s, failures: %s", String::num_uint64(stats.requests), String::num_uint64(stats.cache_hits), String::num_uint64(stats.failures)));
	print_line(vformat("  last: %s ms, average: %s ms", String::num(stats.last_duration_usec / 1000.0, 1), String::num(average_ms, 1)));

	const Vector<CppScriptBuildRecord> history = CppScriptCompiler::get_build_history();
	if (history.is_empty()) {
		print_line("  (no builds recorded in this session)");
	}
	for (const CppScriptBuildRecord &record : history) {
		const String kind = record.from_cache ? "cache" : "build";
		const String status = record.success ? "ok" : "FAILED";
		print_line(vformat("  [%s] %s %s (%s ms)", status, kind, record.script_path, String::num(record.duration_usec / 1000.0, 1)));
		if (!record.success && !record.error.is_empty()) {
			print_line("      " + record.error);
		}
	}

	String cache_dir = CppScriptCompiler::get_cache_dir();
	if (!cache_dir.is_empty()) {
		uint64_t total_bytes = 0;
		const Vector<String> files = DirAccess::get_files_at(cache_dir);
		for (const String &file_name : files) {
			total_bytes += FileAccess::get_size(cache_dir.path_join(file_name));
		}
		print_line(vformat("  cache: %s files, %s KiB in %s", String::num_uint64(files.size()), String::num(total_bytes / 1024.0, 1), cache_dir));
	}
}

void CppScriptEditorPlugin::_check_toolchain() {
	String info;
	String error;
	if (CppScriptCompiler::probe_toolchain(String(), &info, &error)) {
		print_line("CppScript toolchain check: OK");
		print_line("  " + info.replace("\n", "\n  "));
	} else {
		ERR_PRINT("CppScript toolchain check failed: " + error);
	}
}

void CppScriptEditorPlugin::_apply_toolchain_preset(const String &p_compiler, const String &p_target) {
	ProjectSettings *settings = ProjectSettings::get_singleton();
	settings->set_setting("cppscript/compiler/compiler_path", p_compiler);
	settings->set_setting("cppscript/compiler/target_platform", p_target);
	print_line(vformat("CppScript: toolchain preset applied (compiler '%s', target '%s').", p_compiler, p_target));
	_check_toolchain();
}
