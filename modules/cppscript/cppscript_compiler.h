/**************************************************************************/
/*  cppscript_compiler.h                                                  */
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

#pragma once

#include "cppscript/cppscript_runtime.h"

#include "core/object/ref_counted.h"
#include "core/string/ustring.h"
#include "core/variant/variant.h"

struct CppScriptPropertyMetadata {
	String name;
	String type;
	bool read_only = false;
};

struct CppScriptMethodMetadata {
	String name;
	String return_type;
	Vector<String> args;
};

struct CppScriptSignalMetadata {
	String name;
	Vector<String> args;
};

struct CppScriptMetadata {
	bool valid = false;
	String class_name;
	String base_name;
	bool is_tool = false;
	bool is_abstract = false;
	Vector<CppScriptPropertyMetadata> properties;
	Vector<CppScriptMethodMetadata> methods;
	Vector<CppScriptSignalMetadata> signals;

	bool has_method(const String &p_name) const;
	bool has_property(const String &p_name) const;
	bool has_signal(const String &p_name) const;
};

struct CppScriptDiagnostic {
	String path;
	int line = 0;
	int column = 0;
	String message;
	bool warning = false;
};

struct CppScriptCompileResult {
	bool success = false;
	bool from_cache = false;
	String output_path;
	String error;
	String full_output;
	String configuration_hash;
	Vector<CppScriptDiagnostic> diagnostics;
	Vector<String> dependency_paths;
	Vector<String> dependency_hashes;
};

class CppScriptCompiledLibrary : public RefCounted {
	GDCLASS(CppScriptCompiledLibrary, RefCounted);

	void *library_handle = nullptr;
	const CppScriptLibrary *library = nullptr;
	String library_path;
	CppScriptMetadata metadata;

	bool _load(const String &p_path);
	~CppScriptCompiledLibrary();

public:
	static Ref<CppScriptCompiledLibrary> load(const String &p_path, String *r_error = nullptr);

	const CppScriptMetadata &get_metadata() const { return metadata; }
	const CppScriptLibrary *get_library() const { return library; }
	const String &get_path() const { return library_path; }
};

struct CppScriptBuildRecord {
	String script_path;
	bool success = false;
	bool from_cache = false;
	uint64_t duration_usec = 0;
	String error;
};

struct CppScriptBuildStats {
	uint64_t requests = 0;
	uint64_t cache_hits = 0;
	uint64_t failures = 0;
	uint64_t last_duration_usec = 0;
	uint64_t total_duration_usec = 0;
};

class CppScriptCompiler {
	static CppScriptCompileResult _compile_uncached(const String &p_source, const String &p_script_path, bool p_force, const String &p_target_override);

public:
	static CppScriptCompileResult compile(const String &p_source, const String &p_script_path, bool p_force = false, const String &p_target_override = String());
	// Compiles for an explicit target platform family (linux/windows/macos/android/ios/web),
	// bypassing the cppscript/compiler/target_platform setting. Used by the export plugin
	// to cross-compile with the toolchain configured in the project settings.
	static CppScriptCompileResult compile_for_target(const String &p_source, const String &p_script_path, const String &p_target_platform);
	// The effective compile target: the cppscript/compiler/target_platform setting, with
	// "auto"/empty resolved to the host platform family.
	static String resolve_target_platform();
	// Runs the configured compiler with --version and checks the runtime headers.
	// On success r_info receives a human-readable summary for the target.
	static bool probe_toolchain(const String &p_target, String *r_info = nullptr, String *r_error = nullptr);
	// Build telemetry: every compile() request is timed and kept in a bounded history.
	static CppScriptBuildStats get_build_stats();
	static Vector<CppScriptBuildRecord> get_build_history();
	static double monitor_last_compile_ms();
	static double monitor_failed_compiles();
	static int clear_cache();
	// Drops superseded build artifacts. Every compile writes a uniquely named library
	// ("<source hash>-<pid>-<ticks>.<ext>") so a loaded library is never overwritten, which means the
	// cache grows with every edit. This keeps the p_keep_builds newest artifacts per source hash and
	// never removes a library that is currently loaded. Returns the number of removed files, or -1
	// when the cache directory is not available.
	static int prune_cache(int p_keep_builds = 4);
	static void store_validation_result(const String &p_script_path, const String &p_source, const CppScriptCompileResult &p_result);
	static bool get_validation_result(const String &p_script_path, const String &p_source, CppScriptCompileResult &r_result);
	static bool validation_result_is_current(const CppScriptCompileResult &p_result);
	static String get_include_dir();
	static String get_cache_dir();
	static CppScriptMetadata parse_source_metadata(const String &p_source);
	static void parse_diagnostics(const String &p_output, const String &p_source_path, Vector<CppScriptDiagnostic> *r_diagnostics);
	static String library_suffix();
	static String library_suffix_for_target(const String &p_target);
};
