/**************************************************************************/
/*  cppscript_compiler.cpp                                                */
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

#include "cppscript_compiler.h"

#include "cppscript_runtime_api.h"

#include "core/config/project_settings.h"
#include "core/io/dir_access.h"
#include "core/io/file_access.h"
#include "core/io/json.h"
#include "core/os/mutex.h"
#include "core/os/os.h"
#include "core/string/print_string.h"
#include "core/templates/hash_map.h"

#include <cstring>

namespace {

Mutex compiler_mutex;
Mutex loaded_libraries_mutex;

// Build telemetry, shared by the worker threads that compile scripts.
Mutex build_telemetry_mutex;
CppScriptBuildStats build_telemetry_stats;
Vector<CppScriptBuildRecord> build_telemetry_history;
const int BUILD_TELEMETRY_HISTORY_LIMIT = 100;
HashMap<String, int> loaded_libraries;

struct ValidationCacheEntry {
	String source;
	CppScriptCompileResult result;
};

String compilation_configuration_hash() {
	ProjectSettings *settings = ProjectSettings::get_singleton();
	String compiler = settings->get_setting("cppscript/compiler/compiler_path", String("g++"));
	String flags = settings->get_setting("cppscript/compiler/extra_flags", String());
	String defines = settings->get_setting("cppscript/compiler/defines", String());
	String optimization = settings->get_setting("cppscript/compiler/optimization", String("-O0"));
	String target_platform = CppScriptCompiler::resolve_target_platform();
	bool warnings_as_errors = settings->get_setting("cppscript/compiler/warnings_as_errors", false);
	bool sdk_full_api = settings->get_setting("cppscript/compiler/sdk_full_api", true);
	String include_dir = CppScriptCompiler::get_include_dir();
	String configuration = String::num_uint64(CPPSCRIPT_RUNTIME_ABI_VERSION) + "\n" + compiler + "\n" + flags + "\n" + defines + "\n" + optimization + "\n" + target_platform + "\n" + (warnings_as_errors ? "Werror" : "") + "\n" + (sdk_full_api ? "full" : "lite") + "\n" + include_dir;
	if (!include_dir.is_empty()) {
		configuration += "\n" + FileAccess::get_file_as_string(include_dir.path_join("cppscript/cppscript.hpp"));
		configuration += "\n" + FileAccess::get_file_as_string(include_dir.path_join("cppscript/cppscript_runtime.h"));
	}
	String compiler_file = compiler;
	if (!FileAccess::exists(compiler_file)) {
		PackedStringArray search_paths = OS::get_singleton()->get_environment("PATH").split(OS::get_singleton()->get_name().contains("Windows") ? ";" : ":");
		for (const String &directory : search_paths) {
			String candidate = directory.path_join(compiler);
			if (FileAccess::exists(candidate)) {
				compiler_file = candidate;
				break;
			}
		}
	}
	if (FileAccess::exists(compiler_file)) {
		configuration += "\n" + compiler_file + ":" + String::num_uint64(FileAccess::get_modified_time(compiler_file)) + ":" + String::num_uint64(FileAccess::get_size(compiler_file));
	} else {
		configuration += "\ncompiler-not-found:" + compiler;
	}
	return configuration.sha256_text();
}

Mutex validation_cache_mutex;
HashMap<String, ValidationCacheEntry> validation_cache;

void register_loaded_library(const String &p_path) {
	MutexLock lock(loaded_libraries_mutex);
	HashMap<String, int>::Iterator entry = loaded_libraries.find(p_path);
	if (entry) {
		entry->value++;
	} else {
		loaded_libraries.insert(p_path, 1);
	}
}

void unregister_loaded_library(const String &p_path) {
	MutexLock lock(loaded_libraries_mutex);
	HashMap<String, int>::Iterator entry = loaded_libraries.find(p_path);
	if (entry) {
		entry->value--;
		if (entry->value <= 0) {
			loaded_libraries.erase(p_path);
		}
	}
}

bool is_library_loaded(const String &p_path) {
	MutexLock lock(loaded_libraries_mutex);
	return loaded_libraries.has(p_path);
}

} // namespace

bool CppScriptMetadata::has_method(const String &p_name) const {
	for (const CppScriptMethodMetadata &method : methods) {
		if (method.name == p_name) {
			return true;
		}
	}
	return false;
}

bool CppScriptMetadata::has_property(const String &p_name) const {
	for (const CppScriptPropertyMetadata &property : properties) {
		if (property.name == p_name) {
			return true;
		}
	}
	return false;
}

bool CppScriptMetadata::has_signal(const String &p_name) const {
	for (const CppScriptSignalMetadata &signal : signals) {
		if (signal.name == p_name) {
			return true;
		}
	}
	return false;
}

namespace {

typedef const CppScriptLibrary *(*CppScriptGetLibraryFn)(void);

CppScriptMetadata parse_metadata_json(const String &p_json, String *r_error) {
	CppScriptMetadata metadata;
	Variant parsed = JSON::parse_string(p_json);
	if (parsed.get_type() != Variant::DICTIONARY) {
		if (r_error) {
			*r_error = "CppScript library returned invalid metadata JSON.";
		}
		return metadata;
	}
	Dictionary root = parsed;
	metadata.class_name = root.get("class", String());
	metadata.base_name = root.get("base", String());
	if (metadata.class_name.is_empty()) {
		if (r_error) {
			*r_error = "CppScript metadata does not contain a class name.";
		}
		return metadata;
	}

	Array properties = root.get("properties", Array());
	for (const Variant &entry : properties) {
		if (entry.get_type() != Variant::DICTIONARY) {
			continue;
		}
		Dictionary d = entry;
		CppScriptPropertyMetadata prop;
		prop.name = d.get("name", String());
		prop.type = d.get("type", String("Variant"));
		prop.read_only = d.get("read_only", false);
		if (!prop.name.is_empty()) {
			metadata.properties.push_back(prop);
		}
	}

	Array methods = root.get("methods", Array());
	for (const Variant &entry : methods) {
		if (entry.get_type() != Variant::DICTIONARY) {
			continue;
		}
		Dictionary d = entry;
		CppScriptMethodMetadata method;
		method.name = d.get("name", String());
		method.return_type = d.get("return", String("void"));
		Array args = d.get("args", Array());
		for (const Variant &arg : args) {
			method.args.push_back(String(arg));
		}
		if (!method.name.is_empty()) {
			bool duplicate = false;
			for (const CppScriptMethodMetadata &existing : metadata.methods) {
				if (existing.name == method.name) {
					duplicate = true;
					break;
				}
			}
			if (!duplicate) {
				metadata.methods.push_back(method);
			}
		}
	}

	Array signals = root.get("signals", Array());
	for (const Variant &entry : signals) {
		if (entry.get_type() != Variant::DICTIONARY) {
			continue;
		}
		Dictionary d = entry;
		CppScriptSignalMetadata signal;
		signal.name = d.get("name", String());
		Array args = d.get("args", Array());
		for (const Variant &arg : args) {
			signal.args.push_back(String(arg));
		}
		if (!signal.name.is_empty()) {
			metadata.signals.push_back(signal);
		}
	}

	metadata.valid = true;
	return metadata;
}

String trimmed_identifier(const String &p_text) {
	String result = p_text.strip_edges();
	result = result.trim_prefix("public ").strip_edges();
	result = result.trim_prefix("virtual ").strip_edges();
	int ns = result.rfind("::");
	if (ns != -1) {
		result = result.substr(ns + 2);
	}
	return result.strip_edges();
}

// Read GCC/Clang make dependencies. The target is fixed with -MT, and make
// escapes spaces and backslashes in filenames.
Vector<String> read_dependencies(const String &p_path, const String &p_input) {
	Vector<String> paths;
	String contents = FileAccess::get_file_as_string(p_path);
	contents = contents.replace("\\\r\n", "").replace("\\\n", "");
	int colon = contents.find_char(':');
	if (colon < 0) {
		return paths;
	}
	String token;
	for (int i = colon + 1; i <= contents.length(); i++) {
		char32_t c = i < contents.length() ? contents[i] : ' ';
		if (c == '\\' && i + 1 < contents.length()) {
			char32_t next = contents[i + 1];
			if (next == ' ' || next == '\\' || next == '#' || next == ':') {
				token += String::chr(next);
				i++;
				continue;
			}
		}
		if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
			if (!token.is_empty()) {
				if (token != p_input) {
					paths.push_back(token);
				}
				token.clear();
			}
		} else {
			token += String::chr(c);
		}
	}
	return paths;
}

bool cached_library(const String &p_manifest, String &r_library, CppScriptCompileResult *r_result = nullptr) {
	if (!FileAccess::exists(p_manifest)) {
		return false;
	}
	Variant parsed = JSON::parse_string(FileAccess::get_file_as_string(p_manifest));
	if (parsed.get_type() != Variant::DICTIONARY) {
		return false;
	}
	Dictionary manifest = parsed;
	String library = manifest.get("library", String());
	Array dependencies = manifest.get("dependencies", Array());
	if (library.is_empty() || !FileAccess::exists(library)) {
		return false;
	}
	for (const Variant &entry : dependencies) {
		if (entry.get_type() != Variant::DICTIONARY) {
			return false;
		}
		Dictionary dependency = entry;
		String path = dependency.get("path", String());
		String digest = dependency.get("sha256", String());
		if (path.is_empty() || digest.is_empty() || !FileAccess::exists(path) || FileAccess::get_sha256(path) != digest) {
			return false;
		}
		if (r_result) {
			r_result->dependency_paths.push_back(path);
			r_result->dependency_hashes.push_back(digest);
		}
	}
	r_library = library;
	return true;
}

} // namespace

bool CppScriptCompiledLibrary::_load(const String &p_path) {
	library_path = p_path;
	Error err = OS::get_singleton()->open_dynamic_library(p_path, library_handle, nullptr);
	if (err != OK || !library_handle) {
		library_path.clear();
		library_handle = nullptr;
		return false;
	}

	void *symbol = nullptr;
	err = OS::get_singleton()->get_dynamic_library_symbol_handle(library_handle, "cppscript_get_library", symbol, false);
	if (err != OK || !symbol) {
		OS::get_singleton()->close_dynamic_library(library_handle);
		library_handle = nullptr;
		library_path.clear();
		return false;
	}

	CppScriptGetLibraryFn fn_get_library = nullptr;
	static_assert(sizeof(fn_get_library) == sizeof(symbol), "Unexpected function pointer size.");
	std::memcpy(&fn_get_library, &symbol, sizeof(fn_get_library));
	library = fn_get_library ? fn_get_library() : nullptr;
	if (!library || library->abi_version != CPPSCRIPT_RUNTIME_ABI_VERSION || !library->get_metadata_json) {
		OS::get_singleton()->close_dynamic_library(library_handle);
		library_handle = nullptr;
		library = nullptr;
		library_path.clear();
		return false;
	}

	if (library->set_api) {
		library->set_api(cppscript_get_runtime_api());
	}

	String metadata_error;
	metadata = parse_metadata_json(String::utf8(library->get_metadata_json()), &metadata_error);
	if (!metadata.valid) {
		OS::get_singleton()->close_dynamic_library(library_handle);
		library_handle = nullptr;
		library = nullptr;
		library_path.clear();
		return false;
	}
	register_loaded_library(library_path);
	return true;
}

Ref<CppScriptCompiledLibrary> CppScriptCompiledLibrary::load(const String &p_path, String *r_error) {
	Ref<CppScriptCompiledLibrary> result;
	result.instantiate();
	if (!result->_load(p_path)) {
		if (r_error) {
			*r_error = vformat("Failed to load compiled CppScript library: %s", p_path);
		}
		return Ref<CppScriptCompiledLibrary>();
	}
	return result;
}

CppScriptCompiledLibrary::~CppScriptCompiledLibrary() {
	if (library_handle) {
		OS::get_singleton()->close_dynamic_library(library_handle);
		library_handle = nullptr;
		library = nullptr;
		unregister_loaded_library(library_path);
	}
}

String CppScriptCompiler::resolve_target_platform() {
	String target = String(ProjectSettings::get_singleton()->get_setting("cppscript/compiler/target_platform", String("auto"))).to_lower();
	if (!target.is_empty() && target != "auto") {
		return target;
	}
	const String os_name = OS::get_singleton()->get_name().to_lower();
	if (os_name.contains("windows")) {
		return "windows";
	}
	if (os_name.contains("macos") || os_name.contains("osx")) {
		return "macos";
	}
	if (os_name.contains("android")) {
		return "android";
	}
	if (os_name.contains("ios")) {
		return "ios";
	}
	if (os_name.contains("web")) {
		return "web";
	}
	return "linux";
}

String CppScriptCompiler::library_suffix_for_target(const String &p_target) {
	const String target = p_target.to_lower();
	if (target == "windows") {
		return "dll";
	}
	if (target == "macos") {
		return "dylib";
	}
	if (target == "web") {
		// Emscripten side modules are emitted as .wasm.
		return "wasm";
	}
	return "so";
}

String CppScriptCompiler::library_suffix() {
	return library_suffix_for_target(resolve_target_platform());
}

bool CppScriptCompiler::probe_toolchain(const String &p_target, String *r_info, String *r_error) {
	const String target = p_target.is_empty() ? resolve_target_platform() : p_target.to_lower();
	String compiler = ProjectSettings::get_singleton()->get_setting("cppscript/compiler/compiler_path", String("g++"));
	if (compiler.is_empty()) {
		compiler = "g++";
	}
	List<String> args;
	args.push_back("--version");
	String output;
	int exit_code = -1;
	const Error err = OS::get_singleton()->execute(compiler, args, &output, &exit_code, true);
	if (err != OK) {
		if (r_error != nullptr) {
			*r_error = vformat("compiler '%s' could not be started. Check 'cppscript/compiler/compiler_path'.", compiler);
		}
		return false;
	}
	if (exit_code != 0) {
		if (r_error != nullptr) {
			*r_error = vformat("compiler '%s' exited with code %d when asked for its version.", compiler, exit_code);
		}
		return false;
	}
	const String include_dir = get_include_dir();
	if (include_dir.is_empty()) {
		if (r_error != nullptr) {
			*r_error = "runtime headers not found. Set 'cppscript/compiler/include_path' in Project Settings.";
		}
		return false;
	}
	if (r_info != nullptr) {
		*r_info = vformat("compiler: %s (%s)\ntarget platform: %s\nlibrary suffix: .%s\nruntime headers: %s",
				compiler, output.get_slice("\n", 0).strip_edges(), target, library_suffix_for_target(target), include_dir);
	}
	return true;
}

String CppScriptCompiler::get_include_dir() {
	String configured = ProjectSettings::get_singleton()->get_setting("cppscript/compiler/include_path", String());
	if (!configured.is_empty()) {
		if (configured.begins_with("res://")) {
			configured = ProjectSettings::get_singleton()->globalize_path(configured);
		}
		if (FileAccess::exists(configured.path_join("cppscript/cppscript.hpp"))) {
			return configured;
		}
	}

	Vector<String> candidates;
	String exe_dir = OS::get_singleton()->get_executable_path().get_base_dir();
	candidates.push_back(exe_dir.path_join("../modules/cppscript/include").simplify_path());
	candidates.push_back(exe_dir.path_join("modules/cppscript/include").simplify_path());
	candidates.push_back(exe_dir.path_join("../include/cppscript").simplify_path());
	String pwd = OS::get_singleton()->get_environment("PWD");
	if (!pwd.is_empty()) {
		candidates.push_back(pwd.path_join("modules/cppscript/include").simplify_path());
	}
	candidates.push_back(ProjectSettings::get_singleton()->globalize_path("res://modules/cppscript/include").simplify_path());
	candidates.push_back(ProjectSettings::get_singleton()->globalize_path("res://addons/cppscript/include").simplify_path());
	candidates.push_back(ProjectSettings::get_singleton()->globalize_path("res://cppscript/include").simplify_path());
	candidates.push_back(ProjectSettings::get_singleton()->globalize_path("res://include/cppscript").simplify_path());

	for (const String &candidate : candidates) {
		if (FileAccess::exists(candidate.path_join("cppscript/cppscript.hpp"))) {
			return candidate;
		}
	}
	return String();
}

String CppScriptCompiler::get_cache_dir() {
	String base;
	if (!ProjectSettings::get_singleton()->get_resource_path().is_empty()) {
		base = ProjectSettings::get_singleton()->globalize_path(ProjectSettings::get_singleton()->get_project_data_path());
	} else {
		base = OS::get_singleton()->get_user_data_dir().path_join("cppscript_cache");
	}
	String cache_dir = base.path_join("cppscript_cache");
	DirAccess::make_dir_recursive_absolute(cache_dir);
	return cache_dir;
}

namespace {

// Returns a copy of the source with comments and string/char literal contents replaced by spaces.
// The length and line layout are preserved, so positions found in the result also index the original.
String mask_comments_and_literals(const String &p_source) {
	const int length = p_source.length();
	Vector<char32_t> out;
	out.resize(length);
	char32_t *dst = out.ptrw();
	int i = 0;
	while (i < length) {
		const char32_t c = p_source[i];
		const char32_t next = i + 1 < length ? p_source[i + 1] : 0;
		if (c == '/' && next == '/') {
			while (i < length && p_source[i] != '\n') {
				dst[i++] = ' ';
			}
		} else if (c == '/' && next == '*') {
			dst[i++] = ' ';
			dst[i++] = ' ';
			while (i < length && !(p_source[i] == '*' && i + 1 < length && p_source[i + 1] == '/')) {
				dst[i] = p_source[i] == '\n' ? '\n' : ' ';
				i++;
			}
			for (int k = 0; k < 2 && i < length; k++) {
				dst[i++] = ' ';
			}
		} else if (c == '"' || c == '\'') {
			const char32_t quote = c;
			dst[i++] = quote;
			while (i < length && p_source[i] != quote && p_source[i] != '\n') {
				if (p_source[i] == '\\' && i + 1 < length) {
					dst[i++] = ' ';
				}
				dst[i++] = ' ';
			}
			if (i < length && p_source[i] == quote) {
				dst[i++] = quote;
			}
		} else {
			dst[i++] = c;
		}
	}
	out.push_back(0);
	return String(out.ptr());
}

} // namespace

CppScriptMetadata CppScriptCompiler::parse_source_metadata(const String &p_source) {
	// Markers inside comments or string literals do not count, so match on the masked text
	// and read the arguments from the original source at the same positions.
	const String masked = mask_comments_and_literals(p_source);
	CppScriptMetadata metadata;
	const String macro = "CPPSCRIPT_CLASS(";
	int class_pos = masked.find(macro);
	if (class_pos != -1) {
		int start = class_pos + macro.length();
		int end = masked.find(")", start);
		if (end != -1) {
			String args = p_source.substr(start, end - start);
			int comma = args.find(",");
			if (comma != -1) {
				metadata.class_name = trimmed_identifier(args.substr(0, comma));
				String base = args.substr(comma + 1).strip_edges();
				base = base.trim_prefix("public ").trim_prefix("protected ").trim_prefix("private ").strip_edges();
				if (base.length() >= 2 && base.begins_with("\"") && base.ends_with("\"")) {
					// A quoted base names the engine class directly, e.g. CPPSCRIPT_CLASS(MyNode, "Node2D").
					base = base.substr(1, base.length() - 2).strip_edges();
				}
				if (base.is_empty()) {
					base = "Node";
				}
				metadata.base_name = trimmed_identifier(base);
				metadata.valid = !metadata.class_name.is_empty();
			}
		}
	}
	metadata.is_tool = masked.contains("CPPSCRIPT_TOOL");
	metadata.is_abstract = masked.contains("CPPSCRIPT_ABSTRACT");
	return metadata;
}

void CppScriptCompiler::parse_diagnostics(const String &p_output, const String &p_source_path, Vector<CppScriptDiagnostic> *r_diagnostics) {
	Vector<String> lines = p_output.split("\n");
	for (String line : lines) {
		line = line.strip_edges(true, false);
		if (line.is_empty()) {
			continue;
		}
		String marker;
		bool warning = false;
		const char *markers[] = { ": fatal error:", ": error:", ": warning:" };
		for (int i = 0; i < 3; i++) {
			if (line.find(markers[i]) != -1) {
				marker = markers[i];
				warning = i == 2;
				break;
			}
		}
		if (marker.is_empty()) {
			continue;
		}
		int marker_pos = line.find(marker);
		String prefix = line.substr(0, marker_pos);
		String message = line.substr(marker_pos + marker.length()).strip_edges();
		String path = p_source_path;
		int line_number = 0;
		int column = 0;
		// Parse the location from the right so paths containing colons
		// (such as `res://` or Windows drive letters) are preserved.
		int last_colon = prefix.rfind(":");
		if (last_colon != -1) {
			String tail = prefix.substr(last_colon + 1);
			if (tail.is_valid_int()) {
				int prev_colon = prefix.rfind(":", last_colon - 1);
				String middle = prev_colon != -1 ? prefix.substr(prev_colon + 1, last_colon - prev_colon - 1) : String();
				if (prev_colon != -1 && middle.is_valid_int()) {
					path = prefix.substr(0, prev_colon);
					line_number = middle.to_int();
					column = tail.to_int();
				} else {
					path = prefix.substr(0, last_colon);
					line_number = tail.to_int();
				}
			}
		}

		CppScriptDiagnostic diagnostic;
		diagnostic.path = path;
		diagnostic.line = line_number;
		diagnostic.column = column;
		diagnostic.message = message;
		diagnostic.warning = warning;
		r_diagnostics->push_back(diagnostic);
	}
}

CppScriptCompileResult CppScriptCompiler::compile(const String &p_source, const String &p_script_path, bool p_force, const String &p_target_override) {
	const uint64_t start_usec = OS::get_singleton()->get_ticks_usec();
	CppScriptCompileResult result = _compile_uncached(p_source, p_script_path, p_force, p_target_override);
	const uint64_t duration_usec = OS::get_singleton()->get_ticks_usec() - start_usec;

	CppScriptBuildRecord record;
	record.script_path = p_script_path;
	record.success = result.success;
	record.from_cache = result.from_cache;
	record.duration_usec = duration_usec;
	record.error = result.error;

	MutexLock lock(build_telemetry_mutex);
	build_telemetry_stats.requests++;
	if (result.from_cache) {
		build_telemetry_stats.cache_hits++;
	}
	if (!result.success) {
		build_telemetry_stats.failures++;
	}
	build_telemetry_stats.last_duration_usec = duration_usec;
	build_telemetry_stats.total_duration_usec += duration_usec;
	build_telemetry_history.push_back(record);
	if (build_telemetry_history.size() > BUILD_TELEMETRY_HISTORY_LIMIT) {
		build_telemetry_history.remove_at(0);
	}
	return result;
}

CppScriptBuildStats CppScriptCompiler::get_build_stats() {
	MutexLock lock(build_telemetry_mutex);
	return build_telemetry_stats;
}

Vector<CppScriptBuildRecord> CppScriptCompiler::get_build_history() {
	MutexLock lock(build_telemetry_mutex);
	return build_telemetry_history;
}

double CppScriptCompiler::monitor_last_compile_ms() {
	return (double)get_build_stats().last_duration_usec / 1000.0;
}

double CppScriptCompiler::monitor_failed_compiles() {
	return (double)get_build_stats().failures;
}

CppScriptCompileResult CppScriptCompiler::compile_for_target(const String &p_source, const String &p_script_path, const String &p_target_platform) {
	return compile(p_source, p_script_path, false, p_target_platform);
}

CppScriptCompileResult CppScriptCompiler::_compile_uncached(const String &p_source, const String &p_script_path, bool p_force, const String &p_target_override) {
	CppScriptCompileResult result;
	result.configuration_hash = compilation_configuration_hash();

	String include_dir = get_include_dir();
	if (include_dir.is_empty()) {
		result.error = "Cannot find the CppScript runtime headers (cppscript/cppscript.hpp). Set 'cppscript/compiler/include_path' in Project Settings.";
		return result;
	}

	String source_file_path = p_script_path;
	bool was_res_path = source_file_path.begins_with("res://") || source_file_path.begins_with("user://");
	if (was_res_path) {
		source_file_path = ProjectSettings::get_singleton()->globalize_path(source_file_path);
	}

	String compiler_path = ProjectSettings::get_singleton()->get_setting("cppscript/compiler/compiler_path", String("g++"));
	if (compiler_path.is_empty()) {
		compiler_path = "g++";
	}
	String extra_flags = ProjectSettings::get_singleton()->get_setting("cppscript/compiler/extra_flags", String());
	String defines = ProjectSettings::get_singleton()->get_setting("cppscript/compiler/defines", String());
	String optimization = ProjectSettings::get_singleton()->get_setting("cppscript/compiler/optimization", String("-O0"));
	// An explicit override (export cross-compile) beats the project setting;
	// "auto" resolves to the host platform family. Everything downstream of
	// this point (hash, suffix, shared flags, defines) follows the target.
	String target_platform = p_target_override.is_empty() ? resolve_target_platform() : p_target_override.to_lower();
	bool warnings_as_errors = ProjectSettings::get_singleton()->get_setting("cppscript/compiler/warnings_as_errors", false);
	bool enable_breakpoints = ProjectSettings::get_singleton()->get_setting("cppscript/debug/enable_breakpoints", true);
	bool sdk_full_api = ProjectSettings::get_singleton()->get_setting("cppscript/compiler/sdk_full_api", true);

	String cache_dir = get_cache_dir();
	if (cache_dir.is_empty()) {
		result.error = "Cannot determine the CppScript cache directory.";
		return result;
	}

	String header_path = include_dir.path_join("cppscript/cppscript.hpp");
	String runtime_header_path = include_dir.path_join("cppscript/cppscript_runtime.h");
	String header_source = FileAccess::get_file_as_string(header_path);
	String runtime_header_source = FileAccess::get_file_as_string(runtime_header_path);

	String hash_input = p_source;
	hash_input += "\n--" + source_file_path;
	hash_input += "\n--" + String::num_uint64(CPPSCRIPT_RUNTIME_ABI_VERSION);
	hash_input += "\n--" + compiler_path;
	hash_input += "\n--" + extra_flags;
	hash_input += "\n--" + defines;
	hash_input += "\n--" + optimization;
	hash_input += "\n--" + target_platform;
	hash_input += "\n--" + String(warnings_as_errors ? "Werror" : "");
	hash_input += "\n--" + String(enable_breakpoints ? "dbg" : "nodebug");
	hash_input += "\n--" + String(sdk_full_api ? "full" : "lite");
	// Covers the resolved compiler binary (path, mtime, size) and the include directory.
	hash_input += "\n--" + result.configuration_hash;
	hash_input += "\n--" + header_source;
	hash_input += "\n--" + runtime_header_source;
	String hash = hash_input.sha256_text();

	String manifest_path = cache_dir.path_join(hash + ".json");

	MutexLock compile_lock(compiler_mutex);

	if (!p_force && cached_library(manifest_path, result.output_path, &result)) {
		result.success = true;
		result.from_cache = true;
		return result;
	}

	// Never overwrite a library that may still be loaded by an instance.
	String build_id = String::num_uint64(OS::get_singleton()->get_process_id()) + "-" + String::num_uint64(OS::get_singleton()->get_ticks_usec());
	String output_path = cache_dir.path_join(hash + "-" + build_id + "." + library_suffix_for_target(target_platform));
	String dependency_path = cache_dir.path_join(hash + "-" + build_id + ".d");
	result.output_path = output_path;

	// Compile the exact source string (which may come from the editor and
	// differ from what is currently on disk). The generated translation unit
	// lives in the cache directory, while the original script directory is
	// added as an include path so relative `#include` directives keep working.
	String compile_input_path = cache_dir.path_join(hash + ".cpp");
	{
		Ref<FileAccess> input_file = FileAccess::open(compile_input_path, FileAccess::WRITE);
		if (input_file.is_null()) {
			result.error = vformat("Cannot write CppScript compilation input: %s", compile_input_path);
			return result;
		}
		String escaped_path = p_script_path.is_empty() ? String("cppscript.cpp") : p_script_path;
		escaped_path = escaped_path.replace("\\", "\\\\").replace("\"", "\\\"");
		input_file->store_string("#line 1 \"" + escaped_path + "\"\n" + p_source);
	}

	List<String> args;
	args.push_back("-std=c++17");
	// Shared-library flags follow the *target* platform, so a cross compiler
	// produces a library that actually loads on the target.
	if (target_platform == "windows") {
		args.push_back("-shared");
	} else if (target_platform == "macos") {
		args.push_back("-dynamiclib");
		args.push_back("-fPIC");
	} else if (target_platform == "web") {
		// Emscripten side module, loadable by a WASM host.
		args.push_back("-sSIDE_MODULE=1");
		args.push_back("-fPIC");
	} else {
		args.push_back("-shared");
		args.push_back("-fPIC");
	}
	// Hide all symbols except the explicitly exported `cppscript_get_library`
	// entry point. This keeps separately compiled script libraries isolated so
	// hot reload cannot resolve symbols against a previously loaded version.
	args.push_back("-fvisibility=hidden");
	if (!optimization.is_empty()) {
		args.push_back(optimization);
	}
	if (enable_breakpoints) {
		args.push_back("-g");
	}
	if (warnings_as_errors) {
		args.push_back("-Werror");
	}
	if (!compiler_path.to_lower().contains("clang")) {
		args.push_back("-Wno-pmf-conversions");
	}
	if (!defines.is_empty()) {
		Vector<String> def_list = defines.split(";", false);
		// Also support space-separated.
		if (def_list.size() == 1 && defines.contains(" ") && !defines.contains(";")) {
			def_list = defines.split(" ", false);
		}
		for (String d : def_list) {
			d = d.strip_edges();
			if (d.is_empty()) {
				continue;
			}
			if (!d.begins_with("-D")) {
				d = "-D" + d;
			}
			args.push_back(d);
		}
	}
	if (!sdk_full_api) {
		args.push_back("-DCPPSCRIPT_LITE_API");
	}
	// The resolved target is always defined, including for "auto" (host) builds,
	// so script code can branch on CPPSCRIPT_TARGET_* reliably.
	args.push_back("-DCPPSCRIPT_TARGET_" + target_platform.to_upper());
	args.push_back("-I" + include_dir);
	if (!source_file_path.is_empty()) {
		String source_dir = source_file_path.get_base_dir();
		if (!source_dir.is_empty() && DirAccess::dir_exists_absolute(source_dir)) {
			args.push_back("-I" + source_dir);
		}
	}
	if (!extra_flags.is_empty()) {
		Vector<String> flag_list = extra_flags.split(" ", false);
		for (const String &flag : flag_list) {
			args.push_back(flag);
		}
	}

	args.push_back("-MMD");
	args.push_back("-MF");
	args.push_back(dependency_path);
	args.push_back("-MT");
	args.push_back("cppscript");
	args.push_back(compile_input_path);
	args.push_back("-o");
	args.push_back(output_path);

	String output;
	int exit_code = -1;
	Error exec_error = OS::get_singleton()->execute(compiler_path, args, &output, &exit_code, true);
	result.full_output = output;
	if (exec_error != OK) {
		result.error = vformat("Failed to run C++ compiler '%s'.", compiler_path);
		return result;
	}

	parse_diagnostics(output, p_script_path, &result.diagnostics);
	for (CppScriptDiagnostic &diagnostic : result.diagnostics) {
		if (diagnostic.path == compile_input_path || diagnostic.path.ends_with(compile_input_path.get_file())) {
			diagnostic.path = p_script_path;
		}
	}
	if (exit_code != 0) {
		if (FileAccess::exists(dependency_path)) {
			for (const String &path : read_dependencies(dependency_path, compile_input_path)) {
				String digest = FileAccess::get_sha256(path);
				result.dependency_paths.push_back(path);
				result.dependency_hashes.push_back(digest);
			}
			DirAccess::remove_absolute(dependency_path);
		}
		String include_prefix = "#include \"";
		PackedStringArray source_lines = p_source.split("\n");
		String source_dir = source_file_path.get_base_dir();
		for (const String &line : source_lines) {
			String stripped = line.strip_edges();
			if (!stripped.begins_with(include_prefix)) {
				continue;
			}
			int end_quote = stripped.find("\"", include_prefix.length());
			if (end_quote == -1) {
				continue;
			}
			String include_name = stripped.substr(include_prefix.length(), end_quote - include_prefix.length());
			String include_path = source_dir.path_join(include_name);
			if (!FileAccess::exists(include_path)) {
				include_path = include_dir.path_join(include_name);
			}
			String digest = FileAccess::exists(include_path) ? FileAccess::get_sha256(include_path) : String();
			result.dependency_paths.push_back(include_path);
			result.dependency_hashes.push_back(digest);
		}
		if (FileAccess::exists(output_path)) {
			DirAccess::remove_absolute(output_path);
		}
		for (const CppScriptDiagnostic &diagnostic : result.diagnostics) {
			if (!diagnostic.warning) {
				result.error = vformat("Line %d, column %d: %s", diagnostic.line, diagnostic.column, diagnostic.message);
				break;
			}
		}
		if (result.error.is_empty()) {
			result.error = output.strip_edges();
			if (result.error.is_empty()) {
				result.error = vformat("C++ compiler exited with code %d.", exit_code);
			}
		}
		return result;
	}

	if (!FileAccess::exists(output_path)) {
		result.error = vformat("C++ compiler succeeded but did not produce '%s'.", output_path);
		return result;
	}

	Vector<String> dependencies = read_dependencies(dependency_path, compile_input_path);
	Array entries;
	bool cacheable = FileAccess::exists(dependency_path);
	for (const String &path : dependencies) {
		String digest = FileAccess::get_sha256(path);
		if (digest.is_empty()) {
			cacheable = false;
			break;
		}
		result.dependency_paths.push_back(path);
		result.dependency_hashes.push_back(digest);
		Dictionary entry;
		entry["path"] = path;
		entry["sha256"] = digest;
		entries.push_back(entry);
	}
	if (FileAccess::exists(dependency_path)) {
		DirAccess::remove_absolute(dependency_path);
	}
	if (cacheable) {
		Dictionary manifest;
		manifest["library"] = output_path;
		manifest["dependencies"] = entries;
		Ref<FileAccess> file = FileAccess::open(manifest_path, FileAccess::WRITE);
		if (file.is_valid()) {
			file->store_string(JSON::stringify(manifest));
		}
	}

	result.success = true;
	return result;
}

int CppScriptCompiler::clear_cache() {
	String cache_dir = get_cache_dir();
	if (cache_dir.is_empty()) {
		return -1;
	}
	MutexLock compile_lock(compiler_mutex);
	int removed = 0;
	for (const String &file_name : DirAccess::get_files_at(cache_dir)) {
		String file_path = cache_dir.path_join(file_name);
		if (is_library_loaded(file_path)) {
			continue;
		}
		if (DirAccess::remove_absolute(file_path) == OK) {
			removed++;
		}
	}
	{
		MutexLock lock(validation_cache_mutex);
		validation_cache.clear();
	}
	return removed;
}

int CppScriptCompiler::prune_cache(int p_keep_builds) {
	String cache_dir = get_cache_dir();
	if (cache_dir.is_empty()) {
		return -1;
	}
	MutexLock compile_lock(compiler_mutex);
	p_keep_builds = MAX(p_keep_builds, 1);

	// Group build artifacts by the source hash they were compiled from. A build artifact is named
	// "<sha256>-<pid>-<ticks>.<ext>" with an optional "<sha256>-<pid>-<ticks>.d" beside it; the
	// per-hash manifest and the generated input are named "<sha256>.json" / "<sha256>.cpp".
	HashMap<String, Vector<String>> builds;
	for (const String &file_name : DirAccess::get_files_at(cache_dir)) {
		const int dash = file_name.find("-");
		if (dash != 64 || !file_name.contains(".")) {
			continue;
		}
		builds[file_name.substr(0, dash)].push_back(file_name);
	}

	int removed = 0;
	for (KeyValue<String, Vector<String>> &entry : builds) {
		Vector<String> artifacts;
		for (const String &file_name : entry.value) {
			if (!file_name.ends_with(".d")) {
				artifacts.push_back(file_name);
			}
		}
		if (artifacts.size() <= p_keep_builds) {
			continue;
		}

		// Newest first: the modification time is the only ordering that holds across editor sessions.
		Vector<Pair<uint64_t, String>> by_time;
		for (const String &file_name : artifacts) {
			by_time.push_back(Pair<uint64_t, String>(FileAccess::get_modified_time(cache_dir.path_join(file_name)), file_name));
		}
		by_time.sort();

		for (int i = 0; i < by_time.size() - p_keep_builds; i++) {
			const String file_path = cache_dir.path_join(by_time[i].second);
			if (is_library_loaded(file_path)) {
				continue;
			}
			const String dependency_path = file_path.get_basename() + ".d";
			if (!is_library_loaded(dependency_path) && DirAccess::remove_absolute(dependency_path) == OK) {
				removed++;
			}
			if (DirAccess::remove_absolute(file_path) == OK) {
				removed++;
			}
		}
	}
	return removed;
}

void CppScriptCompiler::store_validation_result(const String &p_script_path, const String &p_source, const CppScriptCompileResult &p_result) {
	ValidationCacheEntry entry;
	entry.source = p_source;
	entry.result = p_result;
	MutexLock lock(validation_cache_mutex);
	validation_cache.insert(p_script_path, entry);
}

bool CppScriptCompiler::get_validation_result(const String &p_script_path, const String &p_source, CppScriptCompileResult &r_result) {
	MutexLock lock(validation_cache_mutex);
	HashMap<String, ValidationCacheEntry>::ConstIterator entry = validation_cache.find(p_script_path);
	if (!entry || entry->value.source != p_source) {
		return false;
	}
	r_result = entry->value.result;
	return true;
}

bool CppScriptCompiler::validation_result_is_current(const CppScriptCompileResult &p_result) {
	if (p_result.configuration_hash.is_empty() || p_result.configuration_hash != compilation_configuration_hash()) {
		return false;
	}
	if (!p_result.success) {
		return false;
	}
	for (int i = 0; i < p_result.dependency_paths.size(); i++) {
		if (i >= p_result.dependency_hashes.size()) {
			return false;
		}
		bool dependency_exists = FileAccess::exists(p_result.dependency_paths[i]);
		if (p_result.dependency_hashes[i].is_empty()) {
			if (dependency_exists) {
				return false;
			}
		} else if (!dependency_exists || FileAccess::get_sha256(p_result.dependency_paths[i]) != p_result.dependency_hashes[i]) {
			return false;
		}
	}
	return true;
}
