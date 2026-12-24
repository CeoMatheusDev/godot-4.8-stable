/**************************************************************************/
/*  cppscript.cpp                                                         */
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

#include "cppscript.h"

#include "cppscript_instance.h"
#include "cppscript_language.h"
#include "cppscript_runtime_api.h"

#include "core/config/project_settings.h"
#include "core/io/dir_access.h"
#include "core/io/file_access.h"
#include "core/io/resource_loader.h"
#include "core/config/engine.h"
#include "core/object/class_db.h"
#include "core/object/callable_mp.h"
#include "core/object/script_language.h"
#include "core/os/os.h"
#include "core/string/print_string.h"

#ifdef TOOLS_ENABLED
#include "editor/script/script_editor_base.h"
#include "editor/script/script_editor_plugin.h"
#endif
#include "scene/main/scene_tree.h"

Variant::Type cppscript_variant_type_from_name(const String &p_type) {
	String type = p_type.strip_edges();
	if (type.begins_with("godot::")) {
		type = type.substr(7);
	}
	if (type == "bool") {
		return Variant::BOOL;
	}
	if (type == "int" || type == "unsigned int" || type == "long" || type == "long long" || type == "unsigned long" || type == "unsigned long long" || type == "int32_t" || type == "int64_t" || type == "uint32_t" || type == "uint64_t") {
		return Variant::INT;
	}
	if (type == "float" || type == "double") {
		return Variant::FLOAT;
	}
	if (type == "String" || type == "std::string") {
		return Variant::STRING;
	}
	if (type == "Vector2") {
		return Variant::VECTOR2;
	}
	if (type == "Vector3") {
		return Variant::VECTOR3;
	}
	if (type == "Color") {
		return Variant::COLOR;
	}
	if (type == "void") {
		return Variant::NIL;
	}
	if (type == "Object" || type.begins_with("Node") || type == "Control" || type == "Resource" || type == "RefCounted") {
		return Variant::OBJECT;
	}
	return Variant::NIL;
}

PropertyInfo cppscript_property_info_from_metadata(const CppScriptPropertyMetadata &p_property) {
	uint32_t usage = PROPERTY_USAGE_DEFAULT | PROPERTY_USAGE_SCRIPT_VARIABLE;
	if (p_property.read_only) {
		usage |= PROPERTY_USAGE_READ_ONLY;
	}
	return PropertyInfo(cppscript_variant_type_from_name(p_property.type), p_property.name, PROPERTY_HINT_NONE, String(), usage);
}

MethodInfo cppscript_method_info_from_metadata(const CppScriptMethodMetadata &p_method) {
	MethodInfo info;
	info.name = p_method.name;
	info.return_val = PropertyInfo(cppscript_variant_type_from_name(p_method.return_type), String());
	info.flags = METHOD_FLAG_NORMAL;
	for (const String &arg_type : p_method.args) {
		info.arguments.push_back(PropertyInfo(cppscript_variant_type_from_name(arg_type), String()));
	}
	return info;
}

MethodInfo cppscript_signal_info_from_metadata(const CppScriptSignalMetadata &p_signal) {
	MethodInfo info;
	info.name = p_signal.name;
	info.return_val = PropertyInfo(Variant::NIL, String());
	info.flags = METHOD_FLAG_NORMAL;
	for (const String &arg_type : p_signal.args) {
		info.arguments.push_back(PropertyInfo(cppscript_variant_type_from_name(arg_type), String()));
	}
	return info;
}

CppScript::CppScript() {
	if (CppScriptLanguage::get_singleton()) {
		CppScriptLanguage::get_singleton()->register_script(this);
	}
}

CppScript::ExecutionGuard::ExecutionGuard(CppScript *p_script) :
		script(p_script) {
	if (script) {
		MutexLock lock(script->lifecycle_mutex);
		script->active_calls++;
	}
}

CppScript::ExecutionGuard::~ExecutionGuard() {
	if (script) {
		MutexLock lock(script->lifecycle_mutex);
		script->active_calls--;
	}
}

CppScript::~CppScript() {
#ifdef TOOLS_ENABLED
	if (async_compile_thread.is_started()) {
		async_compile_thread.wait_to_finish();
	}
#endif
	if (CppScriptLanguage::get_singleton()) {
		CppScriptLanguage::get_singleton()->unregister_script(this);
	}
}

void CppScript::_bind_methods() {
#ifdef TOOLS_ENABLED
	ClassDB::bind_method(D_METHOD("_finish_async_compile"), &CppScript::_finish_async_compile);
	ClassDB::bind_method(D_METHOD("compile_async"), &CppScript::compile_async);
	ClassDB::bind_method(D_METHOD("compile_for_validation", "source"), &CppScript::compile_for_validation);
	ADD_SIGNAL(MethodInfo("compilation_finished", PropertyInfo(Variant::BOOL, "success")));
#endif
}

Error CppScript::load_source_code(const String &p_path) {
	Error err;
	Ref<FileAccess> file = FileAccess::open(p_path, FileAccess::READ, &err);
	if (err != OK || file.is_null()) {
		return err != OK ? err : ERR_CANT_OPEN;
	}
	source_code = file->get_as_utf8_string();
#ifdef TOOLS_ENABLED
	MutexLock async_lock(async_compile_mutex);
	source_generation++;
#endif
	return OK;
}

Error CppScript::load_precompiled(const String &p_path) {
	MutexLock lock(lifecycle_mutex);
	ERR_FAIL_COND_V(!instances.is_empty() || active_calls > 0, ERR_BUSY);
	String digest = FileAccess::get_sha256(p_path);
	ERR_FAIL_COND_V(digest.is_empty(), ERR_CANT_OPEN);
	String directory = ProjectSettings::get_singleton()->globalize_path("user://cppscript_cache");
	Error err = DirAccess::make_dir_recursive_absolute(directory);
	ERR_FAIL_COND_V(err != OK, err);
	String destination = directory.path_join(digest + "." + CppScriptCompiler::library_suffix());
	if (!FileAccess::exists(destination) || FileAccess::get_sha256(destination) != digest) {
		Vector<uint8_t> bytes = FileAccess::get_file_as_bytes(p_path, &err);
		ERR_FAIL_COND_V(err != OK || bytes.is_empty(), ERR_CANT_OPEN);
		// Publish only complete libraries, including when two game processes
		// start at the same time.
		String temporary = destination + "." + String::num_uint64(OS::get_singleton()->get_process_id()) + "-" + String::num_uint64(OS::get_singleton()->get_ticks_usec()) + ".tmp";
		Ref<FileAccess> file = FileAccess::open(temporary, FileAccess::WRITE, &err);
		ERR_FAIL_COND_V(err != OK || file.is_null(), ERR_CANT_CREATE);
		bool stored = file->store_buffer(bytes);
		file.unref();
		if (!stored || FileAccess::get_sha256(temporary) != digest) {
			DirAccess::remove_absolute(temporary);
			return ERR_CANT_CREATE;
		}
		err = DirAccess::rename_absolute(temporary, destination);
		if (err != OK) {
			DirAccess::remove_absolute(temporary);
			ERR_FAIL_COND_V(FileAccess::get_sha256(destination) != digest, err);
		}
	}
	String load_error;
	Ref<CppScriptCompiledLibrary> compiled = CppScriptCompiledLibrary::load(destination, &load_error);
	if (compiled.is_null()) {
		compile_error = load_error;
		return ERR_CANT_OPEN;
	}
	library = compiled;
	metadata = compiled->get_metadata();
	CppScriptMetadata parsed = CppScriptCompiler::parse_source_metadata(source_code);
	metadata.is_tool = parsed.is_tool;
	metadata.is_abstract = parsed.is_abstract;
	valid = true;
	_rebuild_default_values();
	return OK;
}

bool CppScript::can_instantiate() const {
#ifdef TOOLS_ENABLED
	return valid && !metadata.is_abstract && (is_tool() || ScriptServer::is_scripting_enabled()) && !Engine::get_singleton()->is_recovery_mode_hint();
#else
	return valid && !metadata.is_abstract;
#endif
}

Ref<Script> CppScript::get_base_script() const {
	if (metadata.base_name.is_empty()) {
		return Ref<Script>();
	}
	// Script-to-script inheritance: resolve base_name as a global CppScript class.
	if (ScriptServer::is_global_class(metadata.base_name)) {
		String path = ScriptServer::get_global_class_path(metadata.base_name);
		if (!path.is_empty()) {
			Ref<Resource> res = ResourceLoader::load(path);
			Ref<Script> base = Object::cast_to<Script>(*res);
			if (base.is_valid() && base->get_language() == get_language()) {
				return base;
			}
		}
		if (CppScriptLanguage::get_singleton()) {
			for (CppScript *script : CppScriptLanguage::get_singleton()->get_scripts()) {
				if (script->get_global_name() == metadata.base_name) {
					return Ref<Script>(script);
				}
			}
		}
	}
	// Native base (Node, Resource, etc.) has no Script base.
	return Ref<Script>();
}

StringName CppScript::get_global_name() const {
	return StringName(metadata.class_name);
}

bool CppScript::inherits_script(const Ref<Script> &p_script) const {
	if (p_script.ptr() == this) {
		return true;
	}
	Ref<Script> base = get_base_script();
	if (base.is_valid()) {
		return base->inherits_script(p_script);
	}
	return false;
}

StringName CppScript::get_instance_base_type() const {
	if (!metadata.base_name.is_empty()) {
		return StringName(metadata.base_name);
	}
	return StringName("Object");
}

void CppScript::_clear_instances_from_metadata() {
}

ScriptInstance *CppScript::instance_create(Object *p_this) {
	MutexLock lock(lifecycle_mutex);
	ERR_FAIL_COND_V_MSG(reloading, nullptr, "Cannot create a CppScript instance during reload.");
	if (!valid && !source_code.is_empty()) {
		reload(false);
	}
	ERR_FAIL_COND_V_MSG(!valid, nullptr, "CppScript is invalid and cannot be instantiated.");
	if (is_abstract()) {
		return nullptr;
	}
	String base_type = metadata.base_name;
	if (!base_type.is_empty() && ClassDB::class_exists(base_type) && !p_this->is_class(base_type)) {
		ERR_FAIL_V_MSG(nullptr, vformat("CppScript inherits from native type '%s', so it cannot be attached to an object of type '%s'.", base_type, p_this->get_class()));
	}
	ERR_FAIL_COND_V(library.is_null(), nullptr);

	CppScriptInstance *instance = memnew(CppScriptInstance(Ref<CppScript>(this), p_this, library));
	if (!instance->is_instance_valid()) {
		memdelete(instance);
		return nullptr;
	}
	instances.insert(instance);
	return instance;
}

PlaceHolderScriptInstance *CppScript::placeholder_instance_create(Object *p_this) {
#ifdef TOOLS_ENABLED
	PlaceHolderScriptInstance *si = memnew(PlaceHolderScriptInstance(CppScriptLanguage::get_singleton(), Ref<Script>(this), p_this));
	placeholders.insert(si);
	_update_placeholders();
	return si;
#else
	return nullptr;
#endif
}

bool CppScript::has_source_code() const {
	return !source_code.is_empty();
}

String CppScript::get_source_code() const {
	return source_code;
}

void CppScript::set_source_code(const String &p_code) {
	MutexLock lock(lifecycle_mutex);
	if (source_code == p_code) {
		return;
	}
	source_code = p_code;
#ifdef TOOLS_ENABLED
	{
		MutexLock async_lock(async_compile_mutex);
		source_generation++;
	}
#endif
	CppScriptMetadata parsed = CppScriptCompiler::parse_source_metadata(source_code);
	if (parsed.valid && !valid) {
		parsed.is_tool = parsed.is_tool || metadata.is_tool;
		metadata.class_name = parsed.class_name;
		metadata.base_name = parsed.base_name;
		metadata.is_tool = parsed.is_tool;
		metadata.is_abstract = parsed.is_abstract;
	}
}

void CppScript::_rebuild_default_values() {
	default_values.clear();
	if (library.is_null()) {
		return;
	}
	const CppScriptLibrary *lib = library->get_library();
	if (!lib || !lib->create_instance || !lib->get_property || !lib->destroy_instance) {
		return;
	}
	void *temp = lib->create_instance(0);
	if (!temp) {
		return;
	}
	for (const CppScriptPropertyMetadata &prop : metadata.properties) {
		CharString prop_name = prop.name.utf8();
		CppScriptVariant value{};
		if (lib->get_property(temp, prop_name.get_data(), &value) == CPPSCRIPT_CALL_OK) {
			default_values[StringName(prop.name)] = cppscript_variant_from_c(value);
		}
	}
	lib->destroy_instance(temp);
}

Error CppScript::reload(bool p_keep_state) {
	return _reload(p_keep_state, true);
}

// Returns true when `p_owner` is still an instance of the base named by a CppScript.
// The base is either a native class (checked with ClassDB) or another CppScript global class
// (checked by walking the owner's script chain).
static bool owner_inherits_base(Object *p_owner, const String &p_base) {
	if (p_base.is_empty() || p_owner == nullptr) {
		return true;
	}
	if (ClassDB::class_exists(p_base)) {
		return p_owner->is_class(p_base);
	}
	Ref<Script> script = p_owner->get_script();
	while (script.is_valid()) {
		if (script->get_global_name() == StringName(p_base)) {
			return true;
		}
		script = script->get_base_script();
	}
	return false;
}

Error CppScript::_reload(bool p_keep_state, bool p_report_errors, const CppScriptCompileResult *p_precompiled) {
	MutexLock lock(lifecycle_mutex);
	// Native calls may call back into Godot and request a reload themselves.
	// Also reject reloads while another thread is using this generation.
	if (active_calls > 0) {
		return ERR_BUSY;
	}
	if (reloading) {
		return OK;
	}
	if (!instances.is_empty()) {
		if (!p_keep_state) {
			return ERR_ALREADY_IN_USE;
		}
		if (!GLOBAL_GET("cppscript/hot_reload/enabled")) {
			return ERR_UNAVAILABLE;
		}
		// Exported properties are always carried over to the new library (see prepare_reload).
		// Other C++ member state is not preserved.
	}
	reloading = true;

	String path = get_path();

	CppScriptMetadata parsed_source = CppScriptCompiler::parse_source_metadata(source_code);

	CppScriptCompileResult result = p_precompiled ? *p_precompiled : CppScriptCompiler::compile(source_code, path, false);
	if (result.success) {
		Ref<CppScriptCompiledLibrary> old_library = library;
		if (library.is_valid() && library->get_path() == result.output_path) {
			valid = true;
			compile_error.clear();
			cppscript_debug_set_error(String());
			metadata = library->get_metadata();
			metadata.is_tool = metadata.is_tool || parsed_source.is_tool;
			metadata.is_abstract = metadata.is_abstract || parsed_source.is_abstract;
			reloading = false;
#ifdef TOOLS_ENABLED
			_update_placeholders();
#endif
			return OK;
		}

		String load_error;
		Ref<CppScriptCompiledLibrary> new_library = CppScriptCompiledLibrary::load(result.output_path, &load_error);
		if (new_library.is_null()) {
			// The cached binary may be stale. Force a rebuild and retry once.
			CppScriptCompileResult forced;
			if (!p_precompiled) {
				forced = CppScriptCompiler::compile(source_code, path, true);
			}
			if (forced.success) {
				new_library = CppScriptCompiledLibrary::load(forced.output_path, &load_error);
			}
			if (new_library.is_null()) {
				compile_error = load_error;
				cppscript_debug_set_error(compile_error);
				if (p_report_errors) {
					ERR_PRINT(vformat("CppScript: %s", compile_error));
				}
				if (!valid || library.is_null()) {
					valid = false;
					library.unref();
					default_values.clear();
					metadata = parsed_source;
				}
				reloading = false;
				return ERR_CANT_OPEN;
			}
		}

		// Existing owners cannot change their native Godot class on reload.
		for (CppScriptInstance *instance : instances) {
			String base = new_library->get_metadata().base_name;
			if (!owner_inherits_base(instance->get_owner(), base)) {
				reloading = false;
				compile_error = "The new CppScript base class is incompatible with an existing owner.";
				return ERR_INVALID_DATA;
			}
		}
		Vector<CppScriptInstance *> instance_list;
		Vector<void *> prepared_instances;
		if (old_library != new_library) {
			for (CppScriptInstance *instance : instances) {
				void *prepared = instance->prepare_reload(new_library);
				if (!prepared) {
					// Leave every existing instance and the old library untouched.
					ExecutionGuard execution(this);
					const CppScriptLibrary *new_lib = new_library->get_library();
					for (void *value : prepared_instances) {
						new_lib->destroy_instance(value);
					}
					reloading = false;
					compile_error = "Could not create a replacement CppScript instance.";
					return ERR_CANT_CREATE;
				}
				instance_list.push_back(instance);
				prepared_instances.push_back(prepared);
			}
		}
		library = new_library;
		metadata = new_library->get_metadata();
		metadata.is_tool = metadata.is_tool || parsed_source.is_tool;
		metadata.is_abstract = metadata.is_abstract || parsed_source.is_abstract;
		compile_error.clear();
		cppscript_debug_set_error(String());
		valid = true;
		_rebuild_default_values();

		for (int i = 0; i < instance_list.size(); i++) {
			instance_list[i]->commit_reload(new_library, prepared_instances[i]);
		}
		reloading = false;
#ifdef TOOLS_ENABLED
		_update_placeholders();
#endif
		return OK;
	}

	compile_error = result.error;
	cppscript_debug_set_error(compile_error);
	if (!valid || library.is_null()) {
		// Initial compilation failed: keep the parsed metadata so the editor can
		// still show the script and its base type while the user fixes errors.
		valid = false;
		library.unref();
		default_values.clear();
		metadata = parsed_source;
	}
	reloading = false;
	if (p_report_errors) {
		ERR_PRINT(vformat("CppScript compilation failed for '%s': %s", path, compile_error));
	}
	return ERR_COMPILATION_FAILED;
}

void CppScript::update_exports() {
#ifdef TOOLS_ENABLED
	compile_async();
#endif
}

#ifdef TOOLS_ENABLED
void CppScript::compile_async() {
	_request_async_compile(source_code, true);
}

void CppScript::compile_for_validation(const String &p_source) {
	{
		MutexLock lock(async_compile_mutex);
		if (async_skip_next_validation) {
			if (async_skip_next_validation_source == p_source) {
				async_skip_next_validation = false;
				async_skip_next_validation_source.clear();
				return;
			}
			// Validation source differs from the one we intended to skip (e.g. a tool
			// script was edited while the previous compilation finished). Do not skip
			// this validation so the new edit still gets diagnostics.
			async_skip_next_validation = false;
			async_skip_next_validation_source.clear();
		}
	}
	_request_async_compile(p_source, false);
}

void CppScript::_request_async_compile(const String &p_source, bool p_reload, bool p_force) {
	if (p_source.is_empty()) {
		_update_placeholders();
		return;
	}
	String compile_source = p_source;
	String compile_path = get_path();
	uint64_t generation;
	{
		MutexLock lock(async_compile_mutex);
		if (async_source != compile_source || async_path != compile_path) {
			source_generation++;
			async_source = compile_source;
			async_path = compile_path;
			async_reload_requested = p_reload;
		} else if (p_reload) {
			async_reload_requested = true;
		}
		generation = source_generation;
		if (requested_generation == generation && async_path == compile_path && async_source == compile_source && async_result_ready) {
			return;
		}
		if (requested_generation == generation && async_path == compile_path && async_source == compile_source && async_compile_thread.is_started()) {
			return;
		}
		requested_generation = generation;
		if (!p_force && result_generation == generation && CppScriptCompiler::validation_result_is_current(async_result)) {
			if (p_reload) {
				// Prevent the editor validate -> update_exports -> compile_async loop:
				// if this exact generation/result was already applied, do not schedule
				// another reload. A test can call compile_async() twice without changing
				// the source and must not receive a second compilation_finished.
				if (async_applied_has_value && async_applied_generation == generation && async_applied_success == async_result.success && async_applied_output_path == async_result.output_path) {
					return;
				}
				async_result_ready = true;
				call_deferred(SNAME("_finish_async_compile"));
			}
			return;
		}
		if (async_compile_thread.is_started()) {
			return;
		}
	}
	_start_async_compile(compile_source, compile_path, generation, p_force);
}

void CppScript::_start_async_compile(const String &p_source, const String &p_path, uint64_t p_generation, bool p_force) {
	AsyncCompileContext *context = memnew(AsyncCompileContext);
	context->script = this;
	context->source = p_source;
	context->path = p_path;
	context->generation = p_generation;
	context->force = p_force;
	Thread::Settings settings;
	settings.priority = Thread::PRIORITY_LOW;
	{
		MutexLock lock(async_compile_mutex);
		async_thread_generation = p_generation;
	}
	// Thread::start() returns void in Godot 4.8; success is observed through is_started().
	async_compile_thread.start(&CppScript::_async_compile_thread, context, settings);
	if (!async_compile_thread.is_started()) {
		memdelete(context);
		MutexLock lock(async_compile_mutex);
		async_thread_generation = 0;
		async_result = CppScriptCompileResult();
		async_result.error = "Could not start the CppScript compiler worker thread.";
		async_result_source = p_source;
		async_result_path = p_path;
		result_generation = p_generation;
		async_result_ready = true;
		call_deferred(SNAME("_finish_async_compile"));
	}
}


void CppScript::_async_compile_thread(void *p_userdata) {
	AsyncCompileContext *context = static_cast<AsyncCompileContext *>(p_userdata);
	CppScript *script = context->script;
	CppScriptCompileResult result = CppScriptCompiler::compile(context->source, context->path, context->force);
	{
		MutexLock lock(script->async_compile_mutex);
		script->async_result = result;
		script->async_result_source = context->source;
		script->async_result_path = context->path;
		script->result_generation = context->generation;
		script->async_result_ready = true;
	}
	script->call_deferred(SNAME("_finish_async_compile"));
	memdelete(context);
}

void CppScript::_finish_async_compile() {
	// Avoid blocking the main thread if a newer compilation was started while a
	// reload was waiting on a timer (ERR_BUSY retry). The timer's timeout would
	// otherwise call wait_to_finish() on the new worker and freeze the editor.
	// If the worker thread has not yet delivered its result, do not wait.
	if (async_compile_thread.is_started()) {
		{
			MutexLock lock(async_compile_mutex);
			if (async_thread_generation != 0 && result_generation != async_thread_generation) {
				async_result_ready = false; // descarta o resultado antigo
				return;
			}
		}
		async_compile_thread.wait_to_finish();
		{
			MutexLock lock(async_compile_mutex);
			async_thread_generation = 0;
		}
	}

	CppScriptCompileResult result;
	String result_source;
	String result_path;
	String latest_source;
	String latest_path;
	uint64_t completed_generation;
	uint64_t latest_generation;
	{
		MutexLock lock(async_compile_mutex);
		if (!async_result_ready) {
			return;
		}
		result = async_result;
		completed_generation = result_generation;
		latest_generation = requested_generation;
		result_source = async_result_source;
		result_path = async_result_path;
		latest_source = async_source;
		latest_path = async_path;
		if (source_generation != requested_generation) {
			requested_generation = source_generation;
			latest_source = async_source;
			latest_path = async_path;
		}
		latest_generation = requested_generation;
		async_result_ready = false;
	}

	if (completed_generation != latest_generation || result_source != latest_source || result_path != latest_path) {
		_start_async_compile(latest_source, latest_path, latest_generation);
		return;
	}

	CppScriptCompiler::store_validation_result(result_path, result_source, result);
	bool should_reload;
	{
		MutexLock lock(async_compile_mutex);
		should_reload = async_reload_requested;
		async_reload_requested = false;
	}
	bool compile_applied = result.success;
	if (result.success) {
		if (should_reload) {
			// The native compile has completed on the worker. Reload now consumes the
			// result and performs only library loading and instance swapping.
			Error reload_error = _reload(true, false, &result);
			compile_applied = reload_error == OK;
			if (reload_error == ERR_CANT_OPEN && result.from_cache) {
				{
					MutexLock lock(async_compile_mutex);
					async_reload_requested = true;
				}
				_request_async_compile(result_source, true, true);
				return;
			}
			if (reload_error == ERR_BUSY) {
				// Native calls can outlive the editor event that requested the reload.
				// Retry on a timer after the active call has unwound.
				{
					MutexLock lock(async_compile_mutex);
					async_reload_requested = true;
					async_result = result;
					async_result_source = result_source;
					async_result_path = result_path;
					result_generation = completed_generation;
					async_result_ready = true;
				}
				SceneTree *scene_tree = Object::cast_to<SceneTree>(OS::get_singleton()->get_main_loop());
				if (scene_tree) {
					scene_tree->create_timer(0.05)->connect(SNAME("timeout"), callable_mp(this, &CppScript::_finish_async_compile), CONNECT_ONE_SHOT);
				} else {
					call_deferred(SNAME("_finish_async_compile"));
				}
				return;
			}
		}
	} else {
		MutexLock lock(lifecycle_mutex);
		compile_error = result.error;
		cppscript_debug_set_error(compile_error);
		if (!valid || library.is_null()) {
			valid = false;
			library.unref();
			default_values.clear();
			metadata = CppScriptCompiler::parse_source_metadata(result_source);
		}
	}

	_update_placeholders();
	{
		MutexLock lock(async_compile_mutex);
		async_applied_generation = completed_generation;
		async_applied_output_path = result.output_path;
		async_applied_success = result.success;
		async_applied_has_value = true;
	}
	emit_signal(SNAME("compilation_finished"), compile_applied);
	if (ScriptEditor::get_singleton()) {
		ScriptEditorBase *resource_editor = ScriptEditor::get_singleton()->get_script_container()->get_resource_editor(Ref<Resource>(this));
		if (resource_editor) {
			{
				MutexLock lock(async_compile_mutex);
				async_skip_next_validation = true;
				async_skip_next_validation_source = result_source;
			}
			resource_editor->validate_script();
		}
	}
}
#endif

#ifdef TOOLS_ENABLED
void CppScript::_update_placeholders() {
	List<PropertyInfo> props;
	get_script_property_list(&props);
	HashMap<StringName, Variant> values;
	for (const KeyValue<StringName, Variant> &entry : default_values) {
		values[entry.key] = entry.value;
	}
	for (PlaceHolderScriptInstance *placeholder : placeholders) {
		placeholder->update(props, values);
	}
}

void CppScript::_placeholder_erased(PlaceHolderScriptInstance *p_placeholder) {
	placeholders.erase(p_placeholder);
}

StringName CppScript::get_doc_class_name() const {
	return StringName(metadata.class_name);
}

Vector<DocData::ClassDoc> CppScript::get_documentation() const {
	return Vector<DocData::ClassDoc>();
}

String CppScript::get_class_icon_path() const {
	return String();
}

PropertyInfo CppScript::get_class_category() const {
	return Script::get_class_category();
}
#endif

bool CppScript::has_method(const StringName &p_method) const {
	return metadata.has_method(p_method);
}

int CppScript::get_script_method_argument_count(const StringName &p_method, bool *r_is_valid) const {
	for (const CppScriptMethodMetadata &method : metadata.methods) {
		if (method.name == p_method) {
			if (r_is_valid) {
				*r_is_valid = true;
			}
			return method.args.size();
		}
	}
	if (r_is_valid) {
		*r_is_valid = false;
	}
	return 0;
}

MethodInfo CppScript::get_method_info(const StringName &p_method) const {
	for (const CppScriptMethodMetadata &method : metadata.methods) {
		if (method.name == p_method) {
			return cppscript_method_info_from_metadata(method);
		}
	}
	return MethodInfo();
}

bool CppScript::is_tool() const {
	return metadata.is_tool;
}

bool CppScript::is_script_valid() const {
	return valid;
}

bool CppScript::is_abstract() const {
	return metadata.is_abstract;
}

ScriptLanguage *CppScript::get_language() const {
	return CppScriptLanguage::get_singleton();
}

bool CppScript::has_script_signal(const StringName &p_signal) const {
	return metadata.has_signal(p_signal);
}

void CppScript::get_script_signal_list(List<MethodInfo> *r_signals) const {
	for (const CppScriptSignalMetadata &signal : metadata.signals) {
		r_signals->push_back(cppscript_signal_info_from_metadata(signal));
	}
}

bool CppScript::get_property_default_value(const StringName &p_property, Variant &r_value) const {
	HashMap<StringName, Variant>::ConstIterator E = default_values.find(p_property);
	if (E) {
		r_value = E->value;
		return true;
	}
	return false;
}

void CppScript::get_script_method_list(List<MethodInfo> *r_list) const {
	for (const CppScriptMethodMetadata &method : metadata.methods) {
		r_list->push_back(cppscript_method_info_from_metadata(method));
	}
}

void CppScript::get_script_property_list(List<PropertyInfo> *r_list) const {
	for (const CppScriptPropertyMetadata &property : metadata.properties) {
		r_list->push_back(cppscript_property_info_from_metadata(property));
	}
}

int CppScript::get_member_line(const StringName &p_member) const {
	return -1;
}

const Variant CppScript::get_rpc_config() const {
	return Variant();
}
