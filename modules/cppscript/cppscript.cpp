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

#include "core/config/engine.h"
#include "core/config/project_settings.h"
#include "core/io/dir_access.h"
#include "core/io/file_access.h"
#include "core/object/class_db.h"
#include "core/object/script_language.h"
#include "core/os/os.h"
#include "core/string/print_string.h"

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
	if (CppScriptLanguage::get_singleton()) {
		CppScriptLanguage::get_singleton()->unregister_script(this);
	}
}

void CppScript::_bind_methods() {
}

Error CppScript::load_source_code(const String &p_path) {
	Error err;
	Ref<FileAccess> file = FileAccess::open(p_path, FileAccess::READ, &err);
	if (err != OK || file.is_null()) {
		return err != OK ? err : ERR_CANT_OPEN;
	}
	source_code = file->get_as_utf8_string();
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
	return Ref<Script>();
}

StringName CppScript::get_global_name() const {
	return StringName(metadata.class_name);
}

bool CppScript::inherits_script(const Ref<Script> &p_script) const {
	return p_script.ptr() == this;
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
	void *temp = lib->create_instance(nullptr);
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

Error CppScript::_reload(bool p_keep_state, bool p_report_errors) {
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
	}
	reloading = true;

	String path = get_path();

	CppScriptMetadata parsed_source = CppScriptCompiler::parse_source_metadata(source_code);

	CppScriptCompileResult result = CppScriptCompiler::compile(source_code, path, false);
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
			CppScriptCompileResult forced = CppScriptCompiler::compile(source_code, path, true);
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
			if (!ClassDB::class_exists(base) || !instance->get_owner()->is_class(base)) {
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
	// The editor calls this after validating edits. Recompile from the current
	// in-memory source so placeholders and live script instances pick up new
	// exports without waiting for a disk reload. Errors are reported by the
	// editor's validation pass, so avoid spamming the console here and keep the
	// last valid runtime state on failure.
	if (!source_code.is_empty()) {
		_reload(true, false);
	}
	_update_placeholders();
#endif
}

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
