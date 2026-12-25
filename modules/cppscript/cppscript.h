/**************************************************************************/
/*  cppscript.h                                                           */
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

#include "cppscript_compiler.h"

#include "core/doc_data.h"
#include "core/object/script_language.h"
#include "core/os/mutex.h"
#ifdef TOOLS_ENABLED
#include "core/os/thread.h"
#endif

class CppScriptInstance;

class CppScript : public Script {
	GDCLASS(CppScript, Script);

	friend class CppScriptInstance;
	friend class CppScriptLanguage;

	String source_code;
	String compile_error;
	CppScriptMetadata metadata;
	Ref<CppScriptCompiledLibrary> library;
	HashMap<StringName, Variant> default_values;
	HashSet<CppScriptInstance *> instances;
	bool valid = false;
	bool reloading = false;
	mutable Mutex lifecycle_mutex;
	int active_calls = 0;
#ifdef TOOLS_ENABLED
	Thread async_compile_thread;
	Mutex async_compile_mutex;
	String async_source;
	String async_path;
	String async_result_source;
	String async_result_path;
	uint64_t source_generation = 0;
	uint64_t requested_generation = 0;
	uint64_t result_generation = 0;
	CppScriptCompileResult async_result;
	bool async_result_ready = false;
	bool async_reload_requested = false;
	bool async_skip_next_validation = false;
	String async_skip_next_validation_source;
	uint64_t async_thread_generation = 0;
	uint64_t async_applied_generation = 0;
	String async_applied_output_path;
	bool async_applied_success = false;
	bool async_applied_has_value = false;
	struct AsyncCompileContext {
		CppScript *script = nullptr;
		String source;
		String path;
		uint64_t generation = 0;
		bool force = false;
	};
	static void _async_compile_thread(void *p_userdata);
	void _finish_async_compile();
	void _start_async_compile(const String &p_source, const String &p_path, uint64_t p_generation, bool p_force = false);
	void _request_async_compile(const String &p_source, bool p_reload, bool p_force = false);
#endif

	// Pins the current instance/library generation while native code is in use.
	// Reload checks active_calls while holding the same mutex.
	class ExecutionGuard {
		CppScript *script;

	public:
		explicit ExecutionGuard(CppScript *p_script);
		~ExecutionGuard();
		ExecutionGuard(const ExecutionGuard &) = delete;
		ExecutionGuard &operator=(const ExecutionGuard &) = delete;
	};

#ifdef TOOLS_ENABLED
	HashSet<PlaceHolderScriptInstance *> placeholders;
	void _update_placeholders();
#endif

	void _clear_instances_from_metadata();
	void _rebuild_default_values();
	Error _reload(bool p_keep_state, bool p_report_errors, const CppScriptCompileResult *p_precompiled = nullptr);

protected:
#ifdef TOOLS_ENABLED
	void _placeholder_erased(PlaceHolderScriptInstance *p_placeholder) override;
#endif
	static void _bind_methods();

public:
	CppScript();
	~CppScript();

	Error load_source_code(const String &p_path);
	Error load_precompiled(const String &p_path);

	bool can_instantiate() const override;
	Ref<Script> get_base_script() const override;
	StringName get_global_name() const override;
	bool inherits_script(const Ref<Script> &p_script) const override;
	StringName get_instance_base_type() const override;
	ScriptInstance *instance_create(Object *p_this) override;
	PlaceHolderScriptInstance *placeholder_instance_create(Object *p_this) override;
	bool has_source_code() const override;
	String get_source_code() const override;
	void set_source_code(const String &p_code) override;
	Error reload(bool p_keep_state = false) override;
	bool editor_can_reload_from_file() override { return true; }
	void update_exports() override;

#ifdef TOOLS_ENABLED
	StringName get_doc_class_name() const override;
	Vector<DocData::ClassDoc> get_documentation() const override;
	String get_class_icon_path() const override;
	PropertyInfo get_class_category() const override;
	void compile_async();
	void compile_for_validation(const String &p_source);
#endif

	bool has_method(const StringName &p_method) const override;
	int get_script_method_argument_count(const StringName &p_method, bool *r_is_valid = nullptr) const override;
	MethodInfo get_method_info(const StringName &p_method) const override;
	bool is_tool() const override;
	bool is_script_valid() const override;
	bool is_abstract() const override;
	ScriptLanguage *get_language() const override;
	bool has_script_signal(const StringName &p_signal) const override;
	void get_script_signal_list(List<MethodInfo> *r_signals) const override;
	bool get_property_default_value(const StringName &p_property, Variant &r_value) const override;
	void get_script_method_list(List<MethodInfo> *r_list) const override;
	void get_script_property_list(List<PropertyInfo> *r_list) const override;
	int get_member_line(const StringName &p_member) const override;
	const Variant get_rpc_config() const override;

	const CppScriptMetadata &get_metadata() const { return metadata; }
	Ref<CppScriptCompiledLibrary> get_library() const { return library; }
	const String &get_compile_error() const { return compile_error; }
};

Variant::Type cppscript_variant_type_from_name(const String &p_type);
PropertyInfo cppscript_property_info_from_metadata(const CppScriptPropertyMetadata &p_property);
MethodInfo cppscript_method_info_from_metadata(const CppScriptMethodMetadata &p_method);
MethodInfo cppscript_signal_info_from_metadata(const CppScriptSignalMetadata &p_signal);
