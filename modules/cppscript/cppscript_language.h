/**************************************************************************/
/*  cppscript_language.h                                                  */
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

#include "cppscript.h"

#include "core/object/script_language.h"
#include "core/os/mutex.h"

class CppScriptLanguage : public ScriptLanguage {
	GDCLASS(CppScriptLanguage, ScriptLanguage);

	static CppScriptLanguage *singleton;
	// Scripts are registered from their constructor and unregistered from their destructor.
	// Resource loading runs on worker threads, so the registry is guarded; every reader takes a
	// snapshot instead of iterating the shared set.
	mutable Mutex scripts_mutex;
	HashSet<CppScript *> scripts;

public:
	static CppScriptLanguage *get_singleton() { return singleton; }
	// Snapshot of the registered scripts. The returned set is a copy, so it stays valid while
	// other threads create or destroy scripts.
	HashSet<CppScript *> get_scripts() const;

	CppScriptLanguage();
	~CppScriptLanguage();

	void register_script(CppScript *p_script);
	void unregister_script(CppScript *p_script);

	String get_name() const override;
	void init() override;
	String get_type() const override;
	String get_extension() const override;
	void finish() override;

#ifdef TOOLS_ENABLED
	EditorLanguage *get_editor_language() override;
#endif

	Vector<String> get_reserved_words() const override;
	bool is_control_flow_keyword(const String &p_string) const override;
	Vector<String> get_comment_delimiters() const override;
	Vector<String> get_doc_comment_delimiters() const override;
	Vector<String> get_string_delimiters() const override;
	Ref<Script> make_template(const String &p_template, const String &p_class_name, const String &p_base_class_name) const override;
	Vector<ScriptTemplate> get_built_in_templates(const StringName &p_object) override;
	bool is_using_templates() override;
	bool supports_builtin_mode() const override;
	bool supports_documentation() const override;
	bool can_inherit_from_file() const override;
	String make_function(const String &p_class, const String &p_name, const PackedStringArray &p_args) const override;
	ScriptNameCasing preferred_file_name_casing() const override;

	void add_global_constant(const StringName &p_variable, const Variant &p_value) override;

	String debug_get_error() const override;
	int debug_get_stack_level_count() const override;
	int debug_get_stack_level_line(int p_level) const override;
	String debug_get_stack_level_function(int p_level) const override;
	String debug_get_stack_level_source(int p_level) const override;
	void debug_get_stack_level_locals(int p_level, List<String> *r_locals, List<Variant> *r_values, int p_max_subitems = -1, int p_max_depth = -1) override;
	void debug_get_stack_level_members(int p_level, List<String> *r_members, List<Variant> *r_values, int p_max_subitems = -1, int p_max_depth = -1) override;
	void debug_get_globals(List<String> *r_globals, List<Variant> *r_values, int p_max_subitems = -1, int p_max_depth = -1) override;
	String debug_parse_stack_level_expression(int p_level, const String &p_expression, int p_max_subitems = -1, int p_max_depth = -1) override;
	Vector<StackInfo> debug_get_current_stack_info() override;

	void reload_all_scripts() override;
	void reload_scripts(const Array &p_scripts) override;
	void reload_tool_script(const Ref<Script> &p_script) override;

	void get_public_functions(List<MethodInfo> *r_functions) const override;
	void get_public_constants(List<Pair<String, Variant>> *r_constants) const override;
	void get_public_annotations(List<MethodInfo> *r_annotations) const override;

	void frame() override;
	void profiling_start() override;
	void profiling_stop() override;
	void profiling_set_save_native_calls(bool p_enable) override;
	int profiling_get_accumulated_data(ProfilingInfo *r_info_arr, int p_info_max) override;
	int profiling_get_frame_data(ProfilingInfo *r_info_arr, int p_info_max) override;

	bool handles_global_class_type(const String &p_type) const override;
	String get_global_class_name(const String &p_path, String *r_base_type = nullptr, String *r_icon_path = nullptr, bool *r_is_abstract = nullptr, bool *r_is_tool = nullptr) const override;
};
