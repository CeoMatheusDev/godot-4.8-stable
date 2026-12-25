/**************************************************************************/
/*  cppscript_language.cpp                                                */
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

#include "cppscript_language.h"

#include "cppscript_compiler.h"
#include "cppscript_runtime_api.h"

#ifdef TOOLS_ENABLED
#include "editor/cppscript_editor_language.h"
#endif

#include "core/config/engine.h"
#include "core/io/file_access.h"
#include "core/object/class_db.h"
#include "core/variant/variant.h"

CppScriptLanguage *CppScriptLanguage::singleton = nullptr;

CppScriptLanguage::CppScriptLanguage() {
	ERR_FAIL_COND(singleton != nullptr);
	singleton = this;
}

CppScriptLanguage::~CppScriptLanguage() {
	if (singleton == this) {
		singleton = nullptr;
	}
}

String CppScriptLanguage::get_name() const {
	return "C++";
}

void CppScriptLanguage::init() {
}

HashSet<CppScript *> CppScriptLanguage::get_scripts() const {
	MutexLock lock(scripts_mutex);
	HashSet<CppScript *> snapshot;
	snapshot.reserve(scripts.size());
	for (CppScript *script : scripts) {
		snapshot.insert(script);
	}
	return snapshot;
}

void CppScriptLanguage::register_script(CppScript *p_script) {
	if (p_script == nullptr) {
		return;
	}
	MutexLock lock(scripts_mutex);
	scripts.insert(p_script);
}

void CppScriptLanguage::unregister_script(CppScript *p_script) {
	if (p_script == nullptr) {
		return;
	}
	MutexLock lock(scripts_mutex);
	scripts.erase(p_script);
}

String CppScriptLanguage::get_type() const {
	return "CppScript";
}

String CppScriptLanguage::get_extension() const {
	return "cpp";
}

void CppScriptLanguage::finish() {
	MutexLock lock(scripts_mutex);
	scripts.clear();
}

#ifdef TOOLS_ENABLED
EditorLanguage *CppScriptLanguage::get_editor_language() {
	return CppScriptEditorLanguage::get_singleton();
}
#endif

Vector<String> CppScriptLanguage::get_reserved_words() const {
	static const Vector<String> words = {
		"alignas",
		"alignof",
		"and",
		"and_eq",
		"asm",
		"auto",
		"bitand",
		"bitor",
		"bool",
		"break",
		"case",
		"catch",
		"char",
		"char8_t",
		"char16_t",
		"char32_t",
		"class",
		"compl",
		"concept",
		"const",
		"consteval",
		"constexpr",
		"constinit",
		"const_cast",
		"continue",
		"co_await",
		"co_return",
		"co_yield",
		"decltype",
		"default",
		"delete",
		"do",
		"double",
		"dynamic_cast",
		"else",
		"enum",
		"explicit",
		"export",
		"extern",
		"false",
		"float",
		"for",
		"friend",
		"goto",
		"if",
		"inline",
		"int",
		"long",
		"mutable",
		"namespace",
		"new",
		"noexcept",
		"not",
		"not_eq",
		"nullptr",
		"operator",
		"or",
		"or_eq",
		"private",
		"protected",
		"public",
		"register",
		"reinterpret_cast",
		"requires",
		"return",
		"short",
		"signed",
		"sizeof",
		"static",
		"static_assert",
		"static_cast",
		"struct",
		"switch",
		"template",
		"this",
		"thread_local",
		"throw",
		"true",
		"try",
		"typedef",
		"typeid",
		"typename",
		"union",
		"unsigned",
		"using",
		"virtual",
		"void",
		"volatile",
		"wchar_t",
		"while",
		"xor",
		"xor_eq",
	};
	return words;
}

bool CppScriptLanguage::is_control_flow_keyword(const String &p_string) const {
	static const HashSet<String> keywords = {
		"if", "else", "for", "while", "do", "switch", "case", "default", "break", "continue", "return", "goto", "throw", "try", "catch"
	};
	return keywords.has(p_string);
}

Vector<String> CppScriptLanguage::get_comment_delimiters() const {
	static const Vector<String> delimiters = { "//", "/* */" };
	return delimiters;
}

Vector<String> CppScriptLanguage::get_doc_comment_delimiters() const {
	static const Vector<String> delimiters = { "///", "/** */" };
	return delimiters;
}

Vector<String> CppScriptLanguage::get_string_delimiters() const {
	static const Vector<String> delimiters = { "\" \"", "' '" };
	return delimiters;
}

static String cppscript_valid_identifier(const String &p_name) {
	String result;
	for (int i = 0; i < p_name.length(); i++) {
		char32_t c = p_name[i];
		if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_') {
			result += String::chr(c);
		} else {
			result += "_";
		}
	}
	if (result.is_empty()) {
		result = "CppScriptClass";
	}
	if (result[0] >= '0' && result[0] <= '9') {
		result = "_" + result;
	}
	return result;
}

static String cppscript_base_wrapper(const String &p_base, bool *r_is_node = nullptr) {
	String base = p_base.strip_edges();
	if (base.begins_with("\"") && base.ends_with("\"")) {
		if (r_is_node) {
			*r_is_node = true;
		}
		return "godot::Node";
	}
	if (base.begins_with("godot::")) {
		base = base.substr(7);
	}
	static const HashSet<String> known = {
		"Object", "Node", "Node2D", "Node3D", "Control", "CanvasItem", "PhysicsBody3D", "CollisionObject3D",
		"StaticBody3D", "RigidBody3D", "CharacterBody3D", "Area3D", "RefCounted", "Resource",
		"StaticBody2D", "RigidBody2D", "CharacterBody2D", "Area2D", "CollisionObject2D", "PhysicsBody2D",
		"Sprite2D", "Camera2D", "CollisionShape2D", "Label", "Button", "LineEdit", "Panel", "ColorRect",
		"CanvasLayer", "Sprite3D", "MeshInstance3D", "Camera3D", "CollisionShape3D", "CollisionPolygon3D",
		"DirectionalLight3D", "OmniLight3D", "SpotLight3D", "Light3D", "GPUParticles3D", "CPUParticles3D"
	};
	if (known.has(base)) {
		if (r_is_node) {
			*r_is_node = base != "Object" && base != "RefCounted" && base != "Resource";
		}
		return "godot::" + base;
	}
	if (!ClassDB::class_exists(base) && ScriptServer::is_global_class(base)) {
		StringName native_base = ScriptServer::get_global_class_native_base(base);
		String native_name = native_base;
		if (!native_name.is_empty()) {
			if (native_name.begins_with("godot::")) {
				native_name = native_name.substr(7);
			}
			if (known.has(native_name)) {
				if (r_is_node) {
					*r_is_node = native_name != "Object" && native_name != "RefCounted" && native_name != "Resource";
				}
				return "godot::" + native_name;
			}
		}
	}
	if (ClassDB::class_exists(base)) {
		bool is_node = ClassDB::is_parent_class(base, "Node");
		if (r_is_node) {
			*r_is_node = is_node;
		}
		if (ClassDB::is_parent_class(base, "Node")) {
			return "godot::Node";
		}
		if (ClassDB::is_parent_class(base, "Resource")) {
			return "godot::Resource";
		}
		if (ClassDB::is_parent_class(base, "RefCounted")) {
			return "godot::RefCounted";
		}
		return "godot::Object";
	}
	if (r_is_node) {
		*r_is_node = true;
	}
	return "godot::Node";
}

Ref<Script> CppScriptLanguage::make_template(const String &p_template, const String &p_class_name, const String &p_base_class_name) const {
	Ref<CppScript> script;
	script.instantiate();

	String class_name = cppscript_valid_identifier(p_class_name);
	bool is_node = true;
	String base = cppscript_base_wrapper(p_base_class_name, &is_node);

	String source;
	if (!p_template.is_empty()) {
		source = p_template;
	} else {
		source = "#include \"cppscript/cppscript.hpp\"\n\n";
		source += "class " + class_name + " : public " + base + " {\n";
		source += "\tCPPSCRIPT_CLASS(" + class_name + ", " + base + ")\n\n";
		source += "public:\n";
		if (is_node) {
			source += "\tvoid _ready() override {\n";
			source += "\t}\n\n";
			source += "\tCPPSCRIPT_EXPORT_METHOD(_ready)\n";
		} else {
			source += "\t// Expose methods and properties here:\n";
			source += "\t// CPPSCRIPT_EXPORT_PROPERTY(my_property)\n";
			source += "\t// CPPSCRIPT_EXPORT_METHOD(my_method)\n";
		}
		source += "};\n\n";
		source += "CPPSCRIPT_IMPLEMENT_LIBRARY(" + class_name + ")\n";
	}
	script->set_source_code(source);
	return script;
}

Vector<ScriptLanguage::ScriptTemplate> CppScriptLanguage::get_built_in_templates(const StringName &p_object) {
	return Vector<ScriptLanguage::ScriptTemplate>();
}

bool CppScriptLanguage::is_using_templates() {
	return false;
}

bool CppScriptLanguage::supports_builtin_mode() const {
	return false;
}

bool CppScriptLanguage::supports_documentation() const {
	return false;
}

bool CppScriptLanguage::can_inherit_from_file() const {
	return true;
}

String CppScriptLanguage::make_function(const String &p_class, const String &p_name, const PackedStringArray &p_args) const {
	String result = "void " + p_name + "(";
	for (int i = 0; i < p_args.size(); i++) {
		if (i > 0) {
			result += ", ";
		}
		String arg = p_args[i];
		int colon = arg.find(":");
		if (colon != -1) {
			String arg_name = cppscript_valid_identifier(arg.substr(0, colon).strip_edges());
			String arg_type = arg.substr(colon + 1).strip_edges();
			if (arg_type.is_empty()) {
				arg_type = "godot::Variant";
			} else if (arg_type == "int" || arg_type == "float" || arg_type == "bool" || arg_type == "String") {
				arg_type = "godot::" + arg_type;
			} else if (arg_type == "Vector2" || arg_type == "Vector3" || arg_type == "Color") {
				arg_type = "godot::" + arg_type;
			}
			result += arg_type + " " + arg_name;
		} else {
			result += "godot::Variant " + cppscript_valid_identifier(arg);
		}
	}
	result += ") {\n}\n";
	return result;
}

ScriptLanguage::ScriptNameCasing CppScriptLanguage::preferred_file_name_casing() const {
	return SCRIPT_NAME_CASING_SNAKE_CASE;
}

void CppScriptLanguage::add_global_constant(const StringName &p_variable, const Variant &p_value) {
}

String CppScriptLanguage::debug_get_error() const {
	return cppscript_debug_get_error();
}

int CppScriptLanguage::debug_get_stack_level_count() const {
	return cppscript_debug_get_stack_count();
}

int CppScriptLanguage::debug_get_stack_level_line(int p_level) const {
	return cppscript_debug_get_stack_line(p_level);
}

String CppScriptLanguage::debug_get_stack_level_function(int p_level) const {
	return cppscript_debug_get_stack_function(p_level);
}

String CppScriptLanguage::debug_get_stack_level_source(int p_level) const {
	return cppscript_debug_get_stack_source(p_level);
}

void CppScriptLanguage::debug_get_stack_level_locals(int p_level, List<String> *r_locals, List<Variant> *r_values, int p_max_subitems, int p_max_depth) {
	// Native locals live in registers/stack frames. The compiled library is built
	// with DWARF debug info for external native debuggers; expose script members
	// through debug_get_stack_level_members instead.
}

void CppScriptLanguage::debug_get_stack_level_members(int p_level, List<String> *r_members, List<Variant> *r_values, int p_max_subitems, int p_max_depth) {
	Object *owner = cppscript_debug_get_stack_owner(p_level);
	if (!owner) {
		return;
	}
#ifdef TOOLS_ENABLED
	List<PropertyInfo> properties;
	owner->get_property_list(&properties);
	for (const PropertyInfo &property : properties) {
		if (property.usage & (PROPERTY_USAGE_CATEGORY | PROPERTY_USAGE_GROUP | PROPERTY_USAGE_SUBGROUP)) {
			continue;
		}
		if (property.name.contains_char('/')) {
			continue;
		}
		bool valid = false;
		Variant value = owner->get(property.name, &valid);
		if (valid) {
			r_members->push_back(property.name);
			r_values->push_back(value);
		}
	}
#else
	(void)owner;
#endif
}

void CppScriptLanguage::debug_get_globals(List<String> *r_globals, List<Variant> *r_values, int p_max_subitems, int p_max_depth) {
}

String CppScriptLanguage::debug_parse_stack_level_expression(int p_level, const String &p_expression, int p_max_subitems, int p_max_depth) {
	Object *owner = cppscript_debug_get_stack_owner(p_level);
	if (!owner) {
		return String();
	}
	String expression = p_expression.strip_edges();
	if (expression.begins_with("self.")) {
		expression = expression.substr(5);
	}
	bool valid = false;
	Variant value = owner->get(expression, &valid);
	if (!valid) {
		return String();
	}
	return value.get_construct_string();
}

Vector<ScriptLanguage::StackInfo> CppScriptLanguage::debug_get_current_stack_info() {
	Vector<StackInfo> stack;
	int count = cppscript_debug_get_stack_count();
	for (int i = 0; i < count; i++) {
		StackInfo info;
		info.file = cppscript_debug_get_stack_source(i);
		info.func = cppscript_debug_get_stack_function(i);
		info.line = cppscript_debug_get_stack_line(i);
		stack.push_back(info);
	}
	return stack;
}

void CppScriptLanguage::frame() {
	cppscript_profiling_frame();
}

void CppScriptLanguage::reload_all_scripts() {
	// get_scripts() returns a snapshot: reloads run user code that may create or destroy scripts.
	Vector<CppScript *> list;
	for (CppScript *script : get_scripts()) {
		if (script) {
			list.push_back(script);
		}
	}
	for (CppScript *script : list) {
		if (!script->is_built_in() && !script->get_path().is_empty() && FileAccess::exists(script->get_path())) {
			script->load_source_code(script->get_path());
		}
		script->reload(true);
	}
}

void CppScriptLanguage::reload_scripts(const Array &p_scripts) {
	for (const Variant &entry : p_scripts) {
		if (entry.get_type() == Variant::OBJECT) {
			CppScript *script = Object::cast_to<CppScript>(entry.operator Object *());
			if (script) {
				if (!script->is_built_in() && !script->get_path().is_empty() && FileAccess::exists(script->get_path())) {
					script->load_source_code(script->get_path());
				}
				script->reload(true);
			}
		}
	}
}

void CppScriptLanguage::reload_tool_script(const Ref<Script> &p_script) {
	CppScript *script = Object::cast_to<CppScript>(p_script.ptr());
	if (script) {
		if (!script->is_built_in() && !script->get_path().is_empty() && FileAccess::exists(script->get_path())) {
			script->load_source_code(script->get_path());
		}
		script->reload(true);
	}
}

void CppScriptLanguage::get_public_functions(List<MethodInfo> *r_functions) const {
}

void CppScriptLanguage::get_public_constants(List<Pair<String, Variant>> *r_constants) const {
}

void CppScriptLanguage::get_public_annotations(List<MethodInfo> *r_annotations) const {
}

void CppScriptLanguage::profiling_start() {
	cppscript_profiling_start();
}

void CppScriptLanguage::profiling_stop() {
	cppscript_profiling_stop();
}

void CppScriptLanguage::profiling_set_save_native_calls(bool p_enable) {
}

int CppScriptLanguage::profiling_get_accumulated_data(ProfilingInfo *r_info_arr, int p_info_max) {
	if (!r_info_arr || p_info_max <= 0) {
		return 0;
	}
	Vector<CppScriptProfilingEntry> entries;
	entries.resize(p_info_max);
	int count = cppscript_profiling_get_entries(false, entries.ptrw(), p_info_max);
	for (int i = 0; i < count; i++) {
		r_info_arr[i].signature = entries[i].signature;
		r_info_arr[i].call_count = entries[i].call_count;
		r_info_arr[i].total_time = entries[i].total_time;
		r_info_arr[i].self_time = entries[i].self_time;
		r_info_arr[i].internal_time = 0;
	}
	return count;
}

int CppScriptLanguage::profiling_get_frame_data(ProfilingInfo *r_info_arr, int p_info_max) {
	if (!r_info_arr || p_info_max <= 0) {
		return 0;
	}
	Vector<CppScriptProfilingEntry> entries;
	entries.resize(p_info_max);
	int count = cppscript_profiling_get_entries(true, entries.ptrw(), p_info_max);
	for (int i = 0; i < count; i++) {
		r_info_arr[i].signature = entries[i].signature;
		r_info_arr[i].call_count = entries[i].call_count;
		r_info_arr[i].total_time = entries[i].total_time;
		r_info_arr[i].self_time = entries[i].self_time;
		r_info_arr[i].internal_time = 0;
	}
	return count;
}

bool CppScriptLanguage::handles_global_class_type(const String &p_type) const {
	return p_type == "CppScript";
}

String CppScriptLanguage::get_global_class_name(const String &p_path, String *r_base_type, String *r_icon_path, bool *r_is_abstract, bool *r_is_tool) const {
	Error err;
	Ref<FileAccess> file = FileAccess::open(p_path, FileAccess::READ, &err);
	if (err != OK || file.is_null()) {
		return String();
	}
	String source = file->get_as_utf8_string();
	CppScriptMetadata parsed_metadata = CppScriptCompiler::parse_source_metadata(source);
	if (parsed_metadata.class_name.is_empty()) {
		return String();
	}
	if (r_base_type) {
		*r_base_type = parsed_metadata.base_name;
	}
	if (r_icon_path) {
		*r_icon_path = String();
	}
	if (r_is_abstract) {
		*r_is_abstract = parsed_metadata.is_abstract;
	}
	if (r_is_tool) {
		*r_is_tool = parsed_metadata.is_tool;
	}
	return parsed_metadata.class_name;
}
