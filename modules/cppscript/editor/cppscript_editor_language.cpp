/**************************************************************************/
/*  cppscript_editor_language.cpp                                         */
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

#include "cppscript_editor_language.h"

#include "../cppscript_compiler.h"
#include "../cppscript.h"

#include "core/config/project_settings.h"
#include "core/object/class_db.h"
#include "core/string/string_name.h"
#include "core/variant/variant.h"

CppScriptEditorLanguage *CppScriptEditorLanguage::singleton = nullptr;

namespace {

bool is_identifier_char(char32_t c) {
	return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_';
}

String extract_symbol_around_cursor(const String &p_code, const String &p_fallback) {
	int cursor = p_code.find_char(0xFFFF);
	if (cursor == -1) {
		return p_fallback;
	}
	int start = cursor;
	while (start > 0 && is_identifier_char(p_code[start - 1])) {
		start--;
	}
	int end = cursor + 1;
	while (end < p_code.length() && is_identifier_char(p_code[end])) {
		end++;
	}
	String symbol = p_code.substr(start, end - start);
	if (symbol.is_empty()) {
		return p_fallback;
	}
	return symbol;
}

Vector<Pair<String, int>> parse_functions(const String &p_code) {
	Vector<Pair<String, int>> functions;
	HashSet<String> seen;
	Vector<String> lines = p_code.split("\n");
	for (int i = 0; i < lines.size(); i++) {
		String trimmed = lines[i].strip_edges();
		if (!trimmed.contains_char('(') || !trimmed.contains_char(')')) {
			continue;
		}
		if (trimmed.begins_with("//") || trimmed.begins_with("/*") || trimmed.begins_with("*")) {
			continue;
		}
		if (trimmed.contains("CPPSCRIPT_EXPORT_") || trimmed.contains("CPPSCRIPT_CLASS(") || trimmed.contains("CPPSCRIPT_IMPLEMENT_LIBRARY")) {
			continue;
		}
		int open = trimmed.find("(");
		int close = trimmed.find(")", open);
		if (open <= 0 || close == -1) {
			continue;
		}
		String after = trimmed.substr(close + 1).strip_edges();
		if (!after.begins_with("{") && !after.begins_with("const") && !after.is_empty() && !after.begins_with("override") && !after.begins_with("noexcept")) {
			continue;
		}
		if (after.contains_char(';')) {
			continue;
		}
		int name_end = open;
		while (name_end > 0 && (trimmed[name_end - 1] == ' ' || trimmed[name_end - 1] == '\t')) {
			name_end--;
		}
		int name_start = name_end;
		while (name_start > 0 && is_identifier_char(trimmed[name_start - 1])) {
			name_start--;
		}
		String name = trimmed.substr(name_start, name_end - name_start);
		if (name.is_empty() || name == "if" || name == "for" || name == "while" || name == "switch" || name == "catch" || name == "return") {
			continue;
		}
		if ((name_start == 0 && !trimmed.contains_char(' ')) || (name_start > 0 && trimmed[name_start - 1] == '=')) {
			continue;
		}
		if (!seen.has(name)) {
			seen.insert(name);
			functions.push_back(Pair<String, int>(name, i));
		}
	}
	return functions;
}

String base_type_from_code(const String &p_code) {
	CppScriptMetadata metadata = CppScriptCompiler::parse_source_metadata(p_code);
	String base = metadata.base_name;
	if (base.begins_with("godot::")) {
		base = base.substr(7);
	}
	return base;
}

int line_for_offset(const String &p_code, int p_offset) {
	int line = 1;
	int limit = MIN(p_offset, p_code.length());
	for (int i = 0; i < limit; i++) {
		if (p_code[i] == '\n') {
			line++;
		}
	}
	return line;
}

bool is_identifier_token_char(char32_t c) {
	return is_identifier_char(c) || c == ':';
}

bool is_type_like_token(const String &p_token) {
	static const HashSet<String> qualifiers = {
		"const", "static", "constexpr", "inline", "virtual", "override", "final",
		"unsigned", "signed", "long", "short", "auto", "void", "bool", "char",
		"int", "float", "double", "std", "struct", "class", "enum", "typename"
	};
	static const HashSet<String> ignored = {
		"public", "private", "protected", "return", "if", "else", "for", "while",
		"do", "switch", "case", "break", "continue", "new", "delete", "throw",
		"emit_signal", "call", "connect", "disconnect", "set", "get", "this",
		"true", "false", "nullptr"
	};
	if (p_token.is_empty() || ignored.has(p_token)) {
		return false;
	}
	if (qualifiers.has(p_token)) {
		return true;
	}
	if (p_token.contains("::")) {
		return true;
	}
	char32_t first = p_token[0];
	return (first >= 'A' && first <= 'Z') || p_token.ends_with("_t");
}

// Extracts identifiers that look like local variables or parameters in the
// source fragment before the cursor. This is intentionally lexical (the editor
// requests completions for possibly incomplete code).
void collect_declared_identifiers(const String &p_code, HashSet<String> &r_names) {
	Vector<String> lines = p_code.split("\n");
	for (String line : lines) {
		line = line.replace(String::chr(0xFFFF), "");
		int comment = line.find("//");
		if (comment != -1) {
			line = line.left(comment);
		}
		String trimmed = line.strip_edges();
		if (trimmed.is_empty() || trimmed.begins_with("#")) {
			continue;
		}
		static const HashSet<String> ignored_tokens = {
			"public", "private", "protected", "class", "struct", "return", "if", "else",
			"for", "while", "do", "switch", "case", "break", "continue", "new", "delete",
			"const", "static", "constexpr", "inline", "virtual", "override", "final",
			"unsigned", "signed", "long", "short", "auto", "void", "bool", "char",
			"int", "float", "double", "std", "typename", "using", "namespace", "template",
			"true", "false", "nullptr", "this", "CPPSCRIPT_CLASS", "CPPSCRIPT_TOOL",
			"CPPSCRIPT_ABSTRACT", "CPPSCRIPT_EXPORT_METHOD", "CPPSCRIPT_EXPORT_PROPERTY",
			"CPPSCRIPT_EXPORT_SIGNAL", "CPPSCRIPT_EXPORT_SIGNAL_ARGS", "CPPSCRIPT_IMPLEMENT_LIBRARY",
			"emit_signal", "call", "connect", "disconnect", "set", "get", "print"
		};

		bool expect_declarator = false;
		int i = 0;
		while (i < line.length()) {
			char32_t c = line[i];
			if (c == ' ' || c == '\t' || c == '\r') {
				i++;
				continue;
			}
			if (c == '*' || c == '&' || c == '>') {
				i++;
				continue;
			}
			if (is_identifier_char(c)) {
				int start = i;
				while (i < line.length() && is_identifier_token_char(line[i])) {
					i++;
				}
				String token = line.substr(start, i - start);
				int next = i;
				while (next < line.length() && (line[next] == ' ' || line[next] == '\t')) {
					next++;
				}
				bool followed_by_paren = next < line.length() && line[next] == '(';
				if (ignored_tokens.has(token)) {
					expect_declarator = false;
				} else if (is_type_like_token(token)) {
					expect_declarator = true;
				} else if (expect_declarator) {
					if (!followed_by_paren && !token.ends_with("::")) {
						r_names.insert(token);
					}
					expect_declarator = false;
				} else if (followed_by_paren) {
					expect_declarator = false;
				}
				continue;
			}
			if (c == '(' || c == ',' || c == ';' || c == '{' || c == '}' || c == '=' || c == ':') {
				expect_declarator = false;
			}
			i++;
		}
	}
}

bool find_declaration_line(const String &p_code, const String &p_symbol, int p_before_line, int *r_line) {
	Vector<String> lines = p_code.split("\n");
	int limit = CLAMP(p_before_line, 0, lines.size());
	for (int i = 0; i < limit; i++) {
		String line = lines[i].replace(String::chr(0xFFFF), "");
		int comment = line.find("//");
		if (comment != -1) {
			line = line.left(comment);
		}
		String trimmed = line.strip_edges();
		if (trimmed.is_empty() || trimmed.begins_with("#") || trimmed.contains("CPPSCRIPT_EXPORT")) {
			continue;
		}
		int pos = 0;
		while ((pos = line.find(p_symbol, pos)) != -1) {
			bool left_ok = pos == 0 || (!is_identifier_char(line[pos - 1]) && line[pos - 1] != ':');
			int end = pos + p_symbol.length();
			bool right_ok = end >= line.length() || (!is_identifier_char(line[end]) && line[end] != ':');
			if (left_ok && right_ok) {
				String before = line.substr(0, pos).strip_edges();
				while (before.ends_with("*") || before.ends_with("&")) {
					before = before.substr(0, before.length() - 1).strip_edges();
				}
				String after = line.substr(end).strip_edges();
				bool looks_like_declaration = after.begins_with("=") || after.begins_with(";") || after.begins_with(",") || after.begins_with(")") || after.begins_with("{") || after.begins_with("[") || after.is_empty();
				if (!before.is_empty() && looks_like_declaration) {
					int last_space = before.rfind(" ");
					String last_token = last_space == -1 ? before : before.substr(last_space + 1);
					static const HashSet<String> disallowed = {
						"return", "emit_signal", "call", "connect", "disconnect", "delete", "new",
						"case", "goto", "switch", "if", "while", "for", "else", "throw"
					};
					if (!disallowed.has(last_token) && !last_token.ends_with(".") && !last_token.ends_with("->")) {
						*r_line = i;
						return true;
					}
				}
			}
			pos = end;
		}
	}
	return false;
}

} // namespace

Error CppScriptEditorLanguage::complete_code(const String &p_code, const String &p_path, Object *p_owner, List<EditorLanguage::CompletionOption> *r_options, bool &r_force, String &r_call_hint) {
	r_force = false;
	r_call_hint = String();

	int cursor = p_code.find_char(0xFFFF);
	if (cursor == -1) {
		return ERR_INVALID_PARAMETER;
	}
	String before = p_code.substr(0, cursor);
	int word_start = before.length();
	while (word_start > 0 && is_identifier_char(before[word_start - 1])) {
		word_start--;
	}
	String prefix = before.substr(word_start);
	bool after_godot_scope = before.contains("godot::");
	String before_trimmed = before.substr(0, word_start).strip_edges();
	bool after_member_access = before_trimmed.ends_with("->") || before_trimmed.ends_with(".");

	HashSet<String> added;
	auto add_option = [&](const String &p_name, EditorLanguage::CompletionKind p_kind) {
		if (added.has(p_name)) {
			return;
		}
		if (!prefix.is_empty() && !p_name.to_lower().begins_with(prefix.to_lower())) {
			return;
		}
		added.insert(p_name);
		r_options->push_back(EditorLanguage::CompletionOption(p_name, p_kind, EditorLanguage::CompletionLocation::LOCAL));
	};

	static const char *keywords[] = { "class", "struct", "public", "private", "protected", "virtual", "override", "const", "static", "void", "int", "float", "double", "bool", "auto", "return", "if", "else", "for", "while", "do", "switch", "case", "default", "break", "continue", "new", "delete", "nullptr", "true", "false", "template", "typename", "using", "namespace", "include", "try", "catch", "throw", "constexpr", "inline", "enum", "operator" };
	for (const char *keyword : keywords) {
		add_option(keyword, EditorLanguage::CompletionKind::KEYWORD);
	}

	static const char *macros[] = { "CPPSCRIPT_CLASS", "CPPSCRIPT_TOOL", "CPPSCRIPT_ABSTRACT", "CPPSCRIPT_EXPORT_METHOD", "CPPSCRIPT_EXPORT_PROPERTY", "CPPSCRIPT_EXPORT_SIGNAL", "CPPSCRIPT_EXPORT_SIGNAL_ARGS", "CPPSCRIPT_IMPLEMENT_LIBRARY" };
	for (const char *macro : macros) {
		add_option(macro, EditorLanguage::CompletionKind::KEYWORD);
	}

	static const char *cppscript_types[] = { "Variant", "String", "Vector2", "Vector3", "Color", "Object", "Node", "Node2D", "Node3D", "Control", "Resource", "RefCounted", "StaticBody2D", "RigidBody2D", "CharacterBody2D", "Area2D", "Sprite2D", "Camera2D", "CollisionShape2D", "Label", "Button", "LineEdit", "Panel", "ColorRect", "CanvasLayer", "Sprite3D", "MeshInstance3D", "Camera3D", "StaticBody3D", "RigidBody3D", "CharacterBody3D", "Area3D", "CollisionShape3D", "Light3D", "DirectionalLight3D", "OmniLight3D", "SpotLight3D" };
	for (const char *type : cppscript_types) {
		add_option(type, EditorLanguage::CompletionKind::CLASS);
	}

	if (after_godot_scope || prefix.length() > 0) {
		LocalVector<StringName> classes;
		ClassDB::get_class_list(classes);
		for (const StringName &class_name : classes) {
			add_option(String(class_name), EditorLanguage::CompletionKind::CLASS);
		}
	}

	// Script-exported members.
	Vector<String> lines = p_code.split("\n");
	for (const String &line : lines) {
		int pos = 0;
		while ((pos = line.find("CPPSCRIPT_EXPORT_PROPERTY(", pos)) != -1) {
			int start = pos + String("CPPSCRIPT_EXPORT_PROPERTY(").length();
			int end = line.find(")", start);
			if (end == -1) {
				break;
			}
			add_option(line.substr(start, end - start).strip_edges(), EditorLanguage::CompletionKind::MEMBER_VARIABLE);
			pos = end + 1;
		}
		pos = 0;
		while ((pos = line.find("CPPSCRIPT_EXPORT_METHOD(", pos)) != -1) {
			int start = pos + String("CPPSCRIPT_EXPORT_METHOD(").length();
			int end = line.find(")", start);
			if (end == -1) {
				break;
			}
			add_option(line.substr(start, end - start).strip_edges(), EditorLanguage::CompletionKind::FUNCTION);
			pos = end + 1;
		}
		pos = 0;
		while ((pos = line.find("CPPSCRIPT_EXPORT_SIGNAL(", pos)) != -1) {
			int start = pos + String("CPPSCRIPT_EXPORT_SIGNAL(").length();
			int end = line.find(")", start);
			if (end == -1) {
				break;
			}
			add_option(line.substr(start, end - start).strip_edges(), EditorLanguage::CompletionKind::SIGNAL);
			pos = end + 1;
		}
	}

	for (const Pair<String, int> &function : parse_functions(p_code)) {
		add_option(function.first, EditorLanguage::CompletionKind::FUNCTION);
	}

	HashSet<String> declared_identifiers;
	collect_declared_identifiers(before, declared_identifiers);
	for (const String &identifier : declared_identifiers) {
		add_option(identifier, EditorLanguage::CompletionKind::VARIABLE);
	}

	bool semantic = true;
	if (ProjectSettings::get_singleton()->has_setting("cppscript/editor/semantic_completion")) {
		semantic = (bool)ProjectSettings::get_singleton()->get_setting("cppscript/editor/semantic_completion", true);
	}
	String base = base_type_from_code(p_code);
	if (semantic && after_member_access && ClassDB::class_exists(base)) {
		List<MethodInfo> methods;
		ClassDB::get_method_list(base, &methods);
		for (const MethodInfo &method : methods) {
			add_option(method.name, EditorLanguage::CompletionKind::FUNCTION);
		}
		List<PropertyInfo> properties;
		ClassDB::get_property_list(base, &properties);
		for (const PropertyInfo &property : properties) {
			if (!(property.usage & (PROPERTY_USAGE_CATEGORY | PROPERTY_USAGE_GROUP | PROPERTY_USAGE_SUBGROUP)) && !property.name.contains_char('/')) {
				add_option(property.name, EditorLanguage::CompletionKind::MEMBER_VARIABLE);
			}
		}
		List<MethodInfo> signals;
		ClassDB::get_signal_list(base, &signals);
		for (const MethodInfo &signal_info : signals) {
			add_option(signal_info.name, EditorLanguage::CompletionKind::SIGNAL);
		}
		List<StringName> enums;
		ClassDB::get_enum_list(base, &enums);
		for (const StringName &enum_name : enums) {
			add_option(String(enum_name), EditorLanguage::CompletionKind::ENUM);
		}
	}

	return OK;
}

Error CppScriptEditorLanguage::lookup_code(const String &p_code, const String &p_symbol, const String &p_path, Object *p_owner, LookupResult &r_result) {
	String symbol = extract_symbol_around_cursor(p_code, p_symbol);
	if (symbol.is_empty()) {
		return ERR_UNAVAILABLE;
	}

	int cursor = p_code.find_char(0xFFFF);
	int cursor_line = cursor != -1 ? line_for_offset(p_code, cursor) : p_code.split("\n").size();

	CppScriptMetadata metadata = CppScriptCompiler::parse_source_metadata(p_code);
	String base = base_type_from_code(p_code);
	Vector<String> lines = p_code.split("\n");

	if (ClassDB::class_exists(symbol)) {
		r_result.type = LookupResult::Type::CLASS;
		r_result.class_name = symbol;
		return OK;
	}
	if (!metadata.class_name.is_empty() && symbol == metadata.class_name) {
		r_result.type = LookupResult::Type::CLASS;
		r_result.class_name = metadata.class_name;
		r_result.script_path = p_path;
		for (int i = 0; i < lines.size(); i++) {
			if (lines[i].contains("CPPSCRIPT_CLASS(")) {
				r_result.location = i + 1;
				break;
			}
		}
		return OK;
	}

	if (ClassDB::class_exists(base)) {
		if (ClassDB::has_method(base, symbol, true)) {
			r_result.type = LookupResult::Type::CLASS_METHOD;
			r_result.class_name = base;
			r_result.class_member = symbol;
			return OK;
		}
		if (ClassDB::has_property(base, symbol, true)) {
			r_result.type = LookupResult::Type::CLASS_PROPERTY;
			r_result.class_name = base;
			r_result.class_member = symbol;
			return OK;
		}
		if (ClassDB::has_signal(base, symbol, true)) {
			r_result.type = LookupResult::Type::CLASS_SIGNAL;
			r_result.class_name = base;
			r_result.class_member = symbol;
			return OK;
		}
		bool success = false;
		ClassDB::get_integer_constant(base, symbol, &success);
		if (success) {
			r_result.type = LookupResult::Type::CLASS_CONSTANT;
			r_result.class_name = base;
			r_result.class_member = symbol;
			return OK;
		}
		List<StringName> enums;
		ClassDB::get_enum_list(base, &enums, true);
		for (const StringName &enum_name : enums) {
			if (String(enum_name) == symbol) {
				r_result.type = LookupResult::Type::CLASS_ENUM;
				r_result.class_name = base;
				r_result.class_member = symbol;
				return OK;
			}
		}
	}

	for (const Pair<String, int> &function : parse_functions(p_code)) {
		if (function.first == symbol) {
			r_result.type = LookupResult::Type::CLASS_METHOD;
			r_result.class_name = metadata.class_name;
			r_result.class_member = symbol;
			r_result.script_path = p_path;
			r_result.location = function.second + 1;
			return OK;
		}
	}

	for (int i = 0; i < lines.size(); i++) {
		String line = lines[i].replace(String::chr(0xFFFF), "");
		if (line.contains("CPPSCRIPT_EXPORT_PROPERTY(" + symbol + ")")) {
			r_result.type = LookupResult::Type::CLASS_PROPERTY;
			r_result.class_name = metadata.class_name;
			r_result.class_member = symbol;
			r_result.script_path = p_path;
			r_result.location = i + 1;
			return OK;
		}
		if (line.contains("CPPSCRIPT_EXPORT_SIGNAL(" + symbol + ")") || line.contains("CPPSCRIPT_EXPORT_SIGNAL_ARGS(" + symbol + ",")) {
			r_result.type = LookupResult::Type::CLASS_SIGNAL;
			r_result.class_name = metadata.class_name;
			r_result.class_member = symbol;
			r_result.script_path = p_path;
			r_result.location = i + 1;
			return OK;
		}
	}

	int declaration_line = -1;
	if (find_declaration_line(p_code, symbol, cursor_line, &declaration_line)) {
		r_result.type = LookupResult::Type::LOCAL_VARIABLE;
		r_result.script_path = p_path;
		r_result.location = declaration_line + 1;
		return OK;
	}

	return ERR_UNAVAILABLE;
}

Error CppScriptEditorLanguage::lookup_code_for_rename(const String &p_code, const String &p_symbol, const String &p_path, LookupResult &r_result) {
	return lookup_code(p_code, p_symbol, p_path, nullptr, r_result);
}

int32_t CppScriptEditorLanguage::find_function(const String &p_function, const String &p_code) const {
	Vector<Pair<String, int>> functions = parse_functions(p_code);
	for (const Pair<String, int> &function : functions) {
		if (function.first == p_function) {
			return function.second;
		}
	}
	return -1;
}

void CppScriptEditorLanguage::format_code(String &r_code, uint32_t p_from_line, uint32_t p_to_line) const {
}

bool CppScriptEditorLanguage::validate(const String &p_code, const String &p_path, List<ScriptError> *r_errors, List<Warning> *r_warnings, List<String> *r_functions, HashSet<int> *r_safe_lines) const {
	Ref<CppScript> script = ResourceCache::get_ref(p_path);
	if (script.is_valid()) {
		script->compile_for_validation(p_code);
	}
	CppScriptCompileResult result;
	if (!CppScriptCompiler::get_validation_result(p_path, p_code, result)) {
		if (r_functions) {
			for (const Pair<String, int> &function : parse_functions(p_code)) {
				r_functions->push_back(function.first + ":" + itos(function.second + 1));
			}
		}
		// Compilation is requested by update_exports() after the editor has
		// accepted this edit. Diagnostics are applied when the worker completes.
		return true;
	}

	for (const CppScriptDiagnostic &diagnostic : result.diagnostics) {
		if (diagnostic.warning) {
			if (r_warnings) {
				EditorLanguage::Warning warning;
				warning.start_line = diagnostic.line > 0 ? diagnostic.line : 1;
				warning.start_column = diagnostic.column > 0 ? diagnostic.column : 1;
				warning.end_line = warning.start_line;
				warning.end_column = warning.start_column;
				warning.message = diagnostic.message;
				r_warnings->push_back(warning);
			}
		} else if (r_errors) {
			EditorLanguage::ScriptError error;
			error.path = diagnostic.path.begins_with("res://") ? diagnostic.path : p_path;
			error.start_line = diagnostic.line > 0 ? diagnostic.line : 1;
			error.start_column = diagnostic.column > 0 ? diagnostic.column : 1;
			error.end_line = error.start_line;
			error.end_column = error.start_column;
			error.message = diagnostic.message;
			r_errors->push_back(error);
		}
	}

	if (result.success) {
		if (r_functions) {
			// The editor's outline expects "name:line" entries with a one-based
			// line number (it subtracts one before jumping to the definition).
			Vector<Pair<String, int>> functions = parse_functions(p_code);
			for (const Pair<String, int> &function : functions) {
				r_functions->push_back(function.first + ":" + itos(function.second + 1));
			}
		}
		if (r_safe_lines) {
			int last_line = p_code.split("\n").size();
			for (int i = 1; i <= last_line; i++) {
				r_safe_lines->insert(i);
			}
		}
		return true;
	}

	if (r_errors && result.diagnostics.is_empty()) {
		EditorLanguage::ScriptError error;
		error.path = p_path;
		error.start_line = 1;
		error.start_column = 1;
		error.end_line = 1;
		error.end_column = 1;
		error.message = result.error.is_empty() ? "C++ compilation failed." : result.error;
		r_errors->push_back(error);
	}
	return false;
}
