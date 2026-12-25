/**************************************************************************/
/*  cppscript_highlighter.cpp                                             */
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

#include "cppscript_highlighter.h"

#include "../cppscript_language.h"

#include "core/object/class_db.h"
#include "core/string/string_name.h"
#include "editor/settings/editor_settings.h"

void CppScriptSyntaxHighlighter::_update_cache() {
	highlighter->set_text_edit(text_edit);
	highlighter->clear_keyword_colors();
	highlighter->clear_member_keyword_colors();
	highlighter->clear_color_regions();

	highlighter->set_symbol_color(EDITOR_GET("text_editor/theme/highlighting/symbol_color"));
	highlighter->set_function_color(EDITOR_GET("text_editor/theme/highlighting/function_color"));
	highlighter->set_number_color(EDITOR_GET("text_editor/theme/highlighting/number_color"));
	highlighter->set_member_variable_color(EDITOR_GET("text_editor/theme/highlighting/member_variable_color"));

	const Color type_color = EDITOR_GET("text_editor/theme/highlighting/engine_type_color");
	LocalVector<StringName> types;
	ClassDB::get_class_list(types);
	for (const StringName &type : types) {
		highlighter->add_keyword_color(type, type_color);
	}

	const Color base_type_color = EDITOR_GET("text_editor/theme/highlighting/base_type_color");
	static const char *cppscript_types[] = { "Variant", "String", "Vector2", "Vector3", "Color", "int", "float", "double", "bool", "void", "auto", "const", "char", "long", "short", "unsigned", "signed" };
	for (const char *type : cppscript_types) {
		highlighter->add_keyword_color(type, base_type_color);
	}

	const Color keyword_color = EDITOR_GET("text_editor/theme/highlighting/keyword_color");
	const Color control_flow_keyword_color = EDITOR_GET("text_editor/theme/highlighting/control_flow_keyword_color");
	CppScriptLanguage *language = CppScriptLanguage::get_singleton();
	for (const String &keyword : language->get_reserved_words()) {
		if (language->is_control_flow_keyword(keyword)) {
			highlighter->add_keyword_color(keyword, control_flow_keyword_color);
		} else {
			highlighter->add_keyword_color(keyword, keyword_color);
		}
	}

	static const char *macros[] = { "CPPSCRIPT_CLASS", "CPPSCRIPT_TOOL", "CPPSCRIPT_ABSTRACT", "CPPSCRIPT_EXPORT_METHOD", "CPPSCRIPT_EXPORT_PROPERTY", "CPPSCRIPT_EXPORT_SIGNAL", "CPPSCRIPT_EXPORT_SIGNAL_ARGS", "CPPSCRIPT_IMPLEMENT_LIBRARY" };
	for (const char *macro : macros) {
		highlighter->add_keyword_color(macro, keyword_color);
	}

	const Color comment_color = EDITOR_GET("text_editor/theme/highlighting/comment_color");
	highlighter->add_color_region("//", "", comment_color, true);
	highlighter->add_color_region("/*", "*/", comment_color, false);

	const Color string_color = EDITOR_GET("text_editor/theme/highlighting/string_color");
	highlighter->add_color_region("\"", "\"", string_color);
	highlighter->add_color_region("'", "'", string_color);
}

PackedStringArray CppScriptSyntaxHighlighter::_get_supported_languages() const {
	PackedStringArray languages;
	languages.push_back("C++");
	languages.push_back("cpp");
	return languages;
}

Ref<EditorSyntaxHighlighter> CppScriptSyntaxHighlighter::_create() const {
	Ref<CppScriptSyntaxHighlighter> result;
	result.instantiate();
	return result;
}
