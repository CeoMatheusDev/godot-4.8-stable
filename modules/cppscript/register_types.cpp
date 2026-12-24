/**************************************************************************/
/*  register_types.cpp                                                    */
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

#include "register_types.h"

#include "cppscript.h"
#include "cppscript_compiler.h"
#include "cppscript_language.h"
#include "cppscript_resource_format.h"

#ifdef TOOLS_ENABLED
#include "editor/cppscript_editor_language.h"
#include "editor/cppscript_editor_plugin.h"
#include "editor/cppscript_export_plugin.h"
#include "editor/cppscript_highlighter.h"
#include "editor/editor_node.h"
#include "editor/export/editor_export.h"
#include "editor/script/script_editor_plugin.h"
#endif

#include "core/config/project_settings.h"
#include "servers/display/display_server.h"
#include "core/io/resource_loader.h"
#include "core/io/resource_saver.h"
#include "core/object/callable_mp.h"
#include "core/object/class_db.h"
#include "core/object/script_language.h"

static CppScriptLanguage *script_language_cpp = nullptr;
static Ref<ResourceFormatLoaderCppScript> resource_loader_cpp;
static Ref<ResourceFormatSaverCppScript> resource_saver_cpp;
#ifdef TOOLS_ENABLED
static CppScriptEditorPlugin *editor_plugin_cppscript = nullptr;
#endif

#ifdef TOOLS_ENABLED
static void _create_cppscript_editor_plugin() {
	if (editor_plugin_cppscript == nullptr && DisplayServer::get_singleton() && DisplayServer::get_singleton()->get_name() != "headless") {
		editor_plugin_cppscript = memnew(CppScriptEditorPlugin);
	}
}

static void _editor_init_cppscript() {
	callable_mp_static(&_create_cppscript_editor_plugin).call_deferred();
	Ref<CppScriptExportPlugin> export_plugin;
	export_plugin.instantiate();
	EditorExport::get_singleton()->add_export_plugin(export_plugin);
	Ref<CppScriptSyntaxHighlighter> highlighter;
	highlighter.instantiate();
	if (ScriptEditor::get_singleton()) {
		ScriptEditor::get_singleton()->register_syntax_highlighter(highlighter);
	}
}
#endif

void initialize_cppscript_module(ModuleInitializationLevel p_level) {
	if (p_level == MODULE_INITIALIZATION_LEVEL_SERVERS) {
		GLOBAL_DEF("cppscript/compiler/compiler_path", "g++");
		GLOBAL_DEF("cppscript/compiler/extra_flags", "");
		GLOBAL_DEF("cppscript/compiler/optimization", "-O0");
		GLOBAL_DEF("cppscript/compiler/include_path", "");
		GLOBAL_DEF("cppscript/compiler/defines", "");
		ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::STRING, "cppscript/compiler/defines", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_DEFAULT));
		GLOBAL_DEF("cppscript/compiler/target_platform", "auto");
		ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::STRING, "cppscript/compiler/target_platform", PROPERTY_HINT_ENUM, "auto,linux,windows,macos,android,ios,web"));
		GLOBAL_DEF("cppscript/compiler/warnings_as_errors", false);
		GLOBAL_DEF("cppscript/compiler/sdk_full_api", true);
		GLOBAL_DEF("cppscript/hot_reload/enabled", true);
		GLOBAL_DEF("cppscript/hot_reload/preserve_state", false);
		ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::BOOL, "cppscript/hot_reload/preserve_state", PROPERTY_HINT_NONE, "", PROPERTY_USAGE_DEFAULT));
		GLOBAL_DEF("cppscript/editor/semantic_completion", true);
		GLOBAL_DEF("cppscript/debug/enable_breakpoints", true);
		GLOBAL_DEF("cppscript/export/enable_all_targets", true);

		GDREGISTER_CLASS(CppScript);
		GDREGISTER_INTERNAL_CLASS(CppScriptCompiledLibrary);

		script_language_cpp = memnew(CppScriptLanguage);
		ScriptServer::register_language(script_language_cpp);

		resource_loader_cpp.instantiate();
		ResourceLoader::add_resource_format_loader(resource_loader_cpp);
		resource_saver_cpp.instantiate();
		ResourceSaver::add_resource_format_saver(resource_saver_cpp);

#ifdef TOOLS_ENABLED
		EditorNode::add_init_callback(_editor_init_cppscript);
#endif
	}

#ifdef TOOLS_ENABLED
	if (p_level == MODULE_INITIALIZATION_LEVEL_EDITOR) {
		memnew(CppScriptEditorLanguage);
		GDREGISTER_CLASS(CppScriptSyntaxHighlighter);
	}
#endif
}

void uninitialize_cppscript_module(ModuleInitializationLevel p_level) {
	if (p_level == MODULE_INITIALIZATION_LEVEL_SERVERS) {
		if (script_language_cpp) {
			ScriptServer::unregister_language(script_language_cpp);
			memdelete(script_language_cpp);
			script_language_cpp = nullptr;
		}
		if (resource_loader_cpp.is_valid()) {
			ResourceLoader::remove_resource_format_loader(resource_loader_cpp);
			resource_loader_cpp.unref();
		}
		if (resource_saver_cpp.is_valid()) {
			ResourceSaver::remove_resource_format_saver(resource_saver_cpp);
			resource_saver_cpp.unref();
		}
	}

#ifdef TOOLS_ENABLED
	if (p_level == MODULE_INITIALIZATION_LEVEL_EDITOR) {
		if (editor_plugin_cppscript) {
			memdelete(editor_plugin_cppscript);
			editor_plugin_cppscript = nullptr;
		}
		if (CppScriptEditorLanguage::get_singleton()) {
			memdelete(CppScriptEditorLanguage::get_singleton());
		}
	}
#endif
}
