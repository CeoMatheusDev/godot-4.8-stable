/**************************************************************************/
/*  cppscript_editor_plugin.cpp                                           */
/**************************************************************************/

#include "cppscript_editor_plugin.h"

#include "../cppscript_compiler.h"

#include "core/object/callable_mp.h"
#include "core/string/print_string.h"

CppScriptEditorPlugin::CppScriptEditorPlugin() {
	add_tool_menu_item("Clear CppScript Cache", callable_mp(this, &CppScriptEditorPlugin::_clear_compiler_cache));
}

CppScriptEditorPlugin::~CppScriptEditorPlugin() {
	remove_tool_menu_item("Clear CppScript Cache");
}

void CppScriptEditorPlugin::_clear_compiler_cache() {
	int removed = CppScriptCompiler::clear_cache();
	if (removed < 0) {
		ERR_PRINT("CppScript: could not locate the compiler cache directory.");
		return;
	}
	print_line(vformat("CppScript: removed %d cache files; loaded libraries were preserved.", removed));
}
