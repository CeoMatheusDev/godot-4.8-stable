/**************************************************************************/
/*  cppscript_editor_plugin.h                                             */
/**************************************************************************/

#pragma once

#include "editor/plugins/editor_plugin.h"

class CppScriptEditorPlugin : public EditorPlugin {
	GDCLASS(CppScriptEditorPlugin, EditorPlugin);

	void _clear_compiler_cache();
	void _show_build_log();
	void _check_toolchain();

public:
	CppScriptEditorPlugin();
	~CppScriptEditorPlugin();
};
