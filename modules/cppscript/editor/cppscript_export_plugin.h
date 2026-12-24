#pragma once

#include "editor/export/editor_export_plugin.h"

class CppScriptExportPlugin : public EditorExportPlugin {
	GDSOFTCLASS(CppScriptExportPlugin, EditorExportPlugin);

protected:
	void _export_file(const String &p_path, const String &p_type, const HashSet<String> &p_features) override;

public:
	String get_name() const override { return "CppScript"; }
};
