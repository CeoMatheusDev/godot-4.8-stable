/**************************************************************************/
/*  cppscript_editor_language.h                                           */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/

#pragma once

#include "core/object/editor_language.h"

class CppScriptEditorLanguage final : public EditorLanguage {
	static CppScriptEditorLanguage *singleton;

public:
	static CppScriptEditorLanguage *get_singleton() { return singleton; }

	Error complete_code(const String &p_code, const String &p_path, Object *p_owner, List<EditorLanguage::CompletionOption> *r_options, bool &r_force, String &r_call_hint) override;
	Error lookup_code(const String &p_code, const String &p_symbol, const String &p_path, Object *p_owner, LookupResult &r_result) override;
	Error lookup_code_for_rename(const String &p_code, const String &p_symbol, const String &p_path, LookupResult &r_result) override;
	int32_t find_function(const String &p_function, const String &p_code) const override;
	void format_code(String &r_code, uint32_t p_from_line, uint32_t p_to_line) const override;
	bool validate(const String &p_code, const String &p_path, List<ScriptError> *r_errors, List<Warning> *r_warnings, List<String> *r_functions, HashSet<int> *r_safe_lines) const override;

	CppScriptEditorLanguage() {
		ERR_FAIL_COND(singleton != nullptr);
		singleton = this;
	}
	~CppScriptEditorLanguage() {
		if (singleton == this) {
			singleton = nullptr;
		}
	}
};
