/**************************************************************************/
/*  cppscript_highlighter.h                                               */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/

#pragma once

#include "editor/script/syntax_highlighters.h"

class CppScriptSyntaxHighlighter : public EditorSyntaxHighlighter {
	GDCLASS(CppScriptSyntaxHighlighter, EditorSyntaxHighlighter)

	Ref<CodeHighlighter> highlighter;

public:
	CppScriptSyntaxHighlighter() {
		highlighter.instantiate();
	}

	virtual void _update_cache() override;
	virtual Dictionary _get_line_syntax_highlighting_impl(int p_line) override { return highlighter->get_line_syntax_highlighting(p_line); }
	virtual String _get_name() const override { return "C++"; }
	virtual PackedStringArray _get_supported_languages() const override;
	virtual Ref<EditorSyntaxHighlighter> _create() const override;
};
