/**************************************************************************/
/*  cppscript_runtime_api.h                                               */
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

#include "cppscript/cppscript_runtime.h"

#include "core/string/string_name.h"
#include "core/string/ustring.h"

#include <deque>

class Object;

// Engine-to-library call scope. Strings handed to script code are kept alive until the
// outermost call returns, so they can be read safely for the whole call.
class CppScriptCallScope {
public:
	CppScriptCallScope() { depth()++; }
	~CppScriptCallScope() {
		if (--depth() == 0) {
			strings().clear();
		}
	}

	static int &depth() {
		static thread_local int value = 0;
		return value;
	}

	static std::deque<CharString> &strings() {
		static thread_local std::deque<CharString> value;
		return value;
	}
};

// Returns the process-wide C ABI used by compiled C++ script libraries.
const CppScriptAPI *cppscript_get_runtime_api();

// Convert between the stable C ABI and Godot's Variant representation.
struct Variant;
Variant cppscript_variant_from_c(const CppScriptVariant &p_variant);
void cppscript_variant_to_c(const Variant &p_variant, CppScriptVariant *r_variant);

// Debugger support for the active C++ script call stack.
void cppscript_debug_push_frame(const char *p_function, const char *p_source, int p_line, uint64_t p_owner_handle);
void cppscript_debug_pop_frame();
int cppscript_debug_get_stack_count();
String cppscript_debug_get_stack_function(int p_level);
String cppscript_debug_get_stack_source(int p_level);
int cppscript_debug_get_stack_line(int p_level);
Object *cppscript_debug_get_stack_owner(int p_level);
void cppscript_debug_set_error(const String &p_error);
String cppscript_debug_get_error();
void cppscript_debug_break(const String &p_error);

struct CppScriptProfilingEntry {
	StringName signature;
	uint64_t call_count = 0;
	uint64_t total_time = 0;
	uint64_t self_time = 0;
};

// Lightweight call profiler used by the editor's profiler dock.
void cppscript_profiling_start();
void cppscript_profiling_stop();
void cppscript_profiling_frame();
int cppscript_profiling_get_entries(bool p_frame, CppScriptProfilingEntry *r_entries, int p_max);
