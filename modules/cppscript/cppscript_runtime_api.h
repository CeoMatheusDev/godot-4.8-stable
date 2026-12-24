/**************************************************************************/
/*  cppscript_runtime_api.h                                               */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/

#pragma once

#include "cppscript/cppscript_runtime.h"

#include "core/string/string_name.h"
#include "core/string/ustring.h"

// Returns the process-wide C ABI used by compiled C++ script libraries.
const CppScriptAPI *cppscript_get_runtime_api();

// Convert between the stable C ABI and Godot's Variant representation.
struct Variant;
Variant cppscript_variant_from_c(const CppScriptVariant &p_variant);
void cppscript_variant_to_c(const Variant &p_variant, CppScriptVariant *r_variant);

// Debugger support for the active C++ script call stack.
void cppscript_debug_push_frame(const char *p_function, const char *p_source, int p_line, void *p_owner_handle);
void cppscript_debug_pop_frame();
int cppscript_debug_get_stack_count();
String cppscript_debug_get_stack_function(int p_level);
String cppscript_debug_get_stack_source(int p_level);
int cppscript_debug_get_stack_line(int p_level);
void *cppscript_debug_get_stack_owner(int p_level);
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
