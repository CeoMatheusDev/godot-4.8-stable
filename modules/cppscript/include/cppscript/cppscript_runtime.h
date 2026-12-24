/**************************************************************************/
/*  cppscript_runtime.h                                                   */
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

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Shared ABI between the engine (host) and compiled C++ script libraries.
// This must stay a plain C ABI so the script libraries don't need to link
// against the engine executable nor include internal engine headers.

// ABI history:
//   4 - initial stable ABI.
//   5 - adds `is_instance_valid` (appended; v4 libraries never read it).
#define CPPSCRIPT_RUNTIME_ABI_VERSION 5

typedef enum {
	CPPSCRIPT_VARIANT_NIL = 0,
	CPPSCRIPT_VARIANT_BOOL,
	CPPSCRIPT_VARIANT_INT,
	CPPSCRIPT_VARIANT_FLOAT,
	CPPSCRIPT_VARIANT_STRING,
	CPPSCRIPT_VARIANT_VECTOR2,
	CPPSCRIPT_VARIANT_VECTOR3,
	CPPSCRIPT_VARIANT_COLOR,
	CPPSCRIPT_VARIANT_OBJECT,
} CppScriptVariantType;

// String lifetime: `string_value` pointers returned by the engine stay valid until
// the outermost engine-to-library call returns. Copy them if you need them later.
typedef struct CppScriptVariant {
	int32_t type;
	int32_t bool_value;
	int64_t int_value;
	double float_value;
	double vector[4];
	const char *string_value;
	uint64_t object_handle;
} CppScriptVariant;

enum {
	CPPSCRIPT_CALL_OK = 0,
	CPPSCRIPT_CALL_NOT_FOUND = 1,
	CPPSCRIPT_CALL_INVALID_ARGS = 2,
	CPPSCRIPT_CALL_ERROR = 3,
};

typedef struct CppScriptAPI {
	uint32_t abi_version;

	void (*print)(const char *message);
	void (*printerr)(const char *message);

	int (*call_method)(uint64_t owner_handle, const char *method, const CppScriptVariant *args, int argc, CppScriptVariant *ret);
	int (*get_property)(uint64_t owner_handle, const char *property, CppScriptVariant *value);
	int (*set_property)(uint64_t owner_handle, const char *property, const CppScriptVariant *value);
	int (*has_method)(uint64_t owner_handle, const char *method);
	int (*has_property)(uint64_t owner_handle, const char *property);

	int (*emit_signal)(uint64_t owner_handle, const char *signal, const CppScriptVariant *args, int argc);
	int (*connect_signal)(uint64_t owner_handle, const char *signal, const char *method);
	int (*disconnect_signal)(uint64_t owner_handle, const char *signal, const char *method);
	int (*connect_signal_to)(uint64_t source_handle, const char *signal, uint64_t target_handle, const char *method);

	uint64_t (*get_node)(uint64_t owner_handle, const char *path);
	uint64_t (*get_parent)(uint64_t owner_handle);

	int (*is_instance_of)(uint64_t object_handle, const char *class_name);
	const char *(*get_class_name)(uint64_t object_handle);
	uint64_t (*get_instance_id)(uint64_t object_handle);

	// Debugger call stack notifications. Compiled script libraries push a frame
	// around method/hook execution and pop it when returning.
	void (*push_stack_frame)(const char *function, const char *source, int line, uint64_t owner_handle);
	void (*pop_stack_frame)(void);

	// Request a debugger break at the current script location.
	void (*debug_break)(const char *message);

	// ABI 5: returns 1 while the object behind the handle is alive, 0 once it was freed.
	int (*is_instance_valid)(uint64_t object_handle);
} CppScriptAPI;

// Struct exported by every compiled C++ script shared library through the
// `cppscript_get_library` symbol.
typedef struct CppScriptLibrary {
	uint32_t abi_version;
	const char *(*get_metadata_json)(void);
	void (*set_api)(const CppScriptAPI *api);
	void *(*create_instance)(uint64_t owner_handle);
	void (*destroy_instance)(void *instance);
	int (*call_method)(void *instance, const char *method, const CppScriptVariant *args, int argc, CppScriptVariant *ret);
	int (*get_property)(void *instance, const char *property, CppScriptVariant *value);
	int (*set_property)(void *instance, const char *property, const CppScriptVariant *value);
	int (*has_method)(void *instance, const char *method);
	void (*notification)(void *instance, int notification, int reversed);
} CppScriptLibrary;

#ifdef __cplusplus
}
#endif
