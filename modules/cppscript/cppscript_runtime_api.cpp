/**************************************************************************/
/*  cppscript_runtime_api.cpp                                             */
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

#include "cppscript_runtime_api.h"

#include "cppscript_language.h"

#include "core/debugger/engine_debugger.h"
#include "core/debugger/script_debugger.h"
#include "core/io/dir_access.h"
#include "core/object/object.h"
#include "core/os/os.h"
#include "core/os/thread.h"
#include "core/string/print_string.h"
#include "core/variant/variant.h"
#include "scene/main/node.h"

#include <array>
#include <atomic>
#include <cstring>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

struct DebugFrame {
	String function;
	String source;
	int line = 0;
	uint64_t owner = 0;
	uint64_t start_us = 0;
	uint64_t child_us = 0;
};

struct ProfileStat {
	uint64_t call_count = 0;
	uint64_t total_time = 0;
	uint64_t self_time = 0;
};

thread_local std::vector<DebugFrame> debug_frames;
thread_local String debug_last_error;

std::atomic<bool> profiling_enabled{ false };
std::mutex profiling_mutex;
std::unordered_map<std::string, ProfileStat> profile_accumulated;
std::unordered_map<std::string, ProfileStat> profile_frame;
std::unordered_map<std::string, ProfileStat> profile_last_frame;

void profiling_add(const std::string &p_key, uint64_t p_total, uint64_t p_self) {
	std::lock_guard<std::mutex> lock(profiling_mutex);
	ProfileStat &accumulated = profile_accumulated[p_key];
	accumulated.call_count += 1;
	accumulated.total_time += p_total;
	accumulated.self_time += p_self;
	ProfileStat &frame = profile_frame[p_key];
	frame.call_count += 1;
	frame.total_time += p_total;
	frame.self_time += p_self;
}

inline Object *from_handle(uint64_t p_handle) {
	return p_handle != 0 ? ObjectDB::get_instance(ObjectID(p_handle)) : nullptr;
}

inline uint64_t to_handle(Object *p_object) {
	return p_object ? (uint64_t)p_object->get_instance_id() : 0;
}

inline const char *store_engine_string(const String &p_string) {
	// Strings live until the outermost engine-to-library call returns (see CppScriptCallScope).
	std::deque<CharString> &strings = CppScriptCallScope::strings();
	strings.push_back(p_string.utf8());
	return strings.back().get_data();
}

int api_is_instance_valid(uint64_t p_object_handle) {
	return from_handle(p_object_handle) != nullptr ? 1 : 0;
}

int32_t variant_type_to_c(Variant::Type p_type) {
	switch (p_type) {
		case Variant::BOOL:
			return CPPSCRIPT_VARIANT_BOOL;
		case Variant::INT:
			return CPPSCRIPT_VARIANT_INT;
		case Variant::FLOAT:
			return CPPSCRIPT_VARIANT_FLOAT;
		case Variant::STRING:
			return CPPSCRIPT_VARIANT_STRING;
		case Variant::VECTOR2:
			return CPPSCRIPT_VARIANT_VECTOR2;
		case Variant::VECTOR3:
			return CPPSCRIPT_VARIANT_VECTOR3;
		case Variant::COLOR:
			return CPPSCRIPT_VARIANT_COLOR;
		case Variant::OBJECT:
			return CPPSCRIPT_VARIANT_OBJECT;
		default:
			return CPPSCRIPT_VARIANT_NIL;
	}
}

void api_print(const char *p_message) {
	print_line(String::utf8(p_message ? p_message : ""));
}

void api_printerr(const char *p_message) {
	print_error(String::utf8(p_message ? p_message : ""));
}

int api_call_method(uint64_t p_owner_handle, const char *p_method, const CppScriptVariant *p_args, int p_argc, CppScriptVariant *p_ret) {
	Object *owner = from_handle(p_owner_handle);
	if (!owner || !p_method) {
		return CPPSCRIPT_CALL_INVALID_ARGS;
	}
	Vector<Variant> args;
	args.resize(p_argc > 0 ? p_argc : 0);
	for (int i = 0; i < p_argc; i++) {
		args.write[i] = cppscript_variant_from_c(p_args[i]);
	}
	Vector<const Variant *> arg_ptrs;
	arg_ptrs.resize(args.size());
	for (int i = 0; i < args.size(); i++) {
		arg_ptrs.write[i] = &args[i];
	}
	Callable::CallError ce;
	Variant ret = owner->callp(StringName(p_method), arg_ptrs.is_empty() ? nullptr : (const Variant **)arg_ptrs.ptr(), args.size(), ce);
	if (p_ret) {
		cppscript_variant_to_c(ret, p_ret);
	}
	switch (ce.error) {
		case Callable::CallError::CALL_OK:
			return CPPSCRIPT_CALL_OK;
		case Callable::CallError::CALL_ERROR_INVALID_METHOD:
			return CPPSCRIPT_CALL_NOT_FOUND;
		case Callable::CallError::CALL_ERROR_INVALID_ARGUMENT:
		case Callable::CallError::CALL_ERROR_TOO_MANY_ARGUMENTS:
		case Callable::CallError::CALL_ERROR_TOO_FEW_ARGUMENTS:
		case Callable::CallError::CALL_ERROR_METHOD_NOT_CONST:
			return CPPSCRIPT_CALL_INVALID_ARGS;
		case Callable::CallError::CALL_ERROR_INSTANCE_IS_NULL:
		default:
			return CPPSCRIPT_CALL_ERROR;
	}
}

int api_get_property(uint64_t p_owner_handle, const char *p_property, CppScriptVariant *p_value) {
	Object *owner = from_handle(p_owner_handle);
	if (!owner || !p_property) {
		return CPPSCRIPT_CALL_INVALID_ARGS;
	}
	bool valid = false;
	Variant value = owner->get(StringName(p_property), &valid);
	if (!valid) {
		return CPPSCRIPT_CALL_NOT_FOUND;
	}
	if (p_value) {
		cppscript_variant_to_c(value, p_value);
	}
	return CPPSCRIPT_CALL_OK;
}

int api_set_property(uint64_t p_owner_handle, const char *p_property, const CppScriptVariant *p_value) {
	Object *owner = from_handle(p_owner_handle);
	if (!owner || !p_property || !p_value) {
		return CPPSCRIPT_CALL_INVALID_ARGS;
	}
	bool valid = false;
	owner->set(StringName(p_property), cppscript_variant_from_c(*p_value), &valid);
	return valid ? CPPSCRIPT_CALL_OK : CPPSCRIPT_CALL_NOT_FOUND;
}

int api_has_method(uint64_t p_owner_handle, const char *p_method) {
	Object *owner = from_handle(p_owner_handle);
	return owner && p_method && owner->has_method(StringName(p_method)) ? 1 : 0;
}

int api_has_property(uint64_t p_owner_handle, const char *p_property) {
	Object *owner = from_handle(p_owner_handle);
	if (!owner || !p_property) {
		return 0;
	}
	bool valid = false;
	owner->get(StringName(p_property), &valid);
	return valid ? 1 : 0;
}

int api_emit_signal(uint64_t p_owner_handle, const char *p_signal, const CppScriptVariant *p_args, int p_argc) {
	Object *owner = from_handle(p_owner_handle);
	if (!owner || !p_signal) {
		return CPPSCRIPT_CALL_INVALID_ARGS;
	}
	Vector<Variant> args;
	args.resize(p_argc > 0 ? p_argc : 0);
	for (int i = 0; i < p_argc; i++) {
		args.write[i] = cppscript_variant_from_c(p_args[i]);
	}
	Vector<const Variant *> arg_ptrs;
	arg_ptrs.resize(args.size());
	for (int i = 0; i < args.size(); i++) {
		arg_ptrs.write[i] = &args[i];
	}
	Error err = owner->emit_signalp(StringName(p_signal), arg_ptrs.is_empty() ? nullptr : (const Variant **)arg_ptrs.ptr(), args.size());
	return err == OK ? CPPSCRIPT_CALL_OK : CPPSCRIPT_CALL_ERROR;
}

int api_connect_signal(uint64_t p_owner_handle, const char *p_signal, const char *p_method) {
	Object *owner = from_handle(p_owner_handle);
	if (!owner || !p_signal || !p_method) {
		return CPPSCRIPT_CALL_INVALID_ARGS;
	}
	Error err = owner->connect(StringName(p_signal), Callable(owner, StringName(p_method)));
	return err == OK ? CPPSCRIPT_CALL_OK : CPPSCRIPT_CALL_ERROR;
}

int api_disconnect_signal(uint64_t p_owner_handle, const char *p_signal, const char *p_method) {
	Object *owner = from_handle(p_owner_handle);
	if (!owner || !p_signal || !p_method) {
		return CPPSCRIPT_CALL_INVALID_ARGS;
	}
	owner->disconnect(StringName(p_signal), Callable(owner, StringName(p_method)));
	return CPPSCRIPT_CALL_OK;
}

int api_connect_signal_to(uint64_t p_source_handle, const char *p_signal, uint64_t p_target_handle, const char *p_method) {
	Object *source = from_handle(p_source_handle);
	Object *target = from_handle(p_target_handle);
	if (!source || !target || !p_signal || !p_method) {
		return CPPSCRIPT_CALL_INVALID_ARGS;
	}
	Error err = source->connect(StringName(p_signal), Callable(target, StringName(p_method)));
	return err == OK ? CPPSCRIPT_CALL_OK : CPPSCRIPT_CALL_ERROR;
}

uint64_t api_get_node(uint64_t p_owner_handle, const char *p_path) {
	Node *node = Object::cast_to<Node>(from_handle(p_owner_handle));
	if (!node || !p_path) {
		return 0;
	}
	return to_handle(node->get_node_or_null(NodePath(String::utf8(p_path))));
}

uint64_t api_get_parent(uint64_t p_owner_handle) {
	Node *node = Object::cast_to<Node>(from_handle(p_owner_handle));
	return node ? to_handle(node->get_parent()) : 0;
}

int api_is_instance_of(uint64_t p_object_handle, const char *p_class_name) {
	Object *object = from_handle(p_object_handle);
	return object && p_class_name && object->is_class(StringName(p_class_name)) ? 1 : 0;
}

const char *api_get_class_name(uint64_t p_object_handle) {
	Object *object = from_handle(p_object_handle);
	if (!object) {
		return store_engine_string(String());
	}
	return store_engine_string(object->get_class());
}

uint64_t api_get_instance_id(uint64_t p_object_handle) {
	Object *object = from_handle(p_object_handle);
	return object ? (uint64_t)object->get_instance_id() : 0;
}

void api_push_stack_frame(const char *p_function, const char *p_source, int p_line, uint64_t p_owner_handle) {
	DebugFrame frame;
	frame.function = String::utf8(p_function ? p_function : "");
	frame.source = String::utf8(p_source ? p_source : "");
	frame.line = p_line;
	frame.owner = p_owner_handle;
	if (profiling_enabled.load(std::memory_order_relaxed)) {
		frame.start_us = OS::get_singleton()->get_ticks_usec();
	}
	debug_frames.push_back(frame);
}

void api_pop_stack_frame() {
	if (debug_frames.empty()) {
		return;
	}
	DebugFrame frame = debug_frames.back();
	debug_frames.pop_back();
	if (frame.start_us != 0) {
		uint64_t elapsed = OS::get_singleton()->get_ticks_usec() - frame.start_us;
		uint64_t self = elapsed >= frame.child_us ? elapsed - frame.child_us : 0;
		if (!debug_frames.empty()) {
			debug_frames.back().child_us += elapsed;
		}
		profiling_add(frame.function.utf8().get_data(), elapsed, self);
	}
}

void api_debug_break(const char *p_message) {
	if (!EngineDebugger::is_active() || Thread::get_caller_id() != Thread::get_main_id()) {
		return;
	}
	String previous_error = debug_last_error;
	String message = String::utf8(p_message && *p_message ? p_message : "Breakpoint");
	debug_last_error = message;
	ScriptLanguage *language = CppScriptLanguage::get_singleton();
	if (language) {
		EngineDebugger::get_script_debugger()->debug(language, true, false);
	}
	debug_last_error = previous_error;
}

const CppScriptAPI runtime_api = {
	CPPSCRIPT_RUNTIME_ABI_VERSION,
	api_print,
	api_printerr,
	api_call_method,
	api_get_property,
	api_set_property,
	api_has_method,
	api_has_property,
	api_emit_signal,
	api_connect_signal,
	api_disconnect_signal,
	api_connect_signal_to,
	api_get_node,
	api_get_parent,
	api_is_instance_of,
	api_get_class_name,
	api_get_instance_id,
	api_push_stack_frame,
	api_pop_stack_frame,
	api_debug_break,
	api_is_instance_valid,
};

} // namespace

const CppScriptAPI *cppscript_get_runtime_api() {
	return &runtime_api;
}

Variant cppscript_variant_from_c(const CppScriptVariant &p_variant) {
	switch (p_variant.type) {
		case CPPSCRIPT_VARIANT_BOOL:
			return Variant(p_variant.bool_value != 0);
		case CPPSCRIPT_VARIANT_INT:
			return Variant((int64_t)p_variant.int_value);
		case CPPSCRIPT_VARIANT_FLOAT:
			return Variant((double)p_variant.float_value);
		case CPPSCRIPT_VARIANT_STRING:
			return Variant(String::utf8(p_variant.string_value ? p_variant.string_value : ""));
		case CPPSCRIPT_VARIANT_VECTOR2:
			return Variant(Vector2(p_variant.vector[0], p_variant.vector[1]));
		case CPPSCRIPT_VARIANT_VECTOR3:
			return Variant(Vector3(p_variant.vector[0], p_variant.vector[1], p_variant.vector[2]));
		case CPPSCRIPT_VARIANT_COLOR:
			return Variant(Color(p_variant.vector[0], p_variant.vector[1], p_variant.vector[2], p_variant.vector[3]));
		case CPPSCRIPT_VARIANT_OBJECT: {
			Object *object = from_handle(p_variant.object_handle);
			return object ? Variant(object) : Variant();
		}
		case CPPSCRIPT_VARIANT_NIL:
		default:
			return Variant();
	}
}

void cppscript_variant_to_c(const Variant &p_variant, CppScriptVariant *r_variant) {
	*r_variant = CppScriptVariant();
	r_variant->type = variant_type_to_c(p_variant.get_type());
	switch (p_variant.get_type()) {
		case Variant::BOOL:
			r_variant->bool_value = p_variant.operator bool() ? 1 : 0;
			break;
		case Variant::INT:
			r_variant->int_value = p_variant.operator int64_t();
			break;
		case Variant::FLOAT:
			r_variant->float_value = p_variant.operator double();
			break;
		case Variant::STRING:
			r_variant->string_value = store_engine_string(p_variant.operator String());
			break;
		case Variant::VECTOR2: {
			Vector2 v = p_variant.operator Vector2();
			r_variant->vector[0] = v.x;
			r_variant->vector[1] = v.y;
			break;
		}
		case Variant::VECTOR3: {
			Vector3 v = p_variant.operator Vector3();
			r_variant->vector[0] = v.x;
			r_variant->vector[1] = v.y;
			r_variant->vector[2] = v.z;
			break;
		}
		case Variant::COLOR: {
			Color c = p_variant.operator Color();
			r_variant->vector[0] = c.r;
			r_variant->vector[1] = c.g;
			r_variant->vector[2] = c.b;
			r_variant->vector[3] = c.a;
			break;
		}
		case Variant::OBJECT: {
			Object *object = p_variant;
			r_variant->object_handle = to_handle(object);
			break;
		}
		default:
			r_variant->type = CPPSCRIPT_VARIANT_NIL;
			break;
	}
}

void cppscript_debug_push_frame(const char *p_function, const char *p_source, int p_line, uint64_t p_owner_handle) {
	api_push_stack_frame(p_function, p_source, p_line, p_owner_handle);
}

void cppscript_debug_pop_frame() {
	api_pop_stack_frame();
}

int cppscript_debug_get_stack_count() {
	return (int)debug_frames.size();
}

static const DebugFrame *get_debug_frame(int p_level) {
	if (p_level < 0 || p_level >= (int)debug_frames.size()) {
		return nullptr;
	}
	return &debug_frames[debug_frames.size() - 1 - (size_t)p_level];
}

String cppscript_debug_get_stack_function(int p_level) {
	const DebugFrame *frame = get_debug_frame(p_level);
	return frame ? frame->function : String();
}

String cppscript_debug_get_stack_source(int p_level) {
	const DebugFrame *frame = get_debug_frame(p_level);
	return frame ? frame->source : String();
}

int cppscript_debug_get_stack_line(int p_level) {
	const DebugFrame *frame = get_debug_frame(p_level);
	return frame ? frame->line : 0;
}

Object *cppscript_debug_get_stack_owner(int p_level) {
	const DebugFrame *frame = get_debug_frame(p_level);
	return frame ? from_handle(frame->owner) : nullptr;
}

void cppscript_debug_set_error(const String &p_error) {
	debug_last_error = p_error;
}

String cppscript_debug_get_error() {
	return debug_last_error;
}

void cppscript_debug_break(const String &p_error) {
	api_debug_break(p_error.utf8().get_data());
}

void cppscript_profiling_start() {
	{
		std::lock_guard<std::mutex> lock(profiling_mutex);
		profile_accumulated.clear();
		profile_frame.clear();
		profile_last_frame.clear();
	}
	profiling_enabled.store(true, std::memory_order_relaxed);
}

void cppscript_profiling_stop() {
	profiling_enabled.store(false, std::memory_order_relaxed);
}

void cppscript_profiling_frame() {
	std::lock_guard<std::mutex> lock(profiling_mutex);
	profile_last_frame.swap(profile_frame);
	profile_frame.clear();
}

int cppscript_profiling_get_entries(bool p_frame, CppScriptProfilingEntry *r_entries, int p_max) {
	std::lock_guard<std::mutex> lock(profiling_mutex);
	const std::unordered_map<std::string, ProfileStat> &source = p_frame ? profile_last_frame : profile_accumulated;
	int count = 0;
	for (const auto &entry : source) {
		if (count >= p_max) {
			break;
		}
		r_entries[count].signature = StringName(String::utf8(entry.first.c_str()));
		r_entries[count].call_count = entry.second.call_count;
		r_entries[count].total_time = entry.second.total_time;
		r_entries[count].self_time = entry.second.self_time;
		count++;
	}
	return count;
}
