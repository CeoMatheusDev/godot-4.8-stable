/**************************************************************************/
/*  cppscript.hpp                                                         */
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

#include "cppscript_runtime.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <exception>
#include <functional>
#include <sstream>
#include <string>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

#if defined(_WIN32)
#define CPPSCRIPT_EXPORT __declspec(dllexport)
#else
#define CPPSCRIPT_EXPORT __attribute__((visibility("default")))
#endif

#define CPPSCRIPT_TOOL /* marker parsed by the editor; intentionally empty at compile time */
#define CPPSCRIPT_ABSTRACT /* marker parsed by the editor; intentionally empty at compile time */

namespace godot {

class Object;

// ---------------------------------------------------------------------------
// Basic value types exposed to C++ scripts.
// ---------------------------------------------------------------------------

class String {
public:
	std::string data;

	String() = default;
	String(const char *p_str) :
			data(p_str ? p_str : "") {}
	String(const std::string &p_str) :
			data(p_str) {}

	const char *c_str() const { return data.c_str(); }
	const std::string &std_string() const { return data; }
	bool is_empty() const { return data.empty(); }
	int length() const { return (int)data.size(); }

	bool operator==(const String &p_other) const { return data == p_other.data; }
	bool operator!=(const String &p_other) const { return data != p_other.data; }
	bool operator==(const char *p_other) const { return data == (p_other ? p_other : ""); }
	bool operator!=(const char *p_other) const { return !(*this == p_other); }
	String operator+(const String &p_other) const { return String(data + p_other.data); }
	String operator+(const char *p_other) const { return String(data + (p_other ? p_other : "")); }
	String &operator+=(const String &p_other) {
		data += p_other.data;
		return *this;
	}
	String &operator+=(const char *p_other) {
		if (p_other) {
			data += p_other;
		}
		return *this;
	}

	static String from_int(int64_t p_value) { return String(std::to_string(p_value)); }
	static String from_float(double p_value) {
		std::ostringstream stream;
		stream << p_value;
		return String(stream.str());
	}
	static String from_bool(bool p_value) { return String(p_value ? "true" : "false"); }
};

inline String operator+(const char *p_left, const String &p_right) {
	return String(p_left ? p_left : "") + p_right;
}

struct Vector2 {
	double x = 0.0;
	double y = 0.0;

	Vector2() = default;
	Vector2(double p_x, double p_y) :
			x(p_x), y(p_y) {}
};

struct Vector3 {
	double x = 0.0;
	double y = 0.0;
	double z = 0.0;

	Vector3() = default;
	Vector3(double p_x, double p_y, double p_z) :
			x(p_x), y(p_y), z(p_z) {}
};

struct Color {
	double r = 0.0;
	double g = 0.0;
	double b = 0.0;
	double a = 1.0;

	Color() = default;
	Color(double p_r, double p_g, double p_b, double p_a = 1.0) :
			r(p_r), g(p_g), b(p_b), a(p_a) {}
};

class Variant {
public:
	enum Type {
		NIL = CPPSCRIPT_VARIANT_NIL,
		BOOL = CPPSCRIPT_VARIANT_BOOL,
		INT = CPPSCRIPT_VARIANT_INT,
		FLOAT = CPPSCRIPT_VARIANT_FLOAT,
		STRING = CPPSCRIPT_VARIANT_STRING,
		VECTOR2 = CPPSCRIPT_VARIANT_VECTOR2,
		VECTOR3 = CPPSCRIPT_VARIANT_VECTOR3,
		COLOR = CPPSCRIPT_VARIANT_COLOR,
		OBJECT = CPPSCRIPT_VARIANT_OBJECT,
	};

	Type type = NIL;
	bool bool_value = false;
	int64_t int_value = 0;
	double float_value = 0.0;
	double vector_value[4] = { 0.0, 0.0, 0.0, 0.0 };
	std::string string_value;
	uint64_t object_value = 0;

	Variant() = default;
	Variant(std::nullptr_t) {}
	Variant(bool p_value) :
			type(BOOL), bool_value(p_value) {}
	template <typename T, typename = std::enable_if_t<std::is_integral_v<T> && !std::is_same_v<std::decay_t<T>, bool>>>
	Variant(T p_value) :
			type(INT), int_value((int64_t)p_value) {}
	template <typename T, typename = std::enable_if_t<std::is_floating_point_v<T>>, typename = void>
	Variant(T p_value) :
			type(FLOAT), float_value((double)p_value) {}
	Variant(const char *p_value) :
			type(STRING), string_value(p_value ? p_value : "") {}
	Variant(const std::string &p_value) :
			type(STRING), string_value(p_value) {}
	Variant(const String &p_value) :
			type(STRING), string_value(p_value.data) {}
	Variant(const Vector2 &p_value) :
			type(VECTOR2) {
		vector_value[0] = p_value.x;
		vector_value[1] = p_value.y;
	}
	Variant(const Vector3 &p_value) :
			type(VECTOR3) {
		vector_value[0] = p_value.x;
		vector_value[1] = p_value.y;
		vector_value[2] = p_value.z;
	}
	Variant(const Color &p_value) :
			type(COLOR) {
		vector_value[0] = p_value.r;
		vector_value[1] = p_value.g;
		vector_value[2] = p_value.b;
		vector_value[3] = p_value.a;
	}
	Variant(Object *p_object);

	bool is_nil() const { return type == NIL; }
	bool is_string() const { return type == STRING; }

	bool as_bool() const {
		switch (type) {
			case BOOL:
				return bool_value;
			case INT:
				return int_value != 0;
			case FLOAT:
				return float_value != 0.0;
			case STRING:
				return !string_value.empty();
			case OBJECT:
				return object_value != 0;
			default:
				return false;
		}
	}

	int64_t as_int() const {
		switch (type) {
			case BOOL:
				return bool_value ? 1 : 0;
			case INT:
				return int_value;
			case FLOAT:
				return (int64_t)float_value;
			default:
				return 0;
		}
	}

	double as_float() const {
		switch (type) {
			case BOOL:
				return bool_value ? 1.0 : 0.0;
			case INT:
				return (double)int_value;
			case FLOAT:
				return float_value;
			default:
				return 0.0;
		}
	}

	std::string as_std_string() const {
		if (type != STRING) {
			return std::string();
		}
		return string_value;
	}

	String as_string() const {
		if (type == STRING) {
			return String(string_value);
		}
		if (type == INT) {
			return String(std::to_string(int_value));
		}
		if (type == FLOAT) {
			return String(std::to_string(float_value));
		}
		if (type == BOOL) {
			return String(bool_value ? "true" : "false");
		}
		return String();
	}

	Vector2 as_vector2() const {
		if (type == VECTOR2) {
			return Vector2(vector_value[0], vector_value[1]);
		}
		return Vector2();
	}

	Vector3 as_vector3() const {
		if (type == VECTOR3) {
			return Vector3(vector_value[0], vector_value[1], vector_value[2]);
		}
		return Vector3();
	}

	Color as_color() const {
		if (type == COLOR) {
			return Color(vector_value[0], vector_value[1], vector_value[2], vector_value[3]);
		}
		return Color();
	}

	uint64_t as_object_handle() const {
		return type == OBJECT ? object_value : 0;
	}
};

// ---------------------------------------------------------------------------
// Reflection/registration.
// ---------------------------------------------------------------------------

namespace detail {

template <typename Class>
struct LibraryHolder;

// Set once by the engine right after the library is loaded (LibraryHolder::set_api) and read by
// every subsequent call, potentially from another thread. The store/load pair is what makes the
// pointer publish correctly instead of relying on the loader's ordering.
inline std::atomic<const CppScriptAPI *> &api_storage() {
	static std::atomic<const CppScriptAPI *> api{ nullptr };
	return api;
}

inline const CppScriptAPI *api() {
	return api_storage().load(std::memory_order_acquire);
}

// Runs a native entry point. C++ exceptions must not cross the C ABI into the engine, so they
// are reported here and turned into CPPSCRIPT_CALL_ERROR. Builds without exceptions call directly.
template <typename Fn>
inline int guarded_native_call(const char *p_entry, Fn &&p_fn) {
#if defined(__cpp_exceptions) || defined(__EXCEPTIONS)
	try {
		return p_fn();
	} catch (const std::exception &e) {
		if (api() && api()->printerr) {
			std::string message = std::string("Unhandled C++ exception in ") + p_entry + ": " + e.what();
			api()->printerr(message.c_str());
		}
	} catch (...) {
		if (api() && api()->printerr) {
			std::string message = std::string("Unhandled C++ exception in ") + p_entry;
			api()->printerr(message.c_str());
		}
	}
	return CPPSCRIPT_CALL_ERROR;
#else
	(void)p_entry;
	return p_fn();
#endif
}

inline std::string strip_namespace(const std::string &p_name) {
	size_t pos = p_name.rfind("::");
	return pos == std::string::npos ? p_name : p_name.substr(pos + 2);
}

inline std::string json_escape(const std::string &p_text) {
	std::string out;
	for (char c : p_text) {
		switch (c) {
			case '"':
				out += "\\\"";
				break;
			case '\\':
				out += "\\\\";
				break;
			case '\n':
				out += "\\n";
				break;
			case '\r':
				out += "\\r";
				break;
			case '\t':
				out += "\\t";
				break;
			default:
				out += c;
				break;
		}
	}
	return out;
}

template <typename T>
struct TypeInfo {
	static const char *name() { return "Variant"; }
};

template <>
struct TypeInfo<bool> {
	static const char *name() { return "bool"; }
};
template <>
struct TypeInfo<int> {
	static const char *name() { return "int"; }
};
template <>
struct TypeInfo<unsigned int> {
	static const char *name() { return "int"; }
};
template <>
struct TypeInfo<long> {
	static const char *name() { return "int"; }
};
template <>
struct TypeInfo<long long> {
	static const char *name() { return "int"; }
};
template <>
struct TypeInfo<unsigned long> {
	static const char *name() { return "int"; }
};
template <>
struct TypeInfo<unsigned long long> {
	static const char *name() { return "int"; }
};
template <>
struct TypeInfo<float> {
	static const char *name() { return "float"; }
};
template <>
struct TypeInfo<double> {
	static const char *name() { return "float"; }
};
template <>
struct TypeInfo<String> {
	static const char *name() { return "String"; }
};
template <>
struct TypeInfo<std::string> {
	static const char *name() { return "String"; }
};
template <>
struct TypeInfo<Vector2> {
	static const char *name() { return "Vector2"; }
};
template <>
struct TypeInfo<Vector3> {
	static const char *name() { return "Vector3"; }
};
template <>
struct TypeInfo<Color> {
	static const char *name() { return "Color"; }
};
template <>
struct TypeInfo<Variant> {
	static const char *name() { return "Variant"; }
};
template <>
struct TypeInfo<void> {
	static const char *name() { return "void"; }
};

template <typename T>
inline const char *type_name() {
	return TypeInfo<std::decay_t<T>>::name();
}

template <typename T>
inline bool convert_variant(const Variant &p_variant, T &r_value) {
	using U = std::decay_t<T>;
	if constexpr (std::is_same_v<U, Variant>) {
		r_value = p_variant;
		return true;
	} else if constexpr (std::is_same_v<U, bool>) {
		if (p_variant.type != Variant::BOOL && p_variant.type != Variant::INT && p_variant.type != Variant::NIL) {
			return false;
		}
		r_value = p_variant.as_bool();
		return true;
	} else if constexpr (std::is_integral_v<U>) {
		if (p_variant.type != Variant::INT && p_variant.type != Variant::BOOL) {
			return false;
		}
		r_value = (U)p_variant.as_int();
		return true;
	} else if constexpr (std::is_floating_point_v<U>) {
		if (p_variant.type != Variant::FLOAT && p_variant.type != Variant::INT && p_variant.type != Variant::BOOL) {
			return false;
		}
		r_value = (U)p_variant.as_float();
		return true;
	} else if constexpr (std::is_same_v<U, String>) {
		if (p_variant.type != Variant::STRING) {
			return false;
		}
		r_value = String(p_variant.string_value);
		return true;
	} else if constexpr (std::is_same_v<U, std::string>) {
		if (p_variant.type != Variant::STRING) {
			return false;
		}
		r_value = p_variant.string_value;
		return true;
	} else if constexpr (std::is_same_v<U, Vector2>) {
		if (p_variant.type != Variant::VECTOR2) {
			return false;
		}
		r_value = p_variant.as_vector2();
		return true;
	} else if constexpr (std::is_same_v<U, Vector3>) {
		if (p_variant.type != Variant::VECTOR3) {
			return false;
		}
		r_value = p_variant.as_vector3();
		return true;
	} else if constexpr (std::is_same_v<U, Color>) {
		if (p_variant.type != Variant::COLOR) {
			return false;
		}
		r_value = p_variant.as_color();
		return true;
	} else {
		static_assert(!std::is_same_v<U, U>, "Unsupported CppScript argument/property type");
		return false;
	}
}

inline Variant variant_from_c(const CppScriptVariant &p_variant) {
	switch (p_variant.type) {
		case CPPSCRIPT_VARIANT_BOOL:
			return Variant(p_variant.bool_value != 0);
		case CPPSCRIPT_VARIANT_INT:
			return Variant((int64_t)p_variant.int_value);
		case CPPSCRIPT_VARIANT_FLOAT:
			return Variant((double)p_variant.float_value);
		case CPPSCRIPT_VARIANT_STRING:
			return Variant(std::string(p_variant.string_value ? p_variant.string_value : ""));
		case CPPSCRIPT_VARIANT_VECTOR2:
			return Variant(Vector2(p_variant.vector[0], p_variant.vector[1]));
		case CPPSCRIPT_VARIANT_VECTOR3:
			return Variant(Vector3(p_variant.vector[0], p_variant.vector[1], p_variant.vector[2]));
		case CPPSCRIPT_VARIANT_COLOR:
			return Variant(Color(p_variant.vector[0], p_variant.vector[1], p_variant.vector[2], p_variant.vector[3]));
		case CPPSCRIPT_VARIANT_OBJECT: {
			Variant v;
			v.type = Variant::OBJECT;
			v.object_value = p_variant.object_handle;
			return v;
		}
		case CPPSCRIPT_VARIANT_NIL:
		default:
			return Variant();
	}
}

inline const char *store_c_string(const std::string &p_string) {
	// Thread-local ring of strings so returned C strings stay valid until the
	// receiver converts them into its own string type. This also makes nested
	// calls safe for up to a reasonable depth.
	static thread_local std::array<std::string, 64> ring;
	static thread_local size_t index = 0;
	std::string &slot = ring[index++ % ring.size()];
	slot = p_string;
	return slot.c_str();
}

inline void variant_to_c(const Variant &p_variant, CppScriptVariant *r_out) {
	*r_out = CppScriptVariant();
	r_out->type = (int32_t)p_variant.type;
	switch (p_variant.type) {
		case Variant::BOOL:
			r_out->bool_value = p_variant.bool_value ? 1 : 0;
			break;
		case Variant::INT:
			r_out->int_value = p_variant.int_value;
			break;
		case Variant::FLOAT:
			r_out->float_value = p_variant.float_value;
			break;
		case Variant::STRING:
			r_out->string_value = store_c_string(p_variant.string_value);
			break;
		case Variant::VECTOR2:
		case Variant::VECTOR3:
		case Variant::COLOR:
			for (int i = 0; i < 4; i++) {
				r_out->vector[i] = p_variant.vector_value[i];
			}
			break;
		case Variant::OBJECT:
			r_out->object_handle = p_variant.object_value;
			break;
		default:
			break;
	}
}

struct PropertyBinding {
	std::string name;
	std::string type;
	bool has_setter = true;
	std::function<bool(void *, Variant &)> get;
	std::function<bool(void *, const Variant &)> set;
};

struct MethodBinding {
	std::string name;
	std::string return_type;
	std::vector<std::string> arg_types;
	int line = 0;
	std::function<bool(void *, const std::vector<Variant> &, Variant &)> invoke;
};

struct SignalBinding {
	std::string name;
	std::vector<std::string> arg_types;
};

struct CppScriptClassInfo {
	std::string class_name;
	std::string base_name;
	std::string source_path;
	int class_line = 0;
	std::vector<PropertyBinding> properties;
	std::vector<MethodBinding> methods;
	std::vector<SignalBinding> signals;
};

template <typename Class>
inline CppScriptClassInfo init_class_info(const char *p_class, const char *p_base, const char *p_source, int p_line) {
	CppScriptClassInfo info;
	info.class_name = strip_namespace(p_class);
	info.base_name = strip_namespace(p_base);
	info.source_path = p_source ? p_source : "";
	info.class_line = p_line;
	return info;
}

struct StackFrameGuard {
	bool active = false;

	StackFrameGuard(const char *p_function, const char *p_source, int p_line, uint64_t p_owner) {
		const CppScriptAPI *a = api();
		if (a && a->push_stack_frame) {
			a->push_stack_frame(p_function, p_source, p_line, p_owner);
			active = true;
		}
	}

	~StackFrameGuard() {
		if (active) {
			const CppScriptAPI *a = api();
			if (a && a->pop_stack_frame) {
				a->pop_stack_frame();
			}
		}
	}

	StackFrameGuard(const StackFrameGuard &) = delete;
	StackFrameGuard &operator=(const StackFrameGuard &) = delete;
};

template <typename Class, typename T>
inline bool register_property(const char *p_name, T Class::*p_member) {
	PropertyBinding binding;
	binding.name = p_name;
	binding.type = type_name<T>();
	binding.has_setter = !std::is_const_v<T>;
	binding.get = [p_member](void *p_obj, Variant &r_value) -> bool {
		r_value = Variant(static_cast<Class *>(p_obj)->*p_member);
		return true;
	};
	if constexpr (!std::is_const_v<T>) {
		binding.set = [p_member](void *p_obj, const Variant &p_value) -> bool {
			using U = std::decay_t<T>;
			U converted{};
			if (!convert_variant<U>(p_value, converted)) {
				return false;
			}
			static_cast<Class *>(p_obj)->*p_member = converted;
			return true;
		};
	} else {
		binding.set = [](void *, const Variant &) -> bool { return false; };
	}
	Class::cppscript_class_info().properties.push_back(std::move(binding));
	return true;
}

template <typename Class, typename R, typename... Args, size_t... Is>
inline bool invoke_method_impl(Class *p_obj, R (Class::*p_method)(Args...), const std::vector<Variant> &p_args, Variant &r_ret, std::index_sequence<Is...>) {
	if (p_args.size() != sizeof...(Args)) {
		return false;
	}
	std::tuple<std::decay_t<Args>...> values{};
	bool valid = (convert_variant<std::decay_t<Args>>(p_args[Is], std::get<Is>(values)) && ...);
	if (!valid) {
		return false;
	}
	if constexpr (std::is_void_v<R>) {
		(p_obj->*p_method)(std::get<Is>(values)...);
		r_ret = Variant();
	} else {
		r_ret = Variant((p_obj->*p_method)(std::get<Is>(values)...));
	}
	return true;
}

template <typename Class, typename R, typename... Args, size_t... Is>
inline bool invoke_const_method_impl(const Class *p_obj, R (Class::*p_method)(Args...) const, const std::vector<Variant> &p_args, Variant &r_ret, std::index_sequence<Is...>) {
	if (p_args.size() != sizeof...(Args)) {
		return false;
	}
	std::tuple<std::decay_t<Args>...> values{};
	bool valid = (convert_variant<std::decay_t<Args>>(p_args[Is], std::get<Is>(values)) && ...);
	if (!valid) {
		return false;
	}
	if constexpr (std::is_void_v<R>) {
		(p_obj->*p_method)(std::get<Is>(values)...);
		r_ret = Variant();
	} else {
		r_ret = Variant((p_obj->*p_method)(std::get<Is>(values)...));
	}
	return true;
}

template <typename Class, typename R, typename... Args>
inline bool register_method(const char *p_name, R (Class::*p_method)(Args...), int p_line = 0) {
	MethodBinding binding;
	binding.name = p_name;
	binding.return_type = type_name<R>();
	binding.arg_types = { type_name<Args>()... };
	binding.line = p_line;
	binding.invoke = [p_method](void *p_obj, const std::vector<Variant> &p_args, Variant &r_ret) -> bool {
		return invoke_method_impl<Class, R, Args...>(static_cast<Class *>(p_obj), p_method, p_args, r_ret, std::index_sequence_for<Args...>{});
	};
	Class::cppscript_class_info().methods.push_back(std::move(binding));
	return true;
}

template <typename Class, typename R, typename... Args>
inline bool register_method(const char *p_name, R (Class::*p_method)(Args...) const, int p_line = 0) {
	MethodBinding binding;
	binding.name = p_name;
	binding.return_type = type_name<R>();
	binding.arg_types = { type_name<Args>()... };
	binding.line = p_line;
	binding.invoke = [p_method](void *p_obj, const std::vector<Variant> &p_args, Variant &r_ret) -> bool {
		return invoke_const_method_impl<Class, R, Args...>(static_cast<const Class *>(p_obj), p_method, p_args, r_ret, std::index_sequence_for<Args...>{});
	};
	Class::cppscript_class_info().methods.push_back(std::move(binding));
	return true;
}

inline std::vector<std::string> parse_type_list(const char *p_types) {
	std::vector<std::string> result;
	std::string input = p_types ? p_types : "";
	size_t start = 0;
	while (start <= input.size()) {
		size_t comma = input.find(',', start);
		std::string part = input.substr(start, comma == std::string::npos ? std::string::npos : comma - start);
		size_t begin = part.find_first_not_of(" \t\r\n");
		size_t end = part.find_last_not_of(" \t\r\n");
		if (begin != std::string::npos) {
			part = part.substr(begin, end - begin + 1);
			if (part.size() >= 2 && part.front() == '"' && part.back() == '"') {
				part = part.substr(1, part.size() - 2);
			}
			part = strip_namespace(part);
			result.push_back(std::move(part));
		}
		if (comma == std::string::npos) {
			break;
		}
		start = comma + 1;
	}
	return result;
}

inline bool register_signal(const char *p_name, const std::vector<std::string> &p_arg_types = {}) {
	SignalBinding binding;
	binding.name = p_name;
	binding.arg_types = p_arg_types;
	return true; // Signals are attached to the class by the macro below.
}

// Hook detection: virtual methods from godot::Object that the script class overrides.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wpmf-conversions"
template <typename Class>
inline bool hook_overridden(const char *p_name) {
	using Base = typename Class::CppScriptBase;
	if (std::strcmp(p_name, "_ready") == 0) {
		return ((void *)&Class::_ready) != ((void *)&Base::_ready);
	}
	if (std::strcmp(p_name, "_enter_tree") == 0) {
		return ((void *)&Class::_enter_tree) != ((void *)&Base::_enter_tree);
	}
	if (std::strcmp(p_name, "_exit_tree") == 0) {
		return ((void *)&Class::_exit_tree) != ((void *)&Base::_exit_tree);
	}
	if (std::strcmp(p_name, "_process") == 0) {
		return ((void *)&Class::_process) != ((void *)&Base::_process);
	}
	if (std::strcmp(p_name, "_physics_process") == 0) {
		return ((void *)&Class::_physics_process) != ((void *)&Base::_physics_process);
	}
	if (std::strcmp(p_name, "_notification") == 0) {
		return ((void *)&Class::_notification) != ((void *)&Base::_notification);
	}
	return false;
}
#pragma GCC diagnostic pop

template <typename Class>
inline std::vector<std::string> collect_overridden_hooks() {
	std::vector<std::string> hooks;
	for (const char *name : { "_ready", "_enter_tree", "_exit_tree", "_process", "_physics_process", "_notification" }) {
		if (hook_overridden<Class>(name)) {
			hooks.push_back(name);
		}
	}
	return hooks;
}

inline std::string metadata_json_from_info(const CppScriptClassInfo &p_info, const std::vector<std::string> &p_hooks) {
	std::string json = "{\"class\":\"" + json_escape(p_info.class_name) + "\",\"base\":\"" + json_escape(p_info.base_name) + "\",";
	json += "\"properties\":[";
	for (size_t i = 0; i < p_info.properties.size(); i++) {
		const PropertyBinding &prop = p_info.properties[i];
		if (i) {
			json += ",";
		}
		json += "{\"name\":\"" + json_escape(prop.name) + "\",\"type\":\"" + json_escape(prop.type) + "\",\"read_only\":" + (prop.has_setter ? "false" : "true") + "}";
	}
	json += "],\"methods\":[";
	bool first_method = true;
	for (const MethodBinding &method : p_info.methods) {
		if (!first_method) {
			json += ",";
		}
		first_method = false;
		json += "{\"name\":\"" + json_escape(method.name) + "\",\"args\":[";
		for (size_t i = 0; i < method.arg_types.size(); i++) {
			if (i) {
				json += ",";
			}
			json += "\"" + json_escape(method.arg_types[i]) + "\"";
		}
		json += "],\"return\":\"" + json_escape(method.return_type) + "\"}";
	}
	for (const std::string &hook : p_hooks) {
		if (!first_method) {
			json += ",";
		}
		first_method = false;
		json += "{\"name\":\"" + json_escape(hook) + "\",\"args\":[";
		if (hook == "_process" || hook == "_physics_process") {
			json += "\"float\"";
		} else if (hook == "_notification") {
			json += "\"int\"";
		}
		json += "],\"return\":\"void\"}";
	}
	json += "],\"signals\":[";
	for (size_t i = 0; i < p_info.signals.size(); i++) {
		const SignalBinding &signal = p_info.signals[i];
		if (i) {
			json += ",";
		}
		json += "{\"name\":\"" + json_escape(signal.name) + "\",\"args\":[";
		for (size_t j = 0; j < signal.arg_types.size(); j++) {
			if (j) {
				json += ",";
			}
			json += "\"" + json_escape(signal.arg_types[j]) + "\"";
		}
		json += "]}";
	}
	json += "]}";
	return json;
}

template <typename Class>
struct LibraryHolder {
	static const char *get_metadata_json() {
		static const std::string json = metadata_json_from_info(Class::cppscript_class_info(), collect_overridden_hooks<Class>());
		return json.c_str();
	}

	static void set_api(const CppScriptAPI *p_api) {
		api_storage().store(p_api, std::memory_order_release);
	}

	static void *create_instance(uint64_t p_owner_handle) {
		Class *instance = new Class();
		instance->_cppscript_set_handle(p_owner_handle);
		return instance;
	}

	static void destroy_instance(void *p_instance) {
		delete static_cast<Class *>(p_instance);
	}

	static int call_hook(Class *p_instance, const char *p_method, const std::vector<Variant> &p_args) {
		if (std::strcmp(p_method, "_ready") == 0) {
			p_instance->_ready();
			return CPPSCRIPT_CALL_OK;
		}
		if (std::strcmp(p_method, "_enter_tree") == 0) {
			p_instance->_enter_tree();
			return CPPSCRIPT_CALL_OK;
		}
		if (std::strcmp(p_method, "_exit_tree") == 0) {
			p_instance->_exit_tree();
			return CPPSCRIPT_CALL_OK;
		}
		if (std::strcmp(p_method, "_process") == 0) {
			if (p_args.empty() || (p_args[0].type != Variant::FLOAT && p_args[0].type != Variant::INT)) {
				return CPPSCRIPT_CALL_INVALID_ARGS;
			}
			p_instance->_process(p_args[0].as_float());
			return CPPSCRIPT_CALL_OK;
		}
		if (std::strcmp(p_method, "_physics_process") == 0) {
			if (p_args.empty() || (p_args[0].type != Variant::FLOAT && p_args[0].type != Variant::INT)) {
				return CPPSCRIPT_CALL_INVALID_ARGS;
			}
			p_instance->_physics_process(p_args[0].as_float());
			return CPPSCRIPT_CALL_OK;
		}
		if (std::strcmp(p_method, "_notification") == 0) {
			if (p_args.empty() || p_args[0].type != Variant::INT) {
				return CPPSCRIPT_CALL_INVALID_ARGS;
			}
			p_instance->_notification((int)p_args[0].as_int());
			return CPPSCRIPT_CALL_OK;
		}
		return CPPSCRIPT_CALL_NOT_FOUND;
	}

	static int call_method(void *p_instance, const char *p_method, const CppScriptVariant *p_args, int p_argc, CppScriptVariant *p_ret) {
		return guarded_native_call("method call", [&]() -> int {
			Class *instance = static_cast<Class *>(p_instance);
			std::vector<Variant> args;
			args.reserve((size_t)(p_argc > 0 ? p_argc : 0));
			for (int i = 0; i < p_argc; i++) {
				args.push_back(variant_from_c(p_args[i]));
			}
			Variant ret;
			const CppScriptClassInfo &info = Class::cppscript_class_info();
			const char *source = info.source_path.c_str();
			for (const MethodBinding &method : info.methods) {
				if (method.name == p_method) {
					StackFrameGuard frame(p_method, source, method.line, instance->_cppscript_get_handle());
					if (!method.invoke(instance, args, ret)) {
						return CPPSCRIPT_CALL_INVALID_ARGS;
					}
					if (p_ret) {
						variant_to_c(ret, p_ret);
					}
					return CPPSCRIPT_CALL_OK;
				}
			}
			if (hook_overridden<Class>(p_method)) {
				StackFrameGuard frame(p_method, source, info.class_line, instance->_cppscript_get_handle());
				int hook_result = call_hook(instance, p_method, args);
				if (hook_result == CPPSCRIPT_CALL_OK && p_ret) {
					variant_to_c(Variant(), p_ret);
				}
				return hook_result;
			}
			return CPPSCRIPT_CALL_NOT_FOUND;
		});
	}

	static int get_property(void *p_instance, const char *p_property, CppScriptVariant *p_value) {
		return guarded_native_call("property read", [&]() -> int { return get_property_impl(p_instance, p_property, p_value); });
	}

	static int get_property_impl(void *p_instance, const char *p_property, CppScriptVariant *p_value) {
		Class *instance = static_cast<Class *>(p_instance);
		for (const PropertyBinding &property : Class::cppscript_class_info().properties) {
			if (property.name == p_property) {
				Variant value;
				if (!property.get(instance, value)) {
					return CPPSCRIPT_CALL_ERROR;
				}
				if (p_value) {
					variant_to_c(value, p_value);
				}
				return CPPSCRIPT_CALL_OK;
			}
		}
		return CPPSCRIPT_CALL_NOT_FOUND;
	}

	static int set_property(void *p_instance, const char *p_property, const CppScriptVariant *p_value) {
		return guarded_native_call("property write", [&]() -> int { return set_property_impl(p_instance, p_property, p_value); });
	}

	static int set_property_impl(void *p_instance, const char *p_property, const CppScriptVariant *p_value) {
		Class *instance = static_cast<Class *>(p_instance);
		for (const PropertyBinding &property : Class::cppscript_class_info().properties) {
			if (property.name == p_property) {
				if (!property.has_setter) {
					return CPPSCRIPT_CALL_ERROR;
				}
				if (!property.set(instance, variant_from_c(*p_value))) {
					return CPPSCRIPT_CALL_INVALID_ARGS;
				}
				return CPPSCRIPT_CALL_OK;
			}
		}
		return CPPSCRIPT_CALL_NOT_FOUND;
	}

	static int has_method(void *, const char *p_method) {
		for (const MethodBinding &method : Class::cppscript_class_info().methods) {
			if (method.name == p_method) {
				return 1;
			}
		}
		return hook_overridden<Class>(p_method) ? 1 : 0;
	}

	static void notification(void *p_instance, int p_notification, int reversed) {
		guarded_native_call("notification", [&]() -> int { notification_impl(p_instance, p_notification, reversed); return CPPSCRIPT_CALL_OK; });
	}

	static void notification_impl(void *p_instance, int p_notification, int) {
		Class *instance = static_cast<Class *>(p_instance);
		const CppScriptClassInfo &info = Class::cppscript_class_info();
		StackFrameGuard frame("_notification", info.source_path.c_str(), info.class_line, instance->_cppscript_get_handle());
		instance->_notification(p_notification);
	}
};

} // namespace detail

// ---------------------------------------------------------------------------
// Script-side Object/Node wrappers.
// ---------------------------------------------------------------------------

class Object {
protected:
	uint64_t _cppscript_handle = 0;

public:
	Object() = default;
	explicit Object(uint64_t p_handle) :
			_cppscript_handle(p_handle) {}
	virtual ~Object() = default;

	void _cppscript_set_handle(uint64_t p_handle) { _cppscript_handle = p_handle; }
	uint64_t _cppscript_get_handle() const { return _cppscript_handle; }
	bool is_valid() const { return _cppscript_handle != 0 && detail::api() && detail::api()->get_instance_id && detail::api()->get_instance_id(_cppscript_handle) != 0; }

	// Lifecycle hooks (overridable by scripts).
	virtual void _ready() {}
	virtual void _enter_tree() {}
	virtual void _exit_tree() {}
	virtual void _process(double p_delta) { (void)p_delta; }
	virtual void _physics_process(double p_delta) { (void)p_delta; }
	virtual void _notification(int p_what) { (void)p_what; }

	Variant call(const String &p_method, const std::vector<Variant> &p_args = {}) const;

	template <typename... Args>
	Variant call(const char *p_method, Args &&...p_args) const {
		std::vector<Variant> args;
		(args.push_back(Variant(std::forward<Args>(p_args))), ...);
		return call(String(p_method), args);
	}

	Variant get(const String &p_property) const;
	void set(const String &p_property, const Variant &p_value);
	bool has_method(const String &p_method) const;
	bool has_property(const String &p_property) const;
	bool is_class(const String &p_class_name) const;
	int64_t get_instance_id() const;
	String get_class_name() const;

	void emit_signal(const String &p_signal, const std::vector<Variant> &p_args = {});
	template <typename... Args>
	void emit_signal(const char *p_signal, Args &&...p_args) {
		std::vector<Variant> args;
		(args.push_back(Variant(std::forward<Args>(p_args))), ...);
		emit_signal(String(p_signal), args);
	}

	bool connect(const String &p_signal, const String &p_method);
	bool disconnect(const String &p_signal, const String &p_method);
	bool connect_to(const String &p_signal, Object *p_target, const String &p_method);

	class Node *get_node(const String &p_path) const;
	class Node *get_parent() const;
	void queue_free();
};

inline Variant::Variant(Object *p_object) :
		type(OBJECT), object_value(p_object ? p_object->_cppscript_get_handle() : 0) {}

class Node : public Object {
public:
	using Object::Object;

	String get_name() const { return call("get_name").as_string(); }
	void set_name(const String &p_name) { call("set_name", p_name); }
	bool is_inside_tree() const { return call("is_inside_tree").as_bool(); }
	Node *get_node(const String &p_path) const { return Object::get_node(p_path); }
	Node *get_parent() const { return Object::get_parent(); }
	void add_child(Node *p_child) const;
};

class Node2D : public Node {
public:
	using Node::Node;
	Vector2 get_position() const { return get("position").as_vector2(); }
	void set_position(const Vector2 &p_position) { set("position", Variant(p_position)); }
	double get_rotation() const { return get("rotation").as_float(); }
	void set_rotation(double p_rotation) { set("rotation", Variant(p_rotation)); }
};

class Node3D : public Node {
public:
	using Node::Node;
	Vector3 get_position() const { return get("position").as_vector3(); }
	void set_position(const Vector3 &p_position) { set("position", Variant(p_position)); }
	Vector3 get_rotation() const { return get("rotation").as_vector3(); }
	void set_rotation(const Vector3 &p_rotation) { set("rotation", Variant(p_rotation)); }
	Vector3 get_scale() const { return get("scale").as_vector3(); }
	void set_scale(const Vector3 &p_scale) { set("scale", Variant(p_scale)); }
};

class Control : public Node {
public:
	using Node::Node;
	Vector2 get_position() const { return get("position").as_vector2(); }
	void set_position(const Vector2 &p_position) { set("position", Variant(p_position)); }
	Vector2 get_size() const { return get("size").as_vector2(); }
	void set_size(const Vector2 &p_size) { set("size", Variant(p_size)); }
};

class CanvasItem : public Node {
public:
	using Node::Node;
};

class PhysicsBody3D : public Node3D {
public:
	using Node3D::Node3D;
};

class CollisionObject3D : public Node3D {
public:
	using Node3D::Node3D;
};

class StaticBody3D : public PhysicsBody3D {
public:
	using PhysicsBody3D::PhysicsBody3D;
};

class RigidBody3D : public PhysicsBody3D {
public:
	using PhysicsBody3D::PhysicsBody3D;
};

class CharacterBody3D : public PhysicsBody3D {
public:
	using PhysicsBody3D::PhysicsBody3D;
};

class Area3D : public Node3D {
public:
	using Node3D::Node3D;
};

class Sprite3D : public Node3D {
public:
	using Node3D::Node3D;
};

class MeshInstance3D : public Node3D {
public:
	using Node3D::Node3D;
};

class Camera3D : public Node3D {
public:
	using Node3D::Node3D;
};

class CollisionShape3D : public Node3D {
public:
	using Node3D::Node3D;
};

class CollisionPolygon3D : public Node3D {
public:
	using Node3D::Node3D;
};

class Light3D : public Node3D {
public:
	using Node3D::Node3D;
};

class DirectionalLight3D : public Light3D {
public:
	using Light3D::Light3D;
};

class OmniLight3D : public Light3D {
public:
	using Light3D::Light3D;
};

class SpotLight3D : public Light3D {
public:
	using Light3D::Light3D;
};

class GPUParticles3D : public Node3D {
public:
	using Node3D::Node3D;
};

class CPUParticles3D : public Node3D {
public:
	using Node3D::Node3D;
};

class PhysicsBody2D : public Node2D {
public:
	using Node2D::Node2D;
};

class CollisionObject2D : public Node2D {
public:
	using Node2D::Node2D;
};

class StaticBody2D : public PhysicsBody2D {
public:
	using PhysicsBody2D::PhysicsBody2D;
};

class RigidBody2D : public PhysicsBody2D {
public:
	using PhysicsBody2D::PhysicsBody2D;
};

class CharacterBody2D : public PhysicsBody2D {
public:
	using PhysicsBody2D::PhysicsBody2D;
};

class Area2D : public Node2D {
public:
	using Node2D::Node2D;
};

class Sprite2D : public Node2D {
public:
	using Node2D::Node2D;
};

class Camera2D : public Node2D {
public:
	using Node2D::Node2D;
};

class CollisionShape2D : public Node2D {
public:
	using Node2D::Node2D;
};

class CanvasLayer : public Node {
public:
	using Node::Node;
};

class Label : public Control {
public:
	using Control::Control;
};

class Button : public Control {
public:
	using Control::Control;
};

class LineEdit : public Control {
public:
	using Control::Control;
};

class Panel : public Control {
public:
	using Control::Control;
};

class ColorRect : public Control {
public:
	using Control::Control;
};

class RefCounted : public Object {
public:
	using Object::Object;
};

class Resource : public RefCounted {
public:
	using RefCounted::RefCounted;
};

// ---------------------------------------------------------------------------
// Object API implementations.
// ---------------------------------------------------------------------------

inline Variant Object::call(const String &p_method, const std::vector<Variant> &p_args) const {
	if (!_cppscript_handle || !detail::api() || !detail::api()->call_method) {
		return Variant();
	}
	std::vector<CppScriptVariant> c_args(p_args.size());
	for (size_t i = 0; i < p_args.size(); i++) {
		detail::variant_to_c(p_args[i], &c_args[i]);
	}
	CppScriptVariant c_ret = CppScriptVariant();
	int result = detail::api()->call_method(_cppscript_handle, p_method.c_str(), c_args.empty() ? nullptr : c_args.data(), (int)c_args.size(), &c_ret);
	if (result != CPPSCRIPT_CALL_OK) {
		return Variant();
	}
	return detail::variant_from_c(c_ret);
}

inline Variant Object::get(const String &p_property) const {
	if (!_cppscript_handle || !detail::api() || !detail::api()->get_property) {
		return Variant();
	}
	CppScriptVariant c_value = CppScriptVariant();
	if (detail::api()->get_property(_cppscript_handle, p_property.c_str(), &c_value) != CPPSCRIPT_CALL_OK) {
		return Variant();
	}
	return detail::variant_from_c(c_value);
}

inline void Object::set(const String &p_property, const Variant &p_value) {
	if (!_cppscript_handle || !detail::api() || !detail::api()->set_property) {
		return;
	}
	CppScriptVariant c_value = CppScriptVariant();
	detail::variant_to_c(p_value, &c_value);
	detail::api()->set_property(_cppscript_handle, p_property.c_str(), &c_value);
}

inline bool Object::has_method(const String &p_method) const {
	if (!_cppscript_handle || !detail::api() || !detail::api()->has_method) {
		return false;
	}
	return detail::api()->has_method(_cppscript_handle, p_method.c_str()) != 0;
}

inline bool Object::has_property(const String &p_property) const {
	if (!_cppscript_handle || !detail::api() || !detail::api()->has_property) {
		return false;
	}
	return detail::api()->has_property(_cppscript_handle, p_property.c_str()) != 0;
}

inline bool Object::is_class(const String &p_class_name) const {
	if (!_cppscript_handle || !detail::api() || !detail::api()->is_instance_of) {
		return false;
	}
	return detail::api()->is_instance_of(_cppscript_handle, p_class_name.c_str()) != 0;
}

inline int64_t Object::get_instance_id() const {
	if (!_cppscript_handle || !detail::api() || !detail::api()->get_instance_id) {
		return 0;
	}
	return detail::api()->get_instance_id(_cppscript_handle);
}

inline String Object::get_class_name() const {
	if (!_cppscript_handle || !detail::api() || !detail::api()->get_class_name) {
		return String();
	}
	const char *name = detail::api()->get_class_name(_cppscript_handle);
	return String(name ? name : "");
}

inline void Object::emit_signal(const String &p_signal, const std::vector<Variant> &p_args) {
	if (!_cppscript_handle || !detail::api() || !detail::api()->emit_signal) {
		return;
	}
	std::vector<CppScriptVariant> c_args(p_args.size());
	for (size_t i = 0; i < p_args.size(); i++) {
		detail::variant_to_c(p_args[i], &c_args[i]);
	}
	detail::api()->emit_signal(_cppscript_handle, p_signal.c_str(), c_args.empty() ? nullptr : c_args.data(), (int)c_args.size());
}

inline bool Object::connect(const String &p_signal, const String &p_method) {
	if (!_cppscript_handle || !detail::api() || !detail::api()->connect_signal) {
		return false;
	}
	return detail::api()->connect_signal(_cppscript_handle, p_signal.c_str(), p_method.c_str()) == 0;
}

inline bool Object::disconnect(const String &p_signal, const String &p_method) {
	if (!_cppscript_handle || !detail::api() || !detail::api()->disconnect_signal) {
		return false;
	}
	return detail::api()->disconnect_signal(_cppscript_handle, p_signal.c_str(), p_method.c_str()) == 0;
}

inline bool Object::connect_to(const String &p_signal, Object *p_target, const String &p_method) {
	if (!_cppscript_handle || !p_target || !detail::api() || !detail::api()->connect_signal_to) {
		return false;
	}
	return detail::api()->connect_signal_to(_cppscript_handle, p_signal.c_str(), p_target->_cppscript_get_handle(), p_method.c_str()) == 0;
}

inline void Object::queue_free() {
	call("queue_free");
}

class Node;

inline Node *wrap_node_handle(uint64_t p_handle) {
	if (p_handle == 0) {
		return nullptr;
	}
	// Wrappers are non-owning views keyed by the engine object handle (ObjectID).
	// Reusing them keeps repeated get_node/get_parent calls allocation-free. Entries
	// for freed objects are swept once the cache grows, so it does not grow forever.
	static thread_local std::unordered_map<uint64_t, Node *> cache;
	static thread_local size_t sweep_threshold = 256;
	auto found = cache.find(p_handle);
	if (found != cache.end()) {
		return found->second;
	}
	if (cache.size() >= sweep_threshold && detail::api() && detail::api()->is_instance_valid) {
		for (auto it = cache.begin(); it != cache.end();) {
			if (!detail::api()->is_instance_valid(it->first)) {
				delete it->second;
				it = cache.erase(it);
			} else {
				++it;
			}
		}
		sweep_threshold = std::max<size_t>(256, cache.size() * 2);
	}
	Node *wrapper = new Node(p_handle);
	cache.emplace(p_handle, wrapper);
	return wrapper;
}

inline Node *Object::get_node(const String &p_path) const {
	if (!_cppscript_handle || !detail::api() || !detail::api()->get_node) {
		return nullptr;
	}
	return wrap_node_handle(detail::api()->get_node(_cppscript_handle, p_path.c_str()));
}

inline Node *Object::get_parent() const {
	if (!_cppscript_handle || !detail::api() || !detail::api()->get_parent) {
		return nullptr;
	}
	return wrap_node_handle(detail::api()->get_parent(_cppscript_handle));
}

inline void Node::add_child(Node *p_child) const {
	if (!p_child) {
		return;
	}
	call("add_child", Variant((Object *)p_child));
}

inline void print(const String &p_message) {
	if (detail::api() && detail::api()->print) {
		detail::api()->print(p_message.c_str());
	}
}

inline void print(const char *p_message) {
	print(String(p_message));
}

inline void print(const std::string &p_message) {
	print(String(p_message));
}

inline void printerr(const String &p_message) {
	if (detail::api() && detail::api()->printerr) {
		detail::api()->printerr(p_message.c_str());
	}
}

inline void printerr(const char *p_message) {
	printerr(String(p_message));
}

inline void debug_break(const String &p_message = String()) {
	if (detail::api() && detail::api()->debug_break) {
		detail::api()->debug_break(p_message.c_str());
	}
}

} // namespace godot

// ---------------------------------------------------------------------------
// User-facing declarations.
// ---------------------------------------------------------------------------

#define CPPSCRIPT_CLASS(Class, Base) \
public: \
	using CppScriptSelf = Class; \
	using CppScriptBase = Base; \
	friend struct ::godot::detail::LibraryHolder<Class>; \
	static ::godot::detail::CppScriptClassInfo &cppscript_class_info() { \
		static ::godot::detail::CppScriptClassInfo info = \
				::godot::detail::init_class_info<Class>(#Class, #Base, __FILE__, __LINE__); \
		return info; \
	}

#define CPPSCRIPT_EXPORT_METHOD(Method) \
	inline static const bool cppscript_register_method_##Method = \
			(::godot::detail::register_method<CppScriptSelf>(#Method, &CppScriptSelf::Method, __LINE__), true);

#define CPPSCRIPT_EXPORT_PROPERTY(Property) \
	inline static const bool cppscript_register_property_##Property = \
			(::godot::detail::register_property<CppScriptSelf>(#Property, &CppScriptSelf::Property), true);

#define CPPSCRIPT_EXPORT_SIGNAL(Signal) \
	inline static const bool cppscript_register_signal_##Signal = ([]() { \
		::godot::detail::SignalBinding binding; \
		binding.name = #Signal; \
		CppScriptSelf::cppscript_class_info().signals.push_back(std::move(binding)); \
		return true; \
	})();

#define CPPSCRIPT_EXPORT_SIGNAL_ARGS(Signal, ...) \
	inline static const bool cppscript_register_signal_##Signal = ([]() { \
		::godot::detail::SignalBinding binding; \
		binding.name = #Signal; \
		binding.arg_types = ::godot::detail::parse_type_list(#__VA_ARGS__); \
		CppScriptSelf::cppscript_class_info().signals.push_back(std::move(binding)); \
		return true; \
	})();

#define CPPSCRIPT_IMPLEMENT_LIBRARY(ClassName) \
	extern "C" CPPSCRIPT_EXPORT const CppScriptLibrary *cppscript_get_library() { \
		using Class = ClassName; \
		static const CppScriptLibrary library = { \
			CPPSCRIPT_RUNTIME_ABI_VERSION, \
			&::godot::detail::LibraryHolder<Class>::get_metadata_json, \
			&::godot::detail::LibraryHolder<Class>::set_api, \
			&::godot::detail::LibraryHolder<Class>::create_instance, \
			&::godot::detail::LibraryHolder<Class>::destroy_instance, \
			&::godot::detail::LibraryHolder<Class>::call_method, \
			&::godot::detail::LibraryHolder<Class>::get_property, \
			&::godot::detail::LibraryHolder<Class>::set_property, \
			&::godot::detail::LibraryHolder<Class>::has_method, \
			&::godot::detail::LibraryHolder<Class>::notification, \
		}; \
		return &library; \
	}
