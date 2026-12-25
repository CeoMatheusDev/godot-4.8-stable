/**************************************************************************/
/*  cppscript_instance.cpp                                                */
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

#include "cppscript_instance.h"

#include "cppscript_language.h"
#include "cppscript_runtime_api.h"

#include "core/string/print_string.h"

CppScriptInstance::CppScriptInstance(Ref<CppScript> p_script, Object *p_owner, Ref<CppScriptCompiledLibrary> p_library) :
		script(p_script), library(p_library), owner(p_owner) {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	if (library.is_valid()) {
		const CppScriptLibrary *lib = library->get_library();
		if (lib && lib->create_instance) {
			instance = lib->create_instance(owner ? (uint64_t)owner->get_instance_id() : 0);
		}
	}
}

CppScriptInstance::~CppScriptInstance() {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	if (script.is_valid()) {
		MutexLock lock(script->lifecycle_mutex);
		script->instances.erase(this);
	}
	if (library.is_valid() && instance) {
		const CppScriptLibrary *lib = library->get_library();
		if (lib && lib->destroy_instance) {
			lib->destroy_instance(instance);
		}
		instance = nullptr;
	}
}

bool CppScriptInstance::set(const StringName &p_name, const Variant &p_value) {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	if (!instance || library.is_null()) {
		return false;
	}
	const CppScriptMetadata &meta = library->get_metadata();
	bool found = false;
	for (const CppScriptPropertyMetadata &prop : meta.properties) {
		if (prop.name == p_name) {
			found = true;
			if (prop.read_only) {
				return false;
			}
			break;
		}
	}
	if (!found) {
		return false;
	}
	const CppScriptLibrary *lib = library->get_library();
	if (!lib || !lib->set_property) {
		return false;
	}
	CppScriptVariant c_value{};
	cppscript_variant_to_c(p_value, &c_value);
	CharString name = String(p_name).utf8();
	int result = lib->set_property(instance, name.get_data(), &c_value);
	return result == CPPSCRIPT_CALL_OK;
}

bool CppScriptInstance::get(const StringName &p_name, Variant &r_ret) const {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	if (!instance || library.is_null()) {
		return false;
	}
	const CppScriptMetadata &meta = library->get_metadata();
	bool found = false;
	for (const CppScriptPropertyMetadata &prop : meta.properties) {
		if (prop.name == p_name) {
			found = true;
			break;
		}
	}
	if (!found) {
		return false;
	}
	const CppScriptLibrary *lib = library->get_library();
	if (!lib || !lib->get_property) {
		return false;
	}
	CharString name = String(p_name).utf8();
	CppScriptVariant c_value{};
	int result = lib->get_property(instance, name.get_data(), &c_value);
	if (result != CPPSCRIPT_CALL_OK) {
		return false;
	}
	r_ret = cppscript_variant_from_c(c_value);
	return true;
}

void CppScriptInstance::get_property_list(List<PropertyInfo> *r_properties) const {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	if (library.is_null()) {
		return;
	}
#ifdef TOOLS_ENABLED
	if (script.is_valid()) {
		r_properties->push_back(script->get_class_category());
	}
#endif
	for (const CppScriptPropertyMetadata &prop : library->get_metadata().properties) {
		r_properties->push_back(cppscript_property_info_from_metadata(prop));
	}
}

Variant::Type CppScriptInstance::get_property_type(const StringName &p_name, bool *r_is_valid) const {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	if (library.is_valid()) {
		for (const CppScriptPropertyMetadata &prop : library->get_metadata().properties) {
			if (prop.name == p_name) {
				if (r_is_valid) {
					*r_is_valid = true;
				}
				return cppscript_variant_type_from_name(prop.type);
			}
		}
	}
	if (r_is_valid) {
		*r_is_valid = false;
	}
	return Variant::NIL;
}

void CppScriptInstance::validate_property(PropertyInfo &p_property) const {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	if (library.is_null()) {
		return;
	}
	for (const CppScriptPropertyMetadata &prop : library->get_metadata().properties) {
		if (prop.name == p_property.name) {
			if (prop.read_only) {
				p_property.usage |= PROPERTY_USAGE_READ_ONLY;
			}
			break;
		}
	}
}

bool CppScriptInstance::property_can_revert(const StringName &p_name) const {
	return false;
}

bool CppScriptInstance::property_get_revert(const StringName &p_name, Variant &r_ret) const {
	return false;
}

void CppScriptInstance::get_method_list(List<MethodInfo> *r_list) const {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	if (library.is_null()) {
		return;
	}
	for (const CppScriptMethodMetadata &method : library->get_metadata().methods) {
		r_list->push_back(cppscript_method_info_from_metadata(method));
	}
}

bool CppScriptInstance::has_method(const StringName &p_method) const {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	return library.is_valid() && library->get_metadata().has_method(p_method);
}

int CppScriptInstance::get_method_argument_count(const StringName &p_method, bool *r_is_valid) const {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	if (library.is_valid()) {
		for (const CppScriptMethodMetadata &method : library->get_metadata().methods) {
			if (method.name == p_method) {
				if (r_is_valid) {
					*r_is_valid = true;
				}
				return method.args.size();
			}
		}
	}
	if (r_is_valid) {
		*r_is_valid = false;
	}
	return 0;
}

Variant CppScriptInstance::callp(const StringName &p_method, const Variant **p_args, int p_argcount, Callable::CallError &r_error) {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	r_error.error = Callable::CallError::CALL_OK;
	if (!instance || library.is_null()) {
		r_error.error = Callable::CallError::CALL_ERROR_INSTANCE_IS_NULL;
		return Variant();
	}
	const CppScriptLibrary *lib = library->get_library();
	if (!lib || !lib->call_method) {
		r_error.error = Callable::CallError::CALL_ERROR_INVALID_METHOD;
		return Variant();
	}

	Vector<CppScriptVariant> c_args;
	c_args.resize(p_argcount > 0 ? p_argcount : 0);
	for (int i = 0; i < p_argcount; i++) {
		cppscript_variant_to_c(*p_args[i], &c_args.write[i]);
	}

	CharString method_name = String(p_method).utf8();
	CppScriptVariant c_ret{};
	int result = lib->call_method(instance, method_name.get_data(), p_argcount > 0 ? c_args.ptr() : nullptr, p_argcount, &c_ret);
	if (result == CPPSCRIPT_CALL_OK) {
		r_error.error = Callable::CallError::CALL_OK;
		return cppscript_variant_from_c(c_ret);
	}
	if (result == CPPSCRIPT_CALL_NOT_FOUND) {
		r_error.error = Callable::CallError::CALL_ERROR_INVALID_METHOD;
	} else if (result == CPPSCRIPT_CALL_INVALID_ARGS) {
		r_error.error = Callable::CallError::CALL_ERROR_INVALID_ARGUMENT;
		r_error.argument = -1;
		r_error.expected = 0;
	} else {
		r_error.error = Callable::CallError::CALL_ERROR_INVALID_METHOD;
	}
	return Variant();
}

Variant CppScriptInstance::call_const(const StringName &p_method, const Variant **p_args, int p_argcount, Callable::CallError &r_error) {
	return callp(p_method, p_args, p_argcount, r_error);
}

void CppScriptInstance::notification(int p_notification, bool p_reversed) {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	if (!instance || library.is_null()) {
		return;
	}
	if (!library->get_metadata().has_method("_notification")) {
		return;
	}
	const CppScriptLibrary *lib = library->get_library();
	if (lib && lib->notification) {
		lib->notification(instance, p_notification, p_reversed ? 1 : 0);
	}
}

ScriptLanguage *CppScriptInstance::get_language() {
	return CppScriptLanguage::get_singleton();
}

void *CppScriptInstance::prepare_reload(const Ref<CppScriptCompiledLibrary> &p_library) {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	if (p_library.is_null() || p_library == library) {
		return nullptr;
	}
	const CppScriptLibrary *new_lib = p_library->get_library();
	if (!new_lib || !new_lib->create_instance || !new_lib->destroy_instance) {
		return nullptr;
	}

	HashMap<StringName, Variant> old_values;
	HashMap<StringName, Variant::Type> old_types;
	if (library.is_valid() && instance) {
		const CppScriptLibrary *old_lib = library->get_library();
		if (old_lib && old_lib->get_property) {
			for (const CppScriptPropertyMetadata &prop : library->get_metadata().properties) {
				CharString name = prop.name.utf8();
				CppScriptVariant c_value{};
				if (old_lib->get_property(instance, name.get_data(), &c_value) == CPPSCRIPT_CALL_OK) {
					old_values[StringName(prop.name)] = cppscript_variant_from_c(c_value);
					old_types[StringName(prop.name)] = cppscript_variant_type_from_name(prop.type);
				}
			}
		}
	}

	void *new_instance = new_lib->create_instance(owner ? (uint64_t)owner->get_instance_id() : 0);
	if (!new_instance) {
		return nullptr;
	}

	if (new_lib->set_property) {
		for (const CppScriptPropertyMetadata &prop : p_library->get_metadata().properties) {
			if (prop.read_only) {
				continue;
			}
			HashMap<StringName, Variant>::Iterator E = old_values.find(StringName(prop.name));
			if (!E) {
				continue;
			}
			const Variant::Type *old_type = old_types.getptr(StringName(prop.name));
			if (!old_type) {
				continue;
			}
			const Variant::Type new_type = cppscript_variant_type_from_name(prop.type);
			Variant value = E->value;
			if (*old_type != new_type) {
				// The property changed type in the new version. Numeric types convert the same way the
				// engine converts them elsewhere (truncating towards zero); anything else keeps the
				// default of the new instance and is reported.
				if (*old_type == Variant::INT && new_type == Variant::FLOAT) {
					value = Variant((double)(int64_t)value);
				} else if (*old_type == Variant::FLOAT && new_type == Variant::INT) {
					value = Variant((int64_t)(double)value);
				} else {
					WARN_PRINT(vformat("CppScript hot reload: property '%s' changed type, its value was reset to the default.", prop.name));
					continue;
				}
			}
			CppScriptVariant c_value{};
			cppscript_variant_to_c(value, &c_value);
			CharString name = prop.name.utf8();
			if (new_lib->set_property(new_instance, name.get_data(), &c_value) != CPPSCRIPT_CALL_OK) {
				new_lib->destroy_instance(new_instance);
				return nullptr;
			}
		}
	}

	return new_instance;
}

void CppScriptInstance::commit_reload(const Ref<CppScriptCompiledLibrary> &p_library, void *p_instance) {
	CppScript::ExecutionGuard execution(script.ptr());
	CppScriptCallScope call_scope;
	ERR_FAIL_NULL(p_instance);
	Ref<CppScriptCompiledLibrary> old_library = library;
	if (old_library.is_valid() && instance) {
		const CppScriptLibrary *old_lib = old_library->get_library();
		if (old_lib && old_lib->destroy_instance) {
			old_lib->destroy_instance(instance);
		}
	}

	instance = p_instance;
	library = p_library;
}
