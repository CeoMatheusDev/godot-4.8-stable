/**************************************************************************/
/*  cppscript_instance.h                                                  */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/

#pragma once

#include "cppscript.h"

class CppScriptInstance : public ScriptInstance {
	friend class CppScript;

	Ref<CppScript> script;
	Ref<CppScriptCompiledLibrary> library;
	Object *owner = nullptr;
	void *instance = nullptr;

	bool _call(const char *p_method, const Vector<Variant> &p_args, Variant *r_ret = nullptr) const;

public:
	CppScriptInstance(Ref<CppScript> p_script, Object *p_owner, Ref<CppScriptCompiledLibrary> p_library);
	~CppScriptInstance();

	bool is_instance_valid() const { return instance != nullptr; }

	bool set(const StringName &p_name, const Variant &p_value) override;
	bool get(const StringName &p_name, Variant &r_ret) const override;
	void get_property_list(List<PropertyInfo> *r_properties) const override;
	Variant::Type get_property_type(const StringName &p_name, bool *r_is_valid = nullptr) const override;
	void validate_property(PropertyInfo &p_property) const override;
	bool property_can_revert(const StringName &p_name) const override;
	bool property_get_revert(const StringName &p_name, Variant &r_ret) const override;
	Object *get_owner() override { return owner; }
	void get_method_list(List<MethodInfo> *r_list) const override;
	bool has_method(const StringName &p_method) const override;
	int get_method_argument_count(const StringName &p_method, bool *r_is_valid = nullptr) const override;
	Variant callp(const StringName &p_method, const Variant **p_args, int p_argcount, Callable::CallError &r_error) override;
	Variant call_const(const StringName &p_method, const Variant **p_args, int p_argcount, Callable::CallError &r_error) override;
	void notification(int p_notification, bool p_reversed = false) override;
	Script *get_script() const override { return script.ptr(); }
	ScriptLanguage *get_language() override;
	const Variant get_rpc_config() const override { return Variant(); }

	void *prepare_reload(const Ref<CppScriptCompiledLibrary> &p_library);
	void commit_reload(const Ref<CppScriptCompiledLibrary> &p_library, void *p_instance);
};
