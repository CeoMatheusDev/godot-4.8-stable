/**************************************************************************/
/*  cppscript_resource_format.cpp                                         */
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

#include "cppscript_resource_format.h"

#include "cppscript.h"
#include "cppscript_language.h"

#include "core/config/engine.h"
#include "core/config/project_settings.h"
#include "core/io/file_access.h"
#include "core/object/script_language.h"

Ref<Resource> ResourceFormatLoaderCppScript::load(const String &p_path, const String &p_original_path, Error *r_error, bool p_use_sub_threads, float *r_progress, CacheMode p_cache_mode) {
	String load_path = p_original_path.is_empty() ? p_path : p_original_path;
	Ref<CppScript> script;
	script.instantiate();
	script->set_path(load_path);
	Error err = script->load_source_code(load_path);
	if (err != OK) {
		if (r_error) {
			*r_error = err;
		}
		return Ref<Resource>();
	}
	String compiled_path = load_path + ".cppscript.bin";
	if (!Engine::get_singleton()->is_editor_hint() && FileAccess::exists(compiled_path)) {
		err = script->load_precompiled(compiled_path);
		if (err != OK) {
			if (r_error) {
				*r_error = err;
			}
			return Ref<Resource>();
		}
	} else {
		// No precompiled .cppscript.bin beside the source: compile at load time.
		// This works in exported games too (the compiled library goes to the
		// user:// cache) as long as a compiler is available on the machine;
		// cppscript/runtime/allow_runtime_compile turns it off explicitly.
		bool allow_runtime_compile = true;
		if (ProjectSettings::get_singleton()->has_setting("cppscript/runtime/allow_runtime_compile")) {
			allow_runtime_compile = (bool)ProjectSettings::get_singleton()->get_setting("cppscript/runtime/allow_runtime_compile", true);
		}
		if (!Engine::get_singleton()->is_editor_hint() && !allow_runtime_compile) {
			ERR_PRINT(vformat("CppScript: '%s' has no precompiled library and runtime compilation is disabled ('cppscript/runtime/allow_runtime_compile').", load_path));
			if (r_error != nullptr) {
				*r_error = ERR_CANT_OPEN;
			}
			return Ref<Resource>();
		}
		script->reload(false);
	}
	if (r_error) {
		// Keep the resource loadable even when C++ compilation fails so the
		// script can still be opened and edited in the script editor.
		*r_error = OK;
	}
	return script;
}

void ResourceFormatLoaderCppScript::get_recognized_extensions(List<String> *p_extensions) const {
	p_extensions->push_back("cpp");
}

bool ResourceFormatLoaderCppScript::handles_type(const String &p_type) const {
	return p_type == "Script" || p_type == "CppScript";
}

String ResourceFormatLoaderCppScript::get_resource_type(const String &p_path) const {
	if (p_path.get_extension().to_lower() == "cpp") {
		return "CppScript";
	}
	return String();
}

Error ResourceFormatSaverCppScript::save(const Ref<Resource> &p_resource, const String &p_path, uint32_t p_flags) {
	Ref<CppScript> script = p_resource;
	ERR_FAIL_COND_V(script.is_null(), ERR_INVALID_PARAMETER);

	Error err;
	Ref<FileAccess> file = FileAccess::open(p_path, FileAccess::WRITE, &err);
	ERR_FAIL_COND_V_MSG(err, err, "Cannot save CppScript file '" + p_path + "'.");
	file->store_string(script->get_source_code());
	if (file->get_error() != OK && file->get_error() != ERR_FILE_EOF) {
		return ERR_CANT_CREATE;
	}

	if (ScriptServer::is_reload_scripts_on_save_enabled()) {
		CppScriptLanguage::get_singleton()->reload_tool_script(p_resource);
	}
	return OK;
}

void ResourceFormatSaverCppScript::get_recognized_extensions(const Ref<Resource> &p_resource, List<String> *p_extensions) const {
	if (Object::cast_to<CppScript>(*p_resource)) {
		p_extensions->push_back("cpp");
	}
}

bool ResourceFormatSaverCppScript::recognize(const Ref<Resource> &p_resource) const {
	return Object::cast_to<CppScript>(*p_resource) != nullptr;
}
