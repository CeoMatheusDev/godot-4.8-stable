#include "cppscript_export_plugin.h"

#include "../cppscript_compiler.h"

#include "core/io/file_access.h"
#include "core/os/os.h"

void CppScriptExportPlugin::_export_file(const String &p_path, const String &p_type, const HashSet<String> &p_features) {
	if (p_path.get_extension().to_lower() != "cpp") {
		return;
	}
	String source = FileAccess::get_file_as_string(p_path);
	if (!source.contains("CPPSCRIPT_CLASS(")) {
		return;
	}

	Ref<EditorExportPlatform> platform = get_export_platform();
	// The current compiler configuration builds for the host. Reject other
	// targets until a target-specific toolchain is configured.
	if (OS::get_singleton()->get_name() != "Linux" || !OS::get_singleton()->has_feature("x86_64") || !p_features.has("linux") || !p_features.has("x86_64")) {
		if (platform.is_valid()) {
			platform->add_message(EditorExportPlatform::EXPORT_MESSAGE_ERROR, "CppScript", vformat("Cannot export %s: CppScript export currently requires a Linux x86_64 host and target.", p_path));
		}
		return;
	}

	CppScriptCompileResult result = CppScriptCompiler::compile(source, p_path, false);
	if (!result.success) {
		if (platform.is_valid()) {
			platform->add_message(EditorExportPlatform::EXPORT_MESSAGE_ERROR, "CppScript", vformat("Cannot compile %s: %s", p_path, result.error));
		}
		return;
	}
	Error err;
	Vector<uint8_t> binary = FileAccess::get_file_as_bytes(result.output_path, &err);
	if (err != OK || binary.is_empty()) {
		if (platform.is_valid()) {
			platform->add_message(EditorExportPlatform::EXPORT_MESSAGE_ERROR, "CppScript", vformat("Cannot read compiled library for %s.", p_path));
		}
		return;
	}
	add_file(p_path + ".cppscript.bin", binary, false);
}
