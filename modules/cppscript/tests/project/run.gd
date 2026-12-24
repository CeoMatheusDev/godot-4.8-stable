extends SceneTree

var compile_results: Dictionary = {}

func _record_compile_result(success: bool, key: String) -> void:
	compile_results[key] = success

class ReloadHost extends Node:
	var script_ref: Script
	var entered := Semaphore.new()
	var resume := Semaphore.new()

	func request_reload() -> int:
		return script_ref.reload(true)

	func hold_call() -> void:
		entered.post()
		resume.wait()

func _initialize():
	call_deferred("_run")

func _run() -> void:
	var script = load("res://player.cpp")
	if script == null or not script.can_instantiate():
		quit(1)
		return
	var node = Node.new()
	var host = ReloadHost.new()
	host.script_ref = script
	host.add_child(node)
	node.set_script(script)
	var ok = node.get("speed") == 42 and node.has_signal("changed")
	node.set("speed", 7)
	ok = ok and node.call("multiply", 3) == 26
	ok = ok and script.reload(false) == ERR_ALREADY_IN_USE
	# Reload requested from inside a native method must not destroy its stack.
	ok = ok and node.call("request_reload") == ERR_BUSY

	var worker := Thread.new()
	var start_error = worker.start(node.call.bind("hold_call"))
	if start_error != OK:
		host.free()
		quit(1)
		return
	host.entered.wait()
	var busy_error = script.reload(true)
	host.resume.post()
	worker.wait_to_finish()
	ok = ok and busy_error == ERR_BUSY

	var header = FileAccess.open("res://constants.hpp", FileAccess.WRITE)
	header.store_string("#pragma once\nconstexpr int SCRIPT_OFFSET = 9;\n")
	header.close()
	ok = ok and script.reload(true) == OK
	ok = ok and node.get("speed") == 7 and node.call("multiply", 3) == 30

	var original: String = script.source_code
	script.source_code = original + "\ninvalid syntax here"
	# The failed compilation should leave the previous instance usable.
	var error = script.reload(true)
	ok = ok and error != OK and node.call("multiply", 3) == 30
	script.source_code = original
	for edit_index in range(8):
		script.source_code = original + "\n// rapid edit %d" % edit_index
		script.compile_async()
	var latest_compile_succeeded: bool = await script.compilation_finished
	ok = ok and latest_compile_succeeded and node.call("multiply", 3) == 30
	# Editing only a header must invalidate a successful compile result.
	header = FileAccess.open("res://constants.hpp", FileAccess.WRITE)
	header.store_string("#pragma once\nconstexpr int SCRIPT_OFFSET = 11;\n")
	header.close()
	var secondary = load("res://secondary.cpp")
	compile_results.clear()
	script.compilation_finished.connect(_record_compile_result.bind("player"), CONNECT_ONE_SHOT)
	secondary.compilation_finished.connect(_record_compile_result.bind("secondary"), CONNECT_ONE_SHOT)
	script.compile_async()
	secondary.compile_async()
	while compile_results.size() < 2:
		await process_frame
	var player_recompiled: bool = compile_results["player"]
	var secondary_compiled: bool = compile_results["secondary"]
	ok = ok and player_recompiled and secondary_compiled and node.call("multiply", 3) == 32
	# A failed header build retains the previous library; fixing the header
	# triggers another build even though the C++ source itself is unchanged.
	header = FileAccess.open("res://constants.hpp", FileAccess.WRITE)
	header.store_string("#pragma once\nconstexpr int SCRIPT_OFFSET = ;\n")
	header.close()
	script.compile_async()
	var broken_header_succeeded: bool = await script.compilation_finished
	var broken_header_failed: bool = not broken_header_succeeded
	ok = ok and broken_header_failed and node.call("multiply", 3) == 32
	header = FileAccess.open("res://constants.hpp", FileAccess.WRITE)
	header.store_string("#pragma once\nconstexpr int SCRIPT_OFFSET = 17;\n")
	header.close()
	script.compile_async()
	var fixed_header_succeeded: bool = await script.compilation_finished
	ok = ok and fixed_header_succeeded and node.call("multiply", 3) == 38
	# A cached build that collides with a live native call must retry on a timer,
	# rather than spinning the deferred-call queue.
	var changed_source: String = script.source_code.replace("return speed * n + SCRIPT_OFFSET;", "return speed * n + SCRIPT_OFFSET + 1;")
	compile_results.erase("cached_reload")
	script.compilation_finished.connect(_record_compile_result.bind("cached_reload"), CONNECT_ONE_SHOT)
	script.compile_for_validation(changed_source)
	while not compile_results.has("cached_reload"):
		await process_frame
	script.set_source_code(changed_source)
	compile_results.clear()
	script.compilation_finished.connect(_record_compile_result.bind("busy_reload"), CONNECT_ONE_SHOT)
	worker = Thread.new()
	start_error = worker.start(node.call.bind("hold_call"))
	if start_error != OK:
		host.free()
		quit(1)
		return
	host.entered.wait()
	script.compile_async()
	await create_timer(0.15).timeout
	host.resume.post()
	worker.wait_to_finish()
	while not compile_results.has("busy_reload"):
		await process_frame
	ok = ok and compile_results["busy_reload"] and node.call("multiply", 3) == 39
	# Validation of unsaved tool code compiles for diagnostics but does not swap
	# the library used by live instances or overwrite the saved resource source.
	var saved_source: String = script.source_code
	compile_results.erase("tool_validation")
	script.compilation_finished.connect(_record_compile_result.bind("tool_validation"), CONNECT_ONE_SHOT)
	script.compile_for_validation(saved_source + "\n// CPPSCRIPT_TOOL")
	while not compile_results.has("tool_validation"):
		await process_frame
	var tool_validation_succeeded: bool = compile_results["tool_validation"]
	ok = ok and tool_validation_succeeded and script.source_code == saved_source and node.call("multiply", 3) == 39
	var late_header_source: String = saved_source + "\n#include \"late_header.hpp\""
	compile_results.erase("missing_header")
	script.compilation_finished.connect(_record_compile_result.bind("missing_header"), CONNECT_ONE_SHOT)
	script.compile_for_validation(late_header_source)
	while not compile_results.has("missing_header"):
		await process_frame
	var missing_header_failed: bool = not compile_results["missing_header"]
	var late_header := FileAccess.open("res://late_header.hpp", FileAccess.WRITE)
	late_header.store_string("#pragma once\n")
	late_header.close()
	compile_results.erase("created_header")
	script.compilation_finished.connect(_record_compile_result.bind("created_header"), CONNECT_ONE_SHOT)
	script.compile_for_validation(late_header_source)
	while not compile_results.has("created_header"):
		await process_frame
	var created_header_succeeded: bool = compile_results["created_header"]
	ok = ok and missing_header_failed and created_header_succeeded
	ProjectSettings.set_setting("cppscript/compiler/compiler_path", "cppscript-compiler-does-not-exist")
	compile_results.erase("missing_compiler")
	script.compilation_finished.connect(_record_compile_result.bind("missing_compiler"), CONNECT_ONE_SHOT)
	script.compile_for_validation(late_header_source)
	while not compile_results.has("missing_compiler"):
		await process_frame
	var missing_compiler_failed: bool = not compile_results["missing_compiler"]
	ProjectSettings.set_setting("cppscript/compiler/compiler_path", "g++")
	compile_results.erase("restored_compiler")
	script.compilation_finished.connect(_record_compile_result.bind("restored_compiler"), CONNECT_ONE_SHOT)
	script.compile_for_validation(late_header_source)
	while not compile_results.has("restored_compiler"):
		await process_frame
	var restored_compiler_succeeded: bool = compile_results["restored_compiler"]
	ok = ok and missing_compiler_failed and restored_compiler_succeeded
	# Calling compile_async twice without changing the source must not emit a second signal.
	# This guards the editor cycle: _finish_async_compile -> validate -> update_exports -> compile_async.
	var double_source := saved_source + "\n// double_call_guard"
	script.set_source_code(double_source)
	compile_results.clear()
	script.compilation_finished.connect(_record_compile_result.bind("double_first"), CONNECT_ONE_SHOT)
	script.compile_async()
	while not compile_results.has("double_first"):
		await process_frame
	ok = ok and compile_results["double_first"]
	var double_second_count := [0]
	var double_second_cb := func(success): double_second_count[0] += 1
	script.compilation_finished.connect(double_second_cb)
	script.compile_async()
	script.compile_async()
	await create_timer(0.4).timeout
	script.compilation_finished.disconnect(double_second_cb)
	# Second call without source change must be suppressed.
	ok = ok and double_second_count[0] == 0
	script.set_source_code(saved_source)
	compile_results.clear()
	script.compilation_finished.connect(_record_compile_result.bind("double_restore"), CONNECT_ONE_SHOT)
	script.compile_async()
	while not compile_results.has("double_restore"):
		await process_frame
	ok = ok and compile_results["double_restore"]
	var temporary := Node.new()
	temporary.name = "Temporary"
	node.add_child(temporary)
	node.call("cache_child")
	temporary.queue_free()
	await process_frame
	await process_frame
	ok = ok and not node.call("cached_child_is_valid") and node.call("cached_child_name").is_empty()
	host.free()
	print("CppScript integration test: ", "PASS" if ok else "FAIL")
	quit(0 if ok else 1)
