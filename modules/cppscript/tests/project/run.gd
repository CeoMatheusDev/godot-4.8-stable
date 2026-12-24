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
