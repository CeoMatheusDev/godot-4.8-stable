extends SceneTree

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
