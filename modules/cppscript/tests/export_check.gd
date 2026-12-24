extends SceneTree

func _initialize():
	var script = load("res://player.cpp")
	if script == null or not script.can_instantiate():
		quit(1)
		return
	var node = Node.new()
	node.set_script(script)
	var result = node.call("multiply", 3)
	print("CppScript exported result: ", result)
	node.free()
	quit(0 if result == 131 else 1)
