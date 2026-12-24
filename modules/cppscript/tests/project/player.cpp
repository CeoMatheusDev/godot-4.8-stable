#include "cppscript/cppscript.hpp"
#include "constants.hpp"

class Player : public godot::Node {
	CPPSCRIPT_CLASS(Player, godot::Node)

public:
	int speed = 42;
	int multiply(int n) { return speed * n + SCRIPT_OFFSET; }
	int request_reload() { return (int)get_parent()->call("request_reload").as_int(); }
	void hold_call() { get_parent()->call("hold_call"); }
	CPPSCRIPT_EXPORT_PROPERTY(speed)
	CPPSCRIPT_EXPORT_METHOD(multiply)
	CPPSCRIPT_EXPORT_METHOD(request_reload)
	CPPSCRIPT_EXPORT_METHOD(hold_call)
	CPPSCRIPT_EXPORT_SIGNAL(changed)
};

CPPSCRIPT_IMPLEMENT_LIBRARY(Player)
