#include "cppscript/cppscript.hpp"

class Secondary : public godot::Node {
	CPPSCRIPT_CLASS(Secondary, godot::Node)

public:
	int value() const { return 17; }
	CPPSCRIPT_EXPORT_METHOD(value)
};

CPPSCRIPT_IMPLEMENT_LIBRARY(Secondary)
