#include "physx_project_settings.h"

#include "core/config/project_settings.h"
#include "core/object/callable_mp.h"

void PhysXProjectSettings::register_settings() {
	GLOBAL_DEF("physics/physx_3d/dispatcher_threads", 0);
	ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::INT, "physics/physx_3d/dispatcher_threads", PROPERTY_HINT_RANGE, "-1,256,1,or_greater"));

	ProjectSettings::get_singleton()->connect("settings_changed", callable_mp_static(&PhysXProjectSettings::read_settings));
	read_settings();
}

void PhysXProjectSettings::read_settings() {
	dispatcher_threads = GLOBAL_GET("physics/physx_3d/dispatcher_threads");
}
