#include "register_types.h"

#include "physx_globals.h"
#include "physx_physics_server_3d.h"
#include "physx_project_settings.h"

#include "core/config/project_settings.h"
#include "core/object/callable_mp.h"
#include "servers/physics_3d/physics_server_3d_manager.h"
#include "servers/physics_3d/physics_server_3d_wrap_mt.h"

PhysicsServer3D *create_physx_physics_server() {
#ifdef THREADS_ENABLED
	bool run_on_separate_thread = GLOBAL_GET("physics/3d/run_on_separate_thread");
#else
	bool run_on_separate_thread = false;
#endif

	PhysXPhysicsServer3D *physics_server = memnew(PhysXPhysicsServer3D(run_on_separate_thread));

	return memnew(PhysicsServer3DWrapMT(physics_server, run_on_separate_thread));
}

void initialize_physx_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SERVERS) {
		return;
	}

	ERR_FAIL_COND_MSG(!physx_initialize(), "Failed to initialize PhysX. 3D physics will not be available.");
	PhysicsServer3DManager::get_singleton()->register_server(PhysicsServer3DManager::PHYSX_PHYSICS_NAME, callable_mp_static(&create_physx_physics_server));
	// PhysX is the default engine. Projects set to "DEFAULT", and projects saved with the name of an
	// engine that no longer exists, use it.
	PhysicsServer3DManager::get_singleton()->set_default_server(PhysicsServer3DManager::PHYSX_PHYSICS_NAME, 1);
	PhysXProjectSettings::register_settings();
}

void uninitialize_physx_module(ModuleInitializationLevel p_level) {
	if (p_level != MODULE_INITIALIZATION_LEVEL_SERVERS) {
		return;
	}

	physx_deinitialize();
}
