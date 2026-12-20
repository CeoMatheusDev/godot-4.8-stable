#include "physx_globals.h"

#include "cooking/PxCooking.h"

#include "core/error/error_macros.h"

static physx::PxDefaultAllocator physx_allocator;
static physx::PxDefaultErrorCallback physx_error_callback;
static physx::PxFoundation *physx_foundation = nullptr;
static physx::PxPhysics *physx_physics = nullptr;
static physx::PxCookingParams *physx_cooking_params = nullptr;

bool physx_initialize() {
	if (physx_foundation != nullptr) {
		return true;
	}

	physx_foundation = PxCreateFoundation(PX_PHYSICS_VERSION, physx_allocator, physx_error_callback);
	ERR_FAIL_NULL_V_MSG(physx_foundation, false, "Failed to create PhysX foundation.");

	physx_physics = PxCreatePhysics(PX_PHYSICS_VERSION, *physx_foundation, physx::PxTolerancesScale(), false, nullptr);
	if (physx_physics == nullptr) {
		physx_foundation->release();
		physx_foundation = nullptr;
		ERR_FAIL_V_MSG(false, "Failed to create PhysX physics object.");
	}

	physx_cooking_params = memnew(physx::PxCookingParams(physx::PxTolerancesScale()));

	return true;
}

void physx_deinitialize() {
	if (physx_cooking_params != nullptr) {
		memdelete(physx_cooking_params);
		physx_cooking_params = nullptr;
	}

	if (physx_physics != nullptr) {
		physx_physics->release();
		physx_physics = nullptr;
	}

	if (physx_foundation != nullptr) {
		physx_foundation->release();
		physx_foundation = nullptr;
	}
}

physx::PxFoundation *physx_get_foundation() {
	return physx_foundation;
}

physx::PxPhysics *physx_get_physics() {
	return physx_physics;
}

const physx::PxCookingParams *physx_get_cooking_params() {
	return physx_cooking_params;
}
