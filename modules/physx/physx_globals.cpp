/**************************************************************************/
/*  physx_globals.cpp                                                     */
/**************************************************************************/
/*                         This file is part of:                          */
/*                             GODOT ENGINE                               */
/*                        https://godotengine.org                         */
/**************************************************************************/
/* Copyright (c) 2014-present Godot Engine contributors (see AUTHORS.md). */
/* Copyright (c) 2007-2014 Juan Linietsky, Ariel Manzur.                  */
/*                                                                        */
/* Permission is hereby granted, free of charge, to any person obtaining  */
/* a copy of this software and associated documentation files (the        */
/* "Software"), to deal in the Software without restriction, including    */
/* without limitation the rights to use, copy, modify, merge, publish,    */
/* distribute, sublicense, and/or sell copies of the Software, and to     */
/* permit persons to whom the Software is furnished to do so, subject to  */
/* the following conditions:                                              */
/*                                                                        */
/* The above copyright notice and this permission notice shall be         */
/* included in all copies or substantial portions of the Software.        */
/*                                                                        */
/* THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,        */
/* EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF     */
/* MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. */
/* IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY   */
/* CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT,   */
/* TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION WITH THE      */
/* SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.                 */
/**************************************************************************/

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
