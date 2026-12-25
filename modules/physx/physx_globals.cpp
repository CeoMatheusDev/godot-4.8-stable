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

#include "OmniPvdFileWriteStream.h"
#include "OmniPvdLibraryFunctions.h"
#include "OmniPvdWriter.h"
#include "cooking/PxCooking.h"
#include "extensions/PxExtensionsAPI.h"
#include "omnipvd/PxOmniPvd.h"
#include "pvd/PxPvd.h"
#include "pvd/PxPvdTransport.h"

#ifndef DISABLE_CUDA_PHYSX
#include "gpu/PxGpu.h"
#endif

#include "physx_project_settings.h"

#include "core/config/project_settings.h"
#include "core/error/error_macros.h"
#include "core/string/print_string.h"
#include "core/variant/variant.h"

static physx::PxDefaultAllocator physx_allocator;
static physx::PxDefaultErrorCallback physx_error_callback;
static physx::PxFoundation *physx_foundation = nullptr;
static physx::PxPhysics *physx_physics = nullptr;
static physx::PxCookingParams *physx_cooking_params = nullptr;
static physx::PxPvd *physx_pvd = nullptr;
static physx::PxOmniPvd *physx_omni_pvd = nullptr;
static OmniPvdFileWriteStream *physx_omni_stream = nullptr;
// PxInitExtensions() increments the foundation reference count and, in this build, registers the
// extension OmniPVD sampler. It must be called even without a PVD connection, and PxCloseExtensions()
// must only run when it was called.
static bool physx_extensions_initialized = false;
#ifndef DISABLE_CUDA_PHYSX
static physx::PxCudaContextManager *physx_cuda_ctx = nullptr;
#endif

bool physx_initialize() {
	if (physx_foundation != nullptr) {
		return true;
	}

	physx_foundation = PxCreateFoundation(PX_PHYSICS_VERSION, physx_allocator, physx_error_callback);
	ERR_FAIL_NULL_V_MSG(physx_foundation, false, "Failed to create PhysX foundation.");

	// Optional PhysX Visual Debugger connection. The PVD application must be
	// listening before startup; a failed connection simply disables debugging
	// and never blocks physics.
	if (PhysXProjectSettings::pvd_enable) {
		physx_pvd = PxCreatePvd(*physx_foundation);
		physx::PxPvdTransport *transport = nullptr;
		if (physx_pvd != nullptr) {
			transport = physx::PxDefaultPvdSocketTransportCreate(
					PhysXProjectSettings::pvd_host.utf8().get_data(),
					PhysXProjectSettings::pvd_port,
					(unsigned int)PhysXProjectSettings::pvd_timeout_ms);
		}
		if (physx_pvd == nullptr || transport == nullptr || !physx_pvd->connect(*transport, physx::PxPvdInstrumentationFlag::eALL)) {
			if (transport != nullptr) {
				transport->release();
			}
			if (physx_pvd != nullptr) {
				physx_pvd->release();
				physx_pvd = nullptr;
			}
		} else {
			print_line(vformat("PhysX: connected to the Visual Debugger at %s:%d.", PhysXProjectSettings::pvd_host, PhysXProjectSettings::pvd_port));
		}
	}

	// Optional OmniPVD capture to a file, viewable in the OmniPVD viewer.
	if (PhysXProjectSettings::omnipvd_enable) {
		physx_omni_pvd = PxCreateOmniPvd(*physx_foundation);
		OmniPvdWriter *omni_writer = physx_omni_pvd != nullptr ? physx_omni_pvd->getWriter() : nullptr;
		physx_omni_stream = createOmniPvdFileWriteStream();
		if (omni_writer != nullptr && physx_omni_stream != nullptr) {
			const String omni_path = ProjectSettings::get_singleton()->globalize_path(PhysXProjectSettings::omnipvd_file);
			physx_omni_stream->setFileName(omni_path.utf8().get_data());
			if (physx_omni_stream->openStream()) {
				omni_writer->setWriteStream(*physx_omni_stream);
				print_line(vformat("PhysX: OmniPVD capturing to '%s'.", omni_path));
			} else {
				WARN_PRINT(vformat("PhysX: could not open OmniPVD output file '%s'. OmniPVD capture disabled.", omni_path));
				destroyOmniPvdFileWriteStream(*physx_omni_stream);
				physx_omni_stream = nullptr;
			}
		}
		if (physx_omni_stream == nullptr && physx_omni_pvd != nullptr) {
			physx_omni_pvd->release();
			physx_omni_pvd = nullptr;
		}
	}

	physx_physics = PxCreatePhysics(PX_PHYSICS_VERSION, *physx_foundation, physx::PxTolerancesScale(), false, physx_pvd, physx_omni_pvd);
	if (physx_physics == nullptr) {
		if (physx_pvd != nullptr) {
			physx_pvd->release();
			physx_pvd = nullptr;
		}
		if (physx_omni_pvd != nullptr) {
			physx_omni_pvd->release();
			physx_omni_pvd = nullptr;
		}
		if (physx_omni_stream != nullptr) {
			physx_omni_stream->closeStream();
			destroyOmniPvdFileWriteStream(*physx_omni_stream);
			physx_omni_stream = nullptr;
		}
		physx_foundation->release();
		physx_foundation = nullptr;
		ERR_FAIL_V_MSG(false, "Failed to create PhysX physics object.");
	}

	// Registers joint/actor metadata so PVD can serialize them, and primes the extension OmniPVD
	// sampler. Without it a PVD-less build never emits extension (joint) data to OmniPVD and the
	// foundation reference count taken by PxInitExtensions()/PxCloseExtensions() is unbalanced.
	physx_extensions_initialized = PxInitExtensions(*physx_physics, physx_pvd);
	if (!physx_extensions_initialized) {
		WARN_PRINT("PhysX: extension initialization failed. Joint support may be incomplete.");
	}

	if (physx_omni_pvd != nullptr && !physx_omni_pvd->startSampling()) {
		WARN_PRINT("PhysX: OmniPVD sampling could not be started. Capture disabled.");
	}

#ifndef DISABLE_CUDA_PHYSX
	// GPU dynamics (physx_gpu=yes builds): one shared CUDA context for all scenes.
	if (PhysXProjectSettings::enable_gpu_dynamics) {
		physx::PxCudaContextManagerDesc cuda_desc;
		physx_cuda_ctx = PxCreateCudaContextManager(*physx_foundation, cuda_desc);
		if (physx_cuda_ctx == nullptr) {
			WARN_PRINT("PhysX: CUDA context manager could not be created. GPU dynamics unavailable, falling back to CPU.");
		}
	}
#endif

	physx_cooking_params = memnew(physx::PxCookingParams(physx::PxTolerancesScale()));

	return true;
}

void physx_deinitialize() {
	if (physx_cooking_params != nullptr) {
		memdelete(physx_cooking_params);
		physx_cooking_params = nullptr;
	}

	if (physx_extensions_initialized) {
		PxCloseExtensions();
		physx_extensions_initialized = false;
	}

	if (physx_physics != nullptr) {
		physx_physics->release();
		physx_physics = nullptr;
	}

	if (physx_pvd != nullptr) {
		physx::PxPvdTransport *transport = physx_pvd->getTransport();
		physx_pvd->release();
		physx_pvd = nullptr;
		if (transport != nullptr) {
			transport->release();
		}
	}

	if (physx_omni_pvd != nullptr) {
		physx_omni_pvd->release();
		physx_omni_pvd = nullptr;
	}
	if (physx_omni_stream != nullptr) {
		// Closing finalizes the capture file.
		physx_omni_stream->closeStream();
		destroyOmniPvdFileWriteStream(*physx_omni_stream);
		physx_omni_stream = nullptr;
	}
#ifndef DISABLE_CUDA_PHYSX
	if (physx_cuda_ctx != nullptr) {
		physx_cuda_ctx->release();
		physx_cuda_ctx = nullptr;
	}
#endif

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

physx::PxPvd *physx_get_pvd() {
	return physx_pvd;
}

physx::PxCudaContextManager *physx_get_cuda_context_manager() {
#ifndef DISABLE_CUDA_PHYSX
	return physx_cuda_ctx;
#else
	return nullptr;
#endif
}
