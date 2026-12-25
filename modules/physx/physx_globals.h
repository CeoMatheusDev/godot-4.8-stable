/**************************************************************************/
/*  physx_globals.h                                                       */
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

#pragma once

#include "core/math/basis.h"
#include "core/math/quaternion.h"
#include "core/math/transform_3d.h"
#include "core/math/vector3.h"

// PxPhysicsAPI.h includes PxSamplingExt.h, which intentionally uses virtual inheritance.
// GCC enables -Wvirtual-inheritance for dev/SCU builds, and that third-party warning is
// promoted to an error by Godot's warning policy. Keep the suppression scoped to PhysX.
// Clang has no -Wvirtual-inheritance group; naming it in a pragma is itself an error under -Werror.
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wvirtual-inheritance"
#endif
#include "PxPhysicsAPI.h"
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC diagnostic pop
#endif

namespace physx {
class PxFoundation;
class PxPhysics;
class PxCudaContextManager;
class PxPvd;
struct PxCookingParams;
} // namespace physx

_FORCE_INLINE_ physx::PxVec3 to_px(const Vector3 &p_v) {
	return physx::PxVec3((physx::PxReal)p_v.x, (physx::PxReal)p_v.y, (physx::PxReal)p_v.z);
}

_FORCE_INLINE_ Vector3 to_godot(const physx::PxVec3 &p_v) {
	return Vector3((real_t)p_v.x, (real_t)p_v.y, (real_t)p_v.z);
}

_FORCE_INLINE_ physx::PxQuat to_px(const Quaternion &p_q) {
	return physx::PxQuat((physx::PxReal)p_q.x, (physx::PxReal)p_q.y, (physx::PxReal)p_q.z, (physx::PxReal)p_q.w);
}

_FORCE_INLINE_ Quaternion to_godot(const physx::PxQuat &p_q) {
	return Quaternion((real_t)p_q.x, (real_t)p_q.y, (real_t)p_q.z, (real_t)p_q.w);
}

_FORCE_INLINE_ physx::PxTransform to_px(const Transform3D &p_t) {
	// PhysX actor/shape poses are rigid: any scale in the Godot transform is stripped here.
	const Basis basis = p_t.basis.orthonormalized();
	return physx::PxTransform(to_px(p_t.origin), to_px(basis.get_rotation_quaternion()));
}

_FORCE_INLINE_ Transform3D to_godot(const physx::PxTransform &p_t) {
	return Transform3D(Basis(to_godot(p_t.q)).orthonormalized(), to_godot(p_t.p));
}

// PhysX capsules are aligned along the X axis, Godot capsules along Y.
// Rotating +90 degrees around Z maps the PhysX capsule axis onto Godot's Y axis.
_FORCE_INLINE_ physx::PxQueryFilterData physx_make_query_filter_data(uint32_t p_mask) {
	physx::PxQueryFilterData data;
	data.data = physx::PxFilterData(p_mask, 0, 0, 0);
	data.flags = physx::PxQueryFlag::eSTATIC | physx::PxQueryFlag::eDYNAMIC | physx::PxQueryFlag::ePREFILTER | physx::PxQueryFlag::ePOSTFILTER;
	return data;
}

_FORCE_INLINE_ Basis physx_capsule_fix_basis() {
	return Basis(Vector3(0, 1, 0), Vector3(-1, 0, 0), Vector3(0, 0, 1));
}

// Per-axis magnitude of a basis scale. Godot's get_scale() can be negative for mirrored bases.
_FORCE_INLINE_ Vector3 physx_abs_scale(const Basis &p_basis) {
	const Vector3 s = p_basis.get_scale();
	return Vector3(Math::abs(s.x), Math::abs(s.y), Math::abs(s.z));
}

bool physx_initialize();
void physx_deinitialize();

physx::PxFoundation *physx_get_foundation();
physx::PxPhysics *physx_get_physics();
const physx::PxCookingParams *physx_get_cooking_params();
// Non-null only when physics/physx_3d/pvd_enable was set at startup and the
// connection to the PhysX Visual Debugger application succeeded.
physx::PxPvd *physx_get_pvd();
// Non-null only in physx_gpu=yes builds when physics/physx_3d/enable_gpu_dynamics
// was set at startup and a CUDA context could be created.
physx::PxCudaContextManager *physx_get_cuda_context_manager();
