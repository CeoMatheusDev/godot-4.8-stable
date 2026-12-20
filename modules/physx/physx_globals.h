#pragma once

#include "core/math/basis.h"
#include "core/math/quaternion.h"
#include "core/math/transform_3d.h"
#include "core/math/vector3.h"

#include "PxPhysicsAPI.h"

namespace physx {
class PxFoundation;
class PxPhysics;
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

bool physx_initialize();
void physx_deinitialize();

physx::PxFoundation *physx_get_foundation();
physx::PxPhysics *physx_get_physics();
const physx::PxCookingParams *physx_get_cooking_params();
