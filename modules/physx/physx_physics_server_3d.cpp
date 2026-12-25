/**************************************************************************/
/*  physx_physics_server_3d.cpp                                           */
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

#include "physx_physics_server_3d.h"

#include "cooking/PxCooking.h"
#include "extensions/PxRigidBodyExt.h"
#include "geometry/PxGeometryQuery.h"
#include "geomutils/PxContactBuffer.h"
#include "physx_project_settings.h"

#include "core/config/project_settings.h"
#include "core/object/callable_mp.h"
#include "core/os/os.h"
#include "main/performance.h"

#include <cfloat>

namespace {

physx::PxFilterFlags physx_filter_shader(physx::PxFilterObjectAttributes p_attributes0, physx::PxFilterData p_filter_data0, physx::PxFilterObjectAttributes p_attributes1, physx::PxFilterData p_filter_data1, physx::PxPairFlags &p_pair_flags, const void *p_constant_block, physx::PxU32 p_constant_block_size) {
	const bool trigger0 = physx::PxFilterObjectIsTrigger(p_attributes0);
	const bool trigger1 = physx::PxFilterObjectIsTrigger(p_attributes1);
	if (trigger0 && trigger1) {
		// PhysX does not report trigger/trigger pairs at all (PxShape.h, eTRIGGER_SHAPE), so area to
		// area monitoring queries the scene instead of waiting for events nothing would send.
		return physx::PxFilterFlag::eKILL;
	}
	if (trigger0 || trigger1) {
		// Godot's areas are trigger shapes: accepting the pair and flagging it as a trigger is what
		// makes PhysX report its enter/leave events through onTrigger(). The mask of the area decides,
		// the same rule the query filter applies, so monitoring and overlap queries agree.
		const physx::PxU32 area_mask = trigger0 ? p_filter_data0.word1 : p_filter_data1.word1;
		const physx::PxU32 other_layer = trigger0 ? p_filter_data1.word0 : p_filter_data0.word0;
		if ((area_mask & other_layer) == 0) {
			return physx::PxFilterFlag::eKILL;
		}
		p_pair_flags = physx::PxPairFlag::eTRIGGER_DEFAULT;
		return physx::PxFilterFlag::eDEFAULT;
	}
	// One matching mask is enough for a pair to collide. The body whose mask does not match is not
	// affected by the collision, which is decided by the filter callback.
	if ((p_filter_data0.word0 & p_filter_data1.word1) == 0 && (p_filter_data1.word0 & p_filter_data0.word1) == 0) {
		return physx::PxFilterFlag::eSUPPRESS;
	}
	return physx::PxFilterFlag::eCALLBACK;
}

// Whether `p_body` is affected by collisions with `p_other`.
_FORCE_INLINE_ bool body_reacts_to(const PhysXBody3D *p_body, const PhysXBody3D *p_other) {
	return p_body->is_dynamic() && (p_body->collision_mask & p_other->collision_layer) != 0;
}

// Velocity of the surface of a static or kinematic body at `p_point` that does not come from motion.
_FORCE_INLINE_ Vector3 body_surface_velocity(const PhysXBody3D *p_body, const Vector3 &p_point) {
	if (!p_body->has_surface_velocity()) {
		return Vector3();
	}
	return p_body->linear_velocity + p_body->angular_velocity.cross(p_point - to_godot(p_body->actor->getGlobalPose().p));
}

// PhysX combines the friction and bounce of two materials with one of a few fixed rules. They match
// Godot's for ordinary materials, but not for rough or absorbent ones or when both bodies bounce.
_FORCE_INLINE_ bool needs_material_modify(const PhysXBody3D *p_a, const PhysXBody3D *p_b) {
	return p_a->friction < 0.0 || p_b->friction < 0.0 || (p_a->bounce != 0.0 && p_b->bounce != 0.0);
}

_FORCE_INLINE_ physx::PxRigidDynamicLockFlags to_px_lock_flags(uint32_t p_godot_locks, bool p_rigid_linear) {
	physx::PxRigidDynamicLockFlags flags;
	if (p_godot_locks & PS3DE::BODY_AXIS_LINEAR_X) {
		flags |= physx::PxRigidDynamicLockFlag::eLOCK_LINEAR_X;
	}
	if (p_godot_locks & PS3DE::BODY_AXIS_LINEAR_Y) {
		flags |= physx::PxRigidDynamicLockFlag::eLOCK_LINEAR_Y;
	}
	if (p_godot_locks & PS3DE::BODY_AXIS_LINEAR_Z) {
		flags |= physx::PxRigidDynamicLockFlag::eLOCK_LINEAR_Z;
	}
	if ((p_godot_locks & PS3DE::BODY_AXIS_ANGULAR_X) || p_rigid_linear) {
		flags |= physx::PxRigidDynamicLockFlag::eLOCK_ANGULAR_X;
	}
	if ((p_godot_locks & PS3DE::BODY_AXIS_ANGULAR_Y) || p_rigid_linear) {
		flags |= physx::PxRigidDynamicLockFlag::eLOCK_ANGULAR_Y;
	}
	if ((p_godot_locks & PS3DE::BODY_AXIS_ANGULAR_Z) || p_rigid_linear) {
		flags |= physx::PxRigidDynamicLockFlag::eLOCK_ANGULAR_Z;
	}
	return flags;
}

template <typename T>
_FORCE_INLINE_ void apply_area_override(T &r_value, const T &p_area_value, int p_override_mode, bool &r_finished) {
	switch (p_override_mode) {
		case PS3DE::AREA_SPACE_OVERRIDE_COMBINE: {
			r_value += p_area_value;
		} break;
		case PS3DE::AREA_SPACE_OVERRIDE_COMBINE_REPLACE: {
			r_value += p_area_value;
			r_finished = true;
		} break;
		case PS3DE::AREA_SPACE_OVERRIDE_REPLACE: {
			r_value = p_area_value;
			r_finished = true;
		} break;
		case PS3DE::AREA_SPACE_OVERRIDE_REPLACE_COMBINE: {
			r_value = p_area_value;
		} break;
		default: {
		} break;
	}
}

struct PhysXAreaPrioritySort {
	_FORCE_INLINE_ bool operator()(const PhysXArea3D *p_a, const PhysXArea3D *p_b) const {
		if (p_a->priority == p_b->priority) {
			return p_a->rid < p_b->rid;
		}
		return p_a->priority > p_b->priority;
	}
};

// Collects all the results of an overlap query, which PhysX delivers in batches.
class PhysXOverlapCollector final : public physx::PxOverlapCallback {
	physx::PxOverlapHit batch[64];

public:
	LocalVector<physx::PxOverlapHit> hits;

	PhysXOverlapCollector() :
			physx::PxOverlapCallback(batch, 64) {}

	physx::PxAgain processTouches(const physx::PxOverlapHit *p_buffer, physx::PxU32 p_count) override {
		for (physx::PxU32 i = 0; i < p_count; i++) {
			hits.push_back(p_buffer[i]);
		}
		return true;
	}
};

struct PhysXAreaInfluence {
	PhysXArea3D *area = nullptr;
	HashSet<PhysXBody3D *> bodies;
};

void call_callback(const Callable &p_callback, const Variant *p_args, int p_argcount) {
	Callable::CallError ce;
	Variant ret;
	const Variant *pointers[16];
	for (int i = 0; i < MIN(p_argcount, 16); i++) {
		pointers[i] = &p_args[i];
	}
	p_callback.callp(pointers, p_argcount, ret, ce);
	if (ce.error != Callable::CallError::CALL_OK && ce.error != Callable::CallError::CALL_ERROR_INSTANCE_IS_NULL) {
		ERR_PRINT_ONCE(vformat("Failed to call PhysX physics callback '%s'. It returned the following error: '%s'.", String(p_callback), Variant::get_callable_error_text(p_callback, pointers, p_argcount, ce)));
	}
}

template <typename K, typename V>
_FORCE_INLINE_ V map_get_or(const HashMap<K, V> &p_map, const K &p_key, const V &p_default) {
	const V *value = p_map.getptr(p_key);
	return value != nullptr ? *value : p_default;
}

} // namespace

PhysXPhysicsServer3D::PhysXPhysicsServer3D(bool p_run_on_separate_thread) {
	(void)p_run_on_separate_thread;
	singleton = this;

	event_callback = memnew(PhysXSimulationEventCallback);
	event_callback->server = this;
	filter_callback = memnew(PhysXSimulationFilterCallback);
	filter_callback->server = this;
	contact_modify_callback = memnew(PhysXContactModifyCallback);
	contact_modify_callback->server = this;
}

PhysXPhysicsServer3D::~PhysXPhysicsServer3D() {
	// finish() is idempotent and clears every PhysX resource it created, so running it here
	// also covers servers that are deleted without an explicit finish() (host code and the
	// unit tests construct and destroy servers directly).
	singleton = nullptr;
	finish();
}

void PhysXPhysicsServer3D::init() {
	_register_debug_monitors();
	if (dispatcher != nullptr) {
		return;
	}
	int threads = PhysXProjectSettings::dispatcher_threads;
	if (threads <= 0) {
		threads = MAX(1, OS::get_singleton()->get_processor_count() - 1);
	}
	dispatcher = physx::PxDefaultCpuDispatcherCreate((physx::PxU32)threads);

	// Scenes may have been created before init() (e.g. in tests); create them now.
	Vector<PhysXSpace3D *> spaces;
	for (PhysXSpace3D *space : all_spaces) {
		spaces.push_back(space);
	}
	for (PhysXSpace3D *space : spaces) {
		ensure_space_scene(space);
	}
}

void PhysXPhysicsServer3D::finish() {
	_unregister_debug_monitors();
	Vector<PhysXSpace3D *> spaces;
	for (PhysXSpace3D *space : all_spaces) {
		spaces.push_back(space);
	}
	for (PhysXSpace3D *space : spaces) {
		free_space(space);
	}

	// Also release RIDs that were created but never assigned to a space. This is
	// important during shutdown and for tests that construct server objects directly.
	LocalVector<RID> bodies = body_owner.get_owned_list();
	for (const RID &rid : bodies) {
		if (PhysXBody3D *body = body_owner.get_or_null(rid)) {
			free_body(body);
		}
	}
	LocalVector<RID> areas = area_owner.get_owned_list();
	for (const RID &rid : areas) {
		if (PhysXArea3D *area = area_owner.get_or_null(rid)) {
			free_area(area);
		}
	}
	LocalVector<RID> joints = joint_owner.get_owned_list();
	for (const RID &rid : joints) {
		if (PhysXJoint3D *joint = joint_owner.get_or_null(rid)) {
			free_joint(joint);
		}
	}
	LocalVector<RID> shapes = shape_owner.get_owned_list();
	for (const RID &rid : shapes) {
		if (PhysXShape3D *shape = shape_owner.get_or_null(rid)) {
			free_shape(shape);
		}
	}
	LocalVector<RID> soft_bodies = soft_body_owner.get_owned_list();
	for (const RID &rid : soft_bodies) {
		if (PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(rid)) {
			free_soft_body(soft_body);
		}
	}
	// The per-object frees above remove their own bookkeeping entries. Clearing the remaining
	// containers keeps a later init() of the same server from seeing stale pointers if an object
	// managed to outlive its teardown path.
	pending_area_events.clear();
	contact_events.clear();
	trigger_events.clear();
	dirty_joints.clear();
	dirty_shapes.clear();
	actor_to_body.clear();
	actor_to_area.clear();
	scene_to_space.clear();
	active_spaces.clear();
	all_spaces.clear();
	if (space_owner.get_rid_count() > 0) {
		// free_space() removes every space from the owner, so a surviving RID means the
		// teardown order changed. Report it instead of hiding a leak.
		ERR_PRINT(vformat("PhysX: %d space RID(s) survived server shutdown.", space_owner.get_rid_count()));
	}
	stepping.clear();
	flushing_queries.clear();
	doing_sync = false;

	if (dispatcher != nullptr) {
		dispatcher->release();
		dispatcher = nullptr;
	}
	if (event_callback != nullptr) {
		memdelete(event_callback);
		event_callback = nullptr;
	}
	if (filter_callback != nullptr) {
		memdelete(filter_callback);
		filter_callback = nullptr;
	}
	if (contact_modify_callback != nullptr) {
		memdelete(contact_modify_callback);
		contact_modify_callback = nullptr;
	}
	if (trigger_material != nullptr) {
		trigger_material->release();
		trigger_material = nullptr;
	}
}

RID PhysXPhysicsServer3D::resolve_area_rid(RID p_rid) const {
	if (space_owner.owns(p_rid)) {
		const PhysXSpace3D *space = space_owner.get_or_null(p_rid);
		if (space != nullptr && space->default_area != nullptr) {
			return space->default_area->rid;
		}
	}
	return p_rid;
}

Transform3D PhysXPhysicsServer3D::get_body_transform(PhysXBody3D *p_body) const {
	if (p_body->actor != nullptr) {
		if (p_body->mode == PS3DE::BODY_MODE_KINEMATIC && p_body->transform_dirty) {
			return p_body->transform;
		}
		Transform3D pose = to_godot(p_body->actor->getGlobalPose());
		// PhysX poses are rigid; restore the owner scale so the node keeps its scale.
		pose.basis = pose.basis * Basis::from_scale(p_body->world_scale);
		return pose;
	}
	return p_body->transform;
}

Vector3 PhysXPhysicsServer3D::get_body_linear_velocity(PhysXBody3D *p_body) const {
	if (p_body->is_dynamic() && p_body->actor != nullptr) {
		return to_godot(static_cast<physx::PxRigidDynamic *>(p_body->actor)->getLinearVelocity());
	}
	return p_body->mode == PS3DE::BODY_MODE_KINEMATIC ? p_body->linear_velocity + p_body->kinematic_linear_velocity : p_body->linear_velocity;
}

Vector3 PhysXPhysicsServer3D::get_body_angular_velocity(PhysXBody3D *p_body) const {
	if (p_body->is_dynamic() && p_body->actor != nullptr) {
		return to_godot(static_cast<physx::PxRigidDynamic *>(p_body->actor)->getAngularVelocity());
	}
	return p_body->mode == PS3DE::BODY_MODE_KINEMATIC ? p_body->angular_velocity + p_body->kinematic_angular_velocity : p_body->angular_velocity;
}

Vector3 PhysXPhysicsServer3D::get_body_center_of_mass_offset(const PhysXBody3D *p_body) const {
	if (p_body->is_dynamic() && p_body->actor != nullptr) {
		return to_godot(p_body->actor->getGlobalPose().q.rotate(static_cast<const physx::PxRigidDynamic *>(p_body->actor)->getCMassLocalPose().p));
	}
	return p_body->transform.basis.orthonormalized().xform(p_body->center_of_mass);
}

Vector3 PhysXPhysicsServer3D::get_body_velocity_at_point(PhysXBody3D *p_body, const Vector3 &p_global_point) const {
	const Vector3 center = get_body_transform(p_body).origin + (p_body->is_dynamic() ? get_body_center_of_mass_offset(p_body) : Vector3());
	return get_body_linear_velocity(p_body) + get_body_angular_velocity(p_body).cross(p_global_point - center);
}

int PhysXPhysicsServer3D::find_body_shape_index(PhysXBody3D *p_body, physx::PxShape *p_px_shape) const {
	for (int i = 0; i < p_body->shapes.size(); i++) {
		if (p_body->shapes[i].px_shape == p_px_shape) {
			return i;
		}
	}
	return 0;
}

int PhysXPhysicsServer3D::find_area_shape_index(PhysXArea3D *p_area, physx::PxShape *p_px_shape) const {
	for (int i = 0; i < p_area->shapes.size(); i++) {
		if (p_area->shapes[i].px_shape == p_px_shape) {
			return i;
		}
	}
	return 0;
}

Transform3D PhysXPhysicsServer3D::attachment_local_transform(PhysXShape3D *p_shape, const Transform3D &p_attachment_transform) const {
	Transform3D result = p_attachment_transform;
	switch (p_shape->type) {
		case PS3DE::SHAPE_CAPSULE: {
			result = p_attachment_transform * Transform3D(physx_capsule_fix_basis(), Vector3());
		} break;
		case PS3DE::SHAPE_WORLD_BOUNDARY: {
			// The canonical PhysX plane is the half-space x <= 0; encode the Godot plane in the pose.
			const Plane plane = p_shape->data;
			const Vector3 normal = plane.normal.length() > CMP_EPSILON ? plane.normal.normalized() : Vector3(0, 1, 0);
			const physx::PxPlane px_plane(to_px(normal), (physx::PxReal)plane.d);
			result = p_attachment_transform * to_godot(physx::PxTransformFromPlaneEquation(px_plane));
		} break;
		case PS3DE::SHAPE_HEIGHTMAP: {
			result.origin = p_attachment_transform.xform(p_shape->heightfield_offset);
		} break;
		default: {
		} break;
	}
	return result;
}

void PhysXPhysicsServer3D::release_shape_meshes(PhysXShape3D *p_shape) {
	if (p_shape->proxy_mesh != nullptr) {
		p_shape->proxy_mesh->release();
		p_shape->proxy_mesh = nullptr;
	}
	if (p_shape->convex_mesh != nullptr) {
		p_shape->convex_mesh->release();
		p_shape->convex_mesh = nullptr;
		p_shape->convex_geometry.convexMesh = nullptr;
	}
	if (p_shape->triangle_mesh != nullptr) {
		p_shape->triangle_mesh->release();
		p_shape->triangle_mesh = nullptr;
		p_shape->triangle_geometry.triangleMesh = nullptr;
	}
	if (p_shape->heightfield != nullptr) {
		p_shape->heightfield->release();
		p_shape->heightfield = nullptr;
		p_shape->heightfield_geometry.heightField = nullptr;
	}
	p_shape->geometry = nullptr;
}

// Cooks a convex hull. If PhysX rejects the first attempt, retries with settings that tolerate
// near-degenerate input and hulls that exceed the 255 vertex limit. Returns null if all attempts fail.
static physx::PxConvexMesh *physx_cook_convex_hull(const LocalVector<physx::PxVec3> &p_points) {
	const physx::PxConvexFlags attempts[] = {
		physx::PxConvexFlags(physx::PxConvexFlag::eCOMPUTE_CONVEX),
		physx::PxConvexFlags(physx::PxConvexFlag::eCOMPUTE_CONVEX | physx::PxConvexFlag::ePLANE_SHIFTING),
		physx::PxConvexFlags(physx::PxConvexFlag::eCOMPUTE_CONVEX | physx::PxConvexFlag::ePLANE_SHIFTING | physx::PxConvexFlag::eQUANTIZE_INPUT),
	};
	for (const physx::PxConvexFlags &flags : attempts) {
		physx::PxConvexMeshDesc desc;
		desc.points.count = p_points.size();
		desc.points.stride = sizeof(physx::PxVec3);
		desc.points.data = p_points.ptr();
		desc.flags = flags;
		desc.vertexLimit = 255;
		physx::PxConvexMesh *mesh = PxCreateConvexMesh(*physx_get_cooking_params(), desc);
		if (mesh != nullptr) {
			return mesh;
		}
	}
	return nullptr;
}

// Maps Godot's space contact parameters plus PhysX-specific bias onto PhysX shape offsets.
static void physx_apply_contact_offsets(physx::PxShape *p_shape, const PhysXSpace3D *p_space) {
	real_t separation = map_get_or(p_space->params, PS3DE::SPACE_PARAM_CONTACT_MAX_SEPARATION, real_t(0.05));
	const real_t penetration = map_get_or(p_space->params, PS3DE::SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION, real_t(0.01));
	// PhysX-specific bias widens the contact offset for more robust correlation.
	if (PhysXProjectSettings::contact_bias > 0.0f) {
		separation = MAX(separation, (real_t)PhysXProjectSettings::contact_bias);
	}
	// The contact offset must stay strictly above the rest offset, which is never positive here.
	p_shape->setContactOffset((physx::PxReal)MAX(separation, real_t(0.0001)));
	p_shape->setRestOffset((physx::PxReal)-MAX(penetration, real_t(0)));
}

// Maps Godot's solver iteration count plus PhysX-specific overrides onto PhysX solver iterations.
// Per-body overrides (BODY_PARAM_SOLVER_ITERATIONS / BODY_PARAM_SOLVER_VELOCITY_ITERATIONS)
// win over the space and project defaults; 0 on a body means "inherit".
static void physx_apply_solver_iterations(physx::PxRigidDynamic *p_actor, const PhysXBody3D *p_body, const PhysXSpace3D *p_space) {
	int pos_iters = PhysXProjectSettings::solver_position_iterations;
	int vel_iters = PhysXProjectSettings::solver_velocity_iterations;
	// Fall back to Godot space param when PhysX settings are at defaults and space param differs.
	const int space_iters = CLAMP((int)map_get_or(p_space->params, PS3DE::SPACE_PARAM_SOLVER_ITERATIONS, real_t(16)), 1, 255);
	if (pos_iters == 8 && vel_iters == 1 && space_iters != 16) {
		pos_iters = space_iters;
	}
	if (p_body != nullptr && p_body->solver_position_iterations > 0) {
		pos_iters = p_body->solver_position_iterations;
	}
	if (p_body != nullptr && p_body->solver_velocity_iterations > 0) {
		vel_iters = p_body->solver_velocity_iterations;
	}
	pos_iters = CLAMP(pos_iters, 1, 255);
	vel_iters = CLAMP(vel_iters, 1, 255);
	p_actor->setSolverIterationCounts((physx::PxU32)pos_iters, (physx::PxU32)vel_iters);
}

// Unit-scale convex hull approximating a sphere or capsule. PhysX has no non-uniform sphere or
// capsule, so a non-uniform scale is applied to this hull through PxMeshScale. Capsule points use
// PhysX's capsule frame (axis along X), which the capsule pose fix maps to Godot's Y axis.
static physx::PxConvexMesh *physx_build_proxy_mesh(PhysXShape3D *p_shape) {
	constexpr int rings = 8;
	constexpr int segments = 12;
	LocalVector<physx::PxVec3> points;
	if (p_shape->type == PS3DE::SHAPE_SPHERE) {
		const real_t radius = p_shape->sphere_geometry.radius;
		for (int i = 0; i <= rings; i++) {
			const real_t theta = (real_t)i * Math::PI / (real_t)rings;
			for (int j = 0; j < segments; j++) {
				const real_t phi = (real_t)j * Math::TAU / (real_t)segments;
				points.push_back(physx::PxVec3((physx::PxReal)(cos(theta) * radius), (physx::PxReal)(sin(theta) * cos(phi) * radius), (physx::PxReal)(sin(theta) * sin(phi) * radius)));
			}
		}
	} else if (p_shape->type == PS3DE::SHAPE_CAPSULE) {
		const real_t radius = p_shape->capsule_geometry.radius;
		const real_t half_height = p_shape->capsule_geometry.halfHeight;
		for (int side = -1; side <= 1; side += 2) {
			const real_t center = (real_t)side * half_height;
			for (int i = 0; i <= rings; i++) {
				const real_t theta = (real_t)i * Math::PI / (real_t)rings;
				for (int j = 0; j < segments; j++) {
					const real_t phi = (real_t)j * Math::TAU / (real_t)segments;
					points.push_back(physx::PxVec3((physx::PxReal)(center + cos(theta) * radius), (physx::PxReal)(sin(theta) * cos(phi) * radius), (physx::PxReal)(sin(theta) * sin(phi) * radius)));
				}
			}
		}
	}
	if (points.is_empty()) {
		return nullptr;
	}
	return physx_cook_convex_hull(points);
}

const physx::PxGeometry *physx_scaled_geometry(PhysXShape3D *p_shape, const Vector3 &p_scale, physx::PxGeometryHolder &r_holder) {
	if (p_shape->geometry == nullptr) {
		return nullptr;
	}
	// Zero or negative scale is degenerate for PhysX; clamp it to a tiny positive value.
	const Vector3 scale(MAX(Math::abs(p_scale.x), 1e-4f), MAX(Math::abs(p_scale.y), 1e-4f), MAX(Math::abs(p_scale.z), 1e-4f));
	if (scale.is_equal_approx(Vector3(1, 1, 1))) {
		return p_shape->geometry;
	}
	const bool uniform = Math::is_equal_approx(scale.x, scale.y) && Math::is_equal_approx(scale.y, scale.z);
	switch (p_shape->type) {
		case PS3DE::SHAPE_BOX: {
			const physx::PxVec3 half = p_shape->box_geometry.halfExtents;
			r_holder.storeAny(physx::PxBoxGeometry(half.x * scale.x, half.y * scale.y, half.z * scale.z));
			return &r_holder.any();
		}
		case PS3DE::SHAPE_SPHERE: {
			if (uniform) {
				r_holder.storeAny(physx::PxSphereGeometry(p_shape->sphere_geometry.radius * scale.x));
				return &r_holder.any();
			}
		} break;
		case PS3DE::SHAPE_CAPSULE: {
			// The capsule axis is Godot's Y, so the half height follows scale.y. The radial
			// directions are Godot's X and Z, which is exact only when they match.
			if (Math::is_equal_approx(scale.x, scale.z)) {
				r_holder.storeAny(physx::PxCapsuleGeometry(p_shape->capsule_geometry.radius * scale.x, p_shape->capsule_geometry.halfHeight * scale.y));
				return &r_holder.any();
			}
		} break;
		case PS3DE::SHAPE_CYLINDER:
		case PS3DE::SHAPE_CONVEX_POLYGON: {
			r_holder.storeAny(physx::PxConvexMeshGeometry(p_shape->convex_mesh, physx::PxMeshScale(to_px(scale))));
			return &r_holder.any();
		}
		case PS3DE::SHAPE_CONCAVE_POLYGON: {
			r_holder.storeAny(physx::PxTriangleMeshGeometry(p_shape->triangle_mesh, physx::PxMeshScale(to_px(scale)), p_shape->triangle_geometry.meshFlags));
			return &r_holder.any();
		}
		case PS3DE::SHAPE_HEIGHTMAP: {
			const physx::PxHeightFieldGeometry &base = p_shape->heightfield_geometry;
			r_holder.storeAny(physx::PxHeightFieldGeometry(base.heightField, base.heightFieldFlags, base.heightScale * scale.y, base.rowScale * scale.x, base.columnScale * scale.z));
			return &r_holder.any();
		}
		default: {
			// Planes, separation rays and custom shapes are not scaled.
			return p_shape->geometry;
		}
	}
	// Non-uniform sphere or capsule: scale a convex hull that approximates the shape.
	if (p_shape->proxy_mesh == nullptr) {
		p_shape->proxy_mesh = physx_build_proxy_mesh(p_shape);
		ERR_FAIL_NULL_V_MSG(p_shape->proxy_mesh, nullptr, "Failed to cook a convex proxy for a non-uniformly scaled PhysX shape.");
	}
	// Capsule proxies live in PhysX's frame, where X is the axis and Y/Z are radial.
	const Vector3 proxy_scale = p_shape->type == PS3DE::SHAPE_CAPSULE ? Vector3(scale.y, scale.x, scale.z) : scale;
	r_holder.storeAny(physx::PxConvexMeshGeometry(p_shape->proxy_mesh, physx::PxMeshScale(to_px(proxy_scale))));
	return &r_holder.any();
}

bool PhysXPhysicsServer3D::build_shape_geometry(PhysXShape3D *p_shape) {
	// Bump the generation before cooking. Even failed cooks invalidate every PxShape
	// made from the previous geometry and must detach those stale references.
	p_shape->dirty = false;
	p_shape->geometry_generation++;
	release_shape_meshes(p_shape);
	p_shape->heightfield_offset = Vector3();

	switch (p_shape->type) {
		case PS3DE::SHAPE_WORLD_BOUNDARY: {
			p_shape->plane_geometry = physx::PxPlaneGeometry();
			p_shape->geometry = &p_shape->plane_geometry;
		} break;
		case PS3DE::SHAPE_SEPARATION_RAY:
		case PS3DE::SHAPE_CUSTOM: {
			p_shape->geometry = nullptr;
		} break;
		case PS3DE::SHAPE_SPHERE: {
			const real_t radius = p_shape->data;
			ERR_FAIL_COND_V_MSG(radius <= 0.0, false, "PhysX sphere shape radius must be positive.");
			p_shape->sphere_geometry = physx::PxSphereGeometry((physx::PxReal)radius);
			p_shape->geometry = &p_shape->sphere_geometry;
		} break;
		case PS3DE::SHAPE_BOX: {
			const Vector3 half_extents = p_shape->data;
			ERR_FAIL_COND_V_MSG(half_extents.x <= 0.0 || half_extents.y <= 0.0 || half_extents.z <= 0.0, false, "PhysX box shape half extents must be positive.");
			p_shape->box_geometry = physx::PxBoxGeometry(to_px(half_extents));
			p_shape->geometry = &p_shape->box_geometry;
		} break;
		case PS3DE::SHAPE_CAPSULE: {
			const Dictionary data = p_shape->data;
			const real_t height = data.get("height", 0.0f);
			const real_t radius = data.get("radius", 0.0f);
			ERR_FAIL_COND_V_MSG(radius <= 0.0 || height < radius * 2.0f - CMP_EPSILON, false, "PhysX capsule shape height must be at least double its radius.");
			const real_t half_height = MAX(height * 0.5f - radius, 0.0f);
			p_shape->capsule_geometry = physx::PxCapsuleGeometry((physx::PxReal)radius, (physx::PxReal)half_height);
			p_shape->geometry = &p_shape->capsule_geometry;
		} break;
		case PS3DE::SHAPE_CYLINDER: {
			const Dictionary data = p_shape->data;
			const real_t height = data.get("height", 0.0f);
			const real_t radius = data.get("radius", 0.0f);
			ERR_FAIL_COND_V_MSG(radius <= 0.0 || height <= 0.0, false, "PhysX cylinder shape dimensions must be positive.");
			// PhysX has no cylinder geometry; cook a prism as a convex mesh.
			constexpr int segments = 24;
			LocalVector<physx::PxVec3> points;
			points.reserve(segments * 2);
			for (int i = 0; i < segments; i++) {
				const real_t angle = (real_t)i * Math::TAU / (real_t)segments;
				const physx::PxVec3 ring_point((physx::PxReal)(cos(angle) * radius), 0.0f, (physx::PxReal)(sin(angle) * radius));
				points.push_back(physx::PxVec3(ring_point.x, -(physx::PxReal)height * 0.5f, ring_point.z));
				points.push_back(physx::PxVec3(ring_point.x, (physx::PxReal)height * 0.5f, ring_point.z));
			}
			p_shape->convex_mesh = physx_cook_convex_hull(points);
			ERR_FAIL_NULL_V_MSG(p_shape->convex_mesh, false, "Failed to cook PhysX cylinder shape.");
			p_shape->convex_geometry = physx::PxConvexMeshGeometry(p_shape->convex_mesh);
			p_shape->geometry = &p_shape->convex_geometry;
		} break;
		case PS3DE::SHAPE_CONVEX_POLYGON: {
			const PackedVector3Array vertices = p_shape->data;
			if (vertices.is_empty()) {
				p_shape->geometry = nullptr;
				break;
			}
			LocalVector<physx::PxVec3> points;
			points.resize(vertices.size());
			for (int i = 0; i < vertices.size(); i++) {
				points[i] = to_px(vertices[i]);
			}
			p_shape->convex_mesh = physx_cook_convex_hull(points);
			if (p_shape->convex_mesh == nullptr) {
				// No approximation is substituted silently: the shape is disabled and the error is reported.
				p_shape->convex_geometry.convexMesh = nullptr;
				p_shape->geometry = nullptr;
				ERR_PRINT(vformat("PhysX failed to cook a convex polygon shape with %d vertices, even with tolerant settings. The shape will not collide.", vertices.size()));
				break;
			}
			p_shape->convex_geometry = physx::PxConvexMeshGeometry(p_shape->convex_mesh);
			p_shape->geometry = &p_shape->convex_geometry;
		} break;
		case PS3DE::SHAPE_CONCAVE_POLYGON: {
			const Dictionary data = p_shape->data;
			const PackedVector3Array faces = data.get("faces", PackedVector3Array());
			const bool backface_collision = data.get("backface_collision", true);
			if (faces.is_empty() || faces.size() % 3 != 0) {
				p_shape->geometry = nullptr;
				break;
			}
			LocalVector<physx::PxVec3> points;
			points.resize(faces.size());
			for (int i = 0; i < faces.size(); i++) {
				points[i] = to_px(faces[i]);
			}
			// The front of a Godot triangle has a clockwise winding, the one of a PhysX triangle is the
			// opposite. PhysX only creates contacts on the front, so for the back each triangle is
			// followed by a copy of it that faces the other way.
			const int triangle_count = faces.size() / 3;
			LocalVector<physx::PxU32> indices;
			indices.reserve(faces.size() * (backface_collision ? 2 : 1));
			for (int i = 0; i < triangle_count; i++) {
				const physx::PxU32 first = (physx::PxU32)i * 3;
				indices.push_back(first);
				indices.push_back(first + 2);
				indices.push_back(first + 1);
				if (backface_collision) {
					indices.push_back(first);
					indices.push_back(first + 1);
					indices.push_back(first + 2);
				}
			}
			physx::PxTriangleMeshDesc desc;
			desc.points.count = points.size();
			desc.points.stride = sizeof(physx::PxVec3);
			desc.points.data = points.ptr();
			desc.triangles.count = indices.size() / 3;
			desc.triangles.stride = sizeof(physx::PxU32) * 3;
			desc.triangles.data = indices.ptr();
			p_shape->triangle_mesh = PxCreateTriangleMesh(*physx_get_cooking_params(), desc);
			ERR_FAIL_NULL_V_MSG(p_shape->triangle_mesh, false, "Failed to cook PhysX triangle mesh shape.");
			physx::PxMeshGeometryFlags flags;
			if (backface_collision) {
				flags |= physx::PxMeshGeometryFlag::eDOUBLE_SIDED;
			}
			p_shape->triangle_geometry = physx::PxTriangleMeshGeometry(p_shape->triangle_mesh, physx::PxMeshScale(), flags);
			p_shape->geometry = &p_shape->triangle_geometry;
		} break;
		case PS3DE::SHAPE_HEIGHTMAP: {
			const Dictionary data = p_shape->data;
			const int width = data.get("width", 0);
			const int depth = data.get("depth", 0);
			LocalVector<real_t> heights;
			const Variant heights_variant = data.get("heights", Variant());
			if (heights_variant.get_type() == Variant::PACKED_FLOAT32_ARRAY) {
				const PackedFloat32Array packed = heights_variant;
				heights.resize(packed.size());
				for (int i = 0; i < packed.size(); i++) {
					heights[i] = packed[i];
				}
			} else if (heights_variant.get_type() == Variant::PACKED_FLOAT64_ARRAY) {
				const PackedFloat64Array packed = heights_variant;
				heights.resize(packed.size());
				for (int i = 0; i < packed.size(); i++) {
					heights[i] = (real_t)packed[i];
				}
			}
			ERR_FAIL_COND_V_MSG(width < 2 || depth < 2 || heights.size() != (size_t)width * (size_t)depth, false, "PhysX heightmap shape dimensions do not match its height data.");
			// A sample that is not a number makes a hole in the surface.
			real_t min_height = Math::INF;
			real_t max_height = -Math::INF;
			for (const real_t height : heights) {
				if (Math::is_finite(height)) {
					min_height = MIN(min_height, height);
					max_height = MAX(max_height, height);
				}
			}
			if (min_height > max_height) {
				p_shape->geometry = nullptr;
				break;
			}
			const real_t range = MAX(max_height - min_height, CMP_EPSILON);
			// PhysX rejects a height scale below PX_MIN_HEIGHTFIELD_Y_SCALE (0.0001 / 0xFFFF, for example a flat field),
			// which makes the shape creation fail, so clamp the scale to that minimum.
			const real_t height_scale = MAX(range / 32767.0f, (real_t)(0.0001f / 65535.0f));
			// PhysX rows run along X (Godot width) and columns along Z (Godot depth);
			// sample(row, col) is stored at row * nbColumns + col.
			LocalVector<physx::PxHeightFieldSample> samples;
			samples.resize(heights.size());
			for (int z = 0; z < depth; z++) {
				for (int x = 0; x < width; x++) {
					const real_t h = heights[z * width + x];
					physx::PxHeightFieldSample &sample = samples[x * depth + z];
					sample.height = Math::is_finite(h) ? (physx::PxI16)CLAMP(Math::round((h - min_height) / height_scale), 0.0f, 32767.0f) : (physx::PxI16)0;
					// Both triangles of a cell share the edge from (x, z + 1) to (x + 1, z), like in the other backends.
					sample.clearTessFlag();
					bool hole0 = false;
					bool hole1 = false;
					if (x + 1 < width && z + 1 < depth) {
						const bool shared_hole = !Math::is_finite(heights[(z + 1) * width + x]) || !Math::is_finite(heights[z * width + x + 1]);
						hole0 = shared_hole || !Math::is_finite(h);
						hole1 = shared_hole || !Math::is_finite(heights[(z + 1) * width + x + 1]);
					}
					sample.materialIndex0 = hole0 ? (physx::PxU8)physx::PxHeightFieldMaterial::eHOLE : (physx::PxU8)0;
					sample.materialIndex1 = hole1 ? (physx::PxU8)physx::PxHeightFieldMaterial::eHOLE : (physx::PxU8)0;
				}
			}
			physx::PxHeightFieldDesc desc;
			desc.nbRows = (physx::PxU32)width;
			desc.nbColumns = (physx::PxU32)depth;
			desc.samples.data = samples.ptr();
			desc.samples.stride = sizeof(physx::PxHeightFieldSample);
			desc.format = physx::PxHeightFieldFormat::eS16_TM;
			p_shape->heightfield = PxCreateHeightField(desc);
			ERR_FAIL_NULL_V_MSG(p_shape->heightfield, false, "Failed to create PhysX height field shape.");
			p_shape->heightfield_offset = Vector3((width - 1) * (real_t)-0.5, min_height, (depth - 1) * (real_t)-0.5);
			p_shape->heightfield_geometry = physx::PxHeightFieldGeometry(p_shape->heightfield, physx::PxMeshGeometryFlags(), (physx::PxReal)height_scale, 1.0f, 1.0f);
			p_shape->geometry = &p_shape->heightfield_geometry;
		} break;
		default: {
			p_shape->geometry = nullptr;
		} break;
	}

	p_shape->dirty = false;
	return p_shape->geometry != nullptr;
}

physx::PxShape *PhysXPhysicsServer3D::create_px_shape(PhysXShape3D *p_shape, physx::PxMaterial *p_material, bool p_trigger, const Vector3 &p_scale) {
	if (p_shape->dirty) {
		build_shape_geometry(p_shape);
	}
	if (p_shape->geometry == nullptr || p_material == nullptr) {
		return nullptr;
	}
	physx::PxShapeFlags flags = physx::PxShapeFlag::eSCENE_QUERY_SHAPE;
	flags |= p_trigger ? physx::PxShapeFlag::Enum(physx::PxShapeFlag::eTRIGGER_SHAPE) : physx::PxShapeFlag::Enum(physx::PxShapeFlag::eSIMULATION_SHAPE);
	physx::PxGeometryHolder holder;
	const physx::PxGeometry *geometry = physx_scaled_geometry(p_shape, p_scale, holder);
	if (geometry == nullptr) {
		return nullptr;
	}
	physx::PxShape *shape = physx_get_physics()->createShape(*geometry, *p_material, true, flags);
	return shape;
}

void PhysXPhysicsServer3D::attach_shape_to_actor(PhysXBody3D *p_body, int p_index) {
	const Vector3 owner_scale = p_body->world_scale;
	ERR_FAIL_INDEX(p_index, p_body->shapes.size());
	PhysXShapeAttachment &attachment = p_body->shapes.write[p_index];
	if (attachment.px_shape != nullptr) {
		// Replacing the PhysX shape drops its trigger pairs without a lost touch, so the overlaps of
		// this shape are reported as removed and the ones that remain are reported again afterwards.
		invalidate_body_overlaps(p_body, p_index, true);
		p_body->actor->detachShape(*attachment.px_shape);
		attachment.px_shape->release();
		attachment.px_shape = nullptr;
	}
	if (attachment.disabled || attachment.shape == nullptr || p_body->actor == nullptr) {
		return;
	}
	if (p_body->material == nullptr) {
		apply_body_material(p_body);
	}
	const Vector3 total_scale = p_body->world_scale * physx_abs_scale(attachment.transform.basis);
	attachment.px_shape = create_px_shape(attachment.shape, p_body->material, false, total_scale);
	attachment.geometry_generation = attachment.shape->geometry_generation;
	if (attachment.px_shape == nullptr) {
		return;
	}
	// The owner scale also scales the offset: world = owner_basis * owner_scale * local_origin.
	Transform3D local = attachment_local_transform(attachment.shape, attachment.transform);
	local.origin = local.origin * owner_scale;
	attachment.px_shape->setLocalPose(to_px(local));
	if (p_body->space != nullptr) {
		physx_apply_contact_offsets(attachment.px_shape, p_body->space);
	}
	attachment.px_shape->setSimulationFilterData(physx::PxFilterData(p_body->collision_layer, p_body->collision_mask, 0, 0));
	attachment.px_shape->setQueryFilterData(physx::PxFilterData(p_body->collision_layer, p_body->collision_mask, 0, 0));
	p_body->actor->attachShape(*attachment.px_shape);
}

void PhysXPhysicsServer3D::attach_shape_to_actor(PhysXArea3D *p_area, int p_index) {
	const Vector3 owner_scale = p_area->world_scale;
	ERR_FAIL_INDEX(p_index, p_area->shapes.size());
	PhysXShapeAttachment &attachment = p_area->shapes.write[p_index];
	if (attachment.px_shape != nullptr) {
		invalidate_area_overlaps(p_area, p_index, true);
		p_area->actor->detachShape(*attachment.px_shape);
		attachment.px_shape->release();
		attachment.px_shape = nullptr;
	}
	if (attachment.disabled || attachment.shape == nullptr || p_area->actor == nullptr) {
		return;
	}
	if (trigger_material == nullptr) {
		trigger_material = physx_get_physics()->createMaterial(0.0f, 0.0f, 0.0f);
	}
	const Vector3 total_scale = p_area->world_scale * physx_abs_scale(attachment.transform.basis);
	attachment.px_shape = create_px_shape(attachment.shape, trigger_material, true, total_scale);
	attachment.geometry_generation = attachment.shape->geometry_generation;
	if (attachment.px_shape == nullptr) {
		return;
	}
	// The owner scale also scales the offset: world = owner_basis * owner_scale * local_origin.
	Transform3D local = attachment_local_transform(attachment.shape, attachment.transform);
	local.origin = local.origin * owner_scale;
	attachment.px_shape->setLocalPose(to_px(local));
	attachment.px_shape->setSimulationFilterData(physx::PxFilterData(p_area->collision_layer, p_area->collision_mask, 0, 0));
	attachment.px_shape->setQueryFilterData(physx::PxFilterData(p_area->collision_layer, p_area->collision_mask, 0, 0));
	p_area->actor->attachShape(*attachment.px_shape);
}

void PhysXPhysicsServer3D::detach_all_shapes(PhysXBody3D *p_body) {
	for (PhysXShapeAttachment &attachment : p_body->shapes) {
		if (attachment.px_shape != nullptr) {
			if (p_body->actor != nullptr) {
				p_body->actor->detachShape(*attachment.px_shape);
			}
			attachment.px_shape->release();
			attachment.px_shape = nullptr;
		}
	}
}

void PhysXPhysicsServer3D::detach_all_shapes(PhysXArea3D *p_area) {
	for (PhysXShapeAttachment &attachment : p_area->shapes) {
		if (attachment.px_shape != nullptr) {
			if (p_area->actor != nullptr) {
				p_area->actor->detachShape(*attachment.px_shape);
			}
			attachment.px_shape->release();
			attachment.px_shape = nullptr;
		}
	}
}

void PhysXPhysicsServer3D::apply_body_material(PhysXBody3D *p_body) {
	// Negative values mark rough and absorbent materials. Those are combined by the contact modify callback.
	const physx::PxReal friction = (physx::PxReal)Math::abs(p_body->friction);
	const physx::PxReal bounce = (physx::PxReal)CLAMP(p_body->bounce, (real_t)0.0, (real_t)1.0);
	if (p_body->material == nullptr) {
		p_body->material = physx_get_physics()->createMaterial(friction, friction, bounce);
		ERR_FAIL_NULL(p_body->material);
		p_body->material->setFrictionCombineMode(physx::PxCombineMode::eMIN);
		p_body->material->setRestitutionCombineMode(physx::PxCombineMode::eMAX);
		return;
	}
	p_body->material->setStaticFriction(friction);
	p_body->material->setDynamicFriction(friction);
	p_body->material->setRestitution(bounce);
}

// Makes the filter callback look at the pairs of the body again.
void PhysXPhysicsServer3D::reset_body_filtering(PhysXBody3D *p_body) {
	if (p_body->actor != nullptr && p_body->space != nullptr && p_body->space->scene != nullptr) {
		p_body->space->scene->resetFiltering(*p_body->actor);
	}
}

void PhysXPhysicsServer3D::apply_body_sleep_threshold(PhysXBody3D *p_body) {
	if (p_body->actor == nullptr || p_body->space == nullptr || !p_body->is_dynamic()) {
		return;
	}
	const PhysXSpace3D *space = p_body->space;
	// PhysX decides with one mass-normalized kinetic energy threshold, while Godot exposes a linear
	// and an angular velocity threshold. Whichever of the two speeds is larger is the one that keeps
	// the body awake longest, so its energy is the threshold that reproduces both Godot parameters.
	real_t linear = map_get_or(space->params, PS3DE::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD, real_t(0.1));
	real_t angular = map_get_or(space->params, PS3DE::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD, real_t(0));
	// The PhysX-specific project settings are explicit overrides; 0 leaves the space parameter alone.
	if (PhysXProjectSettings::sleep_angular_threshold > 0.0f) {
		angular = (real_t)PhysXProjectSettings::sleep_angular_threshold;
	}
	const real_t threshold_speed = MAX(linear, MAX(angular, real_t(0)));
	physx::PxRigidDynamic *dynamic = static_cast<physx::PxRigidDynamic *>(p_body->actor);
	// A zero threshold means "no kinetic energy is below it", which is exactly what a body that may
	// not sleep needs; PhysX has no separate flag for that.
	dynamic->setSleepThreshold(p_body->can_sleep ? (physx::PxReal)(real_t(0.5) * threshold_speed * threshold_speed) : 0.0f);

	// Godot's "time before sleep" has no actor property in PhysX. The wake counter is the closest
	// control: the actor stays awake for that long after its last interaction, after which the sleep
	// test above can put it to sleep. (setStabilizationThreshold is not a duration and only has an
	// effect with PxSceneFlag::eENABLE_STABILIZATION, which this backend does not enable.)
	real_t time_to_sleep = map_get_or(space->params, PS3DE::SPACE_PARAM_BODY_TIME_TO_SLEEP, real_t(0.5));
	if (PhysXProjectSettings::sleep_time_before_sleep > 0.0f) {
		time_to_sleep = (real_t)PhysXProjectSettings::sleep_time_before_sleep;
	}
	if (p_body->can_sleep && time_to_sleep > 0.0) {
		dynamic->setWakeCounter((physx::PxReal)time_to_sleep);
	}
}

void PhysXPhysicsServer3D::apply_body_filter_data(PhysXBody3D *p_body) {
	const physx::PxFilterData filter_data(p_body->collision_layer, p_body->collision_mask, 0, 0);
	for (const PhysXShapeAttachment &attachment : p_body->shapes) {
		if (attachment.px_shape != nullptr) {
			attachment.px_shape->setSimulationFilterData(filter_data);
			attachment.px_shape->setQueryFilterData(filter_data);
		}
	}
	reset_body_filtering(p_body);
}

void PhysXPhysicsServer3D::apply_area_filter_data(PhysXArea3D *p_area) {
	const physx::PxFilterData filter_data(p_area->collision_layer, p_area->collision_mask, 0, 0);
	for (const PhysXShapeAttachment &attachment : p_area->shapes) {
		if (attachment.px_shape != nullptr) {
			attachment.px_shape->setSimulationFilterData(filter_data);
			attachment.px_shape->setQueryFilterData(filter_data);
		}
	}
}

void PhysXPhysicsServer3D::reset_body_mass_properties(PhysXBody3D *p_body) {
	if (p_body->actor == nullptr || !p_body->is_dynamic()) {
		return;
	}
	physx::PxRigidDynamic *dynamic = static_cast<physx::PxRigidDynamic *>(p_body->actor);
	const physx::PxReal mass = (physx::PxReal)MAX(p_body->mass, (real_t)CMP_EPSILON);
	const physx::PxVec3 center_of_mass = to_px(p_body->center_of_mass);
	if (dynamic->getNbShapes() == 0 || !physx::PxRigidBodyExt::setMassAndUpdateInertia(*dynamic, mass, p_body->custom_center_of_mass ? &center_of_mass : nullptr)) {
		// Without a volume there is nothing to compute the inertia from. Use the one of a unit sphere.
		dynamic->setMass(mass);
		dynamic->setMassSpaceInertiaTensor(physx::PxVec3(0.4f * mass));
		dynamic->setCMassLocalPose(physx::PxTransform(center_of_mass));
	}
	if (p_body->inertia.x > 0.0 || p_body->inertia.y > 0.0 || p_body->inertia.z > 0.0) {
		// A custom inertia is given along the axes of the body, not along the principal ones.
		const physx::PxTransform mass_pose = dynamic->getCMassLocalPose();
		const physx::PxMat33 axes(mass_pose.q);
		const physx::PxMat33 tensor = axes * physx::PxMat33::createDiagonal(dynamic->getMassSpaceInertiaTensor()) * axes.getTranspose();
		dynamic->setMassSpaceInertiaTensor(physx::PxVec3(
				p_body->inertia.x > 0.0 ? (physx::PxReal)p_body->inertia.x : tensor.column0.x,
				p_body->inertia.y > 0.0 ? (physx::PxReal)p_body->inertia.y : tensor.column1.y,
				p_body->inertia.z > 0.0 ? (physx::PxReal)p_body->inertia.z : tensor.column2.z));
		dynamic->setCMassLocalPose(physx::PxTransform(mass_pose.p));
	}
}

void PhysXPhysicsServer3D::ensure_body_actor(PhysXBody3D *p_body) {
	if (p_body->actor != nullptr || p_body->space == nullptr) {
		return;
	}
	ensure_space_scene(p_body->space);
	if (p_body->space->scene == nullptr) {
		return;
	}
	apply_body_material(p_body);

	const physx::PxTransform pose = to_px(get_body_transform(p_body));
	physx::PxRigidActor *actor = nullptr;
	switch (p_body->mode) {
		case PS3DE::BODY_MODE_STATIC: {
			actor = physx_get_physics()->createRigidStatic(pose);
		} break;
		case PS3DE::BODY_MODE_KINEMATIC: {
			physx::PxRigidDynamic *kinematic_actor = physx_get_physics()->createRigidDynamic(pose);
			if (kinematic_actor != nullptr) {
				kinematic_actor->setRigidBodyFlag(physx::PxRigidBodyFlag::eKINEMATIC, true);
			}
			actor = kinematic_actor;
		} break;
		case PS3DE::BODY_MODE_RIGID:
		case PS3DE::BODY_MODE_RIGID_LINEAR: {
			actor = physx_get_physics()->createRigidDynamic(pose);
		} break;
	}
	ERR_FAIL_NULL(actor);
	actor->userData = p_body;
	p_body->prev_transform = get_body_transform(p_body);
	p_body->actor = actor;
	p_body->transform_dirty = false;
	p_body->transform_committed = false;
	p_body->kinematic_linear_velocity = Vector3();
	p_body->kinematic_angular_velocity = Vector3();
	actor_to_body[actor] = p_body;
	if (p_body->mode != PS3DE::BODY_MODE_STATIC) {
		physx_apply_solver_iterations(static_cast<physx::PxRigidDynamic *>(actor), p_body, p_body->space);
	}

	// Set up everything before adding the actor to the scene, so the scene only has to process it once.
	for (int i = 0; i < p_body->shapes.size(); i++) {
		attach_shape_to_actor(p_body, i);
	}
	if (p_body->is_dynamic()) {
		physx::PxRigidDynamic *dynamic = static_cast<physx::PxRigidDynamic *>(actor);
		reset_body_mass_properties(p_body);
		dynamic->setLinearVelocity(to_px(p_body->linear_velocity));
		dynamic->setAngularVelocity(to_px(p_body->angular_velocity));
		dynamic->setLinearDamping(p_body->omit_force_integration ? 0.0f : (physx::PxReal)p_body->linear_damp);
		dynamic->setAngularDamping(p_body->omit_force_integration ? 0.0f : (physx::PxReal)p_body->angular_damp);
		dynamic->setActorFlag(physx::PxActorFlag::eDISABLE_GRAVITY, p_body->omit_force_integration);
		dynamic->setRigidDynamicLockFlags(to_px_lock_flags(p_body->axis_locks, p_body->mode == PS3DE::BODY_MODE_RIGID_LINEAR));
		dynamic->setRigidBodyFlag(physx::PxRigidBodyFlag::eENABLE_CCD, p_body->continuous_cd);
		apply_body_sleep_threshold(p_body);
	}
	p_body->space->scene->addActor(*actor);
	if (p_body->is_dynamic() && p_body->sleeping) {
		static_cast<physx::PxRigidDynamic *>(actor)->putToSleep();
	}
}

void PhysXPhysicsServer3D::remove_body_actor(PhysXBody3D *p_body) {
	if (p_body->actor == nullptr) {
		return;
	}
	// The trigger pairs of the actor die with it, so the areas that reported it are told that the
	// overlaps are gone.
	invalidate_body_overlaps(p_body, -1, false);
	// Release any PhysX joint referencing this actor before the actor itself goes away.
	release_joints_for_body(p_body);
	// Preserve the current transform/velocities on the Godot-side state.
	p_body->transform = get_body_transform(p_body);
	if (p_body->mode == PS3DE::BODY_MODE_RIGID || p_body->mode == PS3DE::BODY_MODE_RIGID_LINEAR) {
		p_body->linear_velocity = get_body_linear_velocity(p_body);
		p_body->angular_velocity = get_body_angular_velocity(p_body);
		p_body->sleeping = static_cast<physx::PxRigidDynamic *>(p_body->actor)->isSleeping();
	}
	if (p_body->space != nullptr) {
		p_body->space->pending_kinematics.erase(p_body);
		p_body->space->moving_kinematics.erase(p_body);
		if (p_body->space->scene != nullptr) {
			p_body->space->scene->removeActor(*p_body->actor);
		}
	}
	detach_all_shapes(p_body);
	actor_to_body.erase(p_body->actor);
	p_body->actor->release();
	p_body->actor = nullptr;
}

void PhysXPhysicsServer3D::ensure_area_actor(PhysXArea3D *p_area) {
	if (p_area->actor != nullptr || p_area->space == nullptr) {
		return;
	}
	ensure_space_scene(p_area->space);
	if (p_area->space->scene == nullptr) {
		return;
	}
	physx::PxRigidActor *actor = physx_get_physics()->createRigidStatic(to_px(p_area->transform));
	ERR_FAIL_NULL(actor);
	actor->userData = p_area;
	p_area->actor = actor;
	p_area->space->scene->addActor(*actor);
	actor_to_area[actor] = p_area;
	for (int i = 0; i < p_area->shapes.size(); i++) {
		attach_shape_to_actor(p_area, i);
	}
}

void PhysXPhysicsServer3D::remove_area_actor(PhysXArea3D *p_area) {
	if (p_area->actor == nullptr) {
		return;
	}
	invalidate_area_overlaps(p_area, -1, false);
	detach_all_shapes(p_area);
	if (p_area->space != nullptr && p_area->space->scene != nullptr) {
		p_area->space->scene->removeActor(*p_area->actor);
	}
	actor_to_area.erase(p_area->actor);
	p_area->actor->release();
	p_area->actor = nullptr;
}

void PhysXPhysicsServer3D::refresh_dirty_shapes() {
	if (dirty_shapes.is_empty()) {
		return;
	}

	// A RID may be attached to many PxActors. Cook geometry once, then rebind every
	// stale attachment. Testing only `shape->dirty` inside the actor loop is not
	// sufficient: the first attachment clears that flag and leaves later actors stale.
	Vector<PhysXShape3D *> shapes;
	for (PhysXShape3D *shape : dirty_shapes) {
		shapes.push_back(shape);
	}
	dirty_shapes.clear();

	for (PhysXShape3D *shape : shapes) {
		if (shape == nullptr || shape_owner.get_or_null(shape->rid) != shape) {
			continue;
		}

		if (shape->dirty) {
			bool has_enabled_actor_user = false;
			for (PhysXBody3D *body : shape->users_bodies) {
				if (body->actor == nullptr) {
					continue;
				}
				for (const PhysXShapeAttachment &attachment : body->shapes) {
					if (attachment.shape == shape && !attachment.disabled) {
						has_enabled_actor_user = true;
						break;
					}
				}
				if (has_enabled_actor_user) {
					break;
				}
			}
			if (!has_enabled_actor_user) {
				for (PhysXArea3D *area : shape->users_areas) {
					if (area->actor == nullptr) {
						continue;
					}
					for (const PhysXShapeAttachment &attachment : area->shapes) {
						if (attachment.shape == shape && !attachment.disabled) {
							has_enabled_actor_user = true;
							break;
						}
					}
					if (has_enabled_actor_user) {
						break;
					}
				}
			}
			if (has_enabled_actor_user) {
				build_shape_geometry(shape);
			}
		}

		for (PhysXBody3D *body : shape->users_bodies) {
			if (body->actor == nullptr) {
				continue;
			}
			bool mass_properties_dirty = false;
			for (int i = 0; i < body->shapes.size(); i++) {
				PhysXShapeAttachment &attachment = body->shapes.write[i];
				if (attachment.shape == shape && attachment.geometry_generation != shape->geometry_generation) {
					mass_properties_dirty |= !attachment.disabled && (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR);
					attach_shape_to_actor(body, i);
				}
			}
			if (mass_properties_dirty) {
				reset_body_mass_properties(body);
			}
		}

		for (PhysXArea3D *area : shape->users_areas) {
			if (area->actor == nullptr) {
				continue;
			}
			for (int i = 0; i < area->shapes.size(); i++) {
				PhysXShapeAttachment &attachment = area->shapes.write[i];
				if (attachment.shape == shape && attachment.geometry_generation != shape->geometry_generation) {
					attach_shape_to_actor(area, i);
				}
			}
		}
	}
}

void PhysXPhysicsServer3D::commit_pending_transforms(PhysXSpace3D *p_space) {
	// The bodies stay pending: the next step moves them from their last simulated transform, so that
	// they push other bodies with the right velocity.
	for (PhysXBody3D *body : p_space->pending_kinematics) {
		if (!body->transform_committed) {
			body->actor->setGlobalPose(to_px(body->transform));
			body->transform_committed = true;
		}
	}
}

RID PhysXPhysicsServer3D::world_boundary_shape_create() {
	PhysXShape3D *shape = memnew(PhysXShape3D);
	shape->type = PS3DE::SHAPE_WORLD_BOUNDARY;
	shape->data = Plane(0, 1, 0, 0);
	const RID shape_rid = shape_owner.make_rid(shape);
	shape->rid = shape_rid;
	return shape_rid;
}

RID PhysXPhysicsServer3D::separation_ray_shape_create() {
	PhysXShape3D *shape = memnew(PhysXShape3D);
	shape->type = PS3DE::SHAPE_SEPARATION_RAY;
	Dictionary data;
	data["length"] = 0.05f;
	data["slide_on_slope"] = true;
	shape->data = data;
	const RID shape_rid = shape_owner.make_rid(shape);
	shape->rid = shape_rid;
	return shape_rid;
}

RID PhysXPhysicsServer3D::sphere_shape_create() {
	PhysXShape3D *shape = memnew(PhysXShape3D);
	shape->type = PS3DE::SHAPE_SPHERE;
	shape->data = 0.5f;
	const RID shape_rid = shape_owner.make_rid(shape);
	shape->rid = shape_rid;
	return shape_rid;
}

RID PhysXPhysicsServer3D::box_shape_create() {
	PhysXShape3D *shape = memnew(PhysXShape3D);
	shape->type = PS3DE::SHAPE_BOX;
	shape->data = Vector3(0.5f, 0.5f, 0.5f);
	const RID shape_rid = shape_owner.make_rid(shape);
	shape->rid = shape_rid;
	return shape_rid;
}

RID PhysXPhysicsServer3D::capsule_shape_create() {
	PhysXShape3D *shape = memnew(PhysXShape3D);
	shape->type = PS3DE::SHAPE_CAPSULE;
	Dictionary data;
	data["height"] = 1.0f;
	data["radius"] = 0.5f;
	shape->data = data;
	const RID shape_rid = shape_owner.make_rid(shape);
	shape->rid = shape_rid;
	return shape_rid;
}

RID PhysXPhysicsServer3D::cylinder_shape_create() {
	PhysXShape3D *shape = memnew(PhysXShape3D);
	shape->type = PS3DE::SHAPE_CYLINDER;
	Dictionary data;
	data["height"] = 1.0f;
	data["radius"] = 0.5f;
	shape->data = data;
	const RID shape_rid = shape_owner.make_rid(shape);
	shape->rid = shape_rid;
	return shape_rid;
}

RID PhysXPhysicsServer3D::convex_polygon_shape_create() {
	PhysXShape3D *shape = memnew(PhysXShape3D);
	shape->type = PS3DE::SHAPE_CONVEX_POLYGON;
	shape->data = PackedVector3Array();
	const RID shape_rid = shape_owner.make_rid(shape);
	shape->rid = shape_rid;
	return shape_rid;
}

RID PhysXPhysicsServer3D::concave_polygon_shape_create() {
	PhysXShape3D *shape = memnew(PhysXShape3D);
	shape->type = PS3DE::SHAPE_CONCAVE_POLYGON;
	Dictionary data;
	data["faces"] = PackedVector3Array();
	data["backface_collision"] = true;
	shape->data = data;
	const RID shape_rid = shape_owner.make_rid(shape);
	shape->rid = shape_rid;
	return shape_rid;
}

RID PhysXPhysicsServer3D::heightmap_shape_create() {
	PhysXShape3D *shape = memnew(PhysXShape3D);
	shape->type = PS3DE::SHAPE_HEIGHTMAP;
	Dictionary data;
	data["width"] = 0;
	data["depth"] = 0;
	data["heights"] = PackedFloat32Array();
	data["min_height"] = 0.0f;
	data["max_height"] = 0.0f;
	shape->data = data;
	const RID shape_rid = shape_owner.make_rid(shape);
	shape->rid = shape_rid;
	return shape_rid;
}

RID PhysXPhysicsServer3D::custom_shape_create() {
	PhysXShape3D *shape = memnew(PhysXShape3D);
	shape->type = PS3DE::SHAPE_CUSTOM;
	const RID shape_rid = shape_owner.make_rid(shape);
	shape->rid = shape_rid;
	return shape_rid;
}

void PhysXPhysicsServer3D::shape_set_data(RID p_shape, const Variant &p_data) {
	PhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	if (shape->data == p_data) {
		return;
	}
	shape->data = p_data;
	shape->dirty = true;
	dirty_shapes.insert(shape);
	for (PhysXBody3D *body : shape->users_bodies) {
		body->total_environment_valid = false;
	}
	for (PhysXArea3D *area : shape->users_areas) {
		invalidate_space_environment(area->space);
	}
}

void PhysXPhysicsServer3D::shape_set_custom_solver_bias(RID p_shape, real_t p_bias) {
	PhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	shape->custom_solver_bias = p_bias;
}

PS3DE::ShapeType PhysXPhysicsServer3D::shape_get_type(RID p_shape) const {
	const PhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL_V(shape, PS3DE::SHAPE_SPHERE);
	return shape->type;
}

Variant PhysXPhysicsServer3D::shape_get_data(RID p_shape) const {
	const PhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL_V(shape, Variant());
	return shape->data;
}

void PhysXPhysicsServer3D::shape_set_margin(RID p_shape, real_t p_margin) {
	PhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	if (shape->margin == p_margin) {
		return;
	}
	shape->margin = p_margin;
	shape->dirty = true;
	dirty_shapes.insert(shape);
	for (PhysXBody3D *body : shape->users_bodies) {
		body->total_environment_valid = false;
	}
	for (PhysXArea3D *area : shape->users_areas) {
		invalidate_space_environment(area->space);
	}
}

real_t PhysXPhysicsServer3D::shape_get_margin(RID p_shape) const {
	const PhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL_V(shape, 0.0);
	return shape->margin;
}

real_t PhysXPhysicsServer3D::shape_get_custom_solver_bias(RID p_shape) const {
	const PhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL_V(shape, 0.0);
	return shape->custom_solver_bias;
}

Vector3 PhysXPhysicsServer3D::get_area_gravity(const PhysXArea3D *p_area, const Vector3 &p_position) const {
	if (!p_area->gravity_is_point) {
		return p_area->gravity_vector * p_area->gravity;
	}
	const Vector3 offset = p_area->transform.xform(p_area->gravity_vector) - p_position;
	const real_t distance_squared = offset.length_squared();
	if (distance_squared <= CMP_EPSILON * CMP_EPSILON) {
		return Vector3();
	}
	real_t strength = p_area->gravity;
	if (p_area->gravity_point_unit_distance > 0.0) {
		strength *= p_area->gravity_point_unit_distance * p_area->gravity_point_unit_distance / distance_squared;
	}
	return offset / Math::sqrt(distance_squared) * strength;
}

// Gravity applied by the scene itself. Point gravity depends on the position, so it is applied per body.
Vector3 PhysXPhysicsServer3D::get_space_gravity(PhysXSpace3D *p_space) const {
	const PhysXArea3D *area = p_space != nullptr ? p_space->default_area : nullptr;
	return area != nullptr && !area->gravity_is_point ? get_area_gravity(area, Vector3()) : Vector3();
}

void PhysXPhysicsServer3D::update_space_gravity(PhysXSpace3D *p_space) {
	if (p_space != nullptr && p_space->scene != nullptr) {
		p_space->scene->setGravity(to_px(get_space_gravity(p_space)));
	}
}

void PhysXPhysicsServer3D::invalidate_space_environment(PhysXSpace3D *p_space) {
	if (p_space == nullptr) {
		return;
	}
	for (PhysXBody3D *body : p_space->bodies) {
		body->total_environment_valid = false;
	}
}

void PhysXPhysicsServer3D::ensure_space_scene(PhysXSpace3D *p_space) {
	if (p_space == nullptr || p_space->scene != nullptr || dispatcher == nullptr) {
		return;
	}
	physx::PxSceneDesc scene_desc(physx_get_physics()->getTolerancesScale());
	scene_desc.gravity = to_px(get_space_gravity(p_space));
	scene_desc.cpuDispatcher = dispatcher;
	scene_desc.filterShader = &physx_filter_shader;
	scene_desc.filterCallback = filter_callback;
	scene_desc.simulationEventCallback = event_callback;
	scene_desc.solverType = physx::PxSolverType::eTGS;
	scene_desc.contactModifyCallback = contact_modify_callback;
	scene_desc.ccdContactModifyCallback = contact_modify_callback;
	// Kinematic bodies can report contacts with other kinematic and static bodies.
	scene_desc.kineKineFilteringMode = physx::PxPairFilteringMode::eKEEP;
	scene_desc.staticKineFilteringMode = physx::PxPairFilteringMode::eKEEP;
	// Bodies opt in to continuous collision detection, but the scene has to support it from the start.
	scene_desc.flags |= physx::PxSceneFlag::eENABLE_CCD | physx::PxSceneFlag::eENABLE_ACTIVE_ACTORS;
	// Bounce as soon as bodies touch at a moderate speed. The default ignores impacts below 2 m/s.
	scene_desc.bounceThresholdVelocity = 1.0f;
	if (PhysXProjectSettings::contact_recycle_radius > 0.0f) {
		// PhysX 5.x has no contact correlation distance; the closest scene-level control is the
		// friction correlation distance, which sets how far friction anchors are recycled between steps.
		scene_desc.frictionCorrelationDistance = (physx::PxReal)PhysXProjectSettings::contact_recycle_radius;
	}
	if (PhysXProjectSettings::enable_gpu_dynamics) {
		physx::PxCudaContextManager *cuda_ctx = physx_get_cuda_context_manager();
		if (cuda_ctx != nullptr) {
			scene_desc.cudaContextManager = cuda_ctx;
			scene_desc.flags |= physx::PxSceneFlag::eENABLE_GPU_DYNAMICS;
		} else {
			// PhysX rejects eENABLE_GPU_DYNAMICS without a CUDA context manager, and createScene()
			// then fails and leaves the space without a scene. Without a CUDA build (physx_gpu=yes)
			// or a usable GPU, run on the CPU and say so once.
			WARN_PRINT_ONCE("PhysX GPU dynamics (physics/physx_3d/enable_gpu_dynamics) is not available in this build (needs a physx_gpu=yes build and a CUDA-capable GPU). Falling back to CPU dynamics.");
		}
	}
	p_space->scene = physx_get_physics()->createScene(scene_desc);
	ERR_FAIL_NULL(p_space->scene);
	if (physx_get_pvd() != nullptr) {
		physx::PxPvdSceneClient *pvd_client = p_space->scene->getScenePvdClient();
		if (pvd_client != nullptr) {
			pvd_client->setScenePvdFlag(physx::PxPvdSceneFlag::eTRANSMIT_CONSTRAINTS, true);
			pvd_client->setScenePvdFlag(physx::PxPvdSceneFlag::eTRANSMIT_CONTACTS, true);
			pvd_client->setScenePvdFlag(physx::PxPvdSceneFlag::eTRANSMIT_SCENEQUERIES, true);
		}
	}
	scene_to_space[p_space->scene] = p_space;

	// Actors may already have been requested for this space before the scene existed.
	Vector<PhysXBody3D *> bodies;
	for (PhysXBody3D *body : p_space->bodies) {
		bodies.push_back(body);
	}
	for (PhysXBody3D *body : bodies) {
		ensure_body_actor(body);
	}
	Vector<PhysXArea3D *> areas;
	for (PhysXArea3D *area : p_space->areas) {
		areas.push_back(area);
	}
	for (PhysXArea3D *area : areas) {
		ensure_area_actor(area);
	}
}

RID PhysXPhysicsServer3D::space_create() {
	PhysXSpace3D *space = memnew(PhysXSpace3D);
	const RID rid = space_owner.make_rid(space);
	space->rid = rid;
	all_spaces.insert(space);

	space->params[PS3DE::SPACE_PARAM_CONTACT_RECYCLE_RADIUS] = GLOBAL_GET("physics/3d/solver/contact_recycle_radius");
	space->params[PS3DE::SPACE_PARAM_CONTACT_MAX_SEPARATION] = GLOBAL_GET("physics/3d/solver/contact_max_separation");
	space->params[PS3DE::SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION] = GLOBAL_GET("physics/3d/solver/contact_max_allowed_penetration");
	space->params[PS3DE::SPACE_PARAM_CONTACT_DEFAULT_BIAS] = GLOBAL_GET("physics/3d/solver/default_contact_bias");
	space->params[PS3DE::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD] = GLOBAL_GET("physics/3d/sleep_threshold_linear");
	space->params[PS3DE::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD] = GLOBAL_GET("physics/3d/sleep_threshold_angular");
	space->params[PS3DE::SPACE_PARAM_BODY_TIME_TO_SLEEP] = GLOBAL_GET("physics/3d/time_before_sleep");
	space->params[PS3DE::SPACE_PARAM_SOLVER_ITERATIONS] = GLOBAL_GET("physics/3d/solver/solver_iterations");

	const RID default_area_rid = area_create();
	PhysXArea3D *default_area = area_owner.get_or_null(default_area_rid);
	ERR_FAIL_NULL_V(default_area, RID());
	space->default_area = default_area;
	default_area->space = space;
	space->areas.insert(default_area);

	ensure_space_scene(space);
	update_space_gravity(space);
	return rid;
}

void PhysXPhysicsServer3D::space_set_active(RID p_space, bool p_active) {
	PhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL(space);
	space->active = p_active;
	if (p_active) {
		active_spaces.insert(space);
		ensure_space_scene(space);
	} else {
		active_spaces.erase(space);
	}
}

bool PhysXPhysicsServer3D::space_is_active(RID p_space) const {
	const PhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, false);
	return space->active;
}

void PhysXPhysicsServer3D::space_set_param(RID p_space, PS3DE::SpaceParameter p_param, real_t p_value) {
	PhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL(space);
	space->params[p_param] = p_value;
	if (p_param == PS3DE::SPACE_PARAM_BODY_LINEAR_VELOCITY_SLEEP_THRESHOLD ||
			p_param == PS3DE::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD ||
			p_param == PS3DE::SPACE_PARAM_BODY_TIME_TO_SLEEP) {
		for (PhysXBody3D *body : space->bodies) {
			apply_body_sleep_threshold(body);
		}
	}
	if (p_param == PS3DE::SPACE_PARAM_SOLVER_ITERATIONS) {
		for (PhysXBody3D *body : space->bodies) {
			if (body->actor != nullptr && body->mode != PS3DE::BODY_MODE_STATIC) {
				physx_apply_solver_iterations(static_cast<physx::PxRigidDynamic *>(body->actor), body, space);
			}
		}
	}
	if (p_param == PS3DE::SPACE_PARAM_CONTACT_MAX_SEPARATION || p_param == PS3DE::SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION) {
		for (PhysXBody3D *body : space->bodies) {
			for (const PhysXShapeAttachment &attachment : body->shapes) {
				if (attachment.px_shape != nullptr) {
					physx_apply_contact_offsets(attachment.px_shape, space);
				}
			}
		}
	}
	// Contact recycle radius and default bias have no PhysX equivalent; they are stored only.
}

real_t PhysXPhysicsServer3D::space_get_param(RID p_space, PS3DE::SpaceParameter p_param) const {
	const PhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, 0.0);
	return map_get_or(space->params, p_param, real_t(0.0));
}

PhysicsDirectSpaceState3D *PhysXPhysicsServer3D::space_get_direct_state(RID p_space) {
	PhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, nullptr);
	if (space->direct_state == nullptr) {
		space->direct_state = memnew(PhysXDirectSpaceState3D(this, space));
	}
	return space->direct_state;
}

void PhysXPhysicsServer3D::space_set_debug_contacts(RID p_space, int p_max_contacts) {
	PhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL(space);
	space->debug_max_contacts = p_max_contacts;
	if (space->scene != nullptr) {
		for (PhysXBody3D *body : space->bodies) {
			if (body->actor != nullptr) {
				space->scene->resetFiltering(*body->actor);
			}
		}
	}
}

Vector<Vector3> PhysXPhysicsServer3D::space_get_contacts(RID p_space) const {
	PhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, Vector<Vector3>());
	// The stepping thread publishes the contacts of the last step through this mutex.
	MutexLock lock(space->debug_contacts_mutex);
	return space->debug_contacts;
}

int PhysXPhysicsServer3D::space_get_contact_count(RID p_space) const {
	PhysXSpace3D *space = space_owner.get_or_null(p_space);
	ERR_FAIL_NULL_V(space, 0);
	MutexLock lock(space->debug_contacts_mutex);
	return space->debug_contacts.size();
}

RID PhysXPhysicsServer3D::area_create() {
	PhysXArea3D *area = memnew(PhysXArea3D);
	const RID rid = area_owner.make_rid(area);
	area->rid = rid;
	return rid;
}

void PhysXPhysicsServer3D::area_set_space(RID p_area, RID p_space) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	if (area->space != nullptr) {
		PhysXSpace3D *old_space = area->space;
		remove_area_actor(area);
		old_space->areas.erase(area);
		invalidate_space_environment(old_space);
	}
	area->space = space_owner.get_or_null(p_space);
	if (area->space != nullptr) {
		area->space->areas.insert(area);
		ensure_area_actor(area);
		invalidate_space_environment(area->space);
	}
}

RID PhysXPhysicsServer3D::area_get_space(RID p_area) const {
	const PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, RID());
	return area->space != nullptr ? area->space->rid : RID();
}

void PhysXPhysicsServer3D::area_add_shape(RID p_area, RID p_shape, const Transform3D &p_transform, bool p_disabled) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	PhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	PhysXShapeAttachment attachment;
	attachment.shape = shape;
	attachment.transform = p_transform;
	attachment.disabled = p_disabled;
	area->shapes.push_back(attachment);
	shape->users_areas.insert(area);
	if (area->actor != nullptr) {
		attach_shape_to_actor(area, area->shapes.size() - 1);
	}
	invalidate_space_environment(area->space);
}

void PhysXPhysicsServer3D::area_set_shape(RID p_area, int p_shape_idx, RID p_shape) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	ERR_FAIL_INDEX(p_shape_idx, area->shapes.size());
	PhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	PhysXShape3D *old_shape = area->shapes[p_shape_idx].shape;
	if (old_shape != nullptr && old_shape != shape) {
		bool still_used = false;
		for (int i = 0; i < area->shapes.size(); i++) {
			if (i != p_shape_idx && area->shapes.write[i].shape == old_shape) {
				still_used = true;
			}
		}
		if (!still_used) {
			old_shape->users_areas.erase(area);
		}
	}
	area->shapes.write[p_shape_idx].shape = shape;
	shape->users_areas.insert(area);
	if (area->actor != nullptr) {
		attach_shape_to_actor(area, p_shape_idx);
	}
	invalidate_space_environment(area->space);
}

void PhysXPhysicsServer3D::area_set_shape_transform(RID p_area, int p_shape_idx, const Transform3D &p_transform) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	ERR_FAIL_INDEX(p_shape_idx, area->shapes.size());
	area->shapes.write[p_shape_idx].transform = p_transform;
	if (area->actor != nullptr && area->shapes[p_shape_idx].shape != nullptr) {
		attach_shape_to_actor(area, p_shape_idx);
	}
	invalidate_space_environment(area->space);
}

int PhysXPhysicsServer3D::area_get_shape_count(RID p_area) const {
	const PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, 0);
	return area->shapes.size();
}

RID PhysXPhysicsServer3D::area_get_shape(RID p_area, int p_shape_idx) const {
	const PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, RID());
	ERR_FAIL_INDEX_V(p_shape_idx, area->shapes.size(), RID());
	PhysXShape3D *shape = area->shapes[p_shape_idx].shape;
	return shape != nullptr ? shape->rid : RID();
}

Transform3D PhysXPhysicsServer3D::area_get_shape_transform(RID p_area, int p_shape_idx) const {
	const PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, Transform3D());
	ERR_FAIL_INDEX_V(p_shape_idx, area->shapes.size(), Transform3D());
	return area->shapes[p_shape_idx].transform;
}

void PhysXPhysicsServer3D::area_remove_shape(RID p_area, int p_shape_idx) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	ERR_FAIL_INDEX(p_shape_idx, area->shapes.size());
	invalidate_area_overlaps(area, -1, true);
	PhysXShapeAttachment &attachment = area->shapes.write[p_shape_idx];
	if (attachment.px_shape != nullptr) {
		if (area->actor != nullptr) {
			area->actor->detachShape(*attachment.px_shape);
		}
		attachment.px_shape->release();
		attachment.px_shape = nullptr;
	}
	if (attachment.shape != nullptr) {
		bool still_used = false;
		for (int i = 0; i < area->shapes.size(); i++) {
			if (i != p_shape_idx && area->shapes.write[i].shape == attachment.shape) {
				still_used = true;
			}
		}
		if (!still_used) {
			attachment.shape->users_areas.erase(area);
		}
	}
	area->shapes.remove_at(p_shape_idx);
	invalidate_space_environment(area->space);
}

void PhysXPhysicsServer3D::area_clear_shapes(RID p_area) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	while (!area->shapes.is_empty()) {
		area_remove_shape(p_area, 0);
	}
}

void PhysXPhysicsServer3D::area_set_shape_disabled(RID p_area, int p_shape_idx, bool p_disabled) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	ERR_FAIL_INDEX(p_shape_idx, area->shapes.size());
	area->shapes.write[p_shape_idx].disabled = p_disabled;
	if (area->actor != nullptr) {
		attach_shape_to_actor(area, p_shape_idx);
	}
	invalidate_space_environment(area->space);
}

void PhysXPhysicsServer3D::area_attach_object_instance_id(RID p_area, ObjectID p_id) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->instance_id = p_id;
}

ObjectID PhysXPhysicsServer3D::area_get_object_instance_id(RID p_area) const {
	const PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, ObjectID());
	return area->instance_id;
}

void PhysXPhysicsServer3D::area_set_param(RID p_area, PS3DE::AreaParameter p_param, const Variant &p_value) {
	PhysXArea3D *area = area_owner.get_or_null(resolve_area_rid(p_area));
	ERR_FAIL_NULL(area);
	switch (p_param) {
		case PS3DE::AREA_PARAM_GRAVITY_OVERRIDE_MODE: {
			area->gravity_override_mode = p_value;
		} break;
		case PS3DE::AREA_PARAM_GRAVITY: {
			area->gravity = p_value;
		} break;
		case PS3DE::AREA_PARAM_GRAVITY_VECTOR: {
			area->gravity_vector = p_value;
		} break;
		case PS3DE::AREA_PARAM_GRAVITY_IS_POINT: {
			area->gravity_is_point = p_value;
		} break;
		case PS3DE::AREA_PARAM_GRAVITY_POINT_UNIT_DISTANCE: {
			area->gravity_point_unit_distance = p_value;
		} break;
		case PS3DE::AREA_PARAM_LINEAR_DAMP_OVERRIDE_MODE: {
			area->linear_damp_override_mode = p_value;
		} break;
		case PS3DE::AREA_PARAM_LINEAR_DAMP: {
			area->linear_damp = p_value;
		} break;
		case PS3DE::AREA_PARAM_ANGULAR_DAMP_OVERRIDE_MODE: {
			area->angular_damp_override_mode = p_value;
		} break;
		case PS3DE::AREA_PARAM_ANGULAR_DAMP: {
			area->angular_damp = p_value;
		} break;
		case PS3DE::AREA_PARAM_PRIORITY: {
			area->priority = p_value;
		} break;
		case PS3DE::AREA_PARAM_WIND_FORCE_MAGNITUDE: {
			area->wind.force_magnitude = p_value;
		} break;
		case PS3DE::AREA_PARAM_WIND_SOURCE: {
			area->wind.source = p_value;
		} break;
		case PS3DE::AREA_PARAM_WIND_DIRECTION: {
			area->wind.direction = p_value;
		} break;
		case PS3DE::AREA_PARAM_WIND_ATTENUATION_FACTOR: {
			area->wind.attenuation_factor = p_value;
		} break;
	}
	if (area->space != nullptr && area->space->default_area == area) {
		update_space_gravity(area->space);
	}
	invalidate_space_environment(area->space);
}

void PhysXPhysicsServer3D::area_set_transform(RID p_area, const Transform3D &p_transform) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->transform = p_transform;
	const Vector3 new_scale = physx_abs_scale(p_transform.basis);
	if (!new_scale.is_equal_approx(area->world_scale)) {
		area->world_scale = new_scale;
		if (area->actor != nullptr) {
			for (int i = 0; i < area->shapes.size(); i++) {
				attach_shape_to_actor(area, i);
			}
		}
	}
	if (area->actor != nullptr) {
		area->actor->setGlobalPose(to_px(p_transform));
	}
	if (area->space != nullptr && area->space->default_area == area) {
		update_space_gravity(area->space);
	}
	invalidate_space_environment(area->space);
}

Variant PhysXPhysicsServer3D::area_get_param(RID p_area, PS3DE::AreaParameter p_param) const {
	const PhysXArea3D *area = area_owner.get_or_null(resolve_area_rid(p_area));
	ERR_FAIL_NULL_V(area, Variant());
	switch (p_param) {
		case PS3DE::AREA_PARAM_GRAVITY_OVERRIDE_MODE: {
			return area->gravity_override_mode;
		}
		case PS3DE::AREA_PARAM_GRAVITY: {
			return area->gravity;
		}
		case PS3DE::AREA_PARAM_GRAVITY_VECTOR: {
			return area->gravity_vector;
		}
		case PS3DE::AREA_PARAM_GRAVITY_IS_POINT: {
			return area->gravity_is_point;
		}
		case PS3DE::AREA_PARAM_GRAVITY_POINT_UNIT_DISTANCE: {
			return area->gravity_point_unit_distance;
		}
		case PS3DE::AREA_PARAM_LINEAR_DAMP_OVERRIDE_MODE: {
			return area->linear_damp_override_mode;
		}
		case PS3DE::AREA_PARAM_LINEAR_DAMP: {
			return area->linear_damp;
		}
		case PS3DE::AREA_PARAM_ANGULAR_DAMP_OVERRIDE_MODE: {
			return area->angular_damp_override_mode;
		}
		case PS3DE::AREA_PARAM_ANGULAR_DAMP: {
			return area->angular_damp;
		}
		case PS3DE::AREA_PARAM_PRIORITY: {
			return area->priority;
		}
		case PS3DE::AREA_PARAM_WIND_FORCE_MAGNITUDE: {
			return area->wind.force_magnitude;
		}
		case PS3DE::AREA_PARAM_WIND_SOURCE: {
			return area->wind.source;
		}
		case PS3DE::AREA_PARAM_WIND_DIRECTION: {
			return area->wind.direction;
		}
		case PS3DE::AREA_PARAM_WIND_ATTENUATION_FACTOR: {
			return area->wind.attenuation_factor;
		}
	}
	return Variant();
}

Transform3D PhysXPhysicsServer3D::area_get_transform(RID p_area) const {
	const PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, Transform3D());
	return area->transform;
}

void PhysXPhysicsServer3D::area_set_collision_layer(RID p_area, uint32_t p_layer) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->collision_layer = p_layer;
	apply_area_filter_data(area);
	invalidate_space_environment(area->space);
}

uint32_t PhysXPhysicsServer3D::area_get_collision_layer(RID p_area) const {
	const PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, 0);
	return area->collision_layer;
}

void PhysXPhysicsServer3D::area_set_collision_mask(RID p_area, uint32_t p_mask) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->collision_mask = p_mask;
	apply_area_filter_data(area);
	invalidate_space_environment(area->space);
}

uint32_t PhysXPhysicsServer3D::area_get_collision_mask(RID p_area) const {
	const PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL_V(area, 0);
	return area->collision_mask;
}

void PhysXPhysicsServer3D::area_set_monitorable(RID p_area, bool p_monitorable) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	// Monitorable controls whether other areas can observe this area; it does not
	// disable this area's own body/area monitoring or invalidate its overlap cache.
	area->monitorable = p_monitorable;
}

void PhysXPhysicsServer3D::area_set_monitor_callback(RID p_area, const Callable &p_callback) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->monitor_callback = p_callback;
	// Nothing was delivered to the old callback and a new one does not see the pairs that already
	// exist, so the body overlaps are dropped and the next step reports the ones that are inside.
	drop_area_reports(area, false);
	area->seed_pending = p_callback.is_valid();
}

void PhysXPhysicsServer3D::area_set_area_monitor_callback(RID p_area, const Callable &p_callback) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->area_monitor_callback = p_callback;
	// Area overlaps are polled after every step, so the next step reports what overlaps again.
	drop_area_reports(area, true);
}

void PhysXPhysicsServer3D::area_set_ray_pickable(RID p_area, bool p_enable) {
	PhysXArea3D *area = area_owner.get_or_null(p_area);
	ERR_FAIL_NULL(area);
	area->ray_pickable = p_enable;
}

RID PhysXPhysicsServer3D::body_create() {
	PhysXBody3D *body = memnew(PhysXBody3D);
	const RID rid = body_owner.make_rid(body);
	body->rid = rid;
	return rid;
}

void PhysXPhysicsServer3D::body_set_space(RID p_body, RID p_space) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	if (body->space != nullptr) {
		remove_body_actor(body);
		body->space->bodies.erase(body);
	}
	body->space = space_owner.get_or_null(p_space);
	if (body->space != nullptr) {
		body->space->bodies.insert(body);
		ensure_body_actor(body);
	}
	body->total_environment_valid = false;
}

RID PhysXPhysicsServer3D::body_get_space(RID p_body) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, RID());
	return body->space != nullptr ? body->space->rid : RID();
}

void PhysXPhysicsServer3D::body_set_mode(RID p_body, PS3DE::BodyMode p_mode) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	if (body->mode == p_mode) {
		return;
	}
	const bool had_actor = body->actor != nullptr;
	if (had_actor) {
		// The PhysX actor class is fixed at creation, so changing modes recreates the actor.
		remove_body_actor(body);
	}
	const bool was_dynamic = body->is_dynamic();
	body->mode = p_mode;
	if (was_dynamic && !body->is_dynamic()) {
		// The velocities of a body that is no longer simulated must not become constant velocities.
		body->linear_velocity = Vector3();
		body->angular_velocity = Vector3();
	}
	if (had_actor) {
		ensure_body_actor(body);
	}
	body->total_environment_valid = false;
}

PS3DE::BodyMode PhysXPhysicsServer3D::body_get_mode(RID p_body) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, PS3DE::BODY_MODE_STATIC);
	return body->mode;
}

void PhysXPhysicsServer3D::body_add_shape(RID p_body, RID p_shape, const Transform3D &p_transform, bool p_disabled) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	PhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	PhysXShapeAttachment attachment;
	attachment.shape = shape;
	attachment.transform = p_transform;
	attachment.disabled = p_disabled;
	body->shapes.push_back(attachment);
	shape->users_bodies.insert(body);
	if (body->actor != nullptr) {
		attach_shape_to_actor(body, body->shapes.size() - 1);
		if (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR) {
			reset_body_mass_properties(body);
		}
	}
	body->total_environment_valid = false;
}

void PhysXPhysicsServer3D::body_set_shape(RID p_body, int p_shape_idx, RID p_shape) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	ERR_FAIL_INDEX(p_shape_idx, body->shapes.size());
	PhysXShape3D *shape = shape_owner.get_or_null(p_shape);
	ERR_FAIL_NULL(shape);
	PhysXShape3D *old_shape = body->shapes[p_shape_idx].shape;
	if (old_shape != nullptr && old_shape != shape) {
		bool still_used = false;
		for (int i = 0; i < body->shapes.size(); i++) {
			if (i != p_shape_idx && body->shapes.write[i].shape == old_shape) {
				still_used = true;
			}
		}
		if (!still_used) {
			old_shape->users_bodies.erase(body);
		}
	}
	body->shapes.write[p_shape_idx].shape = shape;
	shape->users_bodies.insert(body);
	if (body->actor != nullptr) {
		attach_shape_to_actor(body, p_shape_idx);
		if (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR) {
			reset_body_mass_properties(body);
		}
	}
	body->total_environment_valid = false;
}

void PhysXPhysicsServer3D::body_set_shape_transform(RID p_body, int p_shape_idx, const Transform3D &p_transform) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	ERR_FAIL_INDEX(p_shape_idx, body->shapes.size());
	body->shapes.write[p_shape_idx].transform = p_transform;
	if (body->actor != nullptr && body->shapes[p_shape_idx].shape != nullptr) {
		attach_shape_to_actor(body, p_shape_idx);
		if (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR) {
			reset_body_mass_properties(body);
		}
	}
	body->total_environment_valid = false;
}

int PhysXPhysicsServer3D::body_get_shape_count(RID p_body) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->shapes.size();
}

RID PhysXPhysicsServer3D::body_get_shape(RID p_body, int p_shape_idx) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, RID());
	ERR_FAIL_INDEX_V(p_shape_idx, body->shapes.size(), RID());
	PhysXShape3D *shape = body->shapes[p_shape_idx].shape;
	return shape != nullptr ? shape->rid : RID();
}

Transform3D PhysXPhysicsServer3D::body_get_shape_transform(RID p_body, int p_shape_idx) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Transform3D());
	ERR_FAIL_INDEX_V(p_shape_idx, body->shapes.size(), Transform3D());
	return body->shapes[p_shape_idx].transform;
}

void PhysXPhysicsServer3D::body_remove_shape(RID p_body, int p_shape_idx) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	ERR_FAIL_INDEX(p_shape_idx, body->shapes.size());
	// Every later index shifts, so all recorded overlaps of the body are dropped and rebuilt by the
	// reseed of the next step instead of keeping an index that now names another shape.
	invalidate_body_overlaps(body, -1, true);
	PhysXShapeAttachment &attachment = body->shapes.write[p_shape_idx];
	if (attachment.px_shape != nullptr) {
		if (body->actor != nullptr) {
			body->actor->detachShape(*attachment.px_shape);
		}
		attachment.px_shape->release();
		attachment.px_shape = nullptr;
	}
	if (attachment.shape != nullptr) {
		bool still_used = false;
		for (int i = 0; i < body->shapes.size(); i++) {
			if (i != p_shape_idx && body->shapes.write[i].shape == attachment.shape) {
				still_used = true;
			}
		}
		if (!still_used) {
			attachment.shape->users_bodies.erase(body);
		}
	}
	body->shapes.remove_at(p_shape_idx);
	if (body->actor != nullptr && (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR)) {
		reset_body_mass_properties(body);
	}
	body->total_environment_valid = false;
}

void PhysXPhysicsServer3D::body_clear_shapes(RID p_body) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	while (!body->shapes.is_empty()) {
		body_remove_shape(p_body, 0);
	}
}

void PhysXPhysicsServer3D::body_set_shape_disabled(RID p_body, int p_shape_idx, bool p_disabled) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	ERR_FAIL_INDEX(p_shape_idx, body->shapes.size());
	body->shapes.write[p_shape_idx].disabled = p_disabled;
	if (body->actor != nullptr) {
		attach_shape_to_actor(body, p_shape_idx);
		if (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR) {
			reset_body_mass_properties(body);
		}
	}
	body->total_environment_valid = false;
}

void PhysXPhysicsServer3D::body_attach_object_instance_id(RID p_body, ObjectID p_id) {
	// SoftBody3D passes its soft-body RID here (the GodotPhysics backend shares one owner).
	if (PhysXBody3D *body = body_owner.get_or_null(p_body)) {
		body->instance_id = p_id;
		return;
	}
	if (PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body)) {
		soft_body->instance_id = p_id;
		return;
	}
	ERR_FAIL_MSG("body_attach_object_instance_id called with an invalid body RID.");
}

ObjectID PhysXPhysicsServer3D::body_get_object_instance_id(RID p_body) const {
	if (const PhysXBody3D *body = body_owner.get_or_null(p_body)) {
		return body->instance_id;
	}
	if (const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body)) {
		return soft_body->instance_id;
	}
	ERR_FAIL_V_MSG(ObjectID(), "body_get_object_instance_id called with an invalid body RID.");
}

void PhysXPhysicsServer3D::body_set_enable_continuous_collision_detection(RID p_body, bool p_enable) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->continuous_cd = p_enable;
	if (body->actor != nullptr && (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR)) {
		static_cast<physx::PxRigidDynamic *>(body->actor)->setRigidBodyFlag(physx::PxRigidBodyFlag::eENABLE_CCD, p_enable);
	}
}

bool PhysXPhysicsServer3D::body_is_continuous_collision_detection_enabled(RID p_body) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	return body->continuous_cd;
}

void PhysXPhysicsServer3D::body_set_collision_layer(RID p_body, uint32_t p_layer) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->collision_layer = p_layer;
	apply_body_filter_data(body);
}

uint32_t PhysXPhysicsServer3D::body_get_collision_layer(RID p_body) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->collision_layer;
}

void PhysXPhysicsServer3D::body_set_collision_mask(RID p_body, uint32_t p_mask) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->collision_mask = p_mask;
	apply_body_filter_data(body);
}

uint32_t PhysXPhysicsServer3D::body_get_collision_mask(RID p_body) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->collision_mask;
}

void PhysXPhysicsServer3D::body_set_collision_priority(RID p_body, real_t p_priority) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	// Only used by body_test_motion(). The solver of PhysX has no equivalent.
	body->collision_priority = p_priority;
}

real_t PhysXPhysicsServer3D::body_get_collision_priority(RID p_body) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->collision_priority;
}

void PhysXPhysicsServer3D::body_set_user_flags(RID p_body, uint32_t p_flags) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->user_flags = p_flags;
}

uint32_t PhysXPhysicsServer3D::body_get_user_flags(RID p_body) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->user_flags;
}

void PhysXPhysicsServer3D::body_set_param(RID p_body, PS3DE::BodyParameter p_param, const Variant &p_value) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	switch (p_param) {
		case PS3DE::BODY_PARAM_BOUNCE: {
			body->bounce = p_value;
			apply_body_material(body);
			reset_body_filtering(body);
		} break;
		case PS3DE::BODY_PARAM_FRICTION: {
			const real_t old_friction = body->friction;
			body->friction = p_value;
			apply_body_material(body);
			if ((old_friction < 0.0) != (body->friction < 0.0)) {
				reset_body_filtering(body);
			}
		} break;
		case PS3DE::BODY_PARAM_MASS: {
			body->mass = p_value;
			reset_body_mass_properties(body);
		} break;
		case PS3DE::BODY_PARAM_INERTIA: {
			body->inertia = p_value;
			reset_body_mass_properties(body);
		} break;
		case PS3DE::BODY_PARAM_CENTER_OF_MASS: {
			body->center_of_mass = p_value;
			body->custom_center_of_mass = true;
			reset_body_mass_properties(body);
		} break;
		case PS3DE::BODY_PARAM_GRAVITY_SCALE: {
			body->gravity_scale = p_value;
		} break;
		case PS3DE::BODY_PARAM_LINEAR_DAMP_MODE: {
			body->linear_damp_mode = p_value;
		} break;
		case PS3DE::BODY_PARAM_ANGULAR_DAMP_MODE: {
			body->angular_damp_mode = p_value;
		} break;
		case PS3DE::BODY_PARAM_LINEAR_DAMP: {
			body->linear_damp = p_value;
		} break;
		case PS3DE::BODY_PARAM_ANGULAR_DAMP: {
			body->angular_damp = p_value;
		} break;
		case PS3DE::BODY_PARAM_SOLVER_ITERATIONS: {
			body->solver_position_iterations = CLAMP((int)p_value, 0, 255);
			if (body->actor != nullptr && body->mode != PS3DE::BODY_MODE_STATIC && body->space != nullptr) {
				physx_apply_solver_iterations(static_cast<physx::PxRigidDynamic *>(body->actor), body, body->space);
			}
		} break;
		case PS3DE::BODY_PARAM_SOLVER_VELOCITY_ITERATIONS: {
			body->solver_velocity_iterations = CLAMP((int)p_value, 0, 255);
			if (body->actor != nullptr && body->mode != PS3DE::BODY_MODE_STATIC && body->space != nullptr) {
				physx_apply_solver_iterations(static_cast<physx::PxRigidDynamic *>(body->actor), body, body->space);
			}
		} break;
		default: {
		} break;
	}
	body->total_environment_valid = false;
}

Variant PhysXPhysicsServer3D::body_get_param(RID p_body, PS3DE::BodyParameter p_param) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Variant());
	switch (p_param) {
		case PS3DE::BODY_PARAM_BOUNCE: {
			return body->bounce;
		}
		case PS3DE::BODY_PARAM_FRICTION: {
			return body->friction;
		}
		case PS3DE::BODY_PARAM_MASS: {
			return body->mass;
		}
		case PS3DE::BODY_PARAM_INERTIA: {
			return body->inertia;
		}
		case PS3DE::BODY_PARAM_CENTER_OF_MASS: {
			return body->center_of_mass;
		}
		case PS3DE::BODY_PARAM_GRAVITY_SCALE: {
			return body->gravity_scale;
		}
		case PS3DE::BODY_PARAM_LINEAR_DAMP_MODE: {
			return body->linear_damp_mode;
		}
		case PS3DE::BODY_PARAM_ANGULAR_DAMP_MODE: {
			return body->angular_damp_mode;
		}
		case PS3DE::BODY_PARAM_LINEAR_DAMP: {
			return body->linear_damp;
		}
		case PS3DE::BODY_PARAM_ANGULAR_DAMP: {
			return body->angular_damp;
		}
		case PS3DE::BODY_PARAM_SOLVER_ITERATIONS: {
			// Report the effective count: the per-body override, or the project default it inherits.
			return body->solver_position_iterations > 0 ? Variant(body->solver_position_iterations) : Variant(PhysXProjectSettings::solver_position_iterations);
		}
		case PS3DE::BODY_PARAM_SOLVER_VELOCITY_ITERATIONS: {
			return body->solver_velocity_iterations > 0 ? Variant(body->solver_velocity_iterations) : Variant(PhysXProjectSettings::solver_velocity_iterations);
		}
		default: {
			return Variant();
		}
	}
}

void PhysXPhysicsServer3D::body_reset_mass_properties(RID p_body) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->inertia = Vector3();
	body->center_of_mass = Vector3();
	body->custom_center_of_mass = false;
	reset_body_mass_properties(body);
}

void PhysXPhysicsServer3D::body_set_state(RID p_body, PS3DE::BodyState p_state, const Variant &p_variant) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	switch (p_state) {
		case PS3DE::BODY_STATE_TRANSFORM: {
			const Transform3D new_transform = p_variant;
			body->transform = new_transform;
			const Vector3 new_scale = physx_abs_scale(new_transform.basis);
			if (!new_scale.is_equal_approx(body->world_scale)) {
				body->world_scale = new_scale;
				if (body->actor != nullptr) {
					release_joints_for_body(body);
					for (int i = 0; i < body->shapes.size(); i++) {
						attach_shape_to_actor(body, i);
					}
					if (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR) {
						reset_body_mass_properties(body);
					}
				}
			}
			if (body->actor != nullptr) {
				if (body->mode == PS3DE::BODY_MODE_KINEMATIC && body->space != nullptr) {
					// Applied as a kinematic target in step_space() so PhysX can derive the velocity.
					body->transform_dirty = true;
					body->transform_committed = false;
					body->space->pending_kinematics.insert(body);
				} else if (body->mode == PS3DE::BODY_MODE_KINEMATIC) {
					// Without a space there is nothing to move the actor with; apply it directly.
					body->actor->setGlobalPose(to_px(new_transform));
					body->prev_transform = new_transform;
					body->transform_dirty = false;
					body->transform_committed = false;
				} else {
					body->actor->setGlobalPose(to_px(new_transform));
					body->prev_transform = new_transform;
				}
			}
			body->total_environment_valid = false;
		} break;
		case PS3DE::BODY_STATE_LINEAR_VELOCITY: {
			const bool had_surface_velocity = body->has_surface_velocity();
			body->linear_velocity = p_variant;
			if (body->has_surface_velocity() != had_surface_velocity) {
				reset_body_filtering(body);
			}
			if (body->actor != nullptr && (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR)) {
				physx::PxRigidDynamic *dynamic = static_cast<physx::PxRigidDynamic *>(body->actor);
				dynamic->setLinearVelocity(to_px(body->linear_velocity));
				if (body->linear_velocity != Vector3()) {
					dynamic->wakeUp();
				}
			}
		} break;
		case PS3DE::BODY_STATE_ANGULAR_VELOCITY: {
			const bool had_surface_velocity = body->has_surface_velocity();
			body->angular_velocity = p_variant;
			if (body->has_surface_velocity() != had_surface_velocity) {
				reset_body_filtering(body);
			}
			if (body->actor != nullptr && (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR)) {
				physx::PxRigidDynamic *dynamic = static_cast<physx::PxRigidDynamic *>(body->actor);
				dynamic->setAngularVelocity(to_px(body->angular_velocity));
				if (body->angular_velocity != Vector3()) {
					dynamic->wakeUp();
				}
			}
		} break;
		case PS3DE::BODY_STATE_SLEEPING: {
			body->sleeping = p_variant;
			if (body->actor != nullptr && (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR)) {
				physx::PxRigidDynamic *dynamic = static_cast<physx::PxRigidDynamic *>(body->actor);
				if (body->sleeping) {
					dynamic->putToSleep();
				} else {
					dynamic->wakeUp();
				}
			}
		} break;
		case PS3DE::BODY_STATE_CAN_SLEEP: {
			body->can_sleep = p_variant;
			apply_body_sleep_threshold(body);
			if (!body->can_sleep && body->actor != nullptr && body->is_dynamic()) {
				static_cast<physx::PxRigidDynamic *>(body->actor)->wakeUp();
			}
		} break;
	}
}

Variant PhysXPhysicsServer3D::body_get_state(RID p_body, PS3DE::BodyState p_state) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Variant());
	switch (p_state) {
		case PS3DE::BODY_STATE_TRANSFORM: {
			return get_body_transform(const_cast<PhysXBody3D *>(body));
		}
		case PS3DE::BODY_STATE_LINEAR_VELOCITY: {
			return get_body_linear_velocity(const_cast<PhysXBody3D *>(body));
		}
		case PS3DE::BODY_STATE_ANGULAR_VELOCITY: {
			return get_body_angular_velocity(const_cast<PhysXBody3D *>(body));
		}
		case PS3DE::BODY_STATE_SLEEPING: {
			if (body->actor != nullptr && (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR)) {
				return static_cast<const physx::PxRigidDynamic *>(body->actor)->isSleeping();
			}
			return body->sleeping;
		}
		case PS3DE::BODY_STATE_CAN_SLEEP: {
			return body->can_sleep;
		}
	}
	return Variant();
}

static physx::PxRigidDynamic *get_dynamic(PhysXBody3D *p_body) {
	if (p_body == nullptr || p_body->actor == nullptr) {
		return nullptr;
	}
	if (p_body->mode != PS3DE::BODY_MODE_RIGID && p_body->mode != PS3DE::BODY_MODE_RIGID_LINEAR) {
		return nullptr;
	}
	return static_cast<physx::PxRigidDynamic *>(p_body->actor);
}

// Impulses change the velocity right away, so that it can be read or changed again before the next step.
static void apply_impulse_to_body(physx::PxRigidDynamic *p_dynamic, const physx::PxVec3 &p_impulse, const physx::PxVec3 &p_torque_impulse) {
	physx::PxVec3 linear_change;
	physx::PxVec3 angular_change;
	physx::PxRigidBodyExt::computeVelocityDeltaFromImpulse(*p_dynamic, p_impulse, p_torque_impulse, linear_change, angular_change);
	if (!p_impulse.isZero()) {
		p_dynamic->setLinearVelocity(p_dynamic->getLinearVelocity() + linear_change);
	}
	if (!p_torque_impulse.isZero()) {
		p_dynamic->setAngularVelocity(p_dynamic->getAngularVelocity() + angular_change);
	}
}

void PhysXPhysicsServer3D::body_apply_central_impulse(RID p_body, const Vector3 &p_impulse) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	if (physx::PxRigidDynamic *dynamic = get_dynamic(body)) {
		apply_impulse_to_body(dynamic, to_px(p_impulse), physx::PxVec3(0.0f));
	}
}

void PhysXPhysicsServer3D::body_apply_impulse(RID p_body, const Vector3 &p_impulse, const Vector3 &p_position) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	if (physx::PxRigidDynamic *dynamic = get_dynamic(body)) {
		apply_impulse_to_body(dynamic, to_px(p_impulse), to_px((p_position - get_body_center_of_mass_offset(body)).cross(p_impulse)));
	}
}

void PhysXPhysicsServer3D::body_apply_torque_impulse(RID p_body, const Vector3 &p_impulse) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	if (physx::PxRigidDynamic *dynamic = get_dynamic(body)) {
		apply_impulse_to_body(dynamic, physx::PxVec3(0.0f), to_px(p_impulse));
	}
}

void PhysXPhysicsServer3D::body_apply_central_force(RID p_body, const Vector3 &p_force) {
	physx::PxRigidDynamic *dynamic = get_dynamic(body_owner.get_or_null(p_body));
	if (dynamic != nullptr) {
		dynamic->addForce(to_px(p_force), physx::PxForceMode::eFORCE);
	}
}

void PhysXPhysicsServer3D::body_apply_force(RID p_body, const Vector3 &p_force, const Vector3 &p_position) {
	physx::PxRigidDynamic *dynamic = get_dynamic(body_owner.get_or_null(p_body));
	if (dynamic != nullptr) {
		physx::PxRigidBodyExt::addForceAtPos(*dynamic, to_px(p_force), dynamic->getGlobalPose().p + to_px(p_position), physx::PxForceMode::eFORCE);
	}
}

void PhysXPhysicsServer3D::body_apply_torque(RID p_body, const Vector3 &p_torque) {
	physx::PxRigidDynamic *dynamic = get_dynamic(body_owner.get_or_null(p_body));
	if (dynamic != nullptr) {
		dynamic->addTorque(to_px(p_torque), physx::PxForceMode::eFORCE);
	}
}

void PhysXPhysicsServer3D::body_add_constant_central_force(RID p_body, const Vector3 &p_force) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->constant_force += p_force;
	if (physx::PxRigidDynamic *dynamic = get_dynamic(body)) {
		dynamic->wakeUp();
	}
}

void PhysXPhysicsServer3D::body_add_constant_force(RID p_body, const Vector3 &p_force, const Vector3 &p_position) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->constant_force += p_force;
	body->constant_torque += (p_position - get_body_center_of_mass_offset(body)).cross(p_force);
	if (physx::PxRigidDynamic *dynamic = get_dynamic(body)) {
		dynamic->wakeUp();
	}
}

void PhysXPhysicsServer3D::body_add_constant_torque(RID p_body, const Vector3 &p_torque) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->constant_torque += p_torque;
	if (physx::PxRigidDynamic *dynamic = get_dynamic(body)) {
		dynamic->wakeUp();
	}
}

void PhysXPhysicsServer3D::body_set_constant_force(RID p_body, const Vector3 &p_force) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->constant_force = p_force;
	if (physx::PxRigidDynamic *dynamic = get_dynamic(body)) {
		dynamic->wakeUp();
	}
}

Vector3 PhysXPhysicsServer3D::body_get_constant_force(RID p_body) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Vector3());
	return body->constant_force;
}

void PhysXPhysicsServer3D::body_set_constant_torque(RID p_body, const Vector3 &p_torque) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->constant_torque = p_torque;
	if (physx::PxRigidDynamic *dynamic = get_dynamic(body)) {
		dynamic->wakeUp();
	}
}

Vector3 PhysXPhysicsServer3D::body_get_constant_torque(RID p_body) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, Vector3());
	return body->constant_torque;
}

void PhysXPhysicsServer3D::body_set_axis_velocity(RID p_body, const Vector3 &p_axis_velocity) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	// Only the velocity along the axis is replaced.
	const Vector3 axis = p_axis_velocity.normalized();
	const Vector3 velocity = body->is_dynamic() ? get_body_linear_velocity(body) : body->linear_velocity;
	body_set_state(p_body, PS3DE::BODY_STATE_LINEAR_VELOCITY, velocity - axis * axis.dot(velocity) + p_axis_velocity);
}

void PhysXPhysicsServer3D::body_set_axis_lock(RID p_body, PS3DE::BodyAxis p_axis, bool p_lock) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	if (p_lock) {
		body->axis_locks |= (uint32_t)p_axis;
	} else {
		body->axis_locks &= ~(uint32_t)p_axis;
	}
	physx::PxRigidDynamic *dynamic = get_dynamic(body);
	if (dynamic != nullptr) {
		dynamic->setRigidDynamicLockFlags(to_px_lock_flags(body->axis_locks, body->mode == PS3DE::BODY_MODE_RIGID_LINEAR));
	}
}

bool PhysXPhysicsServer3D::body_is_axis_locked(RID p_body, PS3DE::BodyAxis p_axis) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	if (body->mode == PS3DE::BODY_MODE_RIGID_LINEAR && (p_axis == PS3DE::BODY_AXIS_ANGULAR_X || p_axis == PS3DE::BODY_AXIS_ANGULAR_Y || p_axis == PS3DE::BODY_AXIS_ANGULAR_Z)) {
		return true;
	}
	return (body->axis_locks & (uint32_t)p_axis) != 0;
}

void PhysXPhysicsServer3D::body_add_collision_exception(RID p_body, RID p_body_b) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	// The other body can also be a soft body, which looks at the exceptions of both.
	body->collision_exceptions.insert(p_body_b);
	reset_body_filtering(body);
}

void PhysXPhysicsServer3D::body_remove_collision_exception(RID p_body, RID p_body_b) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	// The other body can also be a soft body, which looks at the exceptions of both.
	body->collision_exceptions.erase(p_body_b);
	reset_body_filtering(body);
}

void PhysXPhysicsServer3D::body_get_collision_exceptions(RID p_body, List<RID> *p_exceptions) {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	for (const RID &exception : body->collision_exceptions) {
		p_exceptions->push_back(exception);
	}
}

void PhysXPhysicsServer3D::body_set_max_contacts_reported(RID p_body, int p_contacts) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->max_contacts_reported = p_contacts;
	reset_body_filtering(body);
}

int PhysXPhysicsServer3D::body_get_max_contacts_reported(RID p_body) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0);
	return body->max_contacts_reported;
}

void PhysXPhysicsServer3D::body_set_contacts_reported_depth_threshold(RID p_body, real_t p_threshold) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->contacts_depth_threshold = p_threshold;
}

real_t PhysXPhysicsServer3D::body_get_contacts_reported_depth_threshold(RID p_body) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, 0.0);
	return body->contacts_depth_threshold;
}

void PhysXPhysicsServer3D::body_set_omit_force_integration(RID p_body, bool p_omit) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->omit_force_integration = p_omit;
	if (physx::PxRigidDynamic *dynamic = get_dynamic(body)) {
		dynamic->setActorFlag(physx::PxActorFlag::eDISABLE_GRAVITY, p_omit);
	}
}

bool PhysXPhysicsServer3D::body_is_omitting_force_integration(RID p_body) const {
	const PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	return body->omit_force_integration;
}

void PhysXPhysicsServer3D::body_set_state_sync_callback(RID p_body, const Callable &p_callable) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->state_sync_callback = p_callable;
}

void PhysXPhysicsServer3D::body_set_force_integration_callback(RID p_body, const Callable &p_callable, const Variant &p_udata) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->force_integration_callback = p_callable;
	body->force_integration_userdata = p_udata;
}

void PhysXPhysicsServer3D::body_set_ray_pickable(RID p_body, bool p_enable) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(body);
	body->ray_pickable = p_enable;
}

PhysicsDirectBodyState3D *PhysXPhysicsServer3D::body_get_direct_state(RID p_body) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, nullptr);
	if (body->direct_state == nullptr) {
		body->direct_state = memnew(PhysXDirectBodyState3D(this, body));
	}
	return body->direct_state;
}

RID PhysXPhysicsServer3D::soft_body_create() {
	PhysXSoftBody3D *soft_body = memnew(PhysXSoftBody3D);
	const RID rid = soft_body_owner.make_rid(soft_body);
	soft_body->rid = rid;
	return rid;
}

void PhysXPhysicsServer3D::soft_body_update_rendering_server(RID p_body, RequiredParam<PhysicsServer3DRenderingServerHandler> p_rendering_server_handler) {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	EXTRACT_PARAM_OR_FAIL(handler, p_rendering_server_handler);
	soft_body->update_rendering_server(handler);
}

void PhysXPhysicsServer3D::soft_body_set_space(RID p_body, RID p_space) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	if (soft_body->space != nullptr) {
		soft_body->space->soft_bodies.erase(soft_body);
	}
	soft_body->space = space_owner.get_or_null(p_space);
	if (soft_body->space != nullptr) {
		soft_body->space->soft_bodies.insert(soft_body);
	}
}

RID PhysXPhysicsServer3D::soft_body_get_space(RID p_body) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, RID());
	return soft_body->space != nullptr ? soft_body->space->rid : RID();
}

void PhysXPhysicsServer3D::soft_body_set_mesh(RID p_body, RID p_mesh) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->set_mesh(p_mesh);
}

AABB PhysXPhysicsServer3D::soft_body_get_bounds(RID p_body) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, AABB());
	return soft_body->get_bounds();
}

void PhysXPhysicsServer3D::soft_body_set_collision_layer(RID p_body, uint32_t p_layer) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->collision_layer = p_layer;
}

uint32_t PhysXPhysicsServer3D::soft_body_get_collision_layer(RID p_body) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, 0);
	return soft_body->collision_layer;
}

void PhysXPhysicsServer3D::soft_body_set_collision_mask(RID p_body, uint32_t p_mask) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->collision_mask = p_mask;
}

uint32_t PhysXPhysicsServer3D::soft_body_get_collision_mask(RID p_body) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, 0);
	return soft_body->collision_mask;
}

void PhysXPhysicsServer3D::soft_body_add_collision_exception(RID p_body, RID p_body_b) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->collision_exceptions.insert(p_body_b);
}

void PhysXPhysicsServer3D::soft_body_remove_collision_exception(RID p_body, RID p_body_b) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->collision_exceptions.erase(p_body_b);
}

void PhysXPhysicsServer3D::soft_body_get_collision_exceptions(RID p_body, List<RID> *p_exceptions) {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	for (const RID &exception : soft_body->collision_exceptions) {
		p_exceptions->push_back(exception);
	}
}

void PhysXPhysicsServer3D::soft_body_set_state(RID p_body, PS3DE::BodyState p_state, const Variant &p_variant) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	ERR_FAIL_COND_MSG(p_state != PS3DE::BODY_STATE_TRANSFORM, "Soft bodies only support the transform state.");
	soft_body->set_transform(p_variant);
}

Variant PhysXPhysicsServer3D::soft_body_get_state(RID p_body, PS3DE::BodyState p_state) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, Variant());
	ERR_FAIL_COND_V_MSG(p_state != PS3DE::BODY_STATE_TRANSFORM, Variant(), "Soft bodies only support the transform state.");
	return soft_body->transform;
}

void PhysXPhysicsServer3D::soft_body_set_transform(RID p_body, const Transform3D &p_transform) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->set_transform(p_transform);
}

void PhysXPhysicsServer3D::soft_body_set_ray_pickable(RID p_body, bool p_enable) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->ray_pickable = p_enable;
}

void PhysXPhysicsServer3D::soft_body_set_simulation_precision(RID p_body, int p_simulation_precision) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->simulation_precision = p_simulation_precision;
}

int PhysXPhysicsServer3D::soft_body_get_simulation_precision(RID p_body) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, 0);
	return soft_body->simulation_precision;
}

void PhysXPhysicsServer3D::soft_body_set_total_mass(RID p_body, real_t p_total_mass) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->set_total_mass(p_total_mass);
}

real_t PhysXPhysicsServer3D::soft_body_get_total_mass(RID p_body) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, 0.0);
	return soft_body->total_mass;
}

void PhysXPhysicsServer3D::soft_body_set_linear_stiffness(RID p_body, real_t p_stiffness) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->linear_stiffness = p_stiffness;
}

real_t PhysXPhysicsServer3D::soft_body_get_linear_stiffness(RID p_body) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, 0.0);
	return soft_body->linear_stiffness;
}

void PhysXPhysicsServer3D::soft_body_set_shrinking_factor(RID p_body, real_t p_shrinking_factor) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->set_shrinking_factor(p_shrinking_factor);
}

real_t PhysXPhysicsServer3D::soft_body_get_shrinking_factor(RID p_body) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, 0.0);
	return soft_body->shrinking_factor;
}

void PhysXPhysicsServer3D::soft_body_set_pressure_coefficient(RID p_body, real_t p_pressure_coefficient) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->pressure_coefficient = p_pressure_coefficient;
}

real_t PhysXPhysicsServer3D::soft_body_get_pressure_coefficient(RID p_body) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, 0.0);
	return soft_body->pressure_coefficient;
}

void PhysXPhysicsServer3D::soft_body_set_damping_coefficient(RID p_body, real_t p_damping_coefficient) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->damping_coefficient = p_damping_coefficient;
}

real_t PhysXPhysicsServer3D::soft_body_get_damping_coefficient(RID p_body) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, 0.0);
	return soft_body->damping_coefficient;
}

void PhysXPhysicsServer3D::soft_body_set_drag_coefficient(RID p_body, real_t p_drag_coefficient) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->drag_coefficient = p_drag_coefficient;
}

real_t PhysXPhysicsServer3D::soft_body_get_drag_coefficient(RID p_body) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, 0.0);
	return soft_body->drag_coefficient;
}

void PhysXPhysicsServer3D::soft_body_move_point(RID p_body, int p_point_index, const Vector3 &p_global_position) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->set_vertex_position(p_point_index, p_global_position);
}

Vector3 PhysXPhysicsServer3D::soft_body_get_point_global_position(RID p_body, int p_point_index) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, Vector3());
	return soft_body->get_vertex_position(p_point_index);
}

void PhysXPhysicsServer3D::soft_body_apply_point_impulse(RID p_body, int p_point_index, const Vector3 &p_impulse) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->apply_vertex_impulse(p_point_index, p_impulse);
}

void PhysXPhysicsServer3D::soft_body_apply_point_force(RID p_body, int p_point_index, const Vector3 &p_force) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->apply_vertex_force(p_point_index, p_force);
}

void PhysXPhysicsServer3D::soft_body_apply_central_impulse(RID p_body, const Vector3 &p_impulse) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->apply_central_impulse(p_impulse);
}

void PhysXPhysicsServer3D::soft_body_apply_central_force(RID p_body, const Vector3 &p_force) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->apply_central_force(p_force);
}

void PhysXPhysicsServer3D::soft_body_remove_all_pinned_points(RID p_body) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->unpin_all_vertices();
}

void PhysXPhysicsServer3D::soft_body_pin_point(RID p_body, int p_point_index, bool p_pin) {
	PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL(soft_body);
	soft_body->set_vertex_pinned(p_point_index, p_pin);
}

bool PhysXPhysicsServer3D::soft_body_is_point_pinned(RID p_body, int p_point_index) const {
	const PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(soft_body, false);
	return soft_body->is_vertex_pinned(p_point_index);
}

static int g6dof_key(Vector3::Axis p_axis, int p_param) {
	return (int)p_axis * 64 + p_param;
}

static Basis joint_basis_with_z_axis(const Vector3 &p_axis) {
	const Vector3 z = p_axis.length_squared() > CMP_EPSILON ? p_axis.normalized() : Vector3(0, 0, 1);
	const Vector3 up = Math::abs(z.dot(Vector3(0, 1, 0))) > 0.99f ? Vector3(0, 0, 1) : Vector3(0, 1, 0);
	const Vector3 x = up.cross(z).normalized();
	const Vector3 y = z.cross(x);
	return Basis(x, y, z);
}

static physx::PxTransform joint_pose_with_revolute_axis(const Transform3D &p_frame) {
	// Godot hinge axis is +Z while PhysX revolute axis is +X.
	// Remap so that PhysX X = Godot Z, PhysX Y = Godot X, PhysX Z = Godot Y.
	static const Basis axis_map = Basis(Vector3(0, 0, 1), Vector3(1, 0, 0), Vector3(0, 1, 0));
	return to_px(Transform3D(p_frame.basis.orthonormalized() * axis_map, p_frame.origin));
}

RID PhysXPhysicsServer3D::joint_create() {
	PhysXJoint3D *joint = memnew(PhysXJoint3D);
	const RID rid = joint_owner.make_rid(joint);
	joint->rid = rid;
	return rid;
}

// Destroys the PhysX joint. It is created again as soon as its bodies are ready.
void PhysXPhysicsServer3D::release_joint(PhysXJoint3D *p_joint) {
	if (p_joint->px_joint != nullptr) {
		p_joint->px_joint->release();
		p_joint->px_joint = nullptr;
	}
	dirty_joints.insert(p_joint);
}

void PhysXPhysicsServer3D::set_joint_bodies(PhysXJoint3D *p_joint, RID p_body_a, RID p_body_b) {
	release_joint(p_joint);
	for (const RID &rid : { p_joint->body_a, p_joint->body_b }) {
		if (PhysXBody3D *body = body_owner.get_or_null(rid)) {
			body->joints.erase(p_joint);
		}
	}
	p_joint->body_a = p_body_a;
	p_joint->body_b = p_body_b;
	// The joint was configured again, so both sides are authoritative once more.
	p_joint->body_a_missing = false;
	p_joint->body_b_missing = false;
	for (const RID &rid : { p_body_a, p_body_b }) {
		if (PhysXBody3D *body = body_owner.get_or_null(rid)) {
			body->joints.insert(p_joint);
		}
	}
}

void PhysXPhysicsServer3D::release_joints_for_body(PhysXBody3D *p_body) {
	// The joints keep working: the actor of this body is replaced (mode or scale change) or the body
	// leaves its space for a while, and the joints are rebuilt for the actor that comes next.
	// release_joint() only touches the joint and the dirty set, so walking the set is safe.
	for (PhysXJoint3D *joint : p_body->joints) {
		release_joint(joint);
	}
}

void PhysXPhysicsServer3D::forget_joints_for_body(PhysXBody3D *p_body) {
	// The body is destroyed, while Godot keeps the joint RID and a joint with a missing body simply
	// stops working. The side that lost its body has to be remembered though: RID_PtrOwner recycles
	// RIDs, so a kept RID would silently bind the joint to whatever body gets that RID next. The
	// joints also stop being retried, since update_dirty_joints() only walks the dirty ones.
	LocalVector<PhysXJoint3D *> affected;
	affected.reserve(p_body->joints.size());
	for (PhysXJoint3D *joint : p_body->joints) {
		affected.push_back(joint);
	}
	for (PhysXJoint3D *joint : affected) {
		if (joint->body_a == p_body->rid) {
			joint->body_a_missing = true;
		}
		if (joint->body_b == p_body->rid) {
			joint->body_b_missing = true;
		}
		release_joint(joint);
		dirty_joints.erase(joint);
	}
	// The body has no joints left to report, otherwise remove_body_actor() queues them again.
	p_body->joints.clear();
}

// Creates the PhysX joint, or applies the current parameters to it. Returns false while that is not possible.
bool PhysXPhysicsServer3D::update_joint(PhysXJoint3D *p_joint) {
	PhysXBody3D *body_a = body_owner.get_or_null(p_joint->body_a);
	PhysXBody3D *body_b = body_owner.get_or_null(p_joint->body_b);
	physx::PxPhysics *physics = physx_get_physics();
	if (physics == nullptr || (body_a == nullptr && body_b == nullptr)) {
		return false;
	}
	// A joint stops working when one of its bodies is freed, and never re-attaches itself
	// because the freed body RID may belong to a different body by now.
	if (p_joint->body_a_missing || p_joint->body_b_missing) {
		return false;
	}
	if ((body_a == nullptr && p_joint->body_a.is_valid()) || (body_b == nullptr && p_joint->body_b.is_valid())) {
		return false;
	}
	// A missing body attaches the joint to the world. A body without an actor is not in a space yet, in
	// which case the joint is built once it is.
	if ((body_a != nullptr && body_a->actor == nullptr) || (body_b != nullptr && body_b->actor == nullptr)) {
		return false;
	}
	if (body_a != nullptr && body_b != nullptr && body_a->space != body_b->space) {
		return false;
	}
	physx::PxRigidActor *actor_a = body_a != nullptr ? body_a->actor : nullptr;
	physx::PxRigidActor *actor_b = body_b != nullptr ? body_b->actor : nullptr;

	// The frames are relative to the unscaled bodies.
	Transform3D frame_a = p_joint->local_frame_a;
	Transform3D frame_b = p_joint->local_frame_b;
	if (body_a != nullptr) {
		frame_a.origin *= body_a->world_scale;
	}
	if (body_b != nullptr) {
		frame_b.origin *= body_b->world_scale;
	}

	const auto read_param = [p_joint](int p_key, real_t p_default) -> real_t {
		return map_get_or(p_joint->params, p_key, p_default);
	};
	const auto read_flag = [p_joint](int p_key, bool p_default) -> bool {
		return map_get_or(p_joint->flags, p_key, p_default);
	};

	const physx::PxTolerancesScale scale = physics->getTolerancesScale();
	physx::PxJoint *existing = p_joint->px_joint;
	physx::PxJoint *created = nullptr;

	switch (p_joint->type) {
		case PS3DE::JOINT_TYPE_PIN: {
			physx::PxSphericalJoint *joint = existing != nullptr ? static_cast<physx::PxSphericalJoint *>(existing) : PxSphericalJointCreate(*physics, actor_a, to_px(frame_a), actor_b, to_px(frame_b));
			if (joint != nullptr) {
				joint->setSphericalJointFlag(physx::PxSphericalJointFlag::eLIMIT_ENABLED, false);
			}
			created = joint;
		} break;

		case PS3DE::JOINT_TYPE_HINGE: {
			physx::PxRevoluteJoint *joint = existing != nullptr ? static_cast<physx::PxRevoluteJoint *>(existing) : PxRevoluteJointCreate(*physics, actor_a, joint_pose_with_revolute_axis(frame_a), actor_b, joint_pose_with_revolute_axis(frame_b));
			if (joint != nullptr) {
				joint->setRevoluteJointFlag(physx::PxRevoluteJointFlag::eLIMIT_ENABLED, false);
				if (read_flag((int)PS3DE::HINGE_JOINT_FLAG_USE_LIMIT, false)) {
					// Godot measures the angle of body A relative to body B, PhysX does the opposite. Limits
					// in the wrong order leave the joint free.
					const real_t lower = read_param((int)PS3DE::HINGE_JOINT_LIMIT_LOWER, 0.0f);
					const real_t upper = read_param((int)PS3DE::HINGE_JOINT_LIMIT_UPPER, 0.0f);
					if (lower <= upper) {
						joint->setLimit(physx::PxJointAngularLimitPair((physx::PxReal)CLAMP(-upper, -Math::TAU, Math::TAU), (physx::PxReal)CLAMP(-lower, -Math::TAU, Math::TAU)));
						joint->setRevoluteJointFlag(physx::PxRevoluteJointFlag::eLIMIT_ENABLED, true);
					}
				}
				joint->setRevoluteJointFlag(physx::PxRevoluteJointFlag::eDRIVE_ENABLED, false);
				if (read_flag((int)PS3DE::HINGE_JOINT_FLAG_ENABLE_MOTOR, false)) {
					const real_t target_velocity = read_param((int)PS3DE::HINGE_JOINT_MOTOR_TARGET_VELOCITY, 0.0f);
					const real_t max_impulse = read_param((int)PS3DE::HINGE_JOINT_MOTOR_MAX_IMPULSE, 0.0f);
					joint->setDriveVelocity((physx::PxReal)-target_velocity);
					joint->setDriveForceLimit((physx::PxReal)MAX(max_impulse, (real_t)0.0));
					joint->setRevoluteJointFlag(physx::PxRevoluteJointFlag::eDRIVE_ENABLED, true);
				}
			}
			created = joint;
		} break;

		case PS3DE::JOINT_TYPE_SLIDER: {
			physx::PxD6Joint *joint = existing != nullptr ? static_cast<physx::PxD6Joint *>(existing) : PxD6JointCreate(*physics, actor_a, to_px(frame_a), actor_b, to_px(frame_b));
			if (joint != nullptr) {
				// Linear motion along Godot's X axis.
				const real_t lin_lower = read_param((int)PS3DE::SLIDER_JOINT_LINEAR_LIMIT_LOWER, -1.0f);
				const real_t lin_upper = read_param((int)PS3DE::SLIDER_JOINT_LINEAR_LIMIT_UPPER, 1.0f);
				if (lin_upper < lin_lower) {
					// Limits in the wrong order leave the axis free.
					joint->setMotion(physx::PxD6Axis::eX, physx::PxD6Motion::eFREE);
				} else {
					joint->setMotion(physx::PxD6Axis::eX, physx::PxD6Motion::eLIMITED);
					physx::PxJointLinearLimitPair limit(scale, (physx::PxReal)lin_lower, (physx::PxReal)lin_upper);
					limit.restitution = (physx::PxReal)CLAMP(read_param((int)PS3DE::SLIDER_JOINT_LINEAR_LIMIT_RESTITUTION, 0.0f), 0.0f, 1.0f);
					joint->setLinearLimit(physx::PxD6Axis::eX, limit);
				}
				joint->setMotion(physx::PxD6Axis::eY, physx::PxD6Motion::eLOCKED);
				joint->setMotion(physx::PxD6Axis::eZ, physx::PxD6Motion::eLOCKED);

				// Angular motion around Godot's X axis (twist).
				const real_t ang_lower = read_param((int)PS3DE::SLIDER_JOINT_ANGULAR_LIMIT_LOWER, 0.0f);
				const real_t ang_upper = read_param((int)PS3DE::SLIDER_JOINT_ANGULAR_LIMIT_UPPER, 0.0f);
				if (ang_upper < ang_lower) {
					joint->setMotion(physx::PxD6Axis::eTWIST, physx::PxD6Motion::eFREE);
				} else if (ang_lower == 0.0 && ang_upper == 0.0) {
					joint->setMotion(physx::PxD6Axis::eTWIST, physx::PxD6Motion::eLOCKED);
				} else {
					joint->setMotion(physx::PxD6Axis::eTWIST, physx::PxD6Motion::eLIMITED);
					physx::PxJointAngularLimitPair limit((physx::PxReal)CLAMP(ang_lower, -Math::TAU, Math::TAU), (physx::PxReal)CLAMP(ang_upper, -Math::TAU, Math::TAU));
					limit.restitution = (physx::PxReal)CLAMP(read_param((int)PS3DE::SLIDER_JOINT_ANGULAR_LIMIT_RESTITUTION, 0.0f), 0.0f, 1.0f);
					joint->setTwistLimit(limit);
				}
				joint->setMotion(physx::PxD6Axis::eSWING1, physx::PxD6Motion::eLOCKED);
				joint->setMotion(physx::PxD6Axis::eSWING2, physx::PxD6Motion::eLOCKED);
			}
			created = joint;
		} break;

		case PS3DE::JOINT_TYPE_CONE_TWIST: {
			physx::PxD6Joint *joint = existing != nullptr ? static_cast<physx::PxD6Joint *>(existing) : PxD6JointCreate(*physics, actor_a, to_px(frame_a), actor_b, to_px(frame_b));
			if (joint != nullptr) {
				joint->setMotion(physx::PxD6Axis::eX, physx::PxD6Motion::eLOCKED);
				joint->setMotion(physx::PxD6Axis::eY, physx::PxD6Motion::eLOCKED);
				joint->setMotion(physx::PxD6Axis::eZ, physx::PxD6Motion::eLOCKED);

				const real_t twist_span = read_param((int)PS3DE::CONE_TWIST_JOINT_TWIST_SPAN, Math::PI);
				if (twist_span < 0.0 || twist_span >= Math::PI) {
					joint->setMotion(physx::PxD6Axis::eTWIST, physx::PxD6Motion::eFREE);
				} else if (twist_span <= CMP_EPSILON) {
					joint->setMotion(physx::PxD6Axis::eTWIST, physx::PxD6Motion::eLOCKED);
				} else {
					joint->setMotion(physx::PxD6Axis::eTWIST, physx::PxD6Motion::eLIMITED);
					joint->setTwistLimit(physx::PxJointAngularLimitPair((physx::PxReal)-twist_span, (physx::PxReal)twist_span));
				}

				const real_t swing_span = read_param((int)PS3DE::CONE_TWIST_JOINT_SWING_SPAN, Math::PI * 0.25f);
				physx::PxD6Motion::Enum swing_motion = physx::PxD6Motion::eLIMITED;
				if (swing_span < 0.0 || swing_span >= Math::PI) {
					swing_motion = physx::PxD6Motion::eFREE;
				} else if (swing_span <= CMP_EPSILON) {
					swing_motion = physx::PxD6Motion::eLOCKED;
				} else {
					joint->setSwingLimit(physx::PxJointLimitCone((physx::PxReal)swing_span, (physx::PxReal)swing_span));
				}
				joint->setMotion(physx::PxD6Axis::eSWING1, swing_motion);
				joint->setMotion(physx::PxD6Axis::eSWING2, swing_motion);
			}
			created = joint;
		} break;

		case PS3DE::JOINT_TYPE_6DOF: {
			physx::PxD6Joint *joint = existing != nullptr ? static_cast<physx::PxD6Joint *>(existing) : PxD6JointCreate(*physics, actor_a, to_px(frame_a), actor_b, to_px(frame_b));
			if (joint != nullptr) {
				joint->setConstraintFlag(physx::PxConstraintFlag::eDRIVE_LIMITS_ARE_FORCES, true);
				const physx::PxD6Axis::Enum linear_axes[3] = { physx::PxD6Axis::eX, physx::PxD6Axis::eY, physx::PxD6Axis::eZ };
				const physx::PxD6Drive::Enum linear_drives[3] = { physx::PxD6Drive::eX, physx::PxD6Drive::eY, physx::PxD6Drive::eZ };
				const physx::PxD6Drive::Enum angular_drives[3] = { physx::PxD6Drive::eTWIST, physx::PxD6Drive::eSWING1, physx::PxD6Drive::eSWING2 };

				// Motors without a spring are only limited by their force, so they track the velocity closely.
				constexpr real_t motor_damping = 1e6;

				physx::PxVec3 linear_drive_velocity(0.0f, 0.0f, 0.0f);
				physx::PxVec3 linear_drive_position(0.0f, 0.0f, 0.0f);
				physx::PxVec3 angular_drive_velocity(0.0f, 0.0f, 0.0f);
				real_t angular_equilibrium[3] = { 0.0f, 0.0f, 0.0f };

				for (int axis = 0; axis < 3; axis++) {
					const Vector3::Axis godot_axis = (Vector3::Axis)axis;

					// Linear limits.
					const int lin_limit_key = g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT);
					const real_t lower = read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_LINEAR_LOWER_LIMIT), 0.0f);
					const real_t upper = read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_LINEAR_UPPER_LIMIT), 0.0f);
					// Limits in the wrong order leave the axis free.
					if (read_flag(lin_limit_key, false) && lower == 0.0 && upper == 0.0) {
						joint->setMotion(linear_axes[axis], physx::PxD6Motion::eLOCKED);
					} else if (read_flag(lin_limit_key, false) && lower <= upper) {
						joint->setMotion(linear_axes[axis], physx::PxD6Motion::eLIMITED);
						physx::PxJointLinearLimitPair limit(scale, (physx::PxReal)lower, (physx::PxReal)upper);
						limit.restitution = (physx::PxReal)CLAMP(read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_LINEAR_RESTITUTION), 0.0f), 0.0f, 1.0f);
						joint->setLinearLimit(linear_axes[axis], limit);
					} else {
						joint->setMotion(linear_axes[axis], physx::PxD6Motion::eFREE);
					}

					// Linear spring / motor drive.
					const bool lin_spring = read_flag(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_SPRING), false);
					const bool lin_motor = read_flag(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_MOTOR), false);
					joint->setDrive(linear_drives[axis], physx::PxD6JointDrive());
					if (lin_spring || lin_motor) {
						real_t stiffness = 0.0f;
						real_t damping = 0.0f;
						real_t force_limit = PX_MAX_F32;
						real_t equilibrium = 0.0f;
						real_t target_velocity = 0.0f;
						if (lin_spring) {
							stiffness = read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS), 0.0f);
							damping = read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_LINEAR_SPRING_DAMPING), 0.0f);
							equilibrium = read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_LINEAR_SPRING_EQUILIBRIUM_POINT), 0.0f);
						}
						if (lin_motor) {
							target_velocity = read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_LINEAR_MOTOR_TARGET_VELOCITY), 0.0f);
							force_limit = read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_LINEAR_MOTOR_FORCE_LIMIT), 0.0f);
							if (!lin_spring) {
								damping = motor_damping;
							}
						}
						// The drive limit applies to springs and motors alike once it is set.
						force_limit = read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_LINEAR_DRIVE_FORCE_LIMIT), force_limit);
						physx::PxD6JointDrive drive((physx::PxReal)MAX(stiffness, 0.0f), (physx::PxReal)MAX(damping, 0.0f), (physx::PxReal)CLAMP(force_limit, (real_t)0.0, (real_t)PX_MAX_F32), false);
						joint->setDrive(linear_drives[axis], drive);
						linear_drive_velocity[axis] = (physx::PxReal)target_velocity;
						linear_drive_position[axis] = (physx::PxReal)equilibrium;
					}
				}

				// Angular limits for X (twist) and Y/Z (swing pyramid).
				real_t angular_lower[3] = { 0.0f, 0.0f, 0.0f };
				real_t angular_upper[3] = { 0.0f, 0.0f, 0.0f };
				bool angular_limit_enabled[3] = { false, false, false };
				for (int axis = 0; axis < 3; axis++) {
					const Vector3::Axis godot_axis = (Vector3::Axis)axis;
					angular_limit_enabled[axis] = read_flag(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT), false);
					// Godot measures the angles of body A relative to body B, PhysX does the opposite.
					angular_lower[axis] = -read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_ANGULAR_UPPER_LIMIT), 0.0f);
					angular_upper[axis] = -read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_ANGULAR_LOWER_LIMIT), 0.0f);
					if (angular_lower[axis] > angular_upper[axis]) {
						angular_limit_enabled[axis] = false;
					}
				}

				if (angular_limit_enabled[0]) {
					if (Math::abs(angular_upper[0] - angular_lower[0]) < CMP_EPSILON) {
						joint->setMotion(physx::PxD6Axis::eTWIST, physx::PxD6Motion::eLOCKED);
					} else {
						joint->setMotion(physx::PxD6Axis::eTWIST, physx::PxD6Motion::eLIMITED);
						physx::PxJointAngularLimitPair limit((physx::PxReal)CLAMP(angular_lower[0], -Math::TAU, Math::TAU), (physx::PxReal)CLAMP(angular_upper[0], -Math::TAU, Math::TAU));
						joint->setTwistLimit(limit);
					}
				} else {
					joint->setMotion(physx::PxD6Axis::eTWIST, physx::PxD6Motion::eFREE);
				}

				// PhysX requires swing limits to be smaller than half a turn.
				const real_t max_swing = Math::PI - (real_t)0.001;
				const bool swing_y_free = !angular_limit_enabled[1];
				const bool swing_z_free = !angular_limit_enabled[2];
				if (swing_y_free && swing_z_free) {
					joint->setMotion(physx::PxD6Axis::eSWING1, physx::PxD6Motion::eFREE);
					joint->setMotion(physx::PxD6Axis::eSWING2, physx::PxD6Motion::eFREE);
				} else if (swing_y_free || swing_z_free) {
					// PhysX cannot combine a free swing axis with a limited one. Approximate the
					// free axis with a full-range limit so the pyramid limit stays valid.
					const real_t ylo = swing_y_free ? -max_swing : angular_lower[1];
					const real_t yhi = swing_y_free ? max_swing : angular_upper[1];
					const real_t zlo = swing_z_free ? -max_swing : angular_lower[2];
					const real_t zhi = swing_z_free ? max_swing : angular_upper[2];
					joint->setMotion(physx::PxD6Axis::eSWING1, physx::PxD6Motion::eLIMITED);
					joint->setMotion(physx::PxD6Axis::eSWING2, physx::PxD6Motion::eLIMITED);
					joint->setPyramidSwingLimit(physx::PxJointLimitPyramid((physx::PxReal)CLAMP(ylo, -max_swing, max_swing), (physx::PxReal)CLAMP(yhi, -max_swing, max_swing), (physx::PxReal)CLAMP(zlo, -max_swing, max_swing), (physx::PxReal)CLAMP(zhi, -max_swing, max_swing)));
				} else {
					const bool y_locked = Math::abs(angular_upper[1] - angular_lower[1]) < CMP_EPSILON;
					const bool z_locked = Math::abs(angular_upper[2] - angular_lower[2]) < CMP_EPSILON;
					joint->setMotion(physx::PxD6Axis::eSWING1, y_locked ? physx::PxD6Motion::eLOCKED : physx::PxD6Motion::eLIMITED);
					joint->setMotion(physx::PxD6Axis::eSWING2, z_locked ? physx::PxD6Motion::eLOCKED : physx::PxD6Motion::eLIMITED);
					if (!(y_locked && z_locked)) {
						joint->setPyramidSwingLimit(physx::PxJointLimitPyramid((physx::PxReal)CLAMP(angular_lower[1], -max_swing, max_swing), (physx::PxReal)CLAMP(angular_upper[1], -max_swing, max_swing), (physx::PxReal)CLAMP(angular_lower[2], -max_swing, max_swing), (physx::PxReal)CLAMP(angular_upper[2], -max_swing, max_swing)));
					}
				}

				for (int axis = 0; axis < 3; axis++) {
					const Vector3::Axis godot_axis = (Vector3::Axis)axis;
					const bool ang_spring = read_flag(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_SPRING), false);
					const bool ang_motor = read_flag(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_MOTOR), false);
					joint->setDrive(angular_drives[axis], physx::PxD6JointDrive());
					if (ang_spring || ang_motor) {
						real_t stiffness = 0.0f;
						real_t damping = 0.0f;
						real_t force_limit = PX_MAX_F32;
						real_t equilibrium = 0.0f;
						real_t target_velocity = 0.0f;
						if (ang_spring) {
							stiffness = read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS), 0.0f);
							damping = read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_ANGULAR_SPRING_DAMPING), 0.0f);
							equilibrium = -read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_ANGULAR_SPRING_EQUILIBRIUM_POINT), 0.0f);
						}
						if (ang_motor) {
							// Unlike the angles, PhysX measures this velocity like Godot does.
							target_velocity = read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_ANGULAR_MOTOR_TARGET_VELOCITY), 0.0f);
							force_limit = read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_ANGULAR_MOTOR_FORCE_LIMIT), 0.0f);
							if (!ang_spring) {
								damping = motor_damping;
							}
						}
						// The drive limit applies to springs and motors alike once it is set.
						force_limit = read_param(g6dof_key(godot_axis, (int)PS3DE::G6DOF_JOINT_ANGULAR_DRIVE_TORQUE_LIMIT), force_limit);
						physx::PxD6JointDrive drive((physx::PxReal)MAX(stiffness, 0.0f), (physx::PxReal)MAX(damping, 0.0f), (physx::PxReal)CLAMP(force_limit, (real_t)0.0, (real_t)PX_MAX_F32), false);
						joint->setDrive(angular_drives[axis], drive);
						angular_drive_velocity[axis] = (physx::PxReal)target_velocity;
						angular_equilibrium[axis] = equilibrium;
					}
				}

				joint->setDriveVelocity(linear_drive_velocity, angular_drive_velocity);
				Quaternion target_rotation;
				if (p_joint->has_angular_target_rotation) {
					// The target is the rotation of body B relative to body A. The drive works on their joint frames.
					target_rotation = p_joint->local_frame_a.basis.get_rotation_quaternion().inverse() * p_joint->angular_target_rotation * p_joint->local_frame_b.basis.get_rotation_quaternion();
				} else {
					target_rotation = Basis::from_euler(Vector3(angular_equilibrium[0], angular_equilibrium[1], angular_equilibrium[2]), EulerOrder::ZYX).get_rotation_quaternion();
				}
				joint->setDrivePosition(physx::PxTransform(linear_drive_position, to_px(target_rotation)));
			}
			created = joint;
		} break;

		default:
			break;
	}

	ERR_FAIL_NULL_V_MSG(created, true, "Failed to create a PhysX joint.");
	created->setConstraintFlag(physx::PxConstraintFlag::eCOLLISION_ENABLED, !p_joint->disable_collisions);
	p_joint->px_joint = created;
	for (PhysXBody3D *body : { body_a, body_b }) {
		if (physx::PxRigidDynamic *dynamic = get_dynamic(body)) {
			dynamic->wakeUp();
		}
	}
	return true;
}

void PhysXPhysicsServer3D::update_dirty_joints() {
	if (dirty_joints.is_empty()) {
		return;
	}
	LocalVector<PhysXJoint3D *> updated_joints;
	for (PhysXJoint3D *joint : dirty_joints) {
		if (update_joint(joint)) {
			updated_joints.push_back(joint);
		}
	}
	for (PhysXJoint3D *joint : updated_joints) {
		dirty_joints.erase(joint);
	}
}

void PhysXPhysicsServer3D::joint_clear(RID p_joint) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	set_joint_bodies(joint, RID(), RID());
	joint->type = PS3DE::JOINT_TYPE_PIN;
	joint->params.clear();
	joint->flags.clear();
	joint->local_a = Vector3();
	joint->local_b = Vector3();
	joint->local_frame_a = Transform3D();
	joint->local_frame_b = Transform3D();
	joint->angular_target_rotation = Quaternion();
	joint->has_angular_target_rotation = false;
}

PS3DE::JointType PhysXPhysicsServer3D::joint_get_type(RID p_joint) const {
	const PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, PS3DE::JOINT_TYPE_PIN);
	return joint->type;
}

void PhysXPhysicsServer3D::joint_set_solver_priority(RID p_joint, int p_priority) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->solver_priority = p_priority;
}

int PhysXPhysicsServer3D::joint_get_solver_priority(RID p_joint) const {
	const PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0);
	return joint->solver_priority;
}

void PhysXPhysicsServer3D::joint_disable_collisions_between_bodies(RID p_joint, bool p_disable) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->disable_collisions = p_disable;
	if (joint->px_joint != nullptr) {
		joint->px_joint->setConstraintFlag(physx::PxConstraintFlag::eCOLLISION_ENABLED, !p_disable);
	}
}

bool PhysXPhysicsServer3D::joint_is_disabled_collisions_between_bodies(RID p_joint) const {
	const PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, false);
	return joint->disable_collisions;
}

void PhysXPhysicsServer3D::joint_make_pin(RID p_joint, RID p_body_a, const Vector3 &p_local_a, RID p_body_b, const Vector3 &p_local_b) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->type = PS3DE::JOINT_TYPE_PIN;
	set_joint_bodies(joint, p_body_a, p_body_b);
	joint->local_a = p_local_a;
	joint->local_b = p_local_b;
	joint->local_frame_a = Transform3D(Basis(), p_local_a);
	joint->local_frame_b = Transform3D(Basis(), p_local_b);
}

void PhysXPhysicsServer3D::pin_joint_set_param(RID p_joint, PS3DE::PinJointParam p_param, real_t p_value) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->params[p_param] = p_value;
	dirty_joints.insert(joint);
}

real_t PhysXPhysicsServer3D::pin_joint_get_param(RID p_joint, PS3DE::PinJointParam p_param) const {
	const PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	return map_get_or(joint->params, (int)p_param, real_t(0.0));
}

void PhysXPhysicsServer3D::pin_joint_set_local_a(RID p_joint, const Vector3 &p_a) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->local_a = p_a;
	joint->local_frame_a = Transform3D(Basis(), p_a);
	release_joint(joint);
}

Vector3 PhysXPhysicsServer3D::pin_joint_get_local_a(RID p_joint) const {
	const PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, Vector3());
	return joint->local_a;
}

void PhysXPhysicsServer3D::pin_joint_set_local_b(RID p_joint, const Vector3 &p_b) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->local_b = p_b;
	joint->local_frame_b = Transform3D(Basis(), p_b);
	release_joint(joint);
}

Vector3 PhysXPhysicsServer3D::pin_joint_get_local_b(RID p_joint) const {
	const PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, Vector3());
	return joint->local_b;
}

void PhysXPhysicsServer3D::joint_make_hinge(RID p_joint, RID p_body_a, const Transform3D &p_hinge_a, RID p_body_b, const Transform3D &p_hinge_b) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->type = PS3DE::JOINT_TYPE_HINGE;
	set_joint_bodies(joint, p_body_a, p_body_b);
	joint->local_a = p_hinge_a.origin;
	joint->local_b = p_hinge_b.origin;
	joint->local_frame_a = p_hinge_a;
	joint->local_frame_b = p_hinge_b;
}

void PhysXPhysicsServer3D::joint_make_hinge_simple(RID p_joint, RID p_body_a, const Vector3 &p_pivot_a, const Vector3 &p_axis_a, RID p_body_b, const Vector3 &p_pivot_b, const Vector3 &p_axis_b) {
	joint_make_hinge(p_joint, p_body_a, Transform3D(joint_basis_with_z_axis(p_axis_a), p_pivot_a), p_body_b, Transform3D(joint_basis_with_z_axis(p_axis_b), p_pivot_b));
}

void PhysXPhysicsServer3D::hinge_joint_set_param(RID p_joint, PS3DE::HingeJointParam p_param, real_t p_value) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->params[p_param] = p_value;
	dirty_joints.insert(joint);
}

real_t PhysXPhysicsServer3D::hinge_joint_get_param(RID p_joint, PS3DE::HingeJointParam p_param) const {
	const PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	return map_get_or(joint->params, (int)p_param, real_t(0.0));
}

void PhysXPhysicsServer3D::hinge_joint_set_flag(RID p_joint, PS3DE::HingeJointFlag p_flag, bool p_enabled) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->flags[p_flag] = p_enabled;
	dirty_joints.insert(joint);
}

bool PhysXPhysicsServer3D::hinge_joint_get_flag(RID p_joint, PS3DE::HingeJointFlag p_flag) const {
	const PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, false);
	return map_get_or(joint->flags, (int)p_flag, false);
}

void PhysXPhysicsServer3D::joint_make_slider(RID p_joint, RID p_body_a, const Transform3D &p_local_frame_a, RID p_body_b, const Transform3D &p_local_frame_b) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->type = PS3DE::JOINT_TYPE_SLIDER;
	set_joint_bodies(joint, p_body_a, p_body_b);
	joint->local_a = p_local_frame_a.origin;
	joint->local_b = p_local_frame_b.origin;
	joint->local_frame_a = p_local_frame_a;
	joint->local_frame_b = p_local_frame_b;
}

void PhysXPhysicsServer3D::slider_joint_set_param(RID p_joint, PS3DE::SliderJointParam p_param, real_t p_value) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->params[p_param] = p_value;
	dirty_joints.insert(joint);
}

real_t PhysXPhysicsServer3D::slider_joint_get_param(RID p_joint, PS3DE::SliderJointParam p_param) const {
	const PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	return map_get_or(joint->params, (int)p_param, real_t(0.0));
}

void PhysXPhysicsServer3D::joint_make_cone_twist(RID p_joint, RID p_body_a, const Transform3D &p_local_frame_a, RID p_body_b, const Transform3D &p_local_frame_b) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->type = PS3DE::JOINT_TYPE_CONE_TWIST;
	set_joint_bodies(joint, p_body_a, p_body_b);
	joint->local_a = p_local_frame_a.origin;
	joint->local_b = p_local_frame_b.origin;
	joint->local_frame_a = p_local_frame_a;
	joint->local_frame_b = p_local_frame_b;
}

void PhysXPhysicsServer3D::cone_twist_joint_set_param(RID p_joint, PS3DE::ConeTwistJointParam p_param, real_t p_value) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->params[p_param] = p_value;
	dirty_joints.insert(joint);
}

real_t PhysXPhysicsServer3D::cone_twist_joint_get_param(RID p_joint, PS3DE::ConeTwistJointParam p_param) const {
	const PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	return map_get_or(joint->params, (int)p_param, real_t(0.0));
}

void PhysXPhysicsServer3D::joint_make_generic_6dof(RID p_joint, RID p_body_a, const Transform3D &p_local_frame_a, RID p_body_b, const Transform3D &p_local_frame_b) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->type = PS3DE::JOINT_TYPE_6DOF;
	set_joint_bodies(joint, p_body_a, p_body_b);
	joint->local_a = p_local_frame_a.origin;
	joint->local_b = p_local_frame_b.origin;
	joint->local_frame_a = p_local_frame_a;
	joint->local_frame_b = p_local_frame_b;
}

void PhysXPhysicsServer3D::generic_6dof_joint_set_param(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisParam p_param, real_t p_value) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->params[g6dof_key(p_axis, p_param)] = p_value;
	if (p_param == PS3DE::G6DOF_JOINT_ANGULAR_SPRING_EQUILIBRIUM_POINT) {
		joint->has_angular_target_rotation = false;
	}
	dirty_joints.insert(joint);
}

real_t PhysXPhysicsServer3D::generic_6dof_joint_get_param(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisParam p_param) const {
	const PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, 0.0);
	// Drive force/torque limits default to unlimited (FLT_MAX), matching the other backends.
	const real_t default_value = (p_param == PS3DE::G6DOF_JOINT_LINEAR_DRIVE_FORCE_LIMIT || p_param == PS3DE::G6DOF_JOINT_ANGULAR_DRIVE_TORQUE_LIMIT) ? (real_t)FLT_MAX : real_t(0.0);
	return map_get_or(joint->params, g6dof_key(p_axis, p_param), default_value);
}

void PhysXPhysicsServer3D::generic_6dof_joint_set_flag(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisFlag p_flag, bool p_enable) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->flags[g6dof_key(p_axis, p_flag)] = p_enable;
	dirty_joints.insert(joint);
}

bool PhysXPhysicsServer3D::generic_6dof_joint_get_flag(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisFlag p_flag) const {
	const PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, false);
	return map_get_or(joint->flags, g6dof_key(p_axis, p_flag), false);
}

void PhysXPhysicsServer3D::generic_6dof_joint_set_angular_target_rotation(RID p_joint, const Quaternion &p_target_rotation) {
	PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL(joint);
	joint->angular_target_rotation = p_target_rotation.normalized();
	joint->has_angular_target_rotation = true;
	dirty_joints.insert(joint);
}

Quaternion PhysXPhysicsServer3D::generic_6dof_joint_get_angular_target_rotation(RID p_joint) const {
	const PhysXJoint3D *joint = joint_owner.get_or_null(p_joint);
	ERR_FAIL_NULL_V(joint, Quaternion());
	return joint->angular_target_rotation;
}

void PhysXPhysicsServer3D::free_shape(PhysXShape3D *p_shape) {
	ERR_FAIL_NULL(p_shape);
	Vector<PhysXBody3D *> bodies;
	for (PhysXBody3D *body : p_shape->users_bodies) {
		bodies.push_back(body);
	}
	for (PhysXBody3D *body : bodies) {
		for (int i = body->shapes.size() - 1; i >= 0; i--) {
			if (body->shapes.write[i].shape == p_shape) {
				body_remove_shape(body->rid, i);
			}
		}
	}
	Vector<PhysXArea3D *> areas;
	for (PhysXArea3D *area : p_shape->users_areas) {
		areas.push_back(area);
	}
	for (PhysXArea3D *area : areas) {
		for (int i = area->shapes.size() - 1; i >= 0; i--) {
			if (area->shapes.write[i].shape == p_shape) {
				area_remove_shape(area->rid, i);
			}
		}
	}
	dirty_shapes.erase(p_shape);
	const RID rid = p_shape->rid;
	shape_owner.free(rid);
	memdelete(p_shape);
}

void PhysXPhysicsServer3D::free_body(PhysXBody3D *p_body) {
	ERR_FAIL_NULL(p_body);
	// The overlaps of the body are dropped (and reported as removed) by remove_body_actor(), which
	// also covers a body that was moved to another space while areas still hold overlap snapshots.
	// A body without an actor (never added to a space) still owns joint references, so the
	// joints are forgotten here instead of relying on remove_body_actor() for it.
	forget_joints_for_body(p_body);
	remove_body_actor(p_body);
	if (p_body->space != nullptr) {
		p_body->space->bodies.erase(p_body);
	}
	for (PhysXShapeAttachment &attachment : p_body->shapes) {
		if (attachment.shape != nullptr) {
			attachment.shape->users_bodies.erase(p_body);
		}
	}
	if (p_body->material != nullptr) {
		p_body->material->release();
		p_body->material = nullptr;
	}
	if (p_body->direct_state != nullptr) {
		memdelete(p_body->direct_state);
		p_body->direct_state = nullptr;
	}
	const RID rid = p_body->rid;
	body_owner.free(rid);
	memdelete(p_body);
}

void PhysXPhysicsServer3D::free_area(PhysXArea3D *p_area) {
	ERR_FAIL_NULL(p_area);
	// As with bodies, remove_area_actor() drops the overlap snapshots of every area that mentions
	// this one, including the areas in another space.
	remove_area_actor(p_area);
	if (p_area->space != nullptr) {
		p_area->space->areas.erase(p_area);
		if (p_area->space->default_area == p_area) {
			p_area->space->default_area = nullptr;
		}
	}
	for (PhysXShapeAttachment &attachment : p_area->shapes) {
		if (attachment.shape != nullptr) {
			attachment.shape->users_areas.erase(p_area);
		}
	}
	const RID rid = p_area->rid;
	area_owner.free(rid);
	memdelete(p_area);
}

void PhysXPhysicsServer3D::free_joint(PhysXJoint3D *p_joint) {
	ERR_FAIL_NULL(p_joint);
	set_joint_bodies(p_joint, RID(), RID());
	dirty_joints.erase(p_joint);
	const RID rid = p_joint->rid;
	joint_owner.free(rid);
	memdelete(p_joint);
}

void PhysXPhysicsServer3D::free_soft_body(PhysXSoftBody3D *p_soft_body) {
	ERR_FAIL_NULL(p_soft_body);
	if (p_soft_body->space != nullptr) {
		p_soft_body->space->soft_bodies.erase(p_soft_body);
	}
	const RID rid = p_soft_body->rid;
	soft_body_owner.free(rid);
	memdelete(p_soft_body);
}

void PhysXPhysicsServer3D::free_space(PhysXSpace3D *p_space) {
	ERR_FAIL_NULL(p_space);
	Vector<PhysXBody3D *> bodies;
	for (PhysXBody3D *body : p_space->bodies) {
		bodies.push_back(body);
	}
	for (PhysXBody3D *body : bodies) {
		free_body(body);
	}
	Vector<PhysXArea3D *> areas;
	for (PhysXArea3D *area : p_space->areas) {
		areas.push_back(area);
	}
	for (PhysXArea3D *area : areas) {
		free_area(area);
	}
	for (PhysXSoftBody3D *soft_body : p_space->soft_bodies) {
		soft_body->space = nullptr;
	}
	if (p_space->direct_state != nullptr) {
		memdelete(p_space->direct_state);
		p_space->direct_state = nullptr;
	}
	if (p_space->scene != nullptr) {
		scene_to_space.erase(p_space->scene);
		p_space->scene->release();
		p_space->scene = nullptr;
	}
	active_spaces.erase(p_space);
	all_spaces.erase(p_space);
	const RID rid = p_space->rid;
	space_owner.free(rid);
	memdelete(p_space);
}

void PhysXPhysicsServer3D::free_rid(RID p_rid) {
	if (PhysXShape3D *shape = shape_owner.get_or_null(p_rid)) {
		free_shape(shape);
	} else if (PhysXBody3D *body = body_owner.get_or_null(p_rid)) {
		free_body(body);
	} else if (PhysXJoint3D *joint = joint_owner.get_or_null(p_rid)) {
		free_joint(joint);
	} else if (PhysXArea3D *area = area_owner.get_or_null(p_rid)) {
		free_area(area);
	} else if (PhysXSoftBody3D *soft_body = soft_body_owner.get_or_null(p_rid)) {
		free_soft_body(soft_body);
	} else if (PhysXSpace3D *space = space_owner.get_or_null(p_rid)) {
		free_space(space);
	} else {
		ERR_FAIL_MSG("Failed to free RID: The specified RID has no owner.");
	}
}

void PhysXPhysicsServer3D::set_active(bool p_active) {
	active = p_active;
}

void PhysXPhysicsServer3D::sync() {
	doing_sync = true;
}

void PhysXPhysicsServer3D::end_sync() {
	doing_sync = false;
}

bool PhysXPhysicsServer3D::is_flushing_queries() const {
	return flushing_queries.is_set();
}

int PhysXPhysicsServer3D::_count_active_objects() const {
	int count = 0;
	for (PhysXSpace3D *space : active_spaces) {
		count += space->active_bodies.size();
	}
	return count;
}

int PhysXPhysicsServer3D::_count_collision_pairs() const {
	int count = 0;
	for (PhysXSpace3D *space : active_spaces) {
		count += space->contact_pairs_last_step;
	}
	return count;
}

int PhysXPhysicsServer3D::get_process_info(PS3DE::ProcessInfo p_info) {
	// With physics/3d/run_on_separate_thread the scene graph is stepped on the physics thread
	// while the engine samples this from the main thread, and the multi-threaded server wrapper
	// does not marshal this call. Walking the spaces here would iterate containers that the
	// stepping thread is mutating, so report the counters cached at the end of the last step.
	switch (p_info) {
		case PS3DE::INFO_ACTIVE_OBJECTS: {
			return monitor_active_bodies.get();
		}
		case PS3DE::INFO_COLLISION_PAIRS: {
			return monitor_collision_pairs.get();
		}
		default: {
			return 0;
		}
	}
}

void PhysXPhysicsServer3D::call_body_queries(PhysXBody3D *p_body) {
	const RID rid = p_body->rid;
	const Variant direct_state_variant(body_get_direct_state(rid));

	if (!p_body->state_sync_callback.is_null()) {
		const Callable callback = p_body->state_sync_callback;
		const Variant *args[1] = { &direct_state_variant };
		Callable::CallError ce;
		Variant ret;
		callback.callp(args, 1, ret, ce);
		// The callback may have freed the body.
		p_body = body_owner.get_or_null(rid);
		if (p_body == nullptr) {
			return;
		}
		if (ce.error == Callable::CallError::CALL_ERROR_INSTANCE_IS_NULL) {
			p_body->state_sync_callback = Callable();
		} else if (ce.error != Callable::CallError::CALL_OK) {
			ERR_PRINT_ONCE(vformat("Failed to call state sync callback for PhysX body. It returned the following error: '%s'.", Variant::get_callable_error_text(callback, args, 1, ce)));
		}
	}

	if (!p_body->force_integration_callback.is_null()) {
		const Callable callback = p_body->force_integration_callback;
		const Variant userdata = p_body->force_integration_userdata;
		const Variant *args[2] = { &direct_state_variant, &userdata };
		const int argc = userdata.get_type() != Variant::NIL ? 2 : 1;
		Callable::CallError ce;
		Variant ret;
		callback.callp(args, argc, ret, ce);
		p_body = body_owner.get_or_null(rid);
		if (p_body == nullptr) {
			return;
		}
		if (ce.error == Callable::CallError::CALL_ERROR_INSTANCE_IS_NULL) {
			p_body->force_integration_callback = Callable();
		} else if (ce.error != Callable::CallError::CALL_OK) {
			ERR_PRINT_ONCE(vformat("Failed to call force integration callback for PhysX body. It returned the following error: '%s'.", Variant::get_callable_error_text(callback, args, argc, ce)));
		}
	}
}

void PhysXPhysicsServer3D::flush_queries() {
	if (!active && pending_area_events.is_empty()) {
		return;
	}
	flushing_queries.set();

	// Simulation runs on the PhysicsServer3D worker when run_on_separate_thread is
	// enabled. Defer Area3D callbacks until this main-thread flush, and resolve each
	// RID again because other queued operations may have destroyed an object meanwhile.
	Vector<PhysXAreaEvent> area_events = pending_area_events;
	pending_area_events.clear();
	for (const PhysXAreaEvent &event : area_events) {
		PhysXArea3D *area = area_owner.get_or_null(event.area_rid);
		if (area == nullptr) {
			continue;
		}
		const Callable &callback = event.is_area ? area->area_monitor_callback : area->monitor_callback;
		if (!callback.is_valid()) {
			continue;
		}
		const Variant args[5] = { event.status, event.other_rid, Variant(event.other_instance_id), event.other_shape, event.self_shape };
		call_callback(callback, args, 5);
	}

	if (!active) {
		flushing_queries.clear();
		return;
	}
	refresh_dirty_shapes();

	// Only the bodies that were simulated have something to synchronize. Callbacks may free any object,
	// so bodies are looked up again right before they are used.
	LocalVector<RID> bodies;
	for (PhysXSpace3D *space : active_spaces) {
		for (const RID &rid : space->sync_bodies) {
			bodies.push_back(rid);
		}
		space->sync_bodies.clear();
	}
	for (const RID &rid : bodies) {
		PhysXBody3D *body = body_owner.get_or_null(rid);
		if (body == nullptr) {
			continue;
		}
		body->sync_queued = false;
		if (!body->force_integration_callback.is_null() || !body->state_sync_callback.is_null()) {
			call_body_queries(body);
		}
	}
	flushing_queries.clear();
}

HashSet<PhysXAreaOverlap, PhysXAreaOverlapHasher> PhysXPhysicsServer3D::compute_area_overlaps(PhysXArea3D *p_area, bool p_include_areas) {
	HashSet<PhysXAreaOverlap, PhysXAreaOverlapHasher> result;
	if (p_area == nullptr || p_area->space == nullptr || p_area->space->scene == nullptr) {
		return result;
	}
	commit_pending_transforms(p_area->space);
	refresh_dirty_shapes();

	PhysXQueryFilterCallback filter;
	filter.server = this;
	filter.collision_mask = p_area->collision_mask;
	filter.collide_with_bodies = true;
	filter.collide_with_areas = p_include_areas;
	filter.pick_ray = false;
	filter.overlap_mode = true;
	if (p_area->actor != nullptr) {
		filter.exclude_actors.insert(p_area->actor);
	}

	for (int i = 0; i < p_area->shapes.size(); i++) {
		const PhysXShapeAttachment &attachment = p_area->shapes.write[i];
		if (attachment.disabled || attachment.shape == nullptr) {
			continue;
		}
		if (attachment.px_shape == nullptr || p_area->actor == nullptr) {
			continue;
		}
		// The PhysX shape of the area already has the right geometry, scale and pose.
		const physx::PxTransform pose = p_area->actor->getGlobalPose() * attachment.px_shape->getLocalPose();
		PhysXOverlapCollector collector;
		p_area->space->scene->overlap(attachment.px_shape->getGeometry(), pose, collector, physx_make_query_filter_data(p_area->collision_mask), &filter);
		for (const physx::PxOverlapHit &hit : collector.hits) {
			if (hit.actor == nullptr || hit.shape == nullptr) {
				continue;
			}
			const bool is_trigger_shape = (hit.shape->getFlags() & physx::PxShapeFlag::eTRIGGER_SHAPE) != physx::PxShapeFlags(0);
			if (is_trigger_shape) {
				PhysXArea3D **other_area = actor_to_area.getptr(hit.actor);
				if (other_area == nullptr || *other_area == p_area || *other_area == p_area->space->default_area || !(*other_area)->monitorable) {
					continue;
				}
				PhysXAreaOverlap overlap;
				overlap.other = *other_area;
				overlap.is_area = true;
				overlap.other_shape = find_area_shape_index(*other_area, hit.shape);
				overlap.self_shape = i;
				result.insert(overlap);
			} else {
				PhysXBody3D **other_body = actor_to_body.getptr(hit.actor);
				if (other_body == nullptr) {
					continue;
				}
				PhysXAreaOverlap overlap;
				overlap.other = *other_body;
				overlap.is_area = false;
				overlap.other_shape = find_body_shape_index(*other_body, hit.shape);
				overlap.self_shape = i;
				result.insert(overlap);
			}
		}
	}
	return result;
}

void PhysXPhysicsServer3D::queue_trigger_events(const physx::PxTriggerPair *p_pairs, physx::PxU32 p_count) {
	for (physx::PxU32 i = 0; i < p_count; i++) {
		const physx::PxTriggerPair &pair = p_pairs[i];
		if (pair.flags.isSet(physx::PxTriggerPairFlag::eREMOVED_SHAPE_TRIGGER) || pair.flags.isSet(physx::PxTriggerPairFlag::eREMOVED_SHAPE_OTHER)) {
			// Reported because a shape is going away: whoever removed the shape already invalidated
			// the overlap, so this report is stale.
			continue;
		}
		if (pair.triggerActor == nullptr || pair.otherActor == nullptr || pair.triggerShape == nullptr || pair.otherShape == nullptr) {
			continue;
		}
		PhysXTriggerEvent event;
		event.area_actor = pair.triggerActor;
		event.other_actor = pair.otherActor;
		event.area_shape = pair.triggerShape;
		event.other_shape = pair.otherShape;
		event.enter = pair.status == physx::PxPairFlag::eNOTIFY_TOUCH_FOUND;
		trigger_events.push_back(event);
	}
}

void PhysXPhysicsServer3D::apply_trigger_events(PhysXSpace3D *p_space) {
	// Runs right after fetchResults(), still on the stepping thread, where the shapes of the pairs are
	// still alive and the actor tables are safe to read.
	for (const PhysXTriggerEvent &event : trigger_events) {
		PhysXArea3D *area = area_from_actor(event.area_actor);
		PhysXBody3D *body = body_from_actor(event.other_actor);
		if (area == nullptr || body == nullptr || area->space != p_space) {
			continue;
		}
		update_area_overlap(area, body, event.other_shape, event.area_shape, event.enter);
	}
	trigger_events.clear();
}

void PhysXPhysicsServer3D::update_area_overlap(PhysXArea3D *p_area, PhysXBody3D *p_body, physx::PxShape *p_body_shape, physx::PxShape *p_area_shape, bool p_enter) {
	PhysXAreaOverlap overlap;
	overlap.other = p_body;
	overlap.is_area = false;
	overlap.other_shape = find_body_shape_index(p_body, p_body_shape);
	overlap.self_shape = find_area_shape_index(p_area, p_area_shape);
	if (p_enter) {
		// Godot reports every body the mask of the area accepts, whether or not the body would be
		// affected by it, which is the rule the filter shader and the overlap query already apply.
		if ((p_area->collision_mask & p_body->collision_layer) == 0 || p_area->overlapping.has(overlap)) {
			return;
		}
		p_area->overlapping.insert(overlap);
		queue_area_event(p_area, overlap, PS3DE::AREA_BODY_ADDED);
	} else if (p_area->overlapping.erase(overlap)) {
		// Leaving is reported even when the mask no longer matches: the object did overlap before.
		queue_area_event(p_area, overlap, PS3DE::AREA_BODY_REMOVED);
	}
}

void PhysXPhysicsServer3D::queue_area_event(PhysXArea3D *p_area, const PhysXAreaOverlap &p_overlap, int p_status) {
	const Callable &callback = p_overlap.is_area ? p_area->area_monitor_callback : p_area->monitor_callback;
	if (!callback.is_valid()) {
		return;
	}
	PhysXAreaEvent event;
	event.area_rid = p_area->rid;
	event.status = p_status;
	event.other_shape = p_overlap.other_shape;
	event.self_shape = p_overlap.self_shape;
	event.is_area = p_overlap.is_area;
	if (p_overlap.is_area) {
		PhysXArea3D *other_area = static_cast<PhysXArea3D *>(p_overlap.other);
		if (other_area == nullptr) {
			return;
		}
		event.other_rid = other_area->rid;
		event.other_instance_id = other_area->instance_id;
	} else {
		PhysXBody3D *other_body = static_cast<PhysXBody3D *>(p_overlap.other);
		if (other_body == nullptr) {
			return;
		}
		event.other_rid = other_body->rid;
		event.other_instance_id = other_body->instance_id;
	}
	// Delivered by flush_queries() on the main thread, like the contact and force callbacks.
	pending_area_events.push_back(event);
}

void PhysXPhysicsServer3D::seed_area_overlaps(PhysXArea3D *p_area) {
	// The trigger pair of a body is created with the actor, not with the callback, so a callback that
	// is installed while bodies are already inside would never see their enter event. The current
	// overlaps are reported once through the same bookkeeping the trigger events use.
	const HashSet<PhysXAreaOverlap, PhysXAreaOverlapHasher> current = compute_area_overlaps(p_area, p_area->area_monitor_callback.is_valid());
	for (const PhysXAreaOverlap &overlap : current) {
		if (p_area->overlapping.has(overlap)) {
			continue;
		}
		p_area->overlapping.insert(overlap);
		queue_area_event(p_area, overlap, overlap.is_area ? PS3DE::AREA_BODY_ADDED : PS3DE::AREA_BODY_ADDED);
	}
}

void PhysXPhysicsServer3D::drop_area_reports(PhysXArea3D *p_area, bool p_is_area) {
	// Keeps the overlaps that belong to the other callback, so reinstalling one callback does not turn
	// the objects that are inside into duplicates for the other one.
	Vector<PhysXAreaOverlap> kept;
	for (const PhysXAreaOverlap &overlap : p_area->overlapping) {
		if (overlap.is_area != p_is_area) {
			kept.push_back(overlap);
		}
	}
	p_area->overlapping.clear();
	for (const PhysXAreaOverlap &overlap : kept) {
		p_area->overlapping.insert(overlap);
	}
}

void PhysXPhysicsServer3D::invalidate_body_overlaps(PhysXBody3D *p_body, int p_shape_index, bool p_reseed) {
	// PhysX drops the trigger pairs of an actor or a shape when they are rebuilt and does not report a
	// lost touch for them, so the bookkeeping is dropped here and the removal is reported instead of
	// waiting for a pair that never comes. A negative index invalidates every shape of the body; when
	// the shapes are only rebuilt, p_reseed makes the areas report the ones that are still overlapping.
	for (PhysXSpace3D *space : all_spaces) {
		for (PhysXArea3D *area : space->areas) {
			Vector<PhysXAreaOverlap> removals;
			for (const PhysXAreaOverlap &overlap : area->overlapping) {
				if (!overlap.is_area && overlap.other == p_body && (p_shape_index < 0 || overlap.other_shape == p_shape_index)) {
					removals.push_back(overlap);
				}
			}
			if (removals.is_empty()) {
				continue;
			}
			for (const PhysXAreaOverlap &overlap : removals) {
				area->overlapping.erase(overlap);
				queue_area_event(area, overlap, PS3DE::AREA_BODY_REMOVED);
			}
			if (p_reseed) {
				area->seed_pending = true;
			}
		}
	}
}

void PhysXPhysicsServer3D::invalidate_area_overlaps(PhysXArea3D *p_area, int p_shape_index, bool p_reseed) {
	// Same as invalidate_body_overlaps(), for an area: its own overlaps and the ones other areas
	// reported for it.
	for (PhysXSpace3D *space : all_spaces) {
		for (PhysXArea3D *area : space->areas) {
			Vector<PhysXAreaOverlap> removals;
			for (const PhysXAreaOverlap &overlap : area->overlapping) {
				const bool own = area == p_area && (p_shape_index < 0 || overlap.self_shape == p_shape_index);
				const bool other_area_entry = overlap.is_area && overlap.other == p_area && (p_shape_index < 0 || overlap.other_shape == p_shape_index);
				if (own || other_area_entry) {
					removals.push_back(overlap);
				}
			}
			if (removals.is_empty()) {
				continue;
			}
			for (const PhysXAreaOverlap &overlap : removals) {
				area->overlapping.erase(overlap);
				queue_area_event(area, overlap, overlap.is_area ? PS3DE::AREA_BODY_REMOVED : PS3DE::AREA_BODY_REMOVED);
			}
			if (p_reseed) {
				area->seed_pending = true;
			}
		}
	}
}

void PhysXPhysicsServer3D::poll_area_area_overlaps(PhysXSpace3D *p_space) {
	// PhysX never reports trigger/trigger pairs, so the area to area part of a monitoring callback
	// still needs the post-step query. Only areas that read area overlaps pay for it.
	for (PhysXArea3D *area : p_space->areas) {
		if (area == p_space->default_area || area->space != p_space || !area->area_monitor_callback.is_valid()) {
			continue;
		}
		const HashSet<PhysXAreaOverlap, PhysXAreaOverlapHasher> current = compute_area_overlaps(area, true);
		for (const PhysXAreaOverlap &overlap : current) {
			if (overlap.is_area && !area->overlapping.has(overlap)) {
				area->overlapping.insert(overlap);
				queue_area_event(area, overlap, PS3DE::AREA_BODY_ADDED);
			}
		}
		Vector<PhysXAreaOverlap> removals;
		for (const PhysXAreaOverlap &overlap : area->overlapping) {
			if (overlap.is_area && !current.has(overlap)) {
				removals.push_back(overlap);
			}
		}
		for (const PhysXAreaOverlap &overlap : removals) {
			area->overlapping.erase(overlap);
			queue_area_event(area, overlap, PS3DE::AREA_BODY_REMOVED);
		}
	}
}

void PhysXPhysicsServer3D::step_soft_bodies(PhysXSpace3D *p_space, real_t p_step) {
	if (p_space->soft_bodies.is_empty()) {
		return;
	}
	Vector<PhysXArea3D *> areas;
	for (PhysXArea3D *area : p_space->areas) {
		if (area != p_space->default_area && area->actor != nullptr && (area->gravity_override_mode != PS3DE::AREA_SPACE_OVERRIDE_DISABLED || area->wind.force_magnitude > CMP_EPSILON)) {
			areas.push_back(area);
		}
	}
	areas.sort_custom<PhysXAreaPrioritySort>();

	LocalVector<PhysXWind3D> winds;
	for (PhysXSoftBody3D *soft_body : p_space->soft_bodies) {
		if (!soft_body->is_simulated()) {
			continue;
		}
		const AABB bounds = soft_body->get_bounds();
		const physx::PxBoxGeometry bounds_geometry(to_px(bounds.size * (real_t)0.5) + physx::PxVec3(0.001f));
		const physx::PxTransform bounds_pose(to_px(bounds.get_center()));

		Vector3 gravity;
		bool gravity_finished = false;
		winds.clear();
		for (const PhysXArea3D *area : areas) {
			if ((area->collision_mask & soft_body->collision_layer) == 0) {
				continue;
			}
			bool inside = false;
			for (const PhysXShapeAttachment &attachment : area->shapes) {
				if (attachment.px_shape != nullptr && physx::PxGeometryQuery::overlap(attachment.px_shape->getGeometry(), area->actor->getGlobalPose() * attachment.px_shape->getLocalPose(), bounds_geometry, bounds_pose)) {
					inside = true;
					break;
				}
			}
			if (!inside) {
				continue;
			}
			if (!gravity_finished && area->gravity_override_mode != PS3DE::AREA_SPACE_OVERRIDE_DISABLED) {
				apply_area_override(gravity, get_area_gravity(area, bounds.get_center()), area->gravity_override_mode, gravity_finished);
			}
			if (area->wind.force_magnitude > CMP_EPSILON) {
				winds.push_back(area->wind);
			}
		}
		if (!gravity_finished && p_space->default_area != nullptr) {
			gravity += get_area_gravity(p_space->default_area, bounds.get_center());
		}
		soft_body->step(this, gravity, winds, p_step);
	}
}

// Moves a kinematic body to its new transform.
void PhysXPhysicsServer3D::step_kinematic_body(PhysXBody3D *p_body, real_t p_step) {
	if (p_body->actor == nullptr || !p_body->transform_dirty) {
		// The actor was released (the body left its space) after the transform was queued.
		p_body->transform_dirty = false;
		p_body->transform_committed = false;
		return;
	}
	physx::PxRigidDynamic *kinematic = static_cast<physx::PxRigidDynamic *>(p_body->actor);
	const physx::PxTransform source = to_px(p_body->prev_transform);
	const physx::PxTransform target = to_px(p_body->transform);
	if (p_body->transform_committed) {
		// Queries already needed the new transform. Undo that so the body moves there with a velocity.
		kinematic->setGlobalPose(source);
	}
	kinematic->setKinematicTarget(target);

	if (p_step > CMP_EPSILON) {
		p_body->kinematic_linear_velocity = to_godot(target.p - source.p) / p_step;
		physx::PxQuat rotation = target.q * source.q.getConjugate();
		if (rotation.w < 0.0f) {
			rotation = -rotation;
		}
		physx::PxReal angle = 0.0f;
		physx::PxVec3 axis;
		rotation.toRadiansAndUnitAxis(angle, axis);
		p_body->kinematic_angular_velocity = to_godot(axis) * ((real_t)angle / p_step);
	}
	p_body->transform_dirty = false;
	p_body->transform_committed = false;
	p_body->prev_transform = p_body->transform;
}

// Records the bodies that were simulated by the last step, and the ones that just stopped.
void PhysXPhysicsServer3D::collect_active_bodies(PhysXSpace3D *p_space) {
	auto queue_sync = [p_space](PhysXBody3D *p_body) {
		if (!p_body->sync_queued) {
			p_body->sync_queued = true;
			p_space->sync_bodies.push_back(p_body->rid);
		}
	};

	LocalVector<RID> previous_bodies = std::move(p_space->active_bodies);
	p_space->active_bodies.clear();
	physx::PxU32 actor_count = 0;
	physx::PxActor **actors = p_space->scene->getActiveActors(actor_count);
	for (physx::PxU32 i = 0; i < actor_count; i++) {
		PhysXBody3D *body = body_from_actor(actors[i]);
		if (body != nullptr) {
			body->active_step = p_space->step_count;
			p_space->active_bodies.push_back(body->rid);
			queue_sync(body);
		}
	}
	// Bodies that fell asleep need one more update to learn about it.
	for (const RID &rid : previous_bodies) {
		PhysXBody3D *body = body_owner.get_or_null(rid);
		if (body != nullptr && body->space == p_space && body->active_step != p_space->step_count) {
			queue_sync(body);
		}
	}
}

void PhysXPhysicsServer3D::step_space(PhysXSpace3D *p_space, real_t p_step) {
	if (p_space == nullptr || p_space->scene == nullptr) {
		return;
	}
	ensure_space_scene(p_space);
	if (p_space->scene == nullptr) {
		return;
	}
	refresh_dirty_shapes();
	p_space->step_count++;
	// Contact positions are collected here and published to the space with a single locked swap
	// at the end of the step, so space_get_contacts() can be called from the main thread while
	// this thread steps the scene.
	Vector<Vector3> debug_contacts;

	const Vector3 scene_gravity = get_space_gravity(p_space);
	PhysXArea3D *default_area = p_space->default_area;

	// Cache the bodies overlapped by each affecting area, ordered from highest to
	// lowest priority. The four override modes have distinct combine/stop semantics,
	// so selecting only the highest-priority area is not sufficient.
	Vector<PhysXArea3D *> affecting_areas;
	for (PhysXArea3D *area : p_space->areas) {
		if (area != default_area &&
				(area->gravity_override_mode != PS3DE::AREA_SPACE_OVERRIDE_DISABLED ||
						area->linear_damp_override_mode != PS3DE::AREA_SPACE_OVERRIDE_DISABLED ||
						area->angular_damp_override_mode != PS3DE::AREA_SPACE_OVERRIDE_DISABLED)) {
			affecting_areas.push_back(area);
		}
	}
	affecting_areas.sort_custom<PhysXAreaPrioritySort>();

	Vector<PhysXAreaInfluence> area_influences;
	for (PhysXArea3D *area : affecting_areas) {
		PhysXAreaInfluence influence;
		influence.area = area;
		const HashSet<PhysXAreaOverlap, PhysXAreaOverlapHasher> overlaps = compute_area_overlaps(area, false);
		for (const PhysXAreaOverlap &overlap : overlaps) {
			if (!overlap.is_area) {
				influence.bodies.insert(static_cast<PhysXBody3D *>(overlap.other));
			}
		}
		area_influences.push_back(influence);
	}

	for (PhysXBody3D *body : p_space->moving_kinematics) {
		body->kinematic_linear_velocity = Vector3();
		body->kinematic_angular_velocity = Vector3();
	}
	for (PhysXBody3D *body : p_space->pending_kinematics) {
		step_kinematic_body(body, p_step);
	}
	p_space->moving_kinematics = p_space->pending_kinematics;
	p_space->pending_kinematics.clear();

	for (PhysXBody3D *body : p_space->bodies) {
		if (body->actor == nullptr || body->mode == PS3DE::BODY_MODE_STATIC) {
			continue;
		}
		if (!body->is_dynamic()) {
			body->contacts.clear();
			continue;
		}
		physx::PxRigidDynamic *dynamic = static_cast<physx::PxRigidDynamic *>(body->actor);
		bool sleeping = dynamic->isSleeping();
		if (sleeping && body->total_environment_valid && area_influences.is_empty()) {
			continue;
		}

		// Areas are visited from the highest priority to the lowest. The space itself comes last.
		Vector3 gravity;
		real_t linear_damp = 0.0;
		real_t angular_damp = 0.0;
		bool gravity_finished = false;
		bool linear_damp_finished = false;
		bool angular_damp_finished = false;
		const Vector3 position = to_godot(dynamic->getGlobalPose().p);
		for (const PhysXAreaInfluence &influence : area_influences) {
			if (!influence.bodies.has(body)) {
				continue;
			}
			const PhysXArea3D *area = influence.area;
			if (!gravity_finished && area->gravity_override_mode != PS3DE::AREA_SPACE_OVERRIDE_DISABLED) {
				apply_area_override(gravity, get_area_gravity(area, position), area->gravity_override_mode, gravity_finished);
			}
			if (!linear_damp_finished) {
				apply_area_override(linear_damp, area->linear_damp, area->linear_damp_override_mode, linear_damp_finished);
			}
			if (!angular_damp_finished) {
				apply_area_override(angular_damp, area->angular_damp, area->angular_damp_override_mode, angular_damp_finished);
			}
		}
		if (default_area != nullptr) {
			if (!gravity_finished) {
				gravity += get_area_gravity(default_area, position);
			}
			if (!linear_damp_finished) {
				linear_damp += default_area->linear_damp;
			}
			if (!angular_damp_finished) {
				angular_damp += default_area->angular_damp;
			}
		}
		linear_damp = body->linear_damp + (body->linear_damp_mode == PS3DE::BODY_DAMP_MODE_COMBINE ? linear_damp : (real_t)0.0);
		angular_damp = body->angular_damp + (body->angular_damp_mode == PS3DE::BODY_DAMP_MODE_COMBINE ? angular_damp : (real_t)0.0);
		gravity *= body->gravity_scale;

		// A resting body has to react when the gravity that keeps it there changes.
		if (sleeping && !gravity.is_equal_approx(body->total_gravity)) {
			dynamic->wakeUp();
			sleeping = false;
		}
		body->total_gravity = gravity;
		body->total_linear_damp = linear_damp;
		body->total_angular_damp = angular_damp;
		body->total_environment_valid = true;
		if (sleeping) {
			continue;
		}

		// Contacts from the previous step were consumed by flush_queries() before this step.
		body->contacts.clear();
		if (body->omit_force_integration) {
			linear_damp = 0.0;
			angular_damp = 0.0;
		}
		if (dynamic->getLinearDamping() != (physx::PxReal)linear_damp) {
			dynamic->setLinearDamping((physx::PxReal)MAX(linear_damp, (real_t)0.0));
		}
		if (dynamic->getAngularDamping() != (physx::PxReal)angular_damp) {
			dynamic->setAngularDamping((physx::PxReal)MAX(angular_damp, (real_t)0.0));
		}
		if (body->omit_force_integration) {
			continue;
		}

		// These forces are part of the environment of the body, so they must not keep it awake.
		const Vector3 extra_acceleration = gravity - scene_gravity;
		if (extra_acceleration != Vector3()) {
			dynamic->addForce(to_px(extra_acceleration), physx::PxForceMode::eACCELERATION, false);
		}
		if (body->constant_force != Vector3()) {
			dynamic->addForce(to_px(body->constant_force), physx::PxForceMode::eFORCE, false);
		}
		if (body->constant_torque != Vector3()) {
			dynamic->addTorque(to_px(body->constant_torque), physx::PxForceMode::eFORCE, false);
		}
	}

	step_soft_bodies(p_space, p_step);

	p_space->scene->simulate((physx::PxReal)p_step);
	p_space->scene->fetchResults(true);
	// Overlaps of the areas, reported by PhysX as trigger pairs while the scene was stepping.
	apply_trigger_events(p_space);

	physx::PxSimulationStatistics statistics;
	p_space->scene->getSimulationStatistics(statistics);
	p_space->contact_pairs_last_step = (int)statistics.nbDiscreteContactPairsTotal;
	p_space->active_transforms_last_step = (int)(statistics.nbActiveDynamicBodies + statistics.nbActiveKinematicBodies);

	collect_active_bodies(p_space);

	// Contacts collected by the simulation event callback.
	for (const PhysXContactEvent &event : contact_events) {
		PhysXBody3D *body = event.body;
		if (body->contacts_step != p_space->step_count) {
			// Bodies that were sleeping before this step still hold their old contacts.
			body->contacts_step = p_space->step_count;
			body->contacts.clear();
		}
		if ((int)body->contacts.size() < body->max_contacts_reported) {
			body->contacts.push_back(event.contact);
		} else if (!body->contacts.is_empty()) {
			// The buffer is full, so only the deepest contacts are kept.
			int shallowest = 0;
			for (int i = 1; i < body->contacts.size(); i++) {
				if (body->contacts[i].depth < body->contacts[shallowest].depth) {
					shallowest = i;
				}
			}
			if (event.contact.depth > body->contacts[shallowest].depth) {
				body->contacts.write[shallowest] = event.contact;
			}
		}
		if ((int)debug_contacts.size() < p_space->debug_max_contacts) {
			debug_contacts.push_back(event.contact.position);
		}
	}
	contact_events.clear();
	{
		MutexLock lock(p_space->debug_contacts_mutex);
		p_space->debug_contacts = debug_contacts;
	}

	// Area monitoring: the body overlaps were reported by the trigger pairs above, the area to area
	// ones still need a query (see poll_area_area_overlaps()).
	{
		Vector<PhysXArea3D *> areas;
		for (PhysXArea3D *area : p_space->areas) {
			areas.push_back(area);
		}
		for (PhysXArea3D *area : areas) {
			if (area->space != p_space) {
				continue;
			}
			if (area->seed_pending) {
				area->seed_pending = false;
				seed_area_overlaps(area);
			}
		}
	}
	poll_area_area_overlaps(p_space);
}

void PhysXPhysicsServer3D::step(real_t p_step) {
	if (!active) {
		return;
	}
	stepping.set();
	last_step = p_step;
	update_dirty_joints();
	Vector<PhysXSpace3D *> spaces;
	for (PhysXSpace3D *space : active_spaces) {
		spaces.push_back(space);
	}
	for (PhysXSpace3D *space : spaces) {
		step_space(space, p_step);
	}
	// Cache debug counters here: monitors may be sampled while the physics thread is stepping.
	monitor_active_bodies.set(_count_active_objects());
	monitor_collision_pairs.set(_count_collision_pairs());
	int active_transforms = 0;
	for (PhysXSpace3D *space : active_spaces) {
		active_transforms += space->active_transforms_last_step;
	}
	monitor_active_transforms.set(active_transforms);
	stepping.clear();
}

// Debug monitors appear in the editor Debugger > Monitors tab under "Custom Monitors".
void PhysXPhysicsServer3D::_register_debug_monitors() {
	Performance *performance = Performance::get_singleton();
	if (performance == nullptr || monitors_registered) {
		return;
	}
	performance->add_custom_monitor("physx_3d/active_bodies", callable_mp_static(&PhysXPhysicsServer3D::_monitor_active_bodies), Vector<Variant>());
	performance->add_custom_monitor("physx_3d/collision_pairs", callable_mp_static(&PhysXPhysicsServer3D::_monitor_collision_pairs), Vector<Variant>());
	performance->add_custom_monitor("physx_3d/active_transforms", callable_mp_static(&PhysXPhysicsServer3D::_monitor_active_transforms), Vector<Variant>());
	monitors_registered = true;
}

void PhysXPhysicsServer3D::_unregister_debug_monitors() {
	Performance *performance = Performance::get_singleton();
	if (performance == nullptr || !monitors_registered) {
		return;
	}
	performance->remove_custom_monitor("physx_3d/active_bodies");
	performance->remove_custom_monitor("physx_3d/collision_pairs");
	performance->remove_custom_monitor("physx_3d/active_transforms");
	monitors_registered = false;
}

double PhysXPhysicsServer3D::_monitor_active_bodies() {
	const PhysXPhysicsServer3D *server = singleton;
	return server != nullptr ? (double)server->monitor_active_bodies.get() : 0.0;
}

double PhysXPhysicsServer3D::_monitor_collision_pairs() {
	const PhysXPhysicsServer3D *server = singleton;
	return server != nullptr ? (double)server->monitor_collision_pairs.get() : 0.0;
}

double PhysXPhysicsServer3D::_monitor_active_transforms() {
	const PhysXPhysicsServer3D *server = singleton;
	return server != nullptr ? (double)server->monitor_active_transforms.get() : 0.0;
}

void PhysXSimulationEventCallback::onTrigger(physx::PxTriggerPair *p_pairs, physx::PxU32 p_count) {
	// This is called by fetchResults() on the thread that steps the simulation, before the actors and
	// shapes are resolved, so only the raw pairs are recorded here.
	if (server == nullptr) {
		return;
	}
	server->queue_trigger_events(p_pairs, p_count);
}

void PhysXSimulationEventCallback::onContact(const physx::PxContactPairHeader &p_pair_header, const physx::PxContactPair *p_pairs, physx::PxU32 p_nb_pairs) {
	// This is called by fetchResults() on the thread that steps the simulation.
	if (server == nullptr || p_pair_header.flags.isSet(physx::PxContactPairHeaderFlag::eREMOVED_ACTOR_0) || p_pair_header.flags.isSet(physx::PxContactPairHeaderFlag::eREMOVED_ACTOR_1)) {
		return;
	}
	PhysXBody3D *bodies[2] = { server->body_from_actor(p_pair_header.actors[0]), server->body_from_actor(p_pair_header.actors[1]) };
	if (bodies[0] == nullptr || bodies[1] == nullptr) {
		return;
	}
	const bool wants_debug = bodies[0]->space != nullptr && bodies[0]->space->debug_max_contacts > 0;
	bool wants_contacts[2];
	for (int side = 0; side < 2; side++) {
		const PhysXBody3D *body = bodies[side];
		wants_contacts[side] = body->mode != PS3DE::BODY_MODE_STATIC && (wants_debug || (body->max_contacts_reported > 0 && (body->collision_mask & bodies[1 - side]->collision_layer) != 0));
	}
	if (!wants_contacts[0] && !wants_contacts[1]) {
		return;
	}

	physx::PxContactPairPoint points[physx::PxContactBuffer::MAX_CONTACTS];
	for (physx::PxU32 i = 0; i < p_nb_pairs; i++) {
		const physx::PxContactPair &pair = p_pairs[i];
		if (pair.contactCount == 0 || pair.flags.isSet(physx::PxContactPairFlag::eREMOVED_SHAPE_0) || pair.flags.isSet(physx::PxContactPairFlag::eREMOVED_SHAPE_1)) {
			continue;
		}
		const int shape_indices[2] = { server->find_body_shape_index(bodies[0], pair.shapes[0]), server->find_body_shape_index(bodies[1], pair.shapes[1]) };
		const physx::PxU32 point_count = pair.extractContacts(points, physx::PxContactBuffer::MAX_CONTACTS);
		for (physx::PxU32 c = 0; c < point_count; c++) {
			const physx::PxContactPairPoint &point = points[c];
			for (int side = 0; side < 2; side++) {
				PhysXBody3D *body = bodies[side];
				PhysXBody3D *other = bodies[1 - side];
				if (!wants_contacts[side] || point.separation > body->contacts_depth_threshold) {
					continue;
				}
				const real_t sign = side == 0 ? 1.0 : -1.0;
				PhysXContactEvent event;
				event.body = body;
				PhysXContact3D &contact = event.contact;
				contact.collider_rid = other->rid;
				contact.collider_id = other->instance_id;
				contact.local_shape = shape_indices[side];
				contact.collider_shape = shape_indices[1 - side];
				contact.position = to_godot(point.position);
				contact.normal = to_godot(point.normal) * sign;
				contact.impulse = to_godot(point.impulse) * sign;
				contact.local_velocity = server->get_body_velocity_at_point(body, contact.position);
				contact.collider_velocity = server->get_body_velocity_at_point(other, contact.position);
				contact.depth = -(real_t)point.separation;
				server->contact_events.push_back(event);
			}
		}
	}
}

void PhysXContactModifyCallback::onContactModify(physx::PxContactModifyPair *const p_pairs, physx::PxU32 p_count) {
	// This is called from the worker threads of the simulation, so it may only read from the bodies.
	for (physx::PxU32 i = 0; i < p_count; i++) {
		physx::PxContactModifyPair &pair = p_pairs[i];
		if (server == nullptr || pair.actor[0] == nullptr || pair.actor[1] == nullptr) {
			continue;
		}
		// The actor user data is a PhysXBody3D for bodies and a PhysXArea3D for areas, so the
		// actor is resolved through the server tables instead of being cast blindly.
		physx::PxActor *actor0 = const_cast<physx::PxRigidActor *>(pair.actor[0]);
		physx::PxActor *actor1 = const_cast<physx::PxRigidActor *>(pair.actor[1]);
		const PhysXBody3D *body0 = server->body_from_actor(actor0);
		const PhysXBody3D *body1 = server->body_from_actor(actor1);
		if (body0 == nullptr || body1 == nullptr) {
			continue;
		}

		// A body whose mask does not include the other one affects it without being affected.
		if (body0->is_dynamic() && !body_reacts_to(body0, body1)) {
			pair.contacts.setInvMassScale0(0.0f);
			pair.contacts.setInvInertiaScale0(0.0f);
		}
		if (body1->is_dynamic() && !body_reacts_to(body1, body0)) {
			pair.contacts.setInvMassScale1(0.0f);
			pair.contacts.setInvInertiaScale1(0.0f);
		}

		if (needs_material_modify(body0, body1)) {
			const physx::PxReal friction = (physx::PxReal)Math::abs(MIN(body0->friction, body1->friction));
			const physx::PxReal bounce = (physx::PxReal)CLAMP(body0->bounce + body1->bounce, (real_t)0.0, (real_t)1.0);
			for (physx::PxU32 c = 0; c < pair.contacts.size(); c++) {
				pair.contacts.setStaticFriction(c, friction);
				pair.contacts.setDynamicFriction(c, friction);
				pair.contacts.setRestitution(c, bounce);
			}
		}

		if (body0->has_surface_velocity() || body1->has_surface_velocity()) {
			for (physx::PxU32 c = 0; c < pair.contacts.size(); c++) {
				const Vector3 point = to_godot(pair.contacts.getPoint(c));
				const Vector3 normal = to_godot(pair.contacts.getNormal(c));
				// The solver drives the velocity of the first body relative to the second one to this value.
				const Vector3 velocity = body_surface_velocity(body1, point) - body_surface_velocity(body0, point);
				pair.contacts.setTargetVelocity(c, to_px(velocity.slide(normal)));
			}
		}
	}
}

physx::PxFilterFlags PhysXSimulationFilterCallback::pairFound(physx::PxU64 p_pair_id, physx::PxFilterObjectAttributes p_attributes0, physx::PxFilterData p_filter_data0, const physx::PxActor *p_actor0, const physx::PxShape *p_shape0, physx::PxFilterObjectAttributes p_attributes1, physx::PxFilterData p_filter_data1, const physx::PxActor *p_actor1, const physx::PxShape *p_shape1, physx::PxPairFlags &p_pair_flags) {
	if (server == nullptr) {
		return physx::PxFilterFlag::eSUPPRESS;
	}
	const PhysXBody3D *body0 = server->body_from_actor(const_cast<physx::PxActor *>(p_actor0));
	const PhysXBody3D *body1 = server->body_from_actor(const_cast<physx::PxActor *>(p_actor1));
	if (body0 == nullptr || body1 == nullptr || body0->collision_exceptions.has(body1->rid) || body1->collision_exceptions.has(body0->rid)) {
		return physx::PxFilterFlag::eSUPPRESS;
	}

	const bool reacts0 = body_reacts_to(body0, body1);
	const bool reacts1 = body_reacts_to(body1, body0);
	const bool reports0 = body0->max_contacts_reported > 0 && body0->mode != PS3DE::BODY_MODE_STATIC && (body0->collision_mask & body1->collision_layer) != 0;
	const bool reports1 = body1->max_contacts_reported > 0 && body1->mode != PS3DE::BODY_MODE_STATIC && (body1->collision_mask & body0->collision_layer) != 0;
	const bool debug = body0->space != nullptr && body0->space->debug_max_contacts > 0;
	const bool solve = reacts0 || reacts1;
	if (!solve && !reports0 && !reports1) {
		return physx::PxFilterFlag::eSUPPRESS;
	}

	p_pair_flags = physx::PxPairFlag::eDETECT_DISCRETE_CONTACT;
	if (solve) {
		p_pair_flags |= physx::PxPairFlag::eSOLVE_CONTACT | physx::PxPairFlag::eDETECT_CCD_CONTACT;
		const bool one_sided = (body0->is_dynamic() && !reacts0) || (body1->is_dynamic() && !reacts1);
		if (one_sided || body0->has_surface_velocity() || body1->has_surface_velocity() || needs_material_modify(body0, body1)) {
			p_pair_flags |= physx::PxPairFlag::eMODIFY_CONTACTS;
		}
	}
	if (reports0 || reports1 || debug) {
		p_pair_flags |= physx::PxPairFlag::eNOTIFY_TOUCH_FOUND | physx::PxPairFlag::eNOTIFY_TOUCH_PERSISTS | physx::PxPairFlag::eNOTIFY_CONTACT_POINTS;
	}
	return physx::PxFilterFlag::eDEFAULT;
}
