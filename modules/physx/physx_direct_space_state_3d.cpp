/**************************************************************************/
/*  physx_direct_space_state_3d.cpp                                       */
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

#include "geometry/PxGeometryQuery.h"
#include "geometry/PxGeometryQueryFlags.h"
#include "physx_physics_server_3d.h"

namespace {

bool query_accepts(PhysXPhysicsServer3D *p_server, physx::PxActor *p_actor, const physx::PxShape *p_shape, uint32_t p_mask, bool p_bodies, bool p_areas, bool p_pick_ray, const HashSet<physx::PxActor *> &p_exclude) {
	if (p_actor == nullptr || p_shape == nullptr) {
		return false;
	}
	if (p_exclude.has(p_actor)) {
		return false;
	}
	const bool is_trigger = (p_shape->getFlags() & physx::PxShapeFlag::eTRIGGER_SHAPE) != physx::PxShapeFlags(0);
	if (is_trigger && !p_areas) {
		return false;
	}
	if (!is_trigger && !p_bodies) {
		return false;
	}
	const uint32_t layer = p_shape->getSimulationFilterData().word0;
	if ((p_mask & layer) == 0) {
		return false;
	}
	if (p_pick_ray && p_server != nullptr) {
		if (is_trigger) {
			PhysXArea3D *area = p_server->area_from_actor(p_actor);
			if (area != nullptr && !area->ray_pickable) {
				return false;
			}
		} else {
			PhysXBody3D *body = p_server->body_from_actor(p_actor);
			if (body != nullptr && !body->ray_pickable) {
				return false;
			}
		}
	}
	return true;
}

HashSet<physx::PxActor *> actors_from_exclude(PhysXPhysicsServer3D *p_server, const HashSet<RID> &p_exclude) {
	HashSet<physx::PxActor *> result;
	for (const RID &rid : p_exclude) {
		if (PhysXBody3D *body = p_server->get_body(rid)) {
			if (body->actor != nullptr) {
				result.insert(body->actor);
			}
		} else if (PhysXArea3D *area = p_server->get_area(rid)) {
			if (area->actor != nullptr) {
				result.insert(area->actor);
			}
		}
	}
	return result;
}

PhysXQueryFilterCallback make_filter(PhysXPhysicsServer3D *p_server, uint32_t p_mask, bool p_bodies, bool p_areas, bool p_pick_ray, const HashSet<RID> &p_exclude, bool p_overlap_mode) {
	PhysXQueryFilterCallback filter;
	filter.server = p_server;
	filter.collision_mask = p_mask;
	filter.collide_with_bodies = p_bodies;
	filter.collide_with_areas = p_areas;
	filter.pick_ray = p_pick_ray;
	filter.overlap_mode = p_overlap_mode;
	filter.exclude_actors = actors_from_exclude(p_server, p_exclude);
	return filter;
}

bool fill_collider(PhysXPhysicsServer3D *p_server, physx::PxActor *p_actor, physx::PxShape *p_shape, RID &r_rid, ObjectID &r_collider_id, int &r_shape_index) {
	if (PhysXBody3D *body = p_server->body_from_actor(p_actor)) {
		r_rid = body->rid;
		r_collider_id = body->instance_id;
		r_shape_index = p_server->find_body_shape_index(body, p_shape);
		return true;
	}
	if (PhysXArea3D *area = p_server->area_from_actor(p_actor)) {
		r_rid = area->rid;
		r_collider_id = area->instance_id;
		r_shape_index = p_server->find_area_shape_index(area, p_shape);
		return true;
	}
	return false;
}

struct SweepHitInfo {
	bool hit = false;
	real_t distance = 0.0;
	Vector3 position;
	Vector3 normal;
	physx::PxActor *actor = nullptr;
	physx::PxShape *shape = nullptr;
};

bool geometry_supports_sweep(const physx::PxGeometry *p_geometry) {
	switch (p_geometry->getType()) {
		case physx::PxGeometryType::eSPHERE:
		case physx::PxGeometryType::eCAPSULE:
		case physx::PxGeometryType::eBOX:
		case physx::PxGeometryType::eCONVEXMESH:
			return true;
		default:
			return false;
	}
}

// Sweeps `p_geometry` from `p_pose` along `p_motion`. Falls back to overlap bisection for
// geometry types PhysX cannot sweep (triangle mesh, heightfield, plane).
SweepHitInfo sweep_geometry(physx::PxScene *p_scene, const physx::PxGeometry *p_geometry, const Transform3D &p_pose, const Vector3 &p_motion, real_t p_inflation, PhysXQueryFilterCallback &p_filter) {
	SweepHitInfo info;
	const real_t motion_length = p_motion.length();
	if (motion_length <= CMP_EPSILON || p_scene == nullptr) {
		return info;
	}
	const Vector3 unit_dir = p_motion / motion_length;
	const physx::PxQueryFilterData filter_data = physx_make_query_filter_data(p_filter.collision_mask);
	const physx::PxGeometryQueryFlags query_flags(physx::PxGeometryQueryFlag::eDEFAULT);

	if (geometry_supports_sweep(p_geometry)) {
		physx::PxSweepBuffer sweep_buffer;
		const bool found = p_scene->sweep(*p_geometry, to_px(p_pose), to_px(unit_dir), (physx::PxReal)motion_length, sweep_buffer, physx::PxHitFlag::eDEFAULT, filter_data, &p_filter, nullptr, (physx::PxReal)p_inflation, query_flags);
		if (found && sweep_buffer.hasBlock) {
			info.hit = true;
			info.distance = (real_t)sweep_buffer.block.distance;
			info.position = to_godot(sweep_buffer.block.position);
			info.normal = to_godot(sweep_buffer.block.normal);
			info.actor = sweep_buffer.block.actor;
			info.shape = sweep_buffer.block.shape;
		}
		return info;
	}

	// Bisection fallback driven by overlap queries.
	PhysXQueryFilterCallback overlap_filter = p_filter;
	overlap_filter.overlap_mode = true;
	auto overlaps_at = [&](real_t p_fraction, physx::PxOverlapHit *r_first_hit) -> bool {
		const Transform3D pose = p_pose.translated(p_motion * p_fraction);
		physx::PxOverlapHit hits[16];
		physx::PxOverlapBuffer buffer(hits, 16);
		p_scene->overlap(*p_geometry, to_px(pose), buffer, filter_data, &overlap_filter, nullptr, physx::PxGeometryQueryFlags(physx::PxGeometryQueryFlag::eDEFAULT));
		if (buffer.nbTouches > 0 && r_first_hit != nullptr) {
			*r_first_hit = buffer.touches[0];
		}
		return buffer.nbTouches > 0;
	};

	physx::PxOverlapHit first_hit;
	if (!overlaps_at(1.0, &first_hit)) {
		return info;
	}
	real_t safe = 0.0;
	real_t unsafe = 1.0;
	for (int i = 0; i < 24; i++) {
		const real_t mid = (safe + unsafe) * 0.5f;
		if (overlaps_at(mid, nullptr)) {
			unsafe = mid;
		} else {
			safe = mid;
		}
	}
	overlaps_at(unsafe, &first_hit);
	info.hit = true;
	info.distance = motion_length * unsafe;
	info.actor = first_hit.actor;
	info.shape = first_hit.shape;
	// Normal/position are refined by the caller with computePenetration when needed.
	info.normal = -unit_dir;
	info.position = p_pose.origin + p_motion * unsafe;
	return info;
}

} // namespace

physx::PxQueryHitType::Enum PhysXQueryFilterCallback::preFilter(const physx::PxFilterData &p_filter_data, const physx::PxShape *p_shape, const physx::PxRigidActor *p_actor, physx::PxHitFlags &p_query_flags) {
	(void)p_filter_data;
	(void)p_query_flags;
	if (!query_accepts(server, const_cast<physx::PxActor *>(static_cast<const physx::PxActor *>(p_actor)), p_shape, collision_mask, collide_with_bodies, collide_with_areas, pick_ray, exclude_actors)) {
		return physx::PxQueryHitType::eNONE;
	}
	return overlap_mode ? physx::PxQueryHitType::eTOUCH : physx::PxQueryHitType::eBLOCK;
}

physx::PxQueryHitType::Enum PhysXQueryFilterCallback::postFilter(const physx::PxFilterData &p_filter_data, const physx::PxQueryHit &p_hit, const physx::PxShape *p_shape, const physx::PxRigidActor *p_actor) {
	(void)p_filter_data;
	(void)p_hit;
	if (!query_accepts(server, const_cast<physx::PxActor *>(static_cast<const physx::PxActor *>(p_actor)), p_shape, collision_mask, collide_with_bodies, collide_with_areas, pick_ray, exclude_actors)) {
		return physx::PxQueryHitType::eNONE;
	}
	return overlap_mode ? physx::PxQueryHitType::eTOUCH : physx::PxQueryHitType::eBLOCK;
}

bool PhysXDirectSpaceState3D::intersect_ray(const PS3DT::RayParameters &p_parameters, PS3DT::RayResult &r_result) {
	ERR_FAIL_NULL_V(server, false);
	ERR_FAIL_NULL_V(space, false);
	server->ensure_space_scene(space);
	ERR_FAIL_NULL_V(space->scene, false);
	if (server->stepping) {
		return false;
	}
	server->commit_pending_transforms(space);
	server->refresh_dirty_shapes();

	const Vector3 from = p_parameters.from;
	const Vector3 to = p_parameters.to;
	const Vector3 delta = to - from;
	const real_t length = delta.length();
	if (length <= CMP_EPSILON) {
		return false;
	}
	const Vector3 unit_dir = delta / length;

	PhysXQueryFilterCallback filter = make_filter(server, p_parameters.collision_mask, p_parameters.collide_with_bodies, p_parameters.collide_with_areas, p_parameters.pick_ray, p_parameters.exclude, false);

	physx::PxHitFlags hit_flags = physx::PxHitFlag::eDEFAULT;
	if (p_parameters.hit_back_faces) {
		hit_flags |= physx::PxHitFlag::eMESH_BOTH_SIDES;
	}
	const physx::PxQueryFilterData filter_data = physx_make_query_filter_data(p_parameters.collision_mask);
	const physx::PxGeometryQueryFlags query_flags(physx::PxGeometryQueryFlag::eDEFAULT);

	// Retry while excluding hits that contain the ray origin when they must be ignored.
	for (int attempt = 0; attempt < 8; attempt++) {
		physx::PxRaycastBuffer raycast_buffer;
		const bool found = space->scene->raycast(to_px(from), to_px(unit_dir), (physx::PxReal)length, raycast_buffer, hit_flags, filter_data, &filter, nullptr, query_flags);
		if (!found || !raycast_buffer.hasBlock) {
			return false;
		}
		const physx::PxRaycastHit &hit = raycast_buffer.block;
		RID collider_rid;
		ObjectID collider_id;
		int shape_index = 0;
		if (!fill_collider(server, hit.actor, hit.shape, collider_rid, collider_id, shape_index)) {
			filter.exclude_actors.insert(hit.actor);
			continue;
		}
		if (!p_parameters.hit_from_inside && hit.actor != nullptr && hit.shape != nullptr) {
			// If the origin is inside the hit shape, ignore this hit (Godot semantics).
			const physx::PxRigidActor *actor = hit.shape->getActor();
			const Transform3D shape_pose = to_godot(actor->getGlobalPose()) * to_godot(hit.shape->getLocalPose());
			if (hit.shape->getGeometry().getType() != physx::PxGeometryType::ePLANE) {
				const physx::PxGeometry &geom = hit.shape->getGeometry();
				if (physx::PxGeometryQuery::pointDistance(to_px(from), geom, to_px(shape_pose)) == 0.0f) {
					filter.exclude_actors.insert(hit.actor);
					continue;
				}
			}
		}
		r_result.position = to_godot(hit.position);
		r_result.normal = to_godot(hit.normal);
		r_result.rid = collider_rid;
		r_result.collider_id = collider_id;
		r_result.shape = shape_index;
		r_result.face_index = (int)hit.faceIndex;
		// Remap the cooked triangle index back to the source mesh index when possible.
		if (hit.shape != nullptr && hit.shape->getGeometry().getType() == physx::PxGeometryType::eTRIANGLEMESH) {
			const physx::PxTriangleMeshGeometry &mesh_geom = static_cast<const physx::PxTriangleMeshGeometry &>(hit.shape->getGeometry());
			if (mesh_geom.triangleMesh != nullptr && mesh_geom.triangleMesh->getTrianglesRemap() != nullptr && hit.faceIndex < mesh_geom.triangleMesh->getNbTriangles()) {
				r_result.face_index = (int)mesh_geom.triangleMesh->getTrianglesRemap()[hit.faceIndex];
			}
		}
		return true;
	}
	return false;
}

int PhysXDirectSpaceState3D::intersect_point(const PS3DT::PointParameters &p_parameters, PS3DT::ShapeResult *r_results, int p_result_max) {
	ERR_FAIL_NULL_V(server, 0);
	ERR_FAIL_NULL_V(space, 0);
	ERR_FAIL_NULL_V_MSG(space->scene, 0, "intersect_point called on a space without a PhysX scene.");
	if (p_result_max <= 0) {
		return 0;
	}
	server->ensure_space_scene(space);
	server->commit_pending_transforms(space);
	server->refresh_dirty_shapes();
	ERR_FAIL_NULL_V(space->scene, 0);

	PhysXQueryFilterCallback filter = make_filter(server, p_parameters.collision_mask, p_parameters.collide_with_bodies, p_parameters.collide_with_areas, false, p_parameters.exclude, true);

	// Godot's point query tests the point against shapes expanded by their margins;
	// a tiny sphere is the closest PhysX equivalent.
	const physx::PxSphereGeometry sphere_geometry(0.001f);
	LocalVector<physx::PxOverlapHit> hits;
	hits.resize(p_result_max);
	physx::PxOverlapBuffer overlap_buffer(hits.ptr(), (physx::PxU32)p_result_max);
	const physx::PxQueryFilterData filter_data = physx_make_query_filter_data(p_parameters.collision_mask);
	space->scene->overlap(sphere_geometry, physx::PxTransform(to_px(p_parameters.position)), overlap_buffer, filter_data, &filter, nullptr, physx::PxGeometryQueryFlags(physx::PxGeometryQueryFlag::eDEFAULT));

	int count = 0;
	HashSet<uint64_t> seen;
	for (physx::PxU32 i = 0; i < overlap_buffer.nbTouches && count < p_result_max; i++) {
		const physx::PxOverlapHit &hit = overlap_buffer.touches[i];
		RID collider_rid;
		ObjectID collider_id;
		int shape_index = 0;
		if (!fill_collider(server, hit.actor, hit.shape, collider_rid, collider_id, shape_index)) {
			continue;
		}
		const uint64_t key = ((uint64_t)(uintptr_t)hit.actor) ^ ((uint64_t)(uintptr_t)hit.shape << 1);
		if (seen.has(key)) {
			continue;
		}
		seen.insert(key);
		r_results[count].rid = collider_rid;
		r_results[count].collider_id = collider_id;
		r_results[count].shape = shape_index;
		count++;
	}
	return count;
}

int PhysXDirectSpaceState3D::intersect_shape(const PS3DT::ShapeParameters &p_parameters, PS3DT::ShapeResult *r_results, int p_result_max) {
	ERR_FAIL_NULL_V(server, 0);
	ERR_FAIL_NULL_V(space, 0);
	if (p_result_max <= 0) {
		return 0;
	}
	server->ensure_space_scene(space);
	server->commit_pending_transforms(space);
	server->refresh_dirty_shapes();
	ERR_FAIL_NULL_V(space->scene, 0);

	PhysXShape3D *shape = server->get_shape(p_parameters.shape_rid);
	ERR_FAIL_NULL_V(shape, 0);
	if (shape->dirty) {
		server->build_shape_geometry(shape);
	}
	ERR_FAIL_NULL_V(shape->geometry, 0);

	PhysXQueryFilterCallback filter = make_filter(server, p_parameters.collision_mask, p_parameters.collide_with_bodies, p_parameters.collide_with_areas, false, p_parameters.exclude, true);

	// Inflate simple geometries by the query margin for overlap purposes.
	physx::PxBoxGeometry box_geometry;
	physx::PxSphereGeometry sphere_geometry;
	physx::PxCapsuleGeometry capsule_geometry;
	physx::PxGeometryHolder query_holder;
	const physx::PxGeometry *geometry = physx_scaled_geometry(shape, physx_abs_scale(p_parameters.transform.basis), query_holder);
	ERR_FAIL_NULL_V(geometry, 0);
	const real_t margin = p_parameters.margin;
	if (margin > 0.0f) {
		switch (shape->type) {
			case PS3DE::SHAPE_BOX: {
				box_geometry = physx::PxBoxGeometry(to_px(to_godot(shape->box_geometry.halfExtents) + Vector3(margin, margin, margin)));
				geometry = &box_geometry;
			} break;
			case PS3DE::SHAPE_SPHERE: {
				sphere_geometry = physx::PxSphereGeometry(shape->sphere_geometry.radius + (physx::PxReal)margin);
				geometry = &sphere_geometry;
			} break;
			case PS3DE::SHAPE_CAPSULE: {
				capsule_geometry = physx::PxCapsuleGeometry(shape->capsule_geometry.radius + (physx::PxReal)margin, shape->capsule_geometry.halfHeight + (physx::PxReal)margin);
				geometry = &capsule_geometry;
			} break;
			default: {
			} break;
		}
	}

	const Transform3D pose = shape->type == PS3DE::SHAPE_HEIGHTMAP
			? p_parameters.transform.translated(Vector3(0, shape->heightfield_offset_y * physx_abs_scale(p_parameters.transform.basis).y, 0))
			: (shape->type == PS3DE::SHAPE_CAPSULE ? p_parameters.transform * Transform3D(physx_capsule_fix_basis(), Vector3()) : p_parameters.transform);

	LocalVector<physx::PxOverlapHit> hits;
	hits.resize(p_result_max);
	physx::PxOverlapBuffer overlap_buffer(hits.ptr(), (physx::PxU32)p_result_max);
	const physx::PxQueryFilterData filter_data = physx_make_query_filter_data(p_parameters.collision_mask);
	space->scene->overlap(*geometry, to_px(pose), overlap_buffer, filter_data, &filter, nullptr, physx::PxGeometryQueryFlags(physx::PxGeometryQueryFlag::eDEFAULT));

	int count = 0;
	HashSet<uint64_t> seen;
	for (physx::PxU32 i = 0; i < overlap_buffer.nbTouches && count < p_result_max; i++) {
		const physx::PxOverlapHit &hit = overlap_buffer.touches[i];
		RID collider_rid;
		ObjectID collider_id;
		int shape_index = 0;
		if (!fill_collider(server, hit.actor, hit.shape, collider_rid, collider_id, shape_index)) {
			continue;
		}
		const uint64_t key = ((uint64_t)(uintptr_t)hit.actor) ^ ((uint64_t)(uintptr_t)hit.shape << 1);
		if (seen.has(key)) {
			continue;
		}
		seen.insert(key);
		r_results[count].rid = collider_rid;
		r_results[count].collider_id = collider_id;
		r_results[count].shape = shape_index;
		count++;
	}
	return count;
}

bool PhysXDirectSpaceState3D::cast_motion(const PS3DT::ShapeParameters &p_parameters, real_t &p_closest_safe, real_t &p_closest_unsafe, PS3DT::ShapeRestInfo *r_info) {
	ERR_FAIL_NULL_V(server, false);
	ERR_FAIL_NULL_V(space, false);
	server->ensure_space_scene(space);
	server->commit_pending_transforms(space);
	server->refresh_dirty_shapes();
	ERR_FAIL_NULL_V(space->scene, false);

	PhysXShape3D *shape = server->get_shape(p_parameters.shape_rid);
	ERR_FAIL_NULL_V(shape, false);
	if (shape->dirty) {
		server->build_shape_geometry(shape);
	}
	ERR_FAIL_NULL_V(shape->geometry, false);

	const real_t motion_length = p_parameters.motion.length();
	if (motion_length <= CMP_EPSILON) {
		p_closest_safe = 1.0;
		p_closest_unsafe = 1.0;
		return true;
	}

	physx::PxGeometryHolder query_holder;
	const physx::PxGeometry *query_geometry = physx_scaled_geometry(shape, physx_abs_scale(p_parameters.transform.basis), query_holder);
	ERR_FAIL_NULL_V(query_geometry, false);

	Transform3D pose = p_parameters.transform;
	if (shape->type == PS3DE::SHAPE_CAPSULE) {
		pose = pose * Transform3D(physx_capsule_fix_basis(), Vector3());
	} else if (shape->type == PS3DE::SHAPE_HEIGHTMAP) {
		pose.origin.y += shape->heightfield_offset_y * physx_abs_scale(p_parameters.transform.basis).y;
	}

	PhysXQueryFilterCallback filter = make_filter(server, p_parameters.collision_mask, p_parameters.collide_with_bodies, p_parameters.collide_with_areas, false, p_parameters.exclude, false);
	const SweepHitInfo sweep = sweep_geometry(space->scene, query_geometry, pose, p_parameters.motion, p_parameters.margin, filter);
	if (!sweep.hit) {
		p_closest_safe = 1.0;
		p_closest_unsafe = 1.0;
		return true;
	}

	const real_t fraction = CLAMP(sweep.distance / motion_length, 0.0f, 1.0f);
	p_closest_unsafe = fraction;
	// The sweep already accounts for the margin skin, so the safe fraction is the contact itself.
	p_closest_safe = MAX(fraction - 0.0001f, 0.0f);

	if (r_info != nullptr) {
		RID collider_rid;
		ObjectID collider_id;
		int shape_index = 0;
		if (fill_collider(server, sweep.actor, sweep.shape, collider_rid, collider_id, shape_index)) {
			r_info->point = sweep.position;
			r_info->normal = sweep.normal;
			r_info->rid = collider_rid;
			r_info->collider_id = collider_id;
			r_info->shape = shape_index;
			if (PhysXBody3D **body = server->actor_to_body.getptr(sweep.actor)) {
				r_info->linear_velocity = server->get_body_velocity_at_point(*body, sweep.position);
			} else {
				r_info->linear_velocity = Vector3();
			}
		}
	}
	return true;
}

// Collects every touching shape of an overlap query. Results are not limited to a fixed
// buffer size: PhysX delivers them in batches through processTouches().
class PhysXOverlapCollector : public physx::PxOverlapCallback {
	physx::PxOverlapHit batch[32];

public:
	LocalVector<physx::PxOverlapHit> hits;

	PhysXOverlapCollector() :
			physx::PxOverlapCallback(batch, 32) {}

	physx::PxAgain processTouches(const physx::PxOverlapHit *p_buffer, physx::PxU32 p_count) override {
		for (physx::PxU32 i = 0; i < p_count; i++) {
			hits.push_back(p_buffer[i]);
		}
		return true;
	}
};

// Returns the geometry used by a shape query inflated by the query margin. Box, sphere and capsule
// geometry is inflated analytically. Convex and mesh geometry cannot be inflated, so it is returned
// unchanged and its query margin is ignored.
static const physx::PxGeometry *physx_inflate_query_geometry(const physx::PxGeometry &p_geometry, real_t p_margin, physx::PxBoxGeometry &r_box, physx::PxSphereGeometry &r_sphere, physx::PxCapsuleGeometry &r_capsule) {
	const physx::PxReal margin = (physx::PxReal)p_margin;
	switch (p_geometry.getType()) {
		case physx::PxGeometryType::eSPHERE: {
			const physx::PxSphereGeometry &sphere = static_cast<const physx::PxSphereGeometry &>(p_geometry);
			r_sphere = physx::PxSphereGeometry(sphere.radius + margin);
			return &r_sphere;
		}
		case physx::PxGeometryType::eBOX: {
			const physx::PxBoxGeometry &box = static_cast<const physx::PxBoxGeometry &>(p_geometry);
			r_box = physx::PxBoxGeometry(box.halfExtents + physx::PxVec3(margin, margin, margin));
			return &r_box;
		}
		case physx::PxGeometryType::eCAPSULE: {
			const physx::PxCapsuleGeometry &capsule = static_cast<const physx::PxCapsuleGeometry &>(p_geometry);
			r_capsule = physx::PxCapsuleGeometry(capsule.radius + margin, capsule.halfHeight);
			return &r_capsule;
		}
		default:
			return &p_geometry;
	}
}

bool PhysXDirectSpaceState3D::collide_shape(const PS3DT::ShapeParameters &p_parameters, Vector3 *r_results, int p_result_max, int &r_result_count) {
	r_result_count = 0;
	ERR_FAIL_NULL_V(server, false);
	ERR_FAIL_NULL_V(space, false);
	if (p_result_max <= 0) {
		return false;
	}
	server->ensure_space_scene(space);
	server->commit_pending_transforms(space);
	server->refresh_dirty_shapes();
	ERR_FAIL_NULL_V(space->scene, false);

	PhysXShape3D *shape = server->get_shape(p_parameters.shape_rid);
	ERR_FAIL_NULL_V(shape, false);
	if (shape->dirty) {
		server->build_shape_geometry(shape);
	}
	ERR_FAIL_NULL_V(shape->geometry, false);

	Transform3D pose = p_parameters.transform;
	if (shape->type == PS3DE::SHAPE_CAPSULE) {
		pose = pose * Transform3D(physx_capsule_fix_basis(), Vector3());
	} else if (shape->type == PS3DE::SHAPE_HEIGHTMAP) {
		pose.origin.y += shape->heightfield_offset_y * physx_abs_scale(p_parameters.transform.basis).y;
	}

	PhysXQueryFilterCallback filter = make_filter(server, p_parameters.collision_mask, p_parameters.collide_with_bodies, p_parameters.collide_with_areas, false, p_parameters.exclude, true);

	const int max_pairs = p_result_max;
	const physx::PxQueryFilterData filter_data = physx_make_query_filter_data(p_parameters.collision_mask);

	// Godot inflates the query shape by the margin. Overlaps are therefore tested against the
	// inflated geometry, which also reports shapes that are separated by less than the margin.
	physx::PxBoxGeometry inflated_box;
	physx::PxSphereGeometry inflated_sphere;
	physx::PxCapsuleGeometry inflated_capsule;
	physx::PxGeometryHolder query_holder;
	const physx::PxGeometry *query_geometry = physx_scaled_geometry(shape, physx_abs_scale(p_parameters.transform.basis), query_holder);
	ERR_FAIL_NULL_V(query_geometry, false);
	if (p_parameters.margin > 0.0f) {
		query_geometry = physx_inflate_query_geometry(*query_geometry, p_parameters.margin, inflated_box, inflated_sphere, inflated_capsule);
	}

	PhysXOverlapCollector collector;
	space->scene->overlap(*query_geometry, to_px(pose), collector, filter_data, &filter, nullptr, physx::PxGeometryQueryFlags(physx::PxGeometryQueryFlag::eDEFAULT));

	const physx::PxTransform query_transform = to_px(pose);
	int pair_count = 0;
	for (const physx::PxOverlapHit &hit : collector.hits) {
		if (pair_count >= max_pairs) {
			break;
		}
		if (hit.actor == nullptr || hit.shape == nullptr) {
			continue;
		}
		const physx::PxTransform other_transform = hit.actor->getGlobalPose() * hit.shape->getLocalPose();

		const physx::PxGeometry &other_geometry = hit.shape->getGeometry();
		physx::PxVec3 own_point = query_transform.p;
		physx::PxVec3 other_point = other_transform.p;

		// computePenetration returns a direction and depth such that moving the query shape by
		// direction * depth separates it from the other shape. The other shape therefore lies on
		// the -direction side of the query shape.
		physx::PxVec3 direction(0.0f);
		physx::PxF32 depth = 0.0f;
		if (physx::PxGeometryQuery::computePenetration(direction, depth, *query_geometry, query_transform, other_geometry, other_transform)) {
			// Probe from far outside the query shape on the -direction side. The closest point of the
			// query shape to that probe lies on the surface facing the other shape, even when the
			// other shape's origin is inside the query shape.
			physx::PxBounds3 query_bounds;
			physx::PxBounds3 other_bounds;
			physx::PxGeometryQuery::computeGeomBounds(query_bounds, *query_geometry, query_transform);
			physx::PxGeometryQuery::computeGeomBounds(other_bounds, other_geometry, other_transform);
			const physx::PxF32 probe_distance = query_bounds.getDimensions().magnitude() + other_bounds.getDimensions().magnitude() + 1.0f;
			const physx::PxVec3 probe = other_transform.p - direction * probe_distance;
			physx::PxGeometryQuery::pointDistance(probe, *query_geometry, query_transform, &own_point);
			// The first point is the deepest point of the query shape. Moving it by direction * depth
			// carries it onto the surface of the other shape.
			other_point = own_point + direction * depth;
		} else {
			// Shapes that overlap in the query but for which no penetration vector is available
			// (for example, exactly touching shapes) fall back to alternating closest-point projections.
			physx::PxVec3 probe = other_transform.p;
			for (int iteration = 0; iteration < 4; iteration++) {
				physx::PxGeometryQuery::pointDistance(probe, *query_geometry, query_transform, &own_point);
				physx::PxGeometryQuery::pointDistance(own_point, other_geometry, other_transform, &other_point);
				probe = other_point;
			}
		}

		if (r_result_count + 1 < p_result_max * 2) {
			r_results[r_result_count++] = to_godot(own_point);
			r_results[r_result_count++] = to_godot(other_point);
		}
		pair_count++;
	}
	return r_result_count > 0;
}

bool PhysXDirectSpaceState3D::rest_info(const PS3DT::ShapeParameters &p_parameters, PS3DT::ShapeRestInfo *r_info) {
	ERR_FAIL_NULL_V(server, false);
	ERR_FAIL_NULL_V(space, false);
	ERR_FAIL_NULL_V(r_info, false);
	server->ensure_space_scene(space);
	server->commit_pending_transforms(space);
	server->refresh_dirty_shapes();
	ERR_FAIL_NULL_V(space->scene, false);

	PhysXShape3D *shape = server->get_shape(p_parameters.shape_rid);
	ERR_FAIL_NULL_V(shape, false);
	if (shape->dirty) {
		server->build_shape_geometry(shape);
	}
	ERR_FAIL_NULL_V(shape->geometry, false);

	physx::PxGeometryHolder query_holder;
	const physx::PxGeometry *query_geometry = physx_scaled_geometry(shape, physx_abs_scale(p_parameters.transform.basis), query_holder);
	ERR_FAIL_NULL_V(query_geometry, false);

	Transform3D pose = p_parameters.transform;
	if (shape->type == PS3DE::SHAPE_CAPSULE) {
		pose = pose * Transform3D(physx_capsule_fix_basis(), Vector3());
	} else if (shape->type == PS3DE::SHAPE_HEIGHTMAP) {
		pose.origin.y += shape->heightfield_offset_y * physx_abs_scale(p_parameters.transform.basis).y;
	}

	PhysXQueryFilterCallback filter = make_filter(server, p_parameters.collision_mask, p_parameters.collide_with_bodies, p_parameters.collide_with_areas, false, p_parameters.exclude, false);

	// GodotPhysics semantics: cast along the motion, then report the contact at the unsafe fraction.
	if (p_parameters.motion.length() > CMP_EPSILON) {
		const SweepHitInfo sweep = sweep_geometry(space->scene, query_geometry, pose, p_parameters.motion, p_parameters.margin, filter);
		if (sweep.hit) {
			RID collider_rid;
			ObjectID collider_id;
			int shape_index = 0;
			if (fill_collider(server, sweep.actor, sweep.shape, collider_rid, collider_id, shape_index)) {
				r_info->point = sweep.position;
				r_info->normal = sweep.normal;
				r_info->rid = collider_rid;
				r_info->collider_id = collider_id;
				r_info->shape = shape_index;
				if (PhysXBody3D **body = server->actor_to_body.getptr(sweep.actor)) {
					r_info->linear_velocity = server->get_body_velocity_at_point(*body, sweep.position);
				} else {
					r_info->linear_velocity = Vector3();
				}
				return true;
			}
		}
	}

	// Fallback (Jolt semantics): closest overlap within the margin at the given transform.
	PhysXQueryFilterCallback overlap_filter = make_filter(server, p_parameters.collision_mask, p_parameters.collide_with_bodies, p_parameters.collide_with_areas, false, p_parameters.exclude, true);
	physx::PxOverlapHit hits[16];
	physx::PxOverlapBuffer overlap_buffer(hits, 16);
	const physx::PxQueryFilterData filter_data = physx_make_query_filter_data(p_parameters.collision_mask);
	space->scene->overlap(*query_geometry, to_px(pose), overlap_buffer, filter_data, &overlap_filter, nullptr, physx::PxGeometryQueryFlags(physx::PxGeometryQueryFlag::eDEFAULT));
	if (overlap_buffer.nbTouches == 0) {
		return false;
	}
	const physx::PxOverlapHit &hit = overlap_buffer.touches[0];
	RID collider_rid;
	ObjectID collider_id;
	int shape_index = 0;
	if (!fill_collider(server, hit.actor, hit.shape, collider_rid, collider_id, shape_index)) {
		return false;
	}
	const Transform3D other_pose = to_godot(hit.actor->getGlobalPose()) * to_godot(hit.shape->getLocalPose());
	physx::PxVec3 direction;
	physx::PxF32 depth = 0.0f;
	Vector3 normal;
	Vector3 point;
	if (physx::PxGeometryQuery::computePenetration(direction, depth, *query_geometry, to_px(pose), hit.shape->getGeometry(), to_px(other_pose))) {
		normal = to_godot(direction);
		physx::PxVec3 closest_other;
		physx::PxGeometryQuery::pointDistance(to_px(pose.origin), hit.shape->getGeometry(), to_px(other_pose), &closest_other);
		point = to_godot(closest_other);
	} else {
		normal = (pose.origin - other_pose.origin).normalized();
		point = pose.origin;
	}
	r_info->point = point;
	r_info->normal = normal;
	r_info->rid = collider_rid;
	r_info->collider_id = collider_id;
	r_info->shape = shape_index;
	if (PhysXBody3D **body = server->actor_to_body.getptr(hit.actor)) {
		r_info->linear_velocity = server->get_body_velocity_at_point(*body, point);
	} else {
		r_info->linear_velocity = Vector3();
	}
	return true;
}

Vector3 PhysXDirectSpaceState3D::get_closest_point_to_object_volume(RID p_object, const Vector3 p_point) const {
	ERR_FAIL_NULL_V(server, Vector3());
	PhysXBody3D *body = server->get_body(p_object);
	PhysXArea3D *area = body == nullptr ? server->get_area(p_object) : nullptr;
	ERR_FAIL_COND_V(body == nullptr && area == nullptr, Vector3());

	Vector3 best_point = p_point;
	real_t best_distance_sq = Math::INF;
	bool found = false;
	auto consider = [&](PhysXShape3D *p_shape, const Transform3D &p_world_pose) {
		if (p_shape == nullptr || p_shape->dirty || p_shape->geometry == nullptr) {
			return;
		}
		physx::PxVec3 closest;
		physx::PxGeometryHolder holder;
		const physx::PxGeometry *geometry = physx_scaled_geometry(p_shape, physx_abs_scale(p_world_pose.basis), holder);
		if (geometry == nullptr) {
			return;
		}
		const physx::PxReal dist_sq = physx::PxGeometryQuery::pointDistance(to_px(p_point), *geometry, to_px(p_world_pose), &closest);
		if (dist_sq < 0.0f) {
			return;
		}
		if ((real_t)dist_sq < best_distance_sq) {
			best_distance_sq = (real_t)dist_sq;
			best_point = to_godot(closest);
			found = true;
		}
	};

	if (body != nullptr) {
		const Transform3D body_transform = server->get_body_transform(body);
		for (const PhysXShapeAttachment &attachment : body->shapes) {
			if (attachment.shape != nullptr && !attachment.disabled) {
				consider(attachment.shape, server->shape_world_transform(attachment.shape, body_transform, attachment.transform));
			}
		}
	} else {
		for (const PhysXShapeAttachment &attachment : area->shapes) {
			if (attachment.shape != nullptr && !attachment.disabled) {
				consider(attachment.shape, server->shape_world_transform(attachment.shape, area->transform, attachment.transform));
			}
		}
	}
	return found ? best_point : p_point;
}

bool PhysXPhysicsServer3D::body_test_motion(RID p_body, const PS3DT::MotionParameters &p_parameters, PS3DT::MotionResult *r_result) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);
	if (body->space == nullptr) {
		if (r_result != nullptr) {
			r_result->travel = Vector3();
			r_result->remainder = p_parameters.motion;
			r_result->collision_depth = 0.0;
			r_result->collision_safe_fraction = 1.0;
			r_result->collision_unsafe_fraction = 1.0;
			r_result->collision_count = 0;
		}
		return false;
	}
	ensure_space_scene(body->space);
	ERR_FAIL_NULL_V(body->space->scene, false);
	commit_pending_transforms(body->space);
	refresh_dirty_shapes();

	const real_t margin = MAX(p_parameters.margin, 0.0001f);
	const int max_collisions = CLAMP(p_parameters.max_collisions, 1, PS3DT::MotionResult::MAX_COLLISIONS);

	HashSet<RID> exclude_rids;
	for (const RID &exclude_rid : p_parameters.exclude_bodies) {
		exclude_rids.insert(exclude_rid);
	}
	// Exclude objects given by ObjectID.
	for (PhysXBody3D *other : body->space->bodies) {
		if (p_parameters.exclude_objects.has(other->instance_id)) {
			exclude_rids.insert(other->rid);
		}
	}
	PhysXQueryFilterCallback filter = make_filter(this, body->collision_mask, true, false, false, exclude_rids, false);
	if (body->actor != nullptr) {
		filter.exclude_actors.insert(body->actor);
	}
	PhysXQueryFilterCallback overlap_filter = filter;
	overlap_filter.overlap_mode = true;

	Transform3D transform = p_parameters.from;

	auto shape_world_pose = [&](PhysXShape3D *p_shape, const Transform3D &p_from, const Transform3D &p_attachment) {
		return shape_world_transform(p_shape, p_from, p_attachment);
	};

	// Recovery: push out of any initial penetration.
	Vector3 recovery;
	for (int iteration = 0; iteration < 4; iteration++) {
		bool recovered_any = false;
		for (int i = 0; i < body->shapes.size() && !recovered_any; i++) {
			PhysXShapeAttachment &attachment = body->shapes.write[i];
			if (attachment.disabled || attachment.shape == nullptr || attachment.shape->type == PS3DE::SHAPE_SEPARATION_RAY) {
				continue;
			}
			PhysXShape3D *shape = attachment.shape;
			if (shape->dirty) {
				build_shape_geometry(shape);
			}
			if (shape->geometry == nullptr) {
				continue;
			}
			const Transform3D pose = shape_world_pose(shape, transform, attachment.transform);
			physx::PxGeometryHolder query_holder;
			const physx::PxGeometry *query_geometry = physx_scaled_geometry(shape, physx_abs_scale(pose.basis), query_holder);
			if (query_geometry == nullptr) {
				continue;
			}
			physx::PxOverlapHit hits[16];
			physx::PxOverlapBuffer overlap_buffer(hits, 16);
			const physx::PxQueryFilterData filter_data = physx_make_query_filter_data(body->collision_mask);
			body->space->scene->overlap(*query_geometry, to_px(pose), overlap_buffer, filter_data, &overlap_filter, nullptr, physx::PxGeometryQueryFlags(physx::PxGeometryQueryFlag::eDEFAULT));
			for (physx::PxU32 h = 0; h < overlap_buffer.nbTouches; h++) {
				const physx::PxOverlapHit &hit = overlap_buffer.touches[h];
				if (hit.actor == nullptr || hit.shape == nullptr) {
					continue;
				}
				if ((hit.shape->getFlags() & physx::PxShapeFlag::eTRIGGER_SHAPE) != physx::PxShapeFlags(0)) {
					continue;
				}
				const Transform3D other_pose = to_godot(hit.actor->getGlobalPose()) * to_godot(hit.shape->getLocalPose());
				physx::PxVec3 direction;
				physx::PxF32 depth = 0.0f;
				if (physx::PxGeometryQuery::computePenetration(direction, depth, *query_geometry, to_px(pose), hit.shape->getGeometry(), to_px(other_pose))) {
					const Vector3 push = to_godot(direction) * (real_t)depth;
					transform.origin += push + to_godot(direction) * margin;
					recovery += push;
					recovered_any = true;
					break;
				}
			}
		}
		if (!recovered_any) {
			break;
		}
	}
	const bool recovered = recovery.length() > CMP_EPSILON;

	// Cast along the motion.
	real_t safe_fraction = 1.0;
	real_t unsafe_fraction = 1.0;
	bool hit_any = false;
	SweepHitInfo best_sweep;
	int best_local_shape = -1;
	const real_t motion_length = p_parameters.motion.length();

	if (motion_length > CMP_EPSILON) {
		for (int i = 0; i < body->shapes.size(); i++) {
			PhysXShapeAttachment &attachment = body->shapes.write[i];
			if (attachment.disabled || attachment.shape == nullptr || attachment.shape->type == PS3DE::SHAPE_SEPARATION_RAY) {
				continue;
			}
			PhysXShape3D *shape = attachment.shape;
			if (shape->dirty) {
				build_shape_geometry(shape);
			}
			if (shape->geometry == nullptr) {
				continue;
			}
			const Transform3D pose = shape_world_pose(shape, transform, attachment.transform);
			physx::PxGeometryHolder query_holder;
			const physx::PxGeometry *query_geometry = physx_scaled_geometry(shape, physx_abs_scale(pose.basis), query_holder);
			if (query_geometry == nullptr) {
				continue;
			}
			const SweepHitInfo sweep = sweep_geometry(body->space->scene, query_geometry, pose, p_parameters.motion, margin, filter);
			if (sweep.hit) {
				const real_t fraction = CLAMP(sweep.distance / motion_length, 0.0f, 1.0f);
				if (fraction < unsafe_fraction) {
					unsafe_fraction = fraction;
					best_sweep = sweep;
					best_local_shape = i;
				}
			}
		}
		hit_any = unsafe_fraction < 1.0f;
		if (hit_any) {
			safe_fraction = MAX(unsafe_fraction - margin / motion_length, 0.0f);
			// The sweep inflation already accounts for the margin skin; keep safe == unsafe for
			// shapes where the fraction is meaningful, mirroring cast_motion.
			safe_fraction = unsafe_fraction;
			(void)best_local_shape;
		}
	}

	// Separation ray shapes: recorded as an extra floor contact when enabled.
	bool separation_hit = false;
	SweepHitInfo separation_sweep;
	int separation_local_shape = -1;
	if (p_parameters.collide_separation_ray) {
		for (int i = 0; i < body->shapes.size(); i++) {
			PhysXShapeAttachment &attachment = body->shapes.write[i];
			if (attachment.disabled || attachment.shape == nullptr || attachment.shape->type != PS3DE::SHAPE_SEPARATION_RAY) {
				continue;
			}
			const Dictionary data = attachment.shape->data;
			const real_t ray_length = data.get("length", 0.05f);
			const Transform3D ray_transform = transform * attachment.transform;
			const Vector3 ray_dir = ray_transform.basis.orthonormalized().xform(Vector3(0, 0, 1));
			physx::PxRaycastBuffer mutable_buffer;
			const physx::PxQueryFilterData filter_data = physx_make_query_filter_data(body->collision_mask);
			const bool found = body->space->scene->raycast(to_px(ray_transform.origin), to_px(ray_dir.normalized()), (physx::PxReal)ray_length, mutable_buffer, physx::PxHitFlag::eDEFAULT, filter_data, &filter, nullptr, physx::PxGeometryQueryFlags(physx::PxGeometryQueryFlag::eDEFAULT));
			if (found && mutable_buffer.hasBlock) {
				separation_hit = true;
				separation_sweep.hit = true;
				separation_sweep.distance = (real_t)mutable_buffer.block.distance;
				separation_sweep.position = to_godot(mutable_buffer.block.position);
				separation_sweep.normal = to_godot(mutable_buffer.block.normal);
				separation_sweep.actor = mutable_buffer.block.actor;
				separation_sweep.shape = mutable_buffer.block.shape;
				separation_local_shape = i;
				break;
			}
		}
	}

	const bool collided = hit_any || separation_hit || (recovered && p_parameters.recovery_as_collision);

	if (r_result == nullptr) {
		return collided;
	}

	r_result->collision_count = 0;
	r_result->collision_depth = 0.0;

	if (!collided) {
		r_result->travel = recovery + p_parameters.motion;
		r_result->remainder = Vector3();
		r_result->collision_safe_fraction = 1.0;
		r_result->collision_unsafe_fraction = 1.0;
		return false;
	}

	// Gather contact details at the unsafe position.
	const Transform3D final_transform = transform.translated(p_parameters.motion * unsafe_fraction);
	Vector<PS3DT::MotionCollision> collisions;

	for (int i = 0; i < body->shapes.size(); i++) {
		PhysXShapeAttachment &attachment = body->shapes.write[i];
		if (attachment.disabled || attachment.shape == nullptr) {
			continue;
		}
		PhysXShape3D *shape = attachment.shape;
		if (shape->dirty) {
			build_shape_geometry(shape);
		}
		if (shape->geometry == nullptr) {
			continue;
		}
		const Transform3D pose = shape_world_pose(shape, final_transform, attachment.transform);
		physx::PxGeometryHolder query_holder;
		const physx::PxGeometry *query_geometry = physx_scaled_geometry(shape, physx_abs_scale(pose.basis), query_holder);
		if (query_geometry == nullptr) {
			continue;
		}
		physx::PxOverlapHit hits[32];
		physx::PxOverlapBuffer overlap_buffer(hits, 32);
		const physx::PxQueryFilterData filter_data = physx_make_query_filter_data(body->collision_mask);
		body->space->scene->overlap(*query_geometry, to_px(pose), overlap_buffer, filter_data, &overlap_filter, nullptr, physx::PxGeometryQueryFlags(physx::PxGeometryQueryFlag::eDEFAULT));
		for (physx::PxU32 h = 0; h < overlap_buffer.nbTouches; h++) {
			const physx::PxOverlapHit &hit = overlap_buffer.touches[h];
			if (hit.actor == nullptr || hit.shape == nullptr) {
				continue;
			}
			if ((hit.shape->getFlags() & physx::PxShapeFlag::eTRIGGER_SHAPE) != physx::PxShapeFlags(0)) {
				continue;
			}
			RID collider_rid;
			ObjectID collider_id;
			int collider_shape_index = 0;
			if (!fill_collider(this, hit.actor, hit.shape, collider_rid, collider_id, collider_shape_index)) {
				continue;
			}
			PS3DT::MotionCollision collision;
			collision.collider = collider_rid;
			collision.collider_id = collider_id;
			collision.collider_shape = collider_shape_index;
			collision.local_shape = i;
			const Transform3D other_pose = to_godot(hit.actor->getGlobalPose()) * to_godot(hit.shape->getLocalPose());
			physx::PxVec3 direction;
			physx::PxF32 depth = 0.0f;
			bool have_penetration = physx::PxGeometryQuery::computePenetration(direction, depth, *query_geometry, to_px(pose), hit.shape->getGeometry(), to_px(other_pose));
			if (have_penetration) {
				collision.normal = to_godot(direction);
				collision.depth = (real_t)depth;
			} else {
				// Just touching (within the margin skin): use the sweep contact if this is the best hit.
				if (hit_any && hit.actor == best_sweep.actor && hit.shape == best_sweep.shape) {
					collision.normal = best_sweep.normal;
					collision.position = best_sweep.position;
				} else {
					collision.normal = (pose.origin - other_pose.origin).normalized();
				}
				collision.depth = margin;
			}
			if (collision.position == Vector3()) {
				physx::PxVec3 closest_other;
				const physx::PxReal dist = physx::PxGeometryQuery::pointDistance(to_px(pose.origin), hit.shape->getGeometry(), to_px(other_pose), &closest_other);
				collision.position = dist >= 0.0f ? to_godot(closest_other) : pose.origin;
			}
			if (PhysXBody3D **other_body = actor_to_body.getptr(hit.actor)) {
				collision.collider_velocity = get_body_linear_velocity(*other_body);
				collision.collider_angular_velocity = get_body_angular_velocity(*other_body);
			}
			bool duplicate = false;
			for (const PS3DT::MotionCollision &existing : collisions) {
				if (existing.collider == collision.collider && existing.collider_shape == collision.collider_shape && existing.local_shape == collision.local_shape) {
					duplicate = true;
					break;
				}
			}
			if (!duplicate) {
				collisions.push_back(collision);
			}
		}
	}

	if (collisions.is_empty()) {
		// Fall back to the best sweep hit (e.g. contact exactly at the margin skin).
		const SweepHitInfo &fallback = separation_hit ? separation_sweep : best_sweep;
		if (fallback.hit && fallback.actor != nullptr) {
			RID collider_rid;
			ObjectID collider_id;
			int collider_shape_index = 0;
			if (fill_collider(this, fallback.actor, fallback.shape, collider_rid, collider_id, collider_shape_index)) {
				PS3DT::MotionCollision collision;
				collision.collider = collider_rid;
				collision.collider_id = collider_id;
				collision.collider_shape = collider_shape_index;
				collision.local_shape = separation_hit ? separation_local_shape : best_local_shape;
				collision.position = fallback.position;
				collision.normal = fallback.normal;
				collision.depth = separation_hit ? 0.0f : margin;
				if (PhysXBody3D **other_body = actor_to_body.getptr(fallback.actor)) {
					collision.collider_velocity = get_body_linear_velocity(*other_body);
					collision.collider_angular_velocity = get_body_angular_velocity(*other_body);
				}
				collisions.push_back(collision);
			}
		}
	}

	// Deepest collision first, capped at the requested maximum.
	for (int i = 0; i < collisions.size(); i++) {
		for (int j = i + 1; j < collisions.size(); j++) {
			if (collisions[j].depth > collisions[i].depth) {
				PS3DT::MotionCollision temporary = collisions.write[i];
				collisions.write[i] = collisions.write[j];
				collisions.write[j] = temporary;
			}
		}
	}
	const int store_count = MIN((int)collisions.size(), max_collisions);
	for (int i = 0; i < store_count; i++) {
		r_result->collisions[i] = collisions[i];
	}
	r_result->collision_count = store_count;
	if (store_count > 0) {
		r_result->collision_depth = r_result->collisions[0].depth;
	}

	r_result->travel = recovery + p_parameters.motion * safe_fraction;
	r_result->remainder = p_parameters.motion - p_parameters.motion * safe_fraction;
	r_result->collision_safe_fraction = safe_fraction;
	r_result->collision_unsafe_fraction = unsafe_fraction;
	return true;
}
