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

#include "PxImmediateMode.h"
#include "geometry/PxGeometryQuery.h"
#include "geometry/PxGeometryQueryFlags.h"
#include "geomutils/PxContactBuffer.h"
#include "physx_physics_server_3d.h"

namespace {

// Penetrations shallower than this do not count as blocking when casting a shape. It absorbs the
// numeric noise of shapes that slide along a surface without entering it.
constexpr real_t CAST_TOLERANCE = 0.00005;
// Distance between the safe and unsafe positions at which a cast stops refining.
constexpr real_t CAST_PRECISION = 0.0001;

// Same tuning as the other Godot physics backends.
constexpr int MOTION_RECOVERY_ITERATIONS = 4;
constexpr real_t MOTION_RECOVERY_FACTOR = 0.4;
constexpr real_t MOTION_MIN_CONTACT_DEPTH_FACTOR = 0.05;
constexpr real_t MOTION_MIN_MARGIN = 0.0001;

bool is_trigger_shape(const physx::PxShape *p_shape) {
	return p_shape->getFlags().isSet(physx::PxShapeFlag::eTRIGGER_SHAPE);
}

bool query_accepts(PhysXPhysicsServer3D *p_server, physx::PxActor *p_actor, const physx::PxShape *p_shape, uint32_t p_mask, bool p_bodies, bool p_areas, bool p_pick_ray, const HashSet<physx::PxActor *> &p_exclude) {
	if (p_actor == nullptr || p_shape == nullptr) {
		return false;
	}
	if ((p_mask & p_shape->getSimulationFilterData().word0) == 0) {
		return false;
	}
	const bool is_trigger = is_trigger_shape(p_shape);
	if (is_trigger ? !p_areas : !p_bodies) {
		return false;
	}
	if (p_exclude.has(p_actor)) {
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

// Brings the scene of `p_space` up to date with the server state. Returns null when it cannot be queried.
physx::PxScene *prepare_scene(PhysXPhysicsServer3D *p_server, PhysXSpace3D *p_space, const char *p_query_name) {
	ERR_FAIL_NULL_V(p_server, nullptr);
	ERR_FAIL_NULL_V(p_space, nullptr);
	ERR_FAIL_COND_V_MSG(p_server->is_stepping(), nullptr, vformat("%s must not be called while the physics space is being stepped.", p_query_name));
	p_server->ensure_space_scene(p_space);
	ERR_FAIL_NULL_V(p_space->scene, nullptr);
	p_server->commit_pending_transforms(p_space);
	p_server->refresh_dirty_shapes();
	return p_space->scene;
}

// A shape used to query the scene: either a PhysX geometry or a separation ray, which PhysX does not have.
struct QueryShape {
	const physx::PxGeometry *shared_geometry = nullptr;
	physx::PxGeometryHolder scaled_geometry;
	physx::PxTransform pose{ physx::PxIdentity };
	physx::PxBounds3 bounds;
	// Longest step a cast may take without the risk of jumping over an obstacle.
	real_t cast_step = 0.05;
	int index = 0;

	bool is_ray = false;
	bool slide_on_slope = false;
	physx::PxVec3 ray_direction{ 0.0f, 0.0f, 1.0f };
	physx::PxReal ray_length = 0.0f;

	const physx::PxGeometry &geometry() const { return shared_geometry != nullptr ? *shared_geometry : scaled_geometry.any(); }
	physx::PxTransform pose_at(const physx::PxVec3 &p_offset) const { return physx::PxTransform(pose.p + p_offset, pose.q); }

	// `p_transform` is the world transform of the shape as seen by Godot.
	bool setup(PhysXPhysicsServer3D *p_server, PhysXShape3D *p_shape, const Transform3D &p_transform) {
		if (p_shape->type == PS3DE::SHAPE_SEPARATION_RAY) {
			const Dictionary data = p_shape->data;
			const Vector3 axis = p_transform.basis.get_column(Vector3::AXIS_Z);
			const real_t axis_length = axis.length();
			if (axis_length <= CMP_EPSILON) {
				return false;
			}
			is_ray = true;
			slide_on_slope = data.get("slide_on_slope", false);
			ray_length = (physx::PxReal)((real_t)data.get("length", 1.0) * axis_length);
			ray_direction = to_px(axis / axis_length);
			pose = physx::PxTransform(to_px(p_transform.origin));
			bounds = physx::PxBounds3::boundsOfPoints(pose.p, pose.p + ray_direction * ray_length);
			return true;
		}

		if (p_shape->dirty) {
			p_server->build_shape_geometry(p_shape);
		}
		if (p_shape->geometry == nullptr) {
			return false;
		}
		const physx::PxGeometry *geometry_at_scale = physx_scaled_geometry(p_shape, physx_abs_scale(p_transform.basis), scaled_geometry);
		if (geometry_at_scale == nullptr) {
			return false;
		}
		shared_geometry = geometry_at_scale == p_shape->geometry ? geometry_at_scale : nullptr;
		pose = to_px(p_server->attachment_local_transform(p_shape, p_transform));
		physx::PxGeometryQuery::computeGeomBounds(bounds, geometry(), pose);
		const physx::PxVec3 extents = bounds.getExtents();
		cast_step = MAX((real_t)extents.minElement(), (real_t)0.005);
		return true;
	}
};

// A shape in the scene that may touch the query shape.
struct QueryCandidate {
	physx::PxRigidActor *actor = nullptr;
	physx::PxShape *shape = nullptr;
	physx::PxTransform pose{ physx::PxIdentity };
	physx::PxBounds3 bounds;
};

struct QueryContact {
	Vector3 point_on_query;
	Vector3 point_on_other;
	// Points from the other shape towards the query shape.
	Vector3 normal;
	// Negative when the shapes penetrate.
	real_t separation = 0.0;
};

// Collects every touching shape of an overlap query. Results are not limited to a fixed
// buffer size: PhysX delivers them in batches through processTouches().
class OverlapCollector final : public physx::PxOverlapCallback {
	physx::PxOverlapHit batch[32];

public:
	LocalVector<QueryCandidate> &candidates;

	OverlapCollector(LocalVector<QueryCandidate> &r_candidates) :
			physx::PxOverlapCallback(batch, 32), candidates(r_candidates) {}

	physx::PxAgain processTouches(const physx::PxOverlapHit *p_buffer, physx::PxU32 p_count) override {
		for (physx::PxU32 i = 0; i < p_count; i++) {
			if (p_buffer[i].actor == nullptr || p_buffer[i].shape == nullptr) {
				continue;
			}
			QueryCandidate candidate;
			candidate.actor = p_buffer[i].actor;
			candidate.shape = p_buffer[i].shape;
			candidate.pose = candidate.actor->getGlobalPose() * candidate.shape->getLocalPose();
			physx::PxGeometryQuery::computeGeomBounds(candidate.bounds, candidate.shape->getGeometry(), candidate.pose);
			candidates.push_back(candidate);
		}
		return true;
	}
};

void collect_candidates(physx::PxScene *p_scene, const physx::PxBounds3 &p_bounds, uint32_t p_mask, physx::PxQueryFilterCallback &p_filter, LocalVector<QueryCandidate> &r_candidates) {
	r_candidates.clear();
	OverlapCollector collector(r_candidates);
	const physx::PxBoxGeometry box(p_bounds.getExtents() + physx::PxVec3(0.001f));
	p_scene->overlap(box, physx::PxTransform(p_bounds.getCenter()), collector, physx_make_query_filter_data(p_mask), &p_filter);
}

// Contact generation caches its manifold in this allocator. The cache is discarded after every pair,
// so a stack buffer is enough for nearly all of them.
class ContactCacheAllocator final : public physx::PxCacheAllocator {
	alignas(16) uint8_t storage[8192];
	uint32_t used = 0;
	LocalVector<void *> overflow;

public:
	physx::PxU8 *allocateCacheData(const physx::PxU32 p_size) override {
		const uint32_t aligned_size = (p_size + 15u) & ~15u;
		if (used + aligned_size <= sizeof(storage)) {
			uint8_t *result = storage + used;
			used += aligned_size;
			return result;
		}
		void *memory = memalloc(aligned_size + 16);
		overflow.push_back(memory);
		return (physx::PxU8 *)(((uintptr_t)memory + 15) & ~(uintptr_t)15);
	}

	~ContactCacheAllocator() {
		for (void *memory : overflow) {
			memfree(memory);
		}
	}
};

class ContactCollector final : public physx::immediate::PxContactRecorder {
public:
	physx::PxContactPoint storage[physx::PxContactBuffer::MAX_CONTACTS];
	uint32_t count = 0;

	bool recordContacts(const physx::PxContactPoint *p_points, physx::PxU32 p_count, physx::PxU32 p_index) override {
		count = MIN(p_count, (physx::PxU32)physx::PxContactBuffer::MAX_CONTACTS);
		for (uint32_t i = 0; i < count; i++) {
			storage[i] = p_points[i];
		}
		return true;
	}
};

bool is_convex_geometry(physx::PxGeometryType::Enum p_type) {
	switch (p_type) {
		case physx::PxGeometryType::eSPHERE:
		case physx::PxGeometryType::eCAPSULE:
		case physx::PxGeometryType::eBOX:
		case physx::PxGeometryType::eCONVEXMESH:
			return true;
		default:
			return false;
	}
}

// Distance of `p_point` to the surface of a sphere or capsule.
physx::PxReal round_surface_distance(const physx::PxGeometry &p_geometry, const physx::PxTransform &p_pose, const physx::PxVec3 &p_point) {
	physx::PxVec3 local = p_pose.transformInv(p_point);
	physx::PxReal radius = 0.0f;
	if (p_geometry.getType() == physx::PxGeometryType::eSPHERE) {
		radius = static_cast<const physx::PxSphereGeometry &>(p_geometry).radius;
	} else {
		const physx::PxCapsuleGeometry &capsule = static_cast<const physx::PxCapsuleGeometry &>(p_geometry);
		radius = capsule.radius;
		local.x -= physx::PxClamp(local.x, -capsule.halfHeight, capsule.halfHeight);
	}
	return physx::PxAbs(local.magnitude() - radius);
}

// Contacts between two geometries that are closer than `p_max_separation`.
void generate_contacts(const physx::PxGeometry &p_query, const physx::PxTransform &p_query_pose, const physx::PxGeometry &p_other, const physx::PxTransform &p_other_pose, real_t p_max_separation, LocalVector<QueryContact> &r_contacts) {
	const physx::PxGeometryType::Enum query_type = p_query.getType();
	const physx::PxGeometryType::Enum other_type = p_other.getType();
	if (!is_convex_geometry(query_type) && !is_convex_geometry(other_type)) {
		// PhysX has no contact generation between planes, meshes and heightfields.
		return;
	}

	const physx::PxGeometry *geometry0 = &p_query;
	const physx::PxGeometry *geometry1 = &p_other;
	physx::PxCache cache;
	ContactCacheAllocator allocator;
	ContactCollector collector;
	const physx::PxReal contact_distance = MAX((physx::PxReal)p_max_separation, 0.0005f);
	physx::immediate::PxGenerateContacts(&geometry0, &geometry1, &p_query_pose, &p_other_pose, &cache, 1, collector, contact_distance, 0.01f, 1.0f, allocator);

	const bool query_is_round = query_type == physx::PxGeometryType::eSPHERE || query_type == physx::PxGeometryType::eCAPSULE;
	const bool other_is_round = other_type == physx::PxGeometryType::eSPHERE || other_type == physx::PxGeometryType::eCAPSULE;
	for (uint32_t i = 0; i < collector.count; i++) {
		const physx::PxContactPoint &source = collector.storage[i];
		if (source.separation > (physx::PxReal)p_max_separation) {
			continue;
		}
		// PhysX puts the contact point on the surface of either shape, depending on the algorithm used
		// for the pair. Work out which one it is, then derive the other from the separation.
		const physx::PxVec3 offset = source.normal * source.separation;
		bool point_on_query = false;
		if (query_type == physx::PxGeometryType::ePLANE || other_type == physx::PxGeometryType::ePLANE) {
			const bool query_is_plane = query_type == physx::PxGeometryType::ePLANE;
			const physx::PxTransform &plane_pose = query_is_plane ? p_query_pose : p_other_pose;
			const physx::PxVec3 plane_normal = plane_pose.q.getBasisVector0();
			const physx::PxReal height = physx::PxAbs(plane_normal.dot(source.point - plane_pose.p));
			const bool on_plane = height < physx::PxAbs(height - physx::PxAbs(source.separation));
			point_on_query = on_plane == query_is_plane;
		} else if (query_is_round) {
			point_on_query = round_surface_distance(p_query, p_query_pose, source.point) < round_surface_distance(p_query, p_query_pose, source.point + offset);
		} else if (other_is_round) {
			point_on_query = round_surface_distance(p_other, p_other_pose, source.point) > round_surface_distance(p_other, p_other_pose, source.point - offset);
		} else {
			point_on_query = query_type > other_type;
		}

		QueryContact contact;
		contact.point_on_query = to_godot(point_on_query ? source.point : source.point + offset);
		contact.point_on_other = to_godot(point_on_query ? source.point - offset : source.point);
		contact.normal = to_godot(source.normal);
		contact.separation = (real_t)source.separation;
		r_contacts.push_back(contact);
	}
}

// Contacts of the query shape moved by `p_offset` against a candidate, within `p_max_separation`.
void collide_query_shape(const QueryShape &p_query, const physx::PxVec3 &p_offset, const QueryCandidate &p_candidate, real_t p_max_separation, LocalVector<QueryContact> &r_contacts) {
	r_contacts.clear();
	physx::PxBounds3 query_bounds(p_query.bounds.minimum + p_offset, p_query.bounds.maximum + p_offset);
	query_bounds.fattenFast((physx::PxReal)MAX(p_max_separation, (real_t)0.0005));
	if (!query_bounds.intersects(p_candidate.bounds)) {
		return;
	}

	const physx::PxGeometry &other_geometry = p_candidate.shape->getGeometry();
	if (!p_query.is_ray) {
		generate_contacts(p_query.geometry(), p_query.pose_at(p_offset), other_geometry, p_candidate.pose, p_max_separation, r_contacts);
		return;
	}

	const physx::PxReal length = p_query.ray_length + (physx::PxReal)MAX(p_max_separation, (real_t)0.0);
	physx::PxGeomRaycastHit hit;
	if (physx::PxGeometryQuery::raycast(p_query.pose.p + p_offset, p_query.ray_direction, other_geometry, p_candidate.pose, length, physx::PxHitFlag::ePOSITION | physx::PxHitFlag::eNORMAL, 1, &hit) == 0) {
		return;
	}
	if (hit.distance <= 0.0f) {
		// The ray starts inside of the shape, so there is no surface to separate from.
		return;
	}
	QueryContact contact;
	contact.point_on_query = to_godot(p_query.pose.p + p_offset + p_query.ray_direction * p_query.ray_length);
	contact.point_on_other = to_godot(hit.position);
	contact.normal = to_godot(p_query.slide_on_slope ? hit.normal : -p_query.ray_direction);
	contact.separation = (real_t)(hit.distance - p_query.ray_length);
	r_contacts.push_back(contact);
}

const QueryContact *deepest_contact(const LocalVector<QueryContact> &p_contacts) {
	const QueryContact *deepest = nullptr;
	for (const QueryContact &contact : p_contacts) {
		if (deepest == nullptr || contact.separation < deepest->separation) {
			deepest = &contact;
		}
	}
	return deepest;
}

struct CastResult {
	real_t safe_fraction = 1.0;
	real_t unsafe_fraction = 1.0;
	int candidate = -1;
};

// Finds how far the query shape can move before it gets closer than `p_margin` to a candidate.
//
// PhysX sweeps stop early for shapes that merely slide along a surface at a very small distance, which is
// what character bodies do all the time. The sweep therefore only provides the starting point, and the
// actual time of impact is found from the exact separation between the shapes.
void cast_query_shape(const QueryShape &p_query, const physx::PxVec3 &p_offset, const Vector3 &p_motion, const LocalVector<QueryCandidate> &p_candidates, real_t p_margin, bool p_ignore_overlaps, CastResult &r_result) {
	const real_t length = p_motion.length();
	if (length <= CMP_EPSILON) {
		return;
	}
	const Vector3 direction = p_motion / length;
	const physx::PxVec3 px_direction = to_px(direction);
	LocalVector<QueryContact> contacts;

	for (uint32_t i = 0; i < p_candidates.size(); i++) {
		const QueryCandidate &candidate = p_candidates[i];
		// Nothing past the closest obstacle found so far matters.
		const real_t max_distance = length * r_result.unsafe_fraction;
		if (max_distance <= 0.0) {
			return;
		}

		physx::PxBounds3 swept_bounds(p_query.bounds.minimum + p_offset, p_query.bounds.maximum + p_offset);
		swept_bounds.include(physx::PxBounds3(swept_bounds.minimum + px_direction * (physx::PxReal)max_distance, swept_bounds.maximum + px_direction * (physx::PxReal)max_distance));
		swept_bounds.fattenFast((physx::PxReal)p_margin + 0.001f);
		if (!swept_bounds.intersects(candidate.bounds)) {
			continue;
		}

		auto blocked_at = [&](real_t p_distance) -> bool {
			collide_query_shape(p_query, p_offset + px_direction * (physx::PxReal)p_distance, candidate, p_margin, contacts);
			const QueryContact *deepest = deepest_contact(contacts);
			return deepest != nullptr && deepest->separation - p_margin < -CAST_TOLERANCE;
		};

		if (blocked_at(0.0)) {
			if (p_ignore_overlaps) {
				continue;
			}
			// Already touching. Only motion that would push the shape further in is blocked.
			for (const QueryContact &contact : contacts) {
				if (contact.separation - p_margin < -CAST_TOLERANCE && contact.normal.dot(direction) < -CMP_EPSILON) {
					r_result.safe_fraction = 0.0;
					r_result.unsafe_fraction = 0.0;
					r_result.candidate = i;
					return;
				}
			}
			continue;
		}

		real_t safe_distance = 0.0;
		if (!p_query.is_ray && is_convex_geometry(p_query.geometry().getType())) {
			physx::PxGeomSweepHit hit;
			if (!physx::PxGeometryQuery::sweep(px_direction, (physx::PxReal)max_distance, p_query.geometry(), p_query.pose_at(p_offset), candidate.shape->getGeometry(), candidate.pose, hit, physx::PxHitFlag::eDEFAULT, (physx::PxReal)p_margin)) {
				continue;
			}
			const real_t sweep_distance = MAX((real_t)hit.distance - (real_t)0.001, (real_t)0.0);
			if (sweep_distance > 0.0 && !blocked_at(sweep_distance)) {
				safe_distance = sweep_distance;
			}
		}

		// Advance in growing steps until the shape is blocked. A regular hit is bracketed by the first few
		// steps, while a sweep that stopped early for a grazing surface continues past it.
		const real_t max_step = MAX(p_query.cast_step, max_distance / (real_t)128.0);
		real_t step = 0.002;
		real_t unsafe_distance = -1.0;
		while (safe_distance < max_distance) {
			const real_t next_distance = MIN(safe_distance + step, max_distance);
			if (blocked_at(next_distance)) {
				unsafe_distance = next_distance;
				break;
			}
			safe_distance = next_distance;
			step = MIN(step * (real_t)2.0, max_step);
		}
		if (unsafe_distance < 0.0) {
			continue;
		}
		for (int iteration = 0; iteration < 24 && unsafe_distance - safe_distance > CAST_PRECISION; iteration++) {
			const real_t middle = (safe_distance + unsafe_distance) * (real_t)0.5;
			if (blocked_at(middle)) {
				unsafe_distance = middle;
			} else {
				safe_distance = middle;
			}
		}

		const real_t safe_fraction = safe_distance / length;
		if (safe_fraction < r_result.safe_fraction) {
			r_result.safe_fraction = safe_fraction;
			r_result.unsafe_fraction = MIN(unsafe_distance / length, (real_t)1.0);
			r_result.candidate = i;
		}
	}
}

void fill_rest_info(PhysXPhysicsServer3D *p_server, const QueryCandidate &p_candidate, const QueryContact &p_contact, PS3DT::ShapeRestInfo *r_info) {
	fill_collider(p_server, p_candidate.actor, p_candidate.shape, r_info->rid, r_info->collider_id, r_info->shape);
	r_info->point = p_contact.point_on_other;
	r_info->normal = p_contact.normal;
	PhysXBody3D *body = p_server->body_from_actor(p_candidate.actor);
	r_info->linear_velocity = body != nullptr ? p_server->get_body_velocity_at_point(body, p_contact.point_on_other) : Vector3();
}

// Accepts the bodies that a body can bump into while being moved by body_test_motion().
struct MotionFilterCallback final : public physx::PxQueryFilterCallback {
	PhysXPhysicsServer3D *server = nullptr;
	const PhysXBody3D *body = nullptr;
	const PS3DT::MotionParameters *parameters = nullptr;

	physx::PxQueryHitType::Enum preFilter(const physx::PxFilterData &p_filter_data, const physx::PxShape *p_shape, const physx::PxRigidActor *p_actor, physx::PxHitFlags &p_query_flags) override {
		if ((body->collision_mask & p_shape->getSimulationFilterData().word0) == 0 || p_actor == body->actor || is_trigger_shape(p_shape)) {
			return physx::PxQueryHitType::eNONE;
		}
		const PhysXBody3D *other = server->body_from_actor(const_cast<physx::PxRigidActor *>(p_actor));
		if (other == nullptr || parameters->exclude_bodies.has(other->rid) || parameters->exclude_objects.has(other->instance_id)) {
			return physx::PxQueryHitType::eNONE;
		}
		if (body->collision_exceptions.has(other->rid) || other->collision_exceptions.has(body->rid)) {
			return physx::PxQueryHitType::eNONE;
		}
		return physx::PxQueryHitType::eTOUCH;
	}

	physx::PxQueryHitType::Enum postFilter(const physx::PxFilterData &p_filter_data, const physx::PxQueryHit &p_hit, const physx::PxShape *p_shape, const physx::PxRigidActor *p_actor) override {
		return physx::PxQueryHitType::eTOUCH;
	}
};

struct MotionContact {
	QueryContact contact;
	uint32_t query_shape = 0;
	uint32_t candidate = 0;

	// Deepest contacts go first.
	bool operator<(const MotionContact &p_other) const { return contact.separation < p_other.contact.separation; }
};

} // namespace

physx::PxQueryHitType::Enum PhysXQueryFilterCallback::preFilter(const physx::PxFilterData &p_filter_data, const physx::PxShape *p_shape, const physx::PxRigidActor *p_actor, physx::PxHitFlags &p_query_flags) {
	if (!query_accepts(server, const_cast<physx::PxRigidActor *>(p_actor), p_shape, collision_mask, collide_with_bodies, collide_with_areas, pick_ray, exclude_actors)) {
		return physx::PxQueryHitType::eNONE;
	}
	return overlap_mode ? physx::PxQueryHitType::eTOUCH : physx::PxQueryHitType::eBLOCK;
}

physx::PxQueryHitType::Enum PhysXQueryFilterCallback::postFilter(const physx::PxFilterData &p_filter_data, const physx::PxQueryHit &p_hit, const physx::PxShape *p_shape, const physx::PxRigidActor *p_actor) {
	if (overlap_mode) {
		return physx::PxQueryHitType::eTOUCH;
	}
	// A ray that starts inside of a solid shape hits it at distance zero.
	if (ignore_initial_overlaps && static_cast<const physx::PxLocationHit &>(p_hit).distance <= 0.0f && is_convex_geometry(p_shape->getGeometry().getType())) {
		return physx::PxQueryHitType::eNONE;
	}
	return physx::PxQueryHitType::eBLOCK;
}

bool PhysXDirectSpaceState3D::intersect_ray(const PS3DT::RayParameters &p_parameters, PS3DT::RayResult &r_result) {
	physx::PxScene *scene = prepare_scene(server, space, "intersect_ray");
	if (scene == nullptr) {
		return false;
	}

	const Vector3 delta = p_parameters.to - p_parameters.from;
	const real_t length = delta.length();
	if (length <= CMP_EPSILON) {
		return false;
	}
	const Vector3 direction = delta / length;

	PhysXQueryFilterCallback filter = make_filter(server, p_parameters.collision_mask, p_parameters.collide_with_bodies, p_parameters.collide_with_areas, p_parameters.pick_ray, p_parameters.exclude, false);
	filter.ignore_initial_overlaps = !p_parameters.hit_from_inside;

	physx::PxHitFlags hit_flags = physx::PxHitFlag::eDEFAULT;
	if (p_parameters.hit_back_faces) {
		hit_flags |= physx::PxHitFlag::eMESH_BOTH_SIDES;
	}

	physx::PxRaycastBuffer buffer;
	const bool found = scene->raycast(to_px(p_parameters.from), to_px(direction), (physx::PxReal)length, buffer, hit_flags, physx_make_query_filter_data(p_parameters.collision_mask), &filter) && buffer.hasBlock;

	// Soft bodies are not part of the PhysX scene.
	if (p_parameters.collide_with_bodies) {
		Vector3 to = found ? to_godot(buffer.block.position) : p_parameters.to;
		const PhysXSoftBody3D *closest = nullptr;
		for (const PhysXSoftBody3D *soft_body : space->soft_bodies) {
			if ((p_parameters.collision_mask & soft_body->collision_layer) == 0 || (p_parameters.pick_ray && !soft_body->ray_pickable) || p_parameters.exclude.has(soft_body->rid)) {
				continue;
			}
			if (soft_body->intersect_ray(p_parameters.from, to, r_result.position, r_result.normal)) {
				closest = soft_body;
				to = r_result.position;
			}
		}
		if (closest != nullptr) {
			r_result.rid = closest->rid;
			r_result.collider_id = closest->instance_id;
			r_result.shape = 0;
			r_result.face_index = -1;
			return true;
		}
	}

	if (!found) {
		return false;
	}
	const physx::PxRaycastHit &hit = buffer.block;
	if (!fill_collider(server, hit.actor, hit.shape, r_result.rid, r_result.collider_id, r_result.shape)) {
		return false;
	}

	const physx::PxGeometry &geometry = hit.shape->getGeometry();
	r_result.position = to_godot(hit.position);
	if (hit.distance <= 0.0f && is_convex_geometry(geometry.getType())) {
		// The ray starts inside of the shape, so there is no surface to take the normal from.
		r_result.normal = Vector3();
	} else {
		r_result.normal = to_godot(hit.normal);
		if (r_result.normal.dot(direction) > 0.0) {
			r_result.normal = -r_result.normal;
		}
	}

	// Face indices are only meaningful for concave polygons, where they refer to the source mesh.
	r_result.face_index = -1;
	if (geometry.getType() == physx::PxGeometryType::eTRIANGLEMESH) {
		const physx::PxTriangleMeshGeometry &mesh_geometry = static_cast<const physx::PxTriangleMeshGeometry &>(geometry);
		const physx::PxTriangleMesh *mesh = mesh_geometry.triangleMesh;
		if (hit.faceIndex < mesh->getNbTriangles()) {
			const physx::PxU32 *remap = mesh->getTrianglesRemap();
			r_result.face_index = remap != nullptr ? (int)remap[hit.faceIndex] : (int)hit.faceIndex;
			if (mesh_geometry.meshFlags.isSet(physx::PxMeshGeometryFlag::eDOUBLE_SIDED)) {
				// Both sides of each triangle are in the mesh.
				r_result.face_index /= 2;
			}
		}
	}
	return true;
}

int PhysXDirectSpaceState3D::intersect_point(const PS3DT::PointParameters &p_parameters, PS3DT::ShapeResult *r_results, int p_result_max) {
	if (p_result_max <= 0) {
		return 0;
	}
	physx::PxScene *scene = prepare_scene(server, space, "intersect_point");
	if (scene == nullptr) {
		return 0;
	}

	PhysXQueryFilterCallback filter = make_filter(server, p_parameters.collision_mask, p_parameters.collide_with_bodies, p_parameters.collide_with_areas, false, p_parameters.exclude, true);

	// PhysX has no point query. A tiny sphere is the closest equivalent.
	LocalVector<physx::PxOverlapHit> hits;
	hits.resize(p_result_max);
	physx::PxOverlapBuffer buffer(hits.ptr(), (physx::PxU32)p_result_max);
	scene->overlap(physx::PxSphereGeometry(0.001f), physx::PxTransform(to_px(p_parameters.position)), buffer, physx_make_query_filter_data(p_parameters.collision_mask), &filter);

	int count = 0;
	for (physx::PxU32 i = 0; i < buffer.nbTouches; i++) {
		PS3DT::ShapeResult &result = r_results[count];
		if (fill_collider(server, buffer.touches[i].actor, buffer.touches[i].shape, result.rid, result.collider_id, result.shape)) {
			count++;
		}
	}
	return count;
}

int PhysXDirectSpaceState3D::intersect_shape(const PS3DT::ShapeParameters &p_parameters, PS3DT::ShapeResult *r_results, int p_result_max) {
	if (p_result_max <= 0) {
		return 0;
	}
	physx::PxScene *scene = prepare_scene(server, space, "intersect_shape");
	if (scene == nullptr) {
		return 0;
	}

	PhysXShape3D *shape = server->get_shape(p_parameters.shape_rid);
	ERR_FAIL_NULL_V(shape, 0);
	QueryShape query;
	if (!query.setup(server, shape, p_parameters.transform)) {
		return 0;
	}

	PhysXQueryFilterCallback filter = make_filter(server, p_parameters.collision_mask, p_parameters.collide_with_bodies, p_parameters.collide_with_areas, false, p_parameters.exclude, true);

	int count = 0;
	const real_t margin = MAX(p_parameters.margin, (real_t)0.0);
	if (!query.is_ray && margin <= 0.0) {
		LocalVector<physx::PxOverlapHit> hits;
		hits.resize(p_result_max);
		physx::PxOverlapBuffer buffer(hits.ptr(), (physx::PxU32)p_result_max);
		scene->overlap(query.geometry(), query.pose, buffer, physx_make_query_filter_data(p_parameters.collision_mask), &filter);
		for (physx::PxU32 i = 0; i < buffer.nbTouches; i++) {
			PS3DT::ShapeResult &result = r_results[count];
			if (fill_collider(server, buffer.touches[i].actor, buffer.touches[i].shape, result.rid, result.collider_id, result.shape)) {
				count++;
			}
		}
		return count;
	}

	physx::PxBounds3 bounds = query.bounds;
	bounds.fattenFast((physx::PxReal)margin);
	LocalVector<QueryCandidate> candidates;
	collect_candidates(scene, bounds, p_parameters.collision_mask, filter, candidates);
	LocalVector<QueryContact> contacts;
	for (const QueryCandidate &candidate : candidates) {
		if (count >= p_result_max) {
			break;
		}
		collide_query_shape(query, physx::PxVec3(0.0f), candidate, margin, contacts);
		if (contacts.is_empty()) {
			continue;
		}
		PS3DT::ShapeResult &result = r_results[count];
		if (fill_collider(server, candidate.actor, candidate.shape, result.rid, result.collider_id, result.shape)) {
			count++;
		}
	}
	return count;
}

bool PhysXDirectSpaceState3D::cast_motion(const PS3DT::ShapeParameters &p_parameters, real_t &p_closest_safe, real_t &p_closest_unsafe, PS3DT::ShapeRestInfo *r_info) {
	p_closest_safe = 1.0;
	p_closest_unsafe = 1.0;
	physx::PxScene *scene = prepare_scene(server, space, "cast_motion");
	if (scene == nullptr) {
		return false;
	}

	PhysXShape3D *shape = server->get_shape(p_parameters.shape_rid);
	ERR_FAIL_NULL_V(shape, false);
	QueryShape query;
	if (!query.setup(server, shape, p_parameters.transform)) {
		return false;
	}

	const real_t margin = MAX(p_parameters.margin, (real_t)0.0);
	const physx::PxVec3 motion = to_px(p_parameters.motion);
	physx::PxBounds3 bounds = query.bounds;
	bounds.include(physx::PxBounds3(bounds.minimum + motion, bounds.maximum + motion));
	bounds.fattenFast((physx::PxReal)margin);

	PhysXQueryFilterCallback filter = make_filter(server, p_parameters.collision_mask, p_parameters.collide_with_bodies, p_parameters.collide_with_areas, false, p_parameters.exclude, true);
	LocalVector<QueryCandidate> candidates;
	collect_candidates(scene, bounds, p_parameters.collision_mask, filter, candidates);

	CastResult result;
	cast_query_shape(query, physx::PxVec3(0.0f), p_parameters.motion, candidates, margin, true, result);
	p_closest_safe = result.safe_fraction;
	p_closest_unsafe = result.unsafe_fraction;

	if (r_info != nullptr && result.candidate >= 0) {
		const QueryCandidate &candidate = candidates[result.candidate];
		LocalVector<QueryContact> contacts;
		collide_query_shape(query, motion * (physx::PxReal)result.unsafe_fraction, candidate, margin, contacts);
		if (const QueryContact *deepest = deepest_contact(contacts)) {
			fill_rest_info(server, candidate, *deepest, r_info);
		}
	}
	return true;
}

bool PhysXDirectSpaceState3D::collide_shape(const PS3DT::ShapeParameters &p_parameters, Vector3 *r_results, int p_result_max, int &r_result_count) {
	r_result_count = 0;
	if (p_result_max <= 0) {
		return false;
	}
	physx::PxScene *scene = prepare_scene(server, space, "collide_shape");
	if (scene == nullptr) {
		return false;
	}

	PhysXShape3D *shape = server->get_shape(p_parameters.shape_rid);
	ERR_FAIL_NULL_V(shape, false);
	QueryShape query;
	if (!query.setup(server, shape, p_parameters.transform)) {
		return false;
	}

	const real_t margin = MAX(p_parameters.margin, (real_t)0.0);
	physx::PxBounds3 bounds = query.bounds;
	bounds.fattenFast((physx::PxReal)margin);
	PhysXQueryFilterCallback filter = make_filter(server, p_parameters.collision_mask, p_parameters.collide_with_bodies, p_parameters.collide_with_areas, false, p_parameters.exclude, true);
	LocalVector<QueryCandidate> candidates;
	collect_candidates(scene, bounds, p_parameters.collision_mask, filter, candidates);

	// `r_result_count` counts pairs of points: one on the query shape, which includes the margin, and
	// one on the other shape.
	LocalVector<QueryContact> contacts;
	for (const QueryCandidate &candidate : candidates) {
		collide_query_shape(query, physx::PxVec3(0.0f), candidate, margin, contacts);
		for (const QueryContact &contact : contacts) {
			r_results[r_result_count * 2 + 0] = contact.point_on_query - contact.normal * margin;
			r_results[r_result_count * 2 + 1] = contact.point_on_other;
			r_result_count++;
			if (r_result_count == p_result_max) {
				return true;
			}
		}
	}
	return r_result_count > 0;
}

bool PhysXDirectSpaceState3D::rest_info(const PS3DT::ShapeParameters &p_parameters, PS3DT::ShapeRestInfo *r_info) {
	ERR_FAIL_NULL_V(r_info, false);
	physx::PxScene *scene = prepare_scene(server, space, "get_rest_info");
	if (scene == nullptr) {
		return false;
	}

	PhysXShape3D *shape = server->get_shape(p_parameters.shape_rid);
	ERR_FAIL_NULL_V(shape, false);
	QueryShape query;
	if (!query.setup(server, shape, p_parameters.transform)) {
		return false;
	}

	const real_t margin = MAX(p_parameters.margin, (real_t)0.0);
	physx::PxBounds3 bounds = query.bounds;
	bounds.fattenFast((physx::PxReal)margin);
	PhysXQueryFilterCallback filter = make_filter(server, p_parameters.collision_mask, p_parameters.collide_with_bodies, p_parameters.collide_with_areas, false, p_parameters.exclude, true);
	LocalVector<QueryCandidate> candidates;
	collect_candidates(scene, bounds, p_parameters.collision_mask, filter, candidates);

	const QueryCandidate *best_candidate = nullptr;
	QueryContact best_contact;
	LocalVector<QueryContact> contacts;
	for (const QueryCandidate &candidate : candidates) {
		collide_query_shape(query, physx::PxVec3(0.0f), candidate, margin, contacts);
		const QueryContact *deepest = deepest_contact(contacts);
		if (deepest != nullptr && (best_candidate == nullptr || deepest->separation < best_contact.separation)) {
			best_candidate = &candidate;
			best_contact = *deepest;
		}
	}
	if (best_candidate == nullptr) {
		return false;
	}
	fill_rest_info(server, *best_candidate, best_contact, r_info);
	return true;
}

Vector3 PhysXDirectSpaceState3D::get_closest_point_to_object_volume(RID p_object, const Vector3 p_point) const {
	ERR_FAIL_NULL_V(server, Vector3());
	PhysXBody3D *body = server->get_body(p_object);
	PhysXArea3D *area = body == nullptr ? server->get_area(p_object) : nullptr;
	ERR_FAIL_COND_V(body == nullptr && area == nullptr, Vector3());

	const Transform3D transform = body != nullptr ? server->get_body_transform(body) : area->transform;
	const Vector<PhysXShapeAttachment> &shapes = body != nullptr ? body->shapes : area->shapes;

	// Objects without a usable shape are represented by their position.
	Vector3 best_point = transform.origin;
	real_t best_distance_sq = Math::INF;
	for (const PhysXShapeAttachment &attachment : shapes) {
		if (attachment.disabled || attachment.shape == nullptr || attachment.shape->type == PS3DE::SHAPE_SEPARATION_RAY) {
			continue;
		}
		QueryShape query;
		if (!query.setup(server, attachment.shape, transform * attachment.transform)) {
			continue;
		}
		physx::PxVec3 closest;
		const physx::PxReal distance_sq = physx::PxGeometryQuery::pointDistance(to_px(p_point), query.geometry(), query.pose, &closest);
		if (distance_sq < 0.0f || (real_t)distance_sq >= best_distance_sq) {
			continue;
		}
		if (distance_sq == 0.0f) {
			return p_point;
		}
		best_distance_sq = (real_t)distance_sq;
		best_point = to_godot(closest);
	}
	return best_point;
}

bool PhysXPhysicsServer3D::body_test_motion(RID p_body, const PS3DT::MotionParameters &p_parameters, PS3DT::MotionResult *r_result) {
	PhysXBody3D *body = body_owner.get_or_null(p_body);
	ERR_FAIL_NULL_V(body, false);

	if (r_result != nullptr) {
		*r_result = PS3DT::MotionResult();
		r_result->travel = p_parameters.motion;
		r_result->collision_safe_fraction = 1.0;
		r_result->collision_unsafe_fraction = 1.0;
	}
	if (body->space == nullptr) {
		return false;
	}
	physx::PxScene *scene = prepare_scene(this, body->space, "body_test_motion");
	if (scene == nullptr) {
		return false;
	}

	const real_t margin = MAX(p_parameters.margin, MOTION_MIN_MARGIN);
	const int max_collisions = CLAMP(p_parameters.max_collisions, 0, PS3DT::MotionResult::MAX_COLLISIONS);
	const Vector3 &motion = p_parameters.motion;
	const physx::PxVec3 px_motion = to_px(motion);

	LocalVector<QueryShape> query_shapes;
	physx::PxBounds3 motion_bounds = physx::PxBounds3::empty();
	for (int i = 0; i < body->shapes.size(); i++) {
		const PhysXShapeAttachment &attachment = body->shapes[i];
		if (attachment.disabled || attachment.shape == nullptr) {
			continue;
		}
		QueryShape query;
		query.index = i;
		if (query.setup(this, attachment.shape, p_parameters.from * attachment.transform)) {
			motion_bounds.include(query.bounds);
			motion_bounds.include(physx::PxBounds3(query.bounds.minimum + px_motion, query.bounds.maximum + px_motion));
			query_shapes.push_back(query);
		}
	}
	if (query_shapes.is_empty()) {
		return false;
	}

	MotionFilterCallback filter;
	filter.server = this;
	filter.body = body;
	filter.parameters = &p_parameters;

	// The scene is queried once for everything around the whole motion. It is only queried again if the
	// recovery pushes the body out of the area that was covered.
	LocalVector<QueryCandidate> candidates;
	const physx::PxReal slack = (physx::PxReal)margin + 0.05f;
	physx::PxVec3 covered_offset(0.0f);
	auto update_candidates = [&](const physx::PxVec3 &p_offset) {
		physx::PxBounds3 bounds(motion_bounds.minimum + p_offset, motion_bounds.maximum + p_offset);
		bounds.fattenFast((physx::PxReal)margin + slack);
		collect_candidates(scene, bounds, body->collision_mask, filter, candidates);
		covered_offset = p_offset;
	};
	update_candidates(physx::PxVec3(0.0f));

	LocalVector<QueryContact> contacts;
	LocalVector<MotionContact> motion_contacts;
	auto collect_motion_contacts = [&](const physx::PxVec3 &p_offset, bool p_collide_separation_ray) {
		motion_contacts.clear();
		for (uint32_t i = 0; i < query_shapes.size(); i++) {
			const QueryShape &query = query_shapes[i];
			if (query.is_ray && !p_collide_separation_ray && !query.slide_on_slope) {
				continue;
			}
			for (uint32_t j = 0; j < candidates.size(); j++) {
				collide_query_shape(query, p_offset, candidates[j], margin, contacts);
				for (const QueryContact &contact : contacts) {
					MotionContact motion_contact;
					motion_contact.contact = contact;
					motion_contact.query_shape = i;
					motion_contact.candidate = j;
					motion_contacts.push_back(motion_contact);
				}
			}
		}
	};

	// Step 1: push the body out of everything that is closer than the margin.
	Vector3 recovery;
	bool recovered = false;
	const real_t min_contact_depth = margin * MOTION_MIN_CONTACT_DEPTH_FACTOR;
	for (int iteration = 0; iteration < MOTION_RECOVERY_ITERATIONS; iteration++) {
		collect_motion_contacts(to_px(recovery), true);
		if (motion_contacts.is_empty()) {
			break;
		}
		recovered = true;

		real_t total_priority = 0.0;
		for (const MotionContact &motion_contact : motion_contacts) {
			total_priority += body_from_actor(candidates[motion_contact.candidate].actor)->collision_priority;
		}
		const real_t average_priority = MAX(total_priority / (real_t)motion_contacts.size(), (real_t)CMP_EPSILON);

		Vector3 step;
		for (const MotionContact &motion_contact : motion_contacts) {
			const QueryContact &contact = motion_contact.contact;
			// Contacts already resolved by the previous ones in this iteration are skipped.
			const real_t depth = margin - contact.separation - contact.normal.dot(step);
			if (depth <= min_contact_depth + CMP_EPSILON) {
				continue;
			}
			const real_t priority = body_from_actor(candidates[motion_contact.candidate].actor)->collision_priority / average_priority;
			step += contact.normal * ((depth - min_contact_depth) * MOTION_RECOVERY_FACTOR * priority);
		}
		if (step == Vector3()) {
			break;
		}
		recovery += step;
		if ((to_px(recovery) - covered_offset).abs().maxElement() > slack) {
			update_candidates(to_px(recovery));
		}
	}
	const physx::PxVec3 px_recovery = to_px(recovery);

	// Step 2: find how far the body can move.
	CastResult cast;
	for (const QueryShape &query : query_shapes) {
		if (query.is_ray && !p_parameters.collide_separation_ray) {
			continue;
		}
		cast_query_shape(query, px_recovery, motion, candidates, 0.0, false, cast);
	}

	// Step 3: gather the contacts where the body got blocked.
	const bool hit = cast.candidate >= 0;
	if (hit || (recovered && p_parameters.recovery_as_collision)) {
		collect_motion_contacts(px_recovery + px_motion * (physx::PxReal)cast.unsafe_fraction, p_parameters.collide_separation_ray);

		// Surfaces that do not oppose the motion did not block it. Reporting them would cause ghost
		// collisions, for example with the floor a character is sliding along.
		const real_t motion_length = motion.length();
		if (motion_length > CMP_EPSILON) {
			const Vector3 direction = motion / motion_length;
			LocalVector<MotionContact> opposing_contacts;
			for (const MotionContact &motion_contact : motion_contacts) {
				if (motion_contact.contact.normal.dot(direction) < -CMP_EPSILON) {
					opposing_contacts.push_back(motion_contact);
				}
			}
			// The body must not pass through what blocked it, whatever the direction of its normal is.
			if (!opposing_contacts.is_empty() || !hit) {
				motion_contacts = std::move(opposing_contacts);
			}
		}
	} else {
		motion_contacts.clear();
	}

	if (motion_contacts.is_empty()) {
		if (r_result != nullptr) {
			r_result->travel = recovery + motion;
		}
		return false;
	}
	if (r_result == nullptr) {
		return true;
	}

	motion_contacts.sort();
	const int collision_count = MIN((int)motion_contacts.size(), max_collisions);
	for (int i = 0; i < collision_count; i++) {
		const MotionContact &motion_contact = motion_contacts[i];
		const QueryCandidate &candidate = candidates[motion_contact.candidate];
		PhysXBody3D *collider = body_from_actor(candidate.actor);
		PS3DT::MotionCollision &collision = r_result->collisions[i];
		collision.position = motion_contact.contact.point_on_other;
		collision.normal = motion_contact.contact.normal;
		collision.depth = margin - motion_contact.contact.separation;
		collision.local_shape = query_shapes[motion_contact.query_shape].index;
		collision.collider = collider->rid;
		collision.collider_id = collider->instance_id;
		collision.collider_shape = find_body_shape_index(collider, candidate.shape);
		collision.collider_velocity = get_body_velocity_at_point(collider, collision.position);
		collision.collider_angular_velocity = get_body_angular_velocity(collider);
	}
	r_result->collision_count = collision_count;
	r_result->collision_depth = margin - motion_contacts[0].contact.separation;
	r_result->collision_safe_fraction = cast.safe_fraction;
	r_result->collision_unsafe_fraction = cast.unsafe_fraction;
	r_result->travel = recovery + motion * cast.safe_fraction;
	r_result->remainder = motion - motion * cast.safe_fraction;
	return true;
}
