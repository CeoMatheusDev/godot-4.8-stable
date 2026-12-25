/**************************************************************************/
/*  physx_physics_server_3d.h                                             */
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

#include "extensions/PxDefaultCpuDispatcher.h"
#include "geometry/PxConvexMeshGeometry.h"
#include "geometry/PxHeightFieldGeometry.h"
#include "geometry/PxTriangleMeshGeometry.h"
#include "physx_globals.h"
#include "physx_soft_body_3d.h"

#include "core/templates/rid_owner.h"
#include "core/templates/safe_refcount.h"
#include "servers/physics_3d/physics_server_3d.h"

struct PhysXArea3D;
struct PhysXBody3D;
class PhysXDirectBodyState3D;
class PhysXDirectSpaceState3D;
struct PhysXJoint3D;
class PhysXPhysicsServer3D;
struct PhysXJoint3D;
struct PhysXShape3D;
struct PhysXSpace3D;

struct PhysXShape3D {
	RID rid;
	PS3DE::ShapeType type = PS3DE::SHAPE_SPHERE;
	Variant data;
	real_t margin = 0.0;
	real_t custom_solver_bias = 0.0;
	bool dirty = true;
	uint64_t geometry_generation = 0;

	// One of these is valid depending on `type` (all kept as values so there is no
	// polymorphic deletion involved); `geometry` points at the valid one.
	physx::PxPlaneGeometry plane_geometry;
	physx::PxSphereGeometry sphere_geometry;
	physx::PxBoxGeometry box_geometry;
	physx::PxCapsuleGeometry capsule_geometry;
	physx::PxConvexMeshGeometry convex_geometry;
	physx::PxTriangleMeshGeometry triangle_geometry;
	physx::PxHeightFieldGeometry heightfield_geometry;
	physx::PxGeometry *geometry = nullptr;

	physx::PxConvexMesh *convex_mesh = nullptr;
	// Unit-scale hull approximating a sphere or capsule, used under non-uniform scale.
	physx::PxConvexMesh *proxy_mesh = nullptr;
	physx::PxTriangleMesh *triangle_mesh = nullptr;
	physx::PxHeightField *heightfield = nullptr;
	// Offset of the PhysX heightfield origin (a corner) from the shape origin (the center).
	Vector3 heightfield_offset;

	HashSet<PhysXBody3D *> users_bodies;
	HashSet<PhysXArea3D *> users_areas;

	~PhysXShape3D() {
		if (proxy_mesh != nullptr) {
			proxy_mesh->release();
		}
		if (convex_mesh != nullptr) {
			convex_mesh->release();
		}
		if (triangle_mesh != nullptr) {
			triangle_mesh->release();
		}
		if (heightfield != nullptr) {
			heightfield->release();
		}
	}
};

struct PhysXShapeAttachment {
	PhysXShape3D *shape = nullptr;
	Transform3D transform;
	bool disabled = false;
	physx::PxShape *px_shape = nullptr;
	uint64_t geometry_generation = 0;
};

// Geometry for `p_shape` at a world scale. Returns the shape's own geometry when the scale is identity.
// Otherwise the scaled geometry is stored in `r_holder` and returned. Returns nullptr when unavailable.
const physx::PxGeometry *physx_scaled_geometry(PhysXShape3D *p_shape, const Vector3 &p_scale, physx::PxGeometryHolder &r_holder);

struct PhysXContact3D {
	RID collider_rid;
	ObjectID collider_id;
	int local_shape = 0;
	int collider_shape = 0;
	Vector3 position;
	Vector3 normal;
	Vector3 impulse;
	Vector3 local_velocity;
	Vector3 collider_velocity;
	real_t depth = 0.0;
};

struct PhysXBody3D {
	RID rid;
	PhysXSpace3D *space = nullptr;
	PS3DE::BodyMode mode = PS3DE::BODY_MODE_RIGID;
	physx::PxRigidActor *actor = nullptr;
	physx::PxMaterial *material = nullptr;
	Vector<PhysXShapeAttachment> shapes;

	Transform3D transform;
	// Absolute scale of the owner transform. PhysX poses are rigid, so this scale is applied to the geometry.
	Vector3 world_scale = Vector3(1, 1, 1);
	Transform3D prev_transform;
	// A kinematic transform that was not simulated yet.
	bool transform_dirty = false;
	// The pending kinematic transform was already applied to the actor for the sake of queries.
	bool transform_committed = false;
	// For static and kinematic bodies these are the constant velocities, which push other bodies
	// without moving the body itself.
	Vector3 linear_velocity;
	Vector3 angular_velocity;
	// Velocities a kinematic body gets from its motion.
	Vector3 kinematic_linear_velocity;
	Vector3 kinematic_angular_velocity;
	bool sleeping = false;
	bool can_sleep = true;

	uint32_t collision_layer = 1;
	uint32_t collision_mask = 1;
	real_t collision_priority = 1.0;
	uint32_t user_flags = 0;
	bool ray_pickable = true;

	real_t bounce = 0.0;
	real_t friction = 1.0;
	real_t mass = 1.0;
	// Components that are not positive are computed from the shapes.
	Vector3 inertia;
	Vector3 center_of_mass;
	bool custom_center_of_mass = false;
	real_t gravity_scale = 1.0;
	int linear_damp_mode = 0;
	int angular_damp_mode = 0;
	real_t linear_damp = 0.0;
	real_t angular_damp = 0.0;
	Vector3 total_gravity;
	real_t total_linear_damp = 0.0;
	real_t total_angular_damp = 0.0;
	bool total_environment_valid = false;
	// Last step in which the body was simulated, and whether its state still has to be synchronized.
	uint64_t active_step = 0;
	uint64_t contacts_step = 0;
	bool sync_queued = false;

	bool continuous_cd = false;
	uint32_t axis_locks = 0;
	// Per-body solver iteration overrides; 0 means "inherit space/project defaults".
	int solver_position_iterations = 0;
	int solver_velocity_iterations = 0;

	Vector3 constant_force;
	Vector3 constant_torque;
	int max_contacts_reported = 0;
	real_t contacts_depth_threshold = 0.001;
	bool omit_force_integration = false;

	Callable state_sync_callback;
	Callable force_integration_callback;
	Variant force_integration_userdata;
	ObjectID instance_id;

	HashSet<RID> collision_exceptions;
	HashSet<PhysXJoint3D *> joints;
	Vector<PhysXContact3D> contacts;
	PhysXDirectBodyState3D *direct_state = nullptr;

	bool is_dynamic() const { return mode == PS3DE::BODY_MODE_RIGID || mode == PS3DE::BODY_MODE_RIGID_LINEAR; }
	bool has_surface_velocity() const { return !is_dynamic() && (linear_velocity != Vector3() || angular_velocity != Vector3()); }
};

struct PhysXAreaEvent {
	RID area_rid;
	RID other_rid;
	ObjectID other_instance_id;
	int status = PS3DE::AREA_BODY_ADDED;
	int other_shape = 0;
	int self_shape = 0;
	bool is_area = false;
};

struct PhysXAreaOverlap {
	// Identifying the other object: either a body (`is_area` false) or an area.
	void *other = nullptr;
	bool is_area = false;
	int other_shape = 0;
	int self_shape = 0;

	bool operator==(const PhysXAreaOverlap &p_other) const {
		return other == p_other.other && is_area == p_other.is_area && other_shape == p_other.other_shape && self_shape == p_other.self_shape;
	}
};

struct PhysXAreaOverlapHasher {
	static _FORCE_INLINE_ uint32_t hash(const PhysXAreaOverlap &p_overlap) {
		uint32_t h = hash_murmur3_one_64((uint64_t)(uintptr_t)p_overlap.other);
		h = hash_murmur3_one_32((uint32_t)(p_overlap.other_shape + 1), h);
		h = hash_murmur3_one_32((uint32_t)(p_overlap.self_shape + 1), h);
		h = hash_murmur3_one_32(p_overlap.is_area ? 0x9e3779b9u : 0u, h);
		return hash_fmix32(h);
	}
};

struct PhysXArea3D {
	RID rid;
	PhysXSpace3D *space = nullptr;
	physx::PxRigidActor *actor = nullptr;
	Vector<PhysXShapeAttachment> shapes;

	Transform3D transform;
	// Absolute scale of the area transform, applied to the geometry like bodies.
	Vector3 world_scale = Vector3(1, 1, 1);
	uint32_t collision_layer = 1;
	uint32_t collision_mask = 1;
	bool monitorable = true;
	bool ray_pickable = true;
	ObjectID instance_id;

	int gravity_override_mode = PS3DE::AREA_SPACE_OVERRIDE_DISABLED;
	real_t gravity = 9.81;
	Vector3 gravity_vector = Vector3(0, -1, 0);
	bool gravity_is_point = false;
	real_t gravity_point_unit_distance = 0.0;
	int linear_damp_override_mode = PS3DE::AREA_SPACE_OVERRIDE_DISABLED;
	real_t linear_damp = 0.0;
	int angular_damp_override_mode = PS3DE::AREA_SPACE_OVERRIDE_DISABLED;
	real_t angular_damp = 0.0;
	real_t priority = 0.0;
	// Only affects soft bodies.
	PhysXWind3D wind;

	Callable monitor_callback;
	Callable area_monitor_callback;
	// A monitor callback was installed while the area may already overlap bodies; the next step
	// reports what is inside once (queries and shape refreshes only run on the stepping thread).
	bool seed_pending = false;
	// What has been reported to Godot for this area: body overlaps maintained from the trigger pairs
	// of the scene, area overlaps from the post-step query. Kept so a repeated report is not sent
	// twice and so a pair that PhysX drops silently is still reported as removed.
	HashSet<PhysXAreaOverlap, PhysXAreaOverlapHasher> overlapping;
};

struct PhysXSpace3D {
	RID rid;
	physx::PxScene *scene = nullptr;
	PhysXArea3D *default_area = nullptr;
	bool active = false;
	HashMap<PS3DE::SpaceParameter, real_t> params;
	HashSet<PhysXBody3D *> bodies;
	HashSet<PhysXArea3D *> areas;
	HashSet<PhysXSoftBody3D *> soft_bodies;
	PhysXDirectSpaceState3D *direct_state = nullptr;
	int debug_max_contacts = 0;
	// Written by the stepping thread and read from space_get_contacts(); the mutex only
	// covers the swap of a finished frame, so the contact collection itself is unlocked.
	Mutex debug_contacts_mutex;
	Vector<Vector3> debug_contacts;
	int contact_pairs_last_step = 0;
	int active_transforms_last_step = 0;
	// Kinematic bodies with a transform that the scene does not know about yet.
	HashSet<PhysXBody3D *> pending_kinematics;
	// Kinematic bodies that were moved by the last step.
	HashSet<PhysXBody3D *> moving_kinematics;
	uint64_t step_count = 0;
	// Bodies simulated by the last step, and bodies whose state callbacks have to be called.
	LocalVector<RID> active_bodies;
	LocalVector<RID> sync_bodies;
};

struct PhysXJoint3D {
	RID rid;
	PS3DE::JointType type = PS3DE::JOINT_TYPE_PIN;
	RID body_a;
	RID body_b;
	// Set when the body behind the RID was destroyed (its RID could later be reused by an
	// unrelated body). A joint with a missing body stays detached until it is configured
	// again, which is why the side is remembered instead of only clearing the RID.
	bool body_a_missing = false;
	bool body_b_missing = false;
	int solver_priority = 1;
	bool disable_collisions = true;
	HashMap<int, real_t> params;
	HashMap<int, bool> flags;
	Vector3 local_a;
	Vector3 local_b;
	Transform3D local_frame_a;
	Transform3D local_frame_b;
	Quaternion angular_target_rotation;
	bool has_angular_target_rotation = false;
	physx::PxJoint *px_joint = nullptr;
};

struct PhysXContactEvent {
	PhysXBody3D *body = nullptr;
	PhysXContact3D contact;
};

// A raw trigger pair as reported by PhysX, kept until the actors and shapes are resolved on the
// stepping thread right after fetchResults().
struct PhysXTriggerEvent {
	physx::PxActor *area_actor = nullptr;
	physx::PxActor *other_actor = nullptr;
	physx::PxShape *area_shape = nullptr;
	physx::PxShape *other_shape = nullptr;
	bool enter = false;
};

class PhysXSimulationEventCallback final : public physx::PxSimulationEventCallback {
public:
	PhysXPhysicsServer3D *server = nullptr;

	void onContact(const physx::PxContactPairHeader &p_pair_header, const physx::PxContactPair *p_pairs, physx::PxU32 p_nb_pairs) override;
	// Area monitoring: physx_filter_shader() accepts every pair that has an area on one side and
	// flags it as a trigger, so PhysX reports the body overlap changes of Godot's areas here.
	void onTrigger(physx::PxTriggerPair *p_pairs, physx::PxU32 p_count) override;
	void onWake(physx::PxActor **p_actors, physx::PxU32 p_count) override {}
	void onSleep(physx::PxActor **p_actors, physx::PxU32 p_count) override {}
	void onAdvance(const physx::PxRigidBody *const *p_body_buffer, const physx::PxTransform *p_pose_buffer, const physx::PxU32 p_nb_bodies) override {}
	void onConstraintBreak(physx::PxConstraintInfo *p_constraints, physx::PxU32 p_count) override {}
};

class PhysXSimulationFilterCallback final : public physx::PxSimulationFilterCallback {
public:
	PhysXPhysicsServer3D *server = nullptr;

	physx::PxFilterFlags pairFound(physx::PxU64 p_pair_id, physx::PxFilterObjectAttributes p_attributes0, physx::PxFilterData p_filter_data0, const physx::PxActor *p_actor0, const physx::PxShape *p_shape0, physx::PxFilterObjectAttributes p_attributes1, physx::PxFilterData p_filter_data1, const physx::PxActor *p_actor1, const physx::PxShape *p_shape1, physx::PxPairFlags &p_pair_flags) override;
	void pairLost(physx::PxU64 p_pair_id, physx::PxFilterObjectAttributes p_attributes0, physx::PxFilterData p_filter_data0, physx::PxFilterObjectAttributes p_attributes1, physx::PxFilterData p_filter_data1, bool p_object_removed) override {}
	bool statusChange(physx::PxU64 &p_pair_id, physx::PxPairFlags &p_pair_flags, physx::PxFilterFlags &p_filter_flags) override { return false; }
};

// Applies the contact behavior PhysX cannot express with materials and pair flags alone.
class PhysXContactModifyCallback final : public physx::PxContactModifyCallback, public physx::PxCCDContactModifyCallback {
public:
	// Used to resolve the actors of a pair through the server tables instead of casting the
	// actor user data, which is a body for one kind of actor and an area for the other.
	PhysXPhysicsServer3D *server = nullptr;

	void onContactModify(physx::PxContactModifyPair *const p_pairs, physx::PxU32 p_count) override;
	void onCCDContactModify(physx::PxContactModifyPair *const p_pairs, physx::PxU32 p_count) override { onContactModify(p_pairs, p_count); }
};

struct PhysXQueryFilterCallback final : public physx::PxQueryFilterCallback {
	PhysXPhysicsServer3D *server = nullptr;
	HashSet<physx::PxActor *> exclude_actors;
	uint32_t collision_mask = UINT32_MAX;
	bool collide_with_bodies = true;
	bool collide_with_areas = false;
	bool pick_ray = false;
	bool overlap_mode = false;
	// Skips solid shapes that contain the origin of a ray.
	bool ignore_initial_overlaps = false;

	physx::PxQueryHitType::Enum preFilter(const physx::PxFilterData &p_filter_data, const physx::PxShape *p_shape, const physx::PxRigidActor *p_actor, physx::PxHitFlags &p_query_flags) override;
	physx::PxQueryHitType::Enum postFilter(const physx::PxFilterData &p_filter_data, const physx::PxQueryHit &p_hit, const physx::PxShape *p_shape, const physx::PxRigidActor *p_actor) override;
};

class PhysXPhysicsServer3D final : public PhysicsServer3D {
	GDCLASS(PhysXPhysicsServer3D, PhysicsServer3D);

	inline static PhysXPhysicsServer3D *singleton = nullptr;

	// Debug counters, refreshed at the end of step() and read by the Performance monitors.
	SafeNumeric<int> monitor_active_bodies;
	SafeNumeric<int> monitor_collision_pairs;
	SafeNumeric<int> monitor_active_transforms;
	bool monitors_registered = false;
	void _register_debug_monitors();
	// Walks the owned structures. Only called from the stepping thread; get_process_info()
	// returns the counters cached at the end of step() because the monitors are sampled from
	// the main thread.
	int _count_active_objects() const;
	int _count_collision_pairs() const;
	void _unregister_debug_monitors();
	static double _monitor_active_bodies();
	static double _monitor_collision_pairs();
	static double _monitor_active_transforms();

	mutable RID_PtrOwner<PhysXSpace3D, true> space_owner;
	mutable RID_PtrOwner<PhysXArea3D, true> area_owner;
	mutable RID_PtrOwner<PhysXBody3D, true> body_owner{ 65536, 1048576 };
	mutable RID_PtrOwner<PhysXSoftBody3D, true> soft_body_owner;
	mutable RID_PtrOwner<PhysXShape3D, true> shape_owner;
	mutable RID_PtrOwner<PhysXJoint3D, true> joint_owner;

	HashSet<PhysXSpace3D *> active_spaces;
	HashSet<PhysXSpace3D *> all_spaces;
	// Joints that have to be created or updated before the next step.
	HashSet<PhysXJoint3D *> dirty_joints;
	HashSet<PhysXShape3D *> dirty_shapes;
	Vector<PhysXAreaEvent> pending_area_events;
	HashMap<physx::PxActor *, PhysXBody3D *> actor_to_body;
	HashMap<physx::PxActor *, PhysXArea3D *> actor_to_area;
	HashMap<physx::PxScene *, PhysXSpace3D *> scene_to_space;

	bool active = true;
	// Read from the main thread (is_stepping(), is_flushing_queries()) while the physics thread
	// may be inside step()/flush_queries(), so these are atomic flags instead of plain booleans.
	SafeFlag flushing_queries;
	bool doing_sync = false;
	SafeFlag stepping;
	real_t last_step = 0.0;

	physx::PxDefaultCpuDispatcher *dispatcher = nullptr;
	PhysXSimulationEventCallback *event_callback = nullptr;
	PhysXSimulationFilterCallback *filter_callback = nullptr;
	PhysXContactModifyCallback *contact_modify_callback = nullptr;
	// Triggers never create contacts, so all of them share one material.
	physx::PxMaterial *trigger_material = nullptr;
	// Contacts reported by the space that is being stepped.
	LocalVector<PhysXContactEvent> contact_events;
	// Trigger pairs reported by the step that just finished, resolved by apply_trigger_events().
	LocalVector<PhysXTriggerEvent> trigger_events;

public:
	// Helpers shared with the direct-state implementations.
	PhysXBody3D *get_body(RID p_rid) const { return body_owner.get_or_null(p_rid); }
	PhysXArea3D *get_area(RID p_rid) const { return area_owner.get_or_null(p_rid); }
	PhysXSpace3D *get_space(RID p_rid) const { return space_owner.get_or_null(p_rid); }
	PhysXShape3D *get_shape(RID p_rid) const { return shape_owner.get_or_null(p_rid); }
	bool is_stepping() const { return stepping.is_set(); }
	RID resolve_area_rid(RID p_rid) const;
	Transform3D get_body_transform(PhysXBody3D *p_body) const;
	Vector3 get_body_linear_velocity(PhysXBody3D *p_body) const;
	Vector3 get_body_angular_velocity(PhysXBody3D *p_body) const;
	Vector3 get_body_velocity_at_point(PhysXBody3D *p_body, const Vector3 &p_global_point) const;
	int find_body_shape_index(PhysXBody3D *p_body, physx::PxShape *p_px_shape) const;
	int find_area_shape_index(PhysXArea3D *p_area, physx::PxShape *p_px_shape) const;
	Vector3 get_body_center_of_mass_offset(const PhysXBody3D *p_body) const;
	bool build_shape_geometry(PhysXShape3D *p_shape);
	void release_shape_meshes(PhysXShape3D *p_shape);
	physx::PxShape *create_px_shape(PhysXShape3D *p_shape, physx::PxMaterial *p_material, bool p_trigger, const Vector3 &p_scale = Vector3(1, 1, 1));
	Transform3D attachment_local_transform(PhysXShape3D *p_shape, const Transform3D &p_attachment_transform) const;
	void attach_shape_to_actor(PhysXBody3D *p_body, int p_index);
	void attach_shape_to_actor(PhysXArea3D *p_area, int p_index);
	void detach_all_shapes(PhysXBody3D *p_body);
	void detach_all_shapes(PhysXArea3D *p_area);
	void ensure_body_actor(PhysXBody3D *p_body);
	void ensure_area_actor(PhysXArea3D *p_area);
	void remove_body_actor(PhysXBody3D *p_body);
	void remove_area_actor(PhysXArea3D *p_area);
	void apply_body_material(PhysXBody3D *p_body);
	void apply_body_filter_data(PhysXBody3D *p_body);
	void apply_body_sleep_threshold(PhysXBody3D *p_body);
	void reset_body_filtering(PhysXBody3D *p_body);
	void apply_area_filter_data(PhysXArea3D *p_area);
	void reset_body_mass_properties(PhysXBody3D *p_body);
	void refresh_dirty_shapes();
	void ensure_space_scene(PhysXSpace3D *p_space);
	void update_space_gravity(PhysXSpace3D *p_space);
	Vector3 get_space_gravity(PhysXSpace3D *p_space) const;
	Vector3 get_area_gravity(const PhysXArea3D *p_area, const Vector3 &p_position) const;
	void invalidate_space_environment(PhysXSpace3D *p_space);
	void commit_pending_transforms(PhysXSpace3D *p_space);
	void call_body_queries(PhysXBody3D *p_body);
	void step_soft_bodies(PhysXSpace3D *p_space, real_t p_step);
	void step_kinematic_body(PhysXBody3D *p_body, real_t p_step);
	void collect_active_bodies(PhysXSpace3D *p_space);
	void step_space(PhysXSpace3D *p_space, real_t p_step);
	void set_joint_bodies(PhysXJoint3D *p_joint, RID p_body_a, RID p_body_b);
	bool update_joint(PhysXJoint3D *p_joint);
	void release_joint(PhysXJoint3D *p_joint);
	void update_dirty_joints();
	void release_joints_for_body(PhysXBody3D *p_body);
	void forget_joints_for_body(PhysXBody3D *p_body);
	HashSet<PhysXAreaOverlap, PhysXAreaOverlapHasher> compute_area_overlaps(PhysXArea3D *p_area, bool p_include_areas);
	// Body overlaps arrive as trigger pairs (see physx_filter_shader()), area overlaps are still
	// queried because PhysX never reports trigger/trigger pairs.
	void queue_trigger_events(const physx::PxTriggerPair *p_pairs, physx::PxU32 p_count);
	void apply_trigger_events(PhysXSpace3D *p_space);
	void update_area_overlap(PhysXArea3D *p_area, PhysXBody3D *p_body, physx::PxShape *p_body_shape, physx::PxShape *p_area_shape, bool p_enter);
	void queue_area_event(PhysXArea3D *p_area, const PhysXAreaOverlap &p_overlap, int p_status);
	void seed_area_overlaps(PhysXArea3D *p_area);
	void drop_area_reports(PhysXArea3D *p_area, bool p_is_area);
	void invalidate_body_overlaps(PhysXBody3D *p_body, int p_shape_index, bool p_reseed);
	void invalidate_area_overlaps(PhysXArea3D *p_area, int p_shape_index, bool p_reseed);
	void poll_area_area_overlaps(PhysXSpace3D *p_space);

	// Free helpers (also used through free_rid).
	void free_space(PhysXSpace3D *p_space);
	void free_area(PhysXArea3D *p_area);
	void free_body(PhysXBody3D *p_body);
	void free_shape(PhysXShape3D *p_shape);
	void free_joint(PhysXJoint3D *p_joint);
	void free_soft_body(PhysXSoftBody3D *p_soft_body);

protected:
	static void _bind_methods() {}

public:
	friend class PhysXDirectBodyState3D;
	friend class PhysXDirectSpaceState3D;
	friend class PhysXSimulationEventCallback;
	friend class PhysXSimulationFilterCallback;
	friend struct PhysXQueryFilterCallback;

	static PhysXPhysicsServer3D *get_singleton() { return singleton; }
	real_t get_last_step() const { return last_step; }
	PhysXBody3D *body_from_actor(physx::PxActor *p_actor) {
		if (p_actor == nullptr) {
			return nullptr;
		}
		PhysXBody3D **found = actor_to_body.getptr(p_actor);
		return found != nullptr ? *found : nullptr;
	}
	PhysXArea3D *area_from_actor(physx::PxActor *p_actor) {
		if (p_actor == nullptr) {
			return nullptr;
		}
		PhysXArea3D **found = actor_to_area.getptr(p_actor);
		return found != nullptr ? *found : nullptr;
	}
	PhysXSpace3D *space_from_scene(physx::PxScene *p_scene) {
		if (p_scene == nullptr) {
			return nullptr;
		}
		PhysXSpace3D **found = scene_to_space.getptr(p_scene);
		return found != nullptr ? *found : nullptr;
	}
	explicit PhysXPhysicsServer3D(bool p_run_on_separate_thread);
	~PhysXPhysicsServer3D();

	// Shapes.
	RID world_boundary_shape_create() override;
	RID separation_ray_shape_create() override;
	RID sphere_shape_create() override;
	RID box_shape_create() override;
	RID capsule_shape_create() override;
	RID cylinder_shape_create() override;
	RID convex_polygon_shape_create() override;
	RID concave_polygon_shape_create() override;
	RID heightmap_shape_create() override;
	RID custom_shape_create() override;
	void shape_set_data(RID p_shape, const Variant &p_data) override;
	void shape_set_custom_solver_bias(RID p_shape, real_t p_bias) override;
	PS3DE::ShapeType shape_get_type(RID p_shape) const override;
	Variant shape_get_data(RID p_shape) const override;
	void shape_set_margin(RID p_shape, real_t p_margin) override;
	real_t shape_get_margin(RID p_shape) const override;
	real_t shape_get_custom_solver_bias(RID p_shape) const override;

	// Space.
	RID space_create() override;
	void space_set_active(RID p_space, bool p_active) override;
	bool space_is_active(RID p_space) const override;
	void space_set_param(RID p_space, PS3DE::SpaceParameter p_param, real_t p_value) override;
	real_t space_get_param(RID p_space, PS3DE::SpaceParameter p_param) const override;
	PhysicsDirectSpaceState3D *space_get_direct_state(RID p_space) override;
	void space_set_debug_contacts(RID p_space, int p_max_contacts) override;
	Vector<Vector3> space_get_contacts(RID p_space) const override;
	int space_get_contact_count(RID p_space) const override;

	// Area.
	RID area_create() override;
	void area_set_space(RID p_area, RID p_space) override;
	RID area_get_space(RID p_area) const override;
	void area_add_shape(RID p_area, RID p_shape, const Transform3D &p_transform = Transform3D(), bool p_disabled = false) override;
	void area_set_shape(RID p_area, int p_shape_idx, RID p_shape) override;
	void area_set_shape_transform(RID p_area, int p_shape_idx, const Transform3D &p_transform) override;
	int area_get_shape_count(RID p_area) const override;
	RID area_get_shape(RID p_area, int p_shape_idx) const override;
	Transform3D area_get_shape_transform(RID p_area, int p_shape_idx) const override;
	void area_remove_shape(RID p_area, int p_shape_idx) override;
	void area_clear_shapes(RID p_area) override;
	void area_set_shape_disabled(RID p_area, int p_shape_idx, bool p_disabled) override;
	void area_attach_object_instance_id(RID p_area, ObjectID p_id) override;
	ObjectID area_get_object_instance_id(RID p_area) const override;
	void area_set_param(RID p_area, PS3DE::AreaParameter p_param, const Variant &p_value) override;
	void area_set_transform(RID p_area, const Transform3D &p_transform) override;
	Variant area_get_param(RID p_area, PS3DE::AreaParameter p_param) const override;
	Transform3D area_get_transform(RID p_area) const override;
	void area_set_collision_layer(RID p_area, uint32_t p_layer) override;
	uint32_t area_get_collision_layer(RID p_area) const override;
	void area_set_collision_mask(RID p_area, uint32_t p_mask) override;
	uint32_t area_get_collision_mask(RID p_area) const override;
	void area_set_monitorable(RID p_area, bool p_monitorable) override;
	void area_set_monitor_callback(RID p_area, const Callable &p_callback) override;
	void area_set_area_monitor_callback(RID p_area, const Callable &p_callback) override;
	void area_set_ray_pickable(RID p_area, bool p_enable) override;

	// Body.
	RID body_create() override;
	void body_set_space(RID p_body, RID p_space) override;
	RID body_get_space(RID p_body) const override;
	void body_set_mode(RID p_body, PS3DE::BodyMode p_mode) override;
	PS3DE::BodyMode body_get_mode(RID p_body) const override;
	void body_add_shape(RID p_body, RID p_shape, const Transform3D &p_transform = Transform3D(), bool p_disabled = false) override;
	void body_set_shape(RID p_body, int p_shape_idx, RID p_shape) override;
	void body_set_shape_transform(RID p_body, int p_shape_idx, const Transform3D &p_transform) override;
	int body_get_shape_count(RID p_body) const override;
	RID body_get_shape(RID p_body, int p_shape_idx) const override;
	Transform3D body_get_shape_transform(RID p_body, int p_shape_idx) const override;
	void body_remove_shape(RID p_body, int p_shape_idx) override;
	void body_clear_shapes(RID p_body) override;
	void body_set_shape_disabled(RID p_body, int p_shape_idx, bool p_disabled) override;
	void body_attach_object_instance_id(RID p_body, ObjectID p_id) override;
	ObjectID body_get_object_instance_id(RID p_body) const override;
	void body_set_enable_continuous_collision_detection(RID p_body, bool p_enable) override;
	bool body_is_continuous_collision_detection_enabled(RID p_body) const override;
	void body_set_collision_layer(RID p_body, uint32_t p_layer) override;
	uint32_t body_get_collision_layer(RID p_body) const override;
	void body_set_collision_mask(RID p_body, uint32_t p_mask) override;
	uint32_t body_get_collision_mask(RID p_body) const override;
	void body_set_collision_priority(RID p_body, real_t p_priority) override;
	real_t body_get_collision_priority(RID p_body) const override;
	void body_set_user_flags(RID p_body, uint32_t p_flags) override;
	uint32_t body_get_user_flags(RID p_body) const override;
	void body_set_param(RID p_body, PS3DE::BodyParameter p_param, const Variant &p_value) override;
	Variant body_get_param(RID p_body, PS3DE::BodyParameter p_param) const override;
	void body_reset_mass_properties(RID p_body) override;
	void body_set_state(RID p_body, PS3DE::BodyState p_state, const Variant &p_variant) override;
	Variant body_get_state(RID p_body, PS3DE::BodyState p_state) const override;
	void body_apply_central_impulse(RID p_body, const Vector3 &p_impulse) override;
	void body_apply_impulse(RID p_body, const Vector3 &p_impulse, const Vector3 &p_position = Vector3()) override;
	void body_apply_torque_impulse(RID p_body, const Vector3 &p_impulse) override;
	void body_apply_central_force(RID p_body, const Vector3 &p_force) override;
	void body_apply_force(RID p_body, const Vector3 &p_force, const Vector3 &p_position = Vector3()) override;
	void body_apply_torque(RID p_body, const Vector3 &p_torque) override;
	void body_add_constant_central_force(RID p_body, const Vector3 &p_force) override;
	void body_add_constant_force(RID p_body, const Vector3 &p_force, const Vector3 &p_position = Vector3()) override;
	void body_add_constant_torque(RID p_body, const Vector3 &p_torque) override;
	void body_set_constant_force(RID p_body, const Vector3 &p_force) override;
	Vector3 body_get_constant_force(RID p_body) const override;
	void body_set_constant_torque(RID p_body, const Vector3 &p_torque) override;
	Vector3 body_get_constant_torque(RID p_body) const override;
	void body_set_axis_velocity(RID p_body, const Vector3 &p_axis_velocity) override;
	void body_set_axis_lock(RID p_body, PS3DE::BodyAxis p_axis, bool p_lock) override;
	bool body_is_axis_locked(RID p_body, PS3DE::BodyAxis p_axis) const override;
	void body_add_collision_exception(RID p_body, RID p_body_b) override;
	void body_remove_collision_exception(RID p_body, RID p_body_b) override;
	void body_get_collision_exceptions(RID p_body, List<RID> *p_exceptions) override;
	void body_set_max_contacts_reported(RID p_body, int p_contacts) override;
	int body_get_max_contacts_reported(RID p_body) const override;
	void body_set_contacts_reported_depth_threshold(RID p_body, real_t p_threshold) override;
	real_t body_get_contacts_reported_depth_threshold(RID p_body) const override;
	void body_set_omit_force_integration(RID p_body, bool p_omit) override;
	bool body_is_omitting_force_integration(RID p_body) const override;
	void body_set_state_sync_callback(RID p_body, const Callable &p_callable) override;
	void body_set_force_integration_callback(RID p_body, const Callable &p_callable, const Variant &p_udata = Variant()) override;
	void body_set_ray_pickable(RID p_body, bool p_enable) override;
	PhysicsDirectBodyState3D *body_get_direct_state(RID p_body) override;
	bool body_test_motion(RID p_body, const PS3DT::MotionParameters &p_parameters, PS3DT::MotionResult *r_result = nullptr) override;

	// Soft body.
	RID soft_body_create() override;
	void soft_body_update_rendering_server(RID p_body, RequiredParam<PhysicsServer3DRenderingServerHandler> p_rendering_server_handler) override;
	void soft_body_set_space(RID p_body, RID p_space) override;
	RID soft_body_get_space(RID p_body) const override;
	void soft_body_set_mesh(RID p_body, RID p_mesh) override;
	AABB soft_body_get_bounds(RID p_body) const override;
	void soft_body_set_collision_layer(RID p_body, uint32_t p_layer) override;
	uint32_t soft_body_get_collision_layer(RID p_body) const override;
	void soft_body_set_collision_mask(RID p_body, uint32_t p_mask) override;
	uint32_t soft_body_get_collision_mask(RID p_body) const override;
	void soft_body_add_collision_exception(RID p_body, RID p_body_b) override;
	void soft_body_remove_collision_exception(RID p_body, RID p_body_b) override;
	void soft_body_get_collision_exceptions(RID p_body, List<RID> *p_exceptions) override;
	void soft_body_set_state(RID p_body, PS3DE::BodyState p_state, const Variant &p_variant) override;
	Variant soft_body_get_state(RID p_body, PS3DE::BodyState p_state) const override;
	void soft_body_set_transform(RID p_body, const Transform3D &p_transform) override;
	void soft_body_set_ray_pickable(RID p_body, bool p_enable) override;
	void soft_body_set_simulation_precision(RID p_body, int p_simulation_precision) override;
	int soft_body_get_simulation_precision(RID p_body) const override;
	void soft_body_set_total_mass(RID p_body, real_t p_total_mass) override;
	real_t soft_body_get_total_mass(RID p_body) const override;
	void soft_body_set_linear_stiffness(RID p_body, real_t p_stiffness) override;
	real_t soft_body_get_linear_stiffness(RID p_body) const override;
	void soft_body_set_shrinking_factor(RID p_body, real_t p_shrinking_factor) override;
	real_t soft_body_get_shrinking_factor(RID p_body) const override;
	void soft_body_set_pressure_coefficient(RID p_body, real_t p_pressure_coefficient) override;
	real_t soft_body_get_pressure_coefficient(RID p_body) const override;
	void soft_body_set_damping_coefficient(RID p_body, real_t p_damping_coefficient) override;
	real_t soft_body_get_damping_coefficient(RID p_body) const override;
	void soft_body_set_drag_coefficient(RID p_body, real_t p_drag_coefficient) override;
	real_t soft_body_get_drag_coefficient(RID p_body) const override;
	void soft_body_move_point(RID p_body, int p_point_index, const Vector3 &p_global_position) override;
	Vector3 soft_body_get_point_global_position(RID p_body, int p_point_index) const override;
	void soft_body_apply_point_impulse(RID p_body, int p_point_index, const Vector3 &p_impulse) override;
	void soft_body_apply_point_force(RID p_body, int p_point_index, const Vector3 &p_force) override;
	void soft_body_apply_central_impulse(RID p_body, const Vector3 &p_impulse) override;
	void soft_body_apply_central_force(RID p_body, const Vector3 &p_force) override;
	void soft_body_remove_all_pinned_points(RID p_body) override;
	void soft_body_pin_point(RID p_body, int p_point_index, bool p_pin) override;
	bool soft_body_is_point_pinned(RID p_body, int p_point_index) const override;

	// Joints.
	RID joint_create() override;
	void joint_clear(RID p_joint) override;
	PS3DE::JointType joint_get_type(RID p_joint) const override;
	void joint_set_solver_priority(RID p_joint, int p_priority) override;
	int joint_get_solver_priority(RID p_joint) const override;
	void joint_disable_collisions_between_bodies(RID p_joint, bool p_disable) override;
	bool joint_is_disabled_collisions_between_bodies(RID p_joint) const override;
	void joint_make_pin(RID p_joint, RID p_body_a, const Vector3 &p_local_a, RID p_body_b, const Vector3 &p_local_b) override;
	void pin_joint_set_param(RID p_joint, PS3DE::PinJointParam p_param, real_t p_value) override;
	real_t pin_joint_get_param(RID p_joint, PS3DE::PinJointParam p_param) const override;
	void pin_joint_set_local_a(RID p_joint, const Vector3 &p_a) override;
	Vector3 pin_joint_get_local_a(RID p_joint) const override;
	void pin_joint_set_local_b(RID p_joint, const Vector3 &p_b) override;
	Vector3 pin_joint_get_local_b(RID p_joint) const override;
	void joint_make_hinge(RID p_joint, RID p_body_a, const Transform3D &p_hinge_a, RID p_body_b, const Transform3D &p_hinge_b) override;
	void joint_make_hinge_simple(RID p_joint, RID p_body_a, const Vector3 &p_pivot_a, const Vector3 &p_axis_a, RID p_body_b, const Vector3 &p_pivot_b, const Vector3 &p_axis_b) override;
	void hinge_joint_set_param(RID p_joint, PS3DE::HingeJointParam p_param, real_t p_value) override;
	real_t hinge_joint_get_param(RID p_joint, PS3DE::HingeJointParam p_param) const override;
	void hinge_joint_set_flag(RID p_joint, PS3DE::HingeJointFlag p_flag, bool p_enabled) override;
	bool hinge_joint_get_flag(RID p_joint, PS3DE::HingeJointFlag p_flag) const override;
	void joint_make_slider(RID p_joint, RID p_body_a, const Transform3D &p_local_frame_a, RID p_body_b, const Transform3D &p_local_frame_b) override;
	void slider_joint_set_param(RID p_joint, PS3DE::SliderJointParam p_param, real_t p_value) override;
	real_t slider_joint_get_param(RID p_joint, PS3DE::SliderJointParam p_param) const override;
	void joint_make_cone_twist(RID p_joint, RID p_body_a, const Transform3D &p_local_frame_a, RID p_body_b, const Transform3D &p_local_frame_b) override;
	void cone_twist_joint_set_param(RID p_joint, PS3DE::ConeTwistJointParam p_param, real_t p_value) override;
	real_t cone_twist_joint_get_param(RID p_joint, PS3DE::ConeTwistJointParam p_param) const override;
	void joint_make_generic_6dof(RID p_joint, RID p_body_a, const Transform3D &p_local_frame_a, RID p_body_b, const Transform3D &p_local_frame_b) override;
	void generic_6dof_joint_set_param(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisParam p_param, real_t p_value) override;
	real_t generic_6dof_joint_get_param(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisParam p_param) const override;
	void generic_6dof_joint_set_flag(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisFlag p_flag, bool p_enable) override;
	bool generic_6dof_joint_get_flag(RID p_joint, Vector3::Axis p_axis, PS3DE::G6DOFJointAxisFlag p_flag) const override;
	void generic_6dof_joint_set_angular_target_rotation(RID p_joint, const Quaternion &p_target_rotation) override;
	Quaternion generic_6dof_joint_get_angular_target_rotation(RID p_joint) const override;

	// Lifecycle.
	void free_rid(RID p_rid) override;
	void set_active(bool p_active) override;
	void init() override;
	void step(real_t p_step) override;
	void sync() override;
	void flush_queries() override;
	void end_sync() override;
	void finish() override;
	bool is_flushing_queries() const override;
	int get_process_info(PS3DE::ProcessInfo p_info) override;
};

class PhysXDirectSpaceState3D final : public PhysicsDirectSpaceState3D {
	GDCLASS(PhysXDirectSpaceState3D, PhysicsDirectSpaceState3D);

public:
	PhysXPhysicsServer3D *server = nullptr;
	PhysXSpace3D *space = nullptr;

	PhysXDirectSpaceState3D() = default;
	PhysXDirectSpaceState3D(PhysXPhysicsServer3D *p_server, PhysXSpace3D *p_space) :
			server(p_server), space(p_space) {}

	bool intersect_ray(const PS3DT::RayParameters &p_parameters, PS3DT::RayResult &r_result) override;
	int intersect_point(const PS3DT::PointParameters &p_parameters, PS3DT::ShapeResult *r_results, int p_result_max) override;
	int intersect_shape(const PS3DT::ShapeParameters &p_parameters, PS3DT::ShapeResult *r_results, int p_result_max) override;
	bool cast_motion(const PS3DT::ShapeParameters &p_parameters, real_t &p_closest_safe, real_t &p_closest_unsafe, PS3DT::ShapeRestInfo *r_info = nullptr) override;
	bool collide_shape(const PS3DT::ShapeParameters &p_parameters, Vector3 *r_results, int p_result_max, int &r_result_count) override;
	bool rest_info(const PS3DT::ShapeParameters &p_parameters, PS3DT::ShapeRestInfo *r_info) override;
	Vector3 get_closest_point_to_object_volume(RID p_object, const Vector3 p_point) const override;
};

class PhysXDirectBodyState3D final : public PhysicsDirectBodyState3D {
	GDCLASS(PhysXDirectBodyState3D, PhysicsDirectBodyState3D);

public:
	PhysXPhysicsServer3D *server = nullptr;
	PhysXBody3D *body = nullptr;

	PhysXDirectBodyState3D() = default;
	PhysXDirectBodyState3D(PhysXPhysicsServer3D *p_server, PhysXBody3D *p_body) :
			server(p_server), body(p_body) {}

	Vector3 get_total_gravity() const override;
	real_t get_total_angular_damp() const override;
	real_t get_total_linear_damp() const override;
	Vector3 get_center_of_mass() const override;
	Vector3 get_center_of_mass_local() const override;
	Basis get_principal_inertia_axes() const override;
	real_t get_inverse_mass() const override;
	Vector3 get_inverse_inertia() const override;
	Basis get_inverse_inertia_tensor() const override;
	void set_linear_velocity(const Vector3 &p_velocity) override;
	Vector3 get_linear_velocity() const override;
	void set_angular_velocity(const Vector3 &p_velocity) override;
	Vector3 get_angular_velocity() const override;
	void set_transform(const Transform3D &p_transform) override;
	Transform3D get_transform() const override;
	Vector3 get_velocity_at_local_position(const Vector3 &p_position) const override;
	void apply_central_impulse(const Vector3 &p_impulse) override;
	void apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position = Vector3()) override;
	void apply_torque_impulse(const Vector3 &p_impulse) override;
	void apply_central_force(const Vector3 &p_force) override;
	void apply_force(const Vector3 &p_force, const Vector3 &p_position = Vector3()) override;
	void apply_torque(const Vector3 &p_torque) override;
	void add_constant_central_force(const Vector3 &p_force) override;
	void add_constant_force(const Vector3 &p_force, const Vector3 &p_position = Vector3()) override;
	void add_constant_torque(const Vector3 &p_torque) override;
	void set_constant_force(const Vector3 &p_force) override;
	Vector3 get_constant_force() const override;
	void set_constant_torque(const Vector3 &p_torque) override;
	Vector3 get_constant_torque() const override;
	void set_sleep_state(bool p_sleep) override;
	bool is_sleeping() const override;
	void set_collision_layer(uint32_t p_layer) override;
	uint32_t get_collision_layer() const override;
	void set_collision_mask(uint32_t p_mask) override;
	uint32_t get_collision_mask() const override;
	int get_contact_count() const override;
	Vector3 get_contact_local_position(int p_contact_idx) const override;
	Vector3 get_contact_local_normal(int p_contact_idx) const override;
	Vector3 get_contact_impulse(int p_contact_idx) const override;
	int get_contact_local_shape(int p_contact_idx) const override;
	Vector3 get_contact_local_velocity_at_position(int p_contact_idx) const override;
	RID get_contact_collider(int p_contact_idx) const override;
	Vector3 get_contact_collider_position(int p_contact_idx) const override;
	ObjectID get_contact_collider_id(int p_contact_idx) const override;
	Object *get_contact_collider_object(int p_contact_idx) const override;
	int get_contact_collider_shape(int p_contact_idx) const override;
	Vector3 get_contact_collider_velocity_at_position(int p_contact_idx) const override;
	real_t get_step() const override;
	void integrate_forces() override {}
	RequiredResult<PhysicsDirectSpaceState3D> get_space_state() override;
};
