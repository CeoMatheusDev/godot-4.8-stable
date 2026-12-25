/**************************************************************************/
/*  physx_soft_body_3d.cpp                                                */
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

#include "physx_soft_body_3d.h"

#include "PxImmediateMode.h"
#include "geometry/PxGeometryQuery.h"
#include "physx_physics_server_3d.h"
#include "physx_project_settings.h"

#include "core/math/geometry_3d.h"
#include "core/templates/hash_map.h"
#include "servers/physics_3d/physics_server_3d_rendering_server_handler.h"
#include "servers/rendering/rendering_server.h"

namespace {

// Distance that nodes keep from the surface of other bodies. It hides that only the nodes collide.
constexpr real_t COLLISION_MARGIN = 0.05;
// Part of an overlap that is resolved by each step.
constexpr real_t RECOVERY_FACTOR = 0.2;
// Smaller changes of the velocity do not wake up a sleeping body.
constexpr real_t WAKE_UP_CHANGE = 0.05;
// Radius of the spheres that represent nodes in the contact generation.
constexpr physx::PxReal NODE_RADIUS = 0.005f;

_FORCE_INLINE_ uint64_t link_key(uint32_t p_a, uint32_t p_b) {
	return ((uint64_t)MIN(p_a, p_b) << 32) | MAX(p_a, p_b);
}

class SoftBodyQueryFilter final : public physx::PxQueryFilterCallback {
public:
	PhysXPhysicsServer3D *server = nullptr;
	const PhysXSoftBody3D *soft_body = nullptr;

	physx::PxQueryHitType::Enum preFilter(const physx::PxFilterData &p_filter_data, const physx::PxShape *p_shape, const physx::PxRigidActor *p_actor, physx::PxHitFlags &p_query_flags) override {
		if (p_shape->getFlags().isSet(physx::PxShapeFlag::eTRIGGER_SHAPE)) {
			return physx::PxQueryHitType::eNONE;
		}
		const PhysXBody3D *body = server->body_from_actor(const_cast<physx::PxRigidActor *>(p_actor));
		if (body == nullptr || body->collision_exceptions.has(soft_body->rid) || soft_body->collision_exceptions.has(body->rid)) {
			return physx::PxQueryHitType::eNONE;
		}
		// One matching mask is enough to collide, like between rigid bodies.
		const bool soft_body_reacts = (soft_body->collision_mask & body->collision_layer) != 0;
		const bool body_reacts = body->is_dynamic() && (body->collision_mask & soft_body->collision_layer) != 0;
		return soft_body_reacts || body_reacts ? physx::PxQueryHitType::eTOUCH : physx::PxQueryHitType::eNONE;
	}

	physx::PxQueryHitType::Enum postFilter(const physx::PxFilterData &p_filter_data, const physx::PxQueryHit &p_hit, const physx::PxShape *p_shape, const physx::PxRigidActor *p_actor) override {
		return physx::PxQueryHitType::eTOUCH;
	}
};

class ShapeCollector final : public physx::PxOverlapCallback {
	physx::PxOverlapHit batch[32];

public:
	LocalVector<physx::PxOverlapHit> hits;

	ShapeCollector() :
			physx::PxOverlapCallback(batch, 32) {}

	physx::PxAgain processTouches(const physx::PxOverlapHit *p_buffer, physx::PxU32 p_count) override {
		for (physx::PxU32 i = 0; i < p_count; i++) {
			hits.push_back(p_buffer[i]);
		}
		return true;
	}
};

// The caches of the contact generation are never reused, so every pair can write to the same memory.
class ScratchCacheAllocator final : public physx::PxCacheAllocator {
	alignas(16) uint8_t storage[4096];
	LocalVector<void *> overflow;

public:
	physx::PxU8 *allocateCacheData(const physx::PxU32 p_size) override {
		if (p_size <= sizeof(storage)) {
			return storage;
		}
		void *memory = memalloc(p_size + 16);
		overflow.push_back(memory);
		return (physx::PxU8 *)(((uintptr_t)memory + 15) & ~(uintptr_t)15);
	}

	~ScratchCacheAllocator() {
		for (void *memory : overflow) {
			memfree(memory);
		}
	}
};

struct NodeContact {
	uint32_t pair = 0;
	physx::PxVec3 normal;
	physx::PxReal separation = 0.0f;
};

class NodeContactCollector final : public physx::immediate::PxContactRecorder {
public:
	LocalVector<NodeContact> contacts;

	bool recordContacts(const physx::PxContactPoint *p_points, physx::PxU32 p_count, physx::PxU32 p_index) override {
		for (physx::PxU32 i = 0; i < p_count; i++) {
			NodeContact contact;
			contact.pair = p_index;
			contact.normal = p_points[i].normal;
			contact.separation = p_points[i].separation;
			contacts.push_back(contact);
		}
		return true;
	}
};

} // namespace

PhysXSoftBody3D::Node *PhysXSoftBody3D::get_vertex_node(int p_vertex) {
	return p_vertex >= 0 && p_vertex < (int)vertex_to_node.size() ? &nodes[vertex_to_node[p_vertex]] : nullptr;
}

const PhysXSoftBody3D::Node *PhysXSoftBody3D::get_vertex_node(int p_vertex) const {
	return p_vertex >= 0 && p_vertex < (int)vertex_to_node.size() ? &nodes[vertex_to_node[p_vertex]] : nullptr;
}

void PhysXSoftBody3D::set_mesh(RID p_mesh) {
	mesh = p_mesh;
	nodes.clear();
	links.clear();
	faces.clear();
	vertex_to_node.clear();
	bounds = AABB();
	if (mesh.is_null()) {
		return;
	}

	const Array arrays = RenderingServer::get_singleton()->mesh_surface_get_arrays(mesh, 0);
	ERR_FAIL_COND_MSG(arrays.is_empty(), "The mesh of a soft body needs to have a surface.");
	const Vector<int> indices = arrays[RSE::ARRAY_INDEX];
	const Vector<Vector3> vertices = arrays[RSE::ARRAY_VERTEX];
	ERR_FAIL_COND_MSG(indices.is_empty(), "The mesh of a soft body needs to have indices.");
	ERR_FAIL_COND_MSG(vertices.is_empty(), "The mesh of a soft body needs to have vertices.");
	create_from_mesh(indices, vertices);
}

void PhysXSoftBody3D::add_link(uint32_t p_a, uint32_t p_b, HashSet<uint64_t> &r_existing) {
	const uint64_t key = link_key(p_a, p_b);
	if (p_a == p_b || r_existing.has(key)) {
		return;
	}
	r_existing.insert(key);
	Link link;
	link.nodes[0] = p_a;
	link.nodes[1] = p_b;
	links.push_back(link);
}

bool PhysXSoftBody3D::create_from_mesh(const Vector<int> &p_indices, const Vector<Vector3> &p_vertices) {
	for (const int index : p_indices) {
		ERR_FAIL_INDEX_V(index, p_vertices.size(), false);
	}

	HashMap<Vector3, uint32_t> unique_vertices;
	vertex_to_node.resize(p_vertices.size());
	for (int i = 0; i < p_vertices.size(); i++) {
		const uint32_t *existing = unique_vertices.getptr(p_vertices[i]);
		if (existing != nullptr) {
			vertex_to_node[i] = *existing;
			continue;
		}
		Node node;
		node.position = p_vertices[i];
		node.previous_position = p_vertices[i];
		vertex_to_node[i] = nodes.size();
		unique_vertices[p_vertices[i]] = nodes.size();
		nodes.push_back(node);
	}

	HashSet<uint64_t> existing_links;
	for (int i = 0; i + 2 < p_indices.size(); i += 3) {
		Face face;
		for (int j = 0; j < 3; j++) {
			face.nodes[j] = vertex_to_node[p_indices[i + j]];
		}
		if (face.nodes[0] == face.nodes[1] || face.nodes[1] == face.nodes[2] || face.nodes[2] == face.nodes[0]) {
			continue;
		}
		faces.push_back(face);
		for (int j = 0; j < 3; j++) {
			add_link(face.nodes[j], face.nodes[(j + 1) % 3], existing_links);
		}
	}

	// Links between the neighbors of each node resist bending.
	LocalVector<LocalVector<uint32_t>> neighbors;
	neighbors.resize(nodes.size());
	for (const Link &link : links) {
		neighbors[link.nodes[0]].push_back(link.nodes[1]);
		neighbors[link.nodes[1]].push_back(link.nodes[0]);
	}
	for (const LocalVector<uint32_t> &around : neighbors) {
		for (uint32_t i = 0; i < around.size(); i++) {
			for (uint32_t j = i + 1; j < around.size(); j++) {
				add_link(around[i], around[j], existing_links);
			}
		}
	}

	update_masses();
	update_rest_state();
	update_normals();
	update_bounds();
	return true;
}

void PhysXSoftBody3D::update_masses() {
	const real_t inverse_mass = (real_t)nodes.size() / MAX(total_mass, (real_t)CMP_EPSILON);
	for (Node &node : nodes) {
		node.inverse_mass = inverse_mass;
	}
	for (const int vertex : pinned_vertices) {
		if (Node *node = get_vertex_node(vertex)) {
			node->inverse_mass = 0.0;
		}
	}
}

void PhysXSoftBody3D::update_rest_state() {
	const real_t scale = (real_t)1.0 - shrinking_factor;
	for (Link &link : links) {
		link.rest_length = nodes[link.nodes[0]].position.distance_to(nodes[link.nodes[1]].position) * scale;
	}

	// The area of a node is the average area of its faces.
	LocalVector<uint32_t> face_counts;
	face_counts.resize_initialized(nodes.size());
	for (Node &node : nodes) {
		node.area = 0.0;
	}
	for (const Face &face : faces) {
		const Vector3 &origin = nodes[face.nodes[0]].position;
		const real_t area = (nodes[face.nodes[1]].position - origin).cross(nodes[face.nodes[2]].position - origin).length() * (real_t)0.5;
		for (const uint32_t node : face.nodes) {
			nodes[node].area += area;
			face_counts[node]++;
		}
	}
	for (uint32_t i = 0; i < nodes.size(); i++) {
		if (face_counts[i] > 0) {
			nodes[i].area /= (real_t)face_counts[i];
		}
	}
}

void PhysXSoftBody3D::update_normals() {
	for (Node &node : nodes) {
		node.normal = Vector3();
	}
	for (const Face &face : faces) {
		Node &a = nodes[face.nodes[0]];
		Node &b = nodes[face.nodes[1]];
		Node &c = nodes[face.nodes[2]];
		const Vector3 normal = (a.position - c.position).cross(a.position - b.position);
		a.normal += normal;
		b.normal += normal;
		c.normal += normal;
	}
	for (Node &node : nodes) {
		node.normal.normalize();
	}
}

void PhysXSoftBody3D::update_bounds() {
	bounds = AABB();
	if (nodes.is_empty()) {
		return;
	}
	bounds.position = nodes[0].position;
	for (const Node &node : nodes) {
		bounds.expand_to(node.position);
	}
}

void PhysXSoftBody3D::set_transform(const Transform3D &p_transform) {
	transform = p_transform;
	if (nodes.is_empty()) {
		return;
	}
	// The nodes are in global space from here on.
	for (Node &node : nodes) {
		node.position = p_transform.xform(node.position);
		node.previous_position = node.position;
		node.velocity = Vector3();
	}
	update_rest_state();
	update_normals();
	update_bounds();
}

void PhysXSoftBody3D::set_total_mass(real_t p_mass) {
	ERR_FAIL_COND(p_mass <= 0.0);
	total_mass = p_mass;
	update_masses();
}

void PhysXSoftBody3D::set_shrinking_factor(real_t p_factor) {
	// The current shape is the reference for the rest lengths, so only their scale changes.
	const real_t old_scale = (real_t)1.0 - shrinking_factor;
	const real_t new_scale = (real_t)1.0 - p_factor;
	shrinking_factor = p_factor;
	if (Math::is_zero_approx(old_scale)) {
		update_rest_state();
		return;
	}
	for (Link &link : links) {
		link.rest_length *= new_scale / old_scale;
	}
}

void PhysXSoftBody3D::set_vertex_position(int p_vertex, const Vector3 &p_position) {
	if (Node *node = get_vertex_node(p_vertex)) {
		node->position = p_position;
		node->previous_position = p_position;
	}
}

Vector3 PhysXSoftBody3D::get_vertex_position(int p_vertex) const {
	const Node *node = get_vertex_node(p_vertex);
	ERR_FAIL_COND_V(node == nullptr && !nodes.is_empty(), Vector3());
	return node != nullptr ? node->position : Vector3();
}

void PhysXSoftBody3D::apply_vertex_impulse(int p_vertex, const Vector3 &p_impulse) {
	Node *node = get_vertex_node(p_vertex);
	ERR_FAIL_NULL(node);
	node->velocity += p_impulse * node->inverse_mass;
}

void PhysXSoftBody3D::apply_vertex_force(int p_vertex, const Vector3 &p_force) {
	Node *node = get_vertex_node(p_vertex);
	ERR_FAIL_NULL(node);
	node->force += p_force;
}

void PhysXSoftBody3D::apply_central_impulse(const Vector3 &p_impulse) {
	const Vector3 impulse = nodes.is_empty() ? Vector3() : p_impulse / (real_t)nodes.size();
	for (Node &node : nodes) {
		node.velocity += impulse * node.inverse_mass;
	}
}

void PhysXSoftBody3D::apply_central_force(const Vector3 &p_force) {
	const Vector3 force = nodes.is_empty() ? Vector3() : p_force / (real_t)nodes.size();
	for (Node &node : nodes) {
		node.force += force;
	}
}

void PhysXSoftBody3D::set_vertex_pinned(int p_vertex, bool p_pinned) {
	ERR_FAIL_COND(p_vertex < 0);
	// Vertices can be pinned before there is a mesh.
	ERR_FAIL_COND(!nodes.is_empty() && p_vertex >= (int)vertex_to_node.size());
	if (p_pinned) {
		pinned_vertices.insert(p_vertex);
	} else {
		pinned_vertices.erase(p_vertex);
	}
	update_masses();
}

void PhysXSoftBody3D::unpin_all_vertices() {
	pinned_vertices.clear();
	update_masses();
}

void PhysXSoftBody3D::apply_face_forces(const LocalVector<PhysXWind3D> &p_winds) {
	const bool has_pressure = pressure_coefficient > CMP_EPSILON;
	if (!has_pressure && p_winds.is_empty()) {
		return;
	}

	const Vector3 origin = nodes[0].position;
	real_t volume = 0.0;
	for (const Face &face : faces) {
		const Vector3 a = nodes[face.nodes[0]].position;
		const Vector3 b = nodes[face.nodes[1]].position;
		const Vector3 c = nodes[face.nodes[2]].position;
		volume += (a - origin).dot((b - origin).cross(c - origin));
		if (p_winds.is_empty()) {
			continue;
		}

		const Vector3 scaled_normal = (a - c).cross(a - b);
		const real_t double_area = scaled_normal.length();
		if (double_area <= CMP_EPSILON2) {
			continue;
		}
		const Vector3 normal = scaled_normal / double_area;
		const Vector3 centroid = (a + b + c) / (real_t)3.0;
		Vector3 force;
		for (const PhysXWind3D &wind : p_winds) {
			real_t strength = wind.force_magnitude;
			if (wind.attenuation_factor != 0.0) {
				const real_t distance = (centroid - wind.source).dot(wind.direction);
				if (distance <= CMP_EPSILON) {
					// The wind blows away from its source.
					continue;
				}
				strength *= Math::pow(distance, -wind.attenuation_factor);
			}
			force += normal * (strength * double_area * (real_t)0.5 * normal.dot(wind.direction) / (real_t)3.0);
		}
		for (const uint32_t node : face.nodes) {
			nodes[node].force += force;
		}
	}

	volume = Math::abs(volume) / (real_t)6.0;
	if (has_pressure && volume > CMP_EPSILON2) {
		const real_t pressure = pressure_coefficient / volume;
		for (Node &node : nodes) {
			node.force += node.normal * (node.area * pressure);
		}
	}
}

void PhysXSoftBody3D::add_shape_contacts(uint32_t p_body, const physx::PxGeometry &p_geometry, const physx::PxTransform &p_pose, real_t p_reach, bool p_reacts, real_t p_step) {
	const ContactBody &contact_body = contact_bodies[p_body];
	physx::PxBounds3 shape_bounds;
	physx::PxGeometryQuery::computeGeomBounds(shape_bounds, p_geometry, p_pose);
	shape_bounds.fattenFast((physx::PxReal)p_reach);

	// Collect the nodes that can reach the shape, and generate their contacts in one go.
	LocalVector<uint32_t> candidates;
	LocalVector<physx::PxTransform> node_poses;
	for (uint32_t i = 0; i < nodes.size(); i++) {
		const physx::PxVec3 position = to_px(nodes[i].previous_position);
		if (shape_bounds.contains(position)) {
			candidates.push_back(i);
			node_poses.push_back(physx::PxTransform(position));
		}
	}
	if (candidates.is_empty()) {
		return;
	}

	const physx::PxSphereGeometry node_geometry(NODE_RADIUS);
	LocalVector<const physx::PxGeometry *> node_geometries;
	LocalVector<const physx::PxGeometry *> shape_geometries;
	LocalVector<physx::PxTransform> shape_poses;
	LocalVector<physx::PxCache> caches;
	node_geometries.resize(candidates.size());
	shape_geometries.resize(candidates.size());
	shape_poses.resize(candidates.size());
	caches.resize(candidates.size());
	for (uint32_t i = 0; i < candidates.size(); i++) {
		node_geometries[i] = &node_geometry;
		shape_geometries[i] = &p_geometry;
		shape_poses[i] = p_pose;
		caches[i] = physx::PxCache();
	}
	NodeContactCollector collector;
	ScratchCacheAllocator allocator;
	physx::immediate::PxGenerateContacts(node_geometries.ptr(), shape_geometries.ptr(), node_poses.ptr(), shape_poses.ptr(), caches.ptr(), candidates.size(), collector, (physx::PxReal)p_reach, 0.01f, 1.0f, allocator);

	for (const NodeContact &node_contact : collector.contacts) {
		Node &node = nodes[candidates[node_contact.pair]];
		const Vector3 normal = to_godot(node_contact.normal);
		real_t distance = (real_t)(node_contact.separation + NODE_RADIUS);
		const Vector3 point = node.previous_position - normal * distance;

		Contact contact;
		contact.node = candidates[node_contact.pair];
		contact.body = p_body;
		contact.normal = normal;
		contact.body_offset = point - contact_body.center;
		contact.node_inverse_mass = p_reacts ? node.inverse_mass : (real_t)0.0;
		const Vector3 arm = contact.body_offset.cross(normal);
		contact.inverse_mass = contact.node_inverse_mass + contact_body.inverse_mass + arm.dot(contact_body.inverse_inertia.xform(arm));
		if (contact.inverse_mass <= CMP_EPSILON2) {
			continue;
		}

		// Resolve a part of the overlap without giving the node a velocity.
		if (distance < COLLISION_MARGIN && contact.node_inverse_mass > 0.0) {
			const Vector3 recovery = normal * ((COLLISION_MARGIN - distance) * RECOVERY_FACTOR);
			node.previous_position += recovery;
			node.position += recovery;
			distance += recovery.length();
		}
		contact.limit = normal.dot(point) + MIN(distance, COLLISION_MARGIN);

		contacts.push_back(contact);
	}
}

void PhysXSoftBody3D::find_contacts(PhysXPhysicsServer3D *p_server, real_t p_step) {
	contacts.clear();
	contact_bodies.clear();
	// Overlap queries need a live scene; a soft body that is not in an initialized space simply
	// has no static or dynamic geometry to collide with.
	if (p_server == nullptr || space == nullptr || space->scene == nullptr) {
		return;
	}

	physx::PxBounds3 motion_bounds = physx::PxBounds3::empty();
	real_t node_motion = 0.0;
	for (const Node &node : nodes) {
		motion_bounds.include(to_px(node.previous_position));
		motion_bounds.include(to_px(node.position));
		node_motion = MAX(node_motion, node.position.distance_squared_to(node.previous_position));
	}
	node_motion = Math::sqrt(node_motion);
	motion_bounds.fattenFast((physx::PxReal)COLLISION_MARGIN * 4.0f);
	if (!motion_bounds.isFinite()) {
		return;
	}

	SoftBodyQueryFilter filter;
	filter.server = p_server;
	filter.soft_body = this;
	ShapeCollector collector;
	physx::PxQueryFilterData filter_data;
	filter_data.flags = physx::PxQueryFlag::eSTATIC | physx::PxQueryFlag::eDYNAMIC | physx::PxQueryFlag::ePREFILTER;
	space->scene->overlap(physx::PxBoxGeometry(motion_bounds.getExtents()), physx::PxTransform(motion_bounds.getCenter()), collector, filter_data, &filter);

	HashMap<PhysXBody3D *, uint32_t> body_indices;
	for (const physx::PxOverlapHit &hit : collector.hits) {
		PhysXBody3D *body = p_server->body_from_actor(hit.actor);
		if (body == nullptr) {
			continue;
		}
		const uint32_t *existing = body_indices.getptr(body);
		uint32_t index = 0;
		if (existing != nullptr) {
			index = *existing;
		} else {
			ContactBody contact_body;
			contact_body.body = body;
			contact_body.friction = Math::abs(body->friction);
			contact_body.linear_velocity = p_server->get_body_linear_velocity(body);
			contact_body.angular_velocity = p_server->get_body_angular_velocity(body);
			contact_body.center = to_godot(hit.actor->getGlobalPose().p);
			if (body->is_dynamic()) {
				contact_body.center += p_server->get_body_center_of_mass_offset(body);
				const physx::PxRigidDynamic *dynamic = static_cast<const physx::PxRigidDynamic *>(hit.actor);
				if (!dynamic->isSleeping() && !body->omit_force_integration) {
					// The simulation adds gravity after this, so take it into account already.
					contact_body.linear_velocity += body->total_gravity * p_step;
				}
				if ((body->collision_mask & collision_layer) != 0) {
					contact_body.inverse_mass = (real_t)dynamic->getInvMass();
					const Basis axes(to_godot(dynamic->getGlobalPose().q * dynamic->getCMassLocalPose().q));
					contact_body.inverse_inertia = axes * Basis::from_scale(to_godot(dynamic->getMassSpaceInvInertiaTensor())) * axes.transposed();
				}
			}
			index = contact_bodies.size();
			body_indices[body] = index;
			contact_bodies.push_back(contact_body);
		}

		const physx::PxTransform pose = hit.actor->getGlobalPose() * hit.shape->getLocalPose();
		const ContactBody &contact_body = contact_bodies[index];
		const physx::PxGeometry &geometry = hit.shape->getGeometry();
		real_t body_motion = contact_body.linear_velocity.length();
		if (contact_body.angular_velocity != Vector3()) {
			physx::PxBounds3 shape_bounds;
			physx::PxGeometryQuery::computeGeomBounds(shape_bounds, geometry, pose);
			const Vector3 center = to_godot(shape_bounds.getCenter());
			body_motion += contact_body.angular_velocity.length() * (contact_body.center.distance_to(center) + (real_t)shape_bounds.getExtents().magnitude());
		}
		add_shape_contacts(index, geometry, pose, COLLISION_MARGIN * (real_t)4.0 + node_motion + body_motion * p_step, (collision_mask & body->collision_layer) != 0, p_step);
	}
}

void PhysXSoftBody3D::solve_links() {
	const real_t stiffness = CLAMP(linear_stiffness, (real_t)0.0, (real_t)1.0);
	for (const Link &link : links) {
		Node &a = nodes[link.nodes[0]];
		Node &b = nodes[link.nodes[1]];
		const real_t inverse_mass = a.inverse_mass + b.inverse_mass;
		const Vector3 offset = b.position - a.position;
		const real_t length = offset.length();
		if (inverse_mass <= 0.0 || length <= CMP_EPSILON2) {
			continue;
		}
		const Vector3 correction = offset * ((length - link.rest_length) / (length * inverse_mass) * stiffness);
		a.position += correction * a.inverse_mass;
		b.position -= correction * b.inverse_mass;
	}
}

void PhysXSoftBody3D::solve_self_contacts() {
	// Lightweight PBD self-collision: repulsive spring between nearby non-linked nodes.
	// A uniform spatial hash (cell size = collision margin) replaces the old all-pairs
	// scan, so the broadphase is near-linear instead of O(n^2).
	const real_t self_margin = COLLISION_MARGIN * 0.5;
	if (self_margin <= CMP_EPSILON2) {
		return;
	}
	const real_t self_margin_sq = self_margin * self_margin;
	// Linked pairs are looked up in a set built once per solve, so each candidate pair costs O(1)
	// instead of a scan over all links.
	HashSet<uint64_t> linked_pairs;
	linked_pairs.reserve(links.size());
	for (const Link &link : links) {
		const uint32_t lo = MIN(link.nodes[0], link.nodes[1]);
		const uint32_t hi = MAX(link.nodes[0], link.nodes[1]);
		linked_pairs.insert((uint64_t)lo << 32 | hi);
	}

	struct CellKey {
		int32_t x = 0;
		int32_t y = 0;
		int32_t z = 0;
		bool operator==(const CellKey &p_other) const {
			return x == p_other.x && y == p_other.y && z == p_other.z;
		}
	};
	struct CellKeyHasher {
		static _FORCE_INLINE_ uint32_t hash(const CellKey &p_cell) {
			uint32_t h = hash_murmur3_one_32((uint32_t)p_cell.x);
			h = hash_murmur3_one_32((uint32_t)p_cell.y, h);
			h = hash_murmur3_one_32((uint32_t)p_cell.z, h);
			return hash_fmix32(h);
		}
	};
	const auto cell_of = [self_margin](const Vector3 &p_position) {
		return CellKey{
			(int32_t)Math::floor(p_position.x / self_margin),
			(int32_t)Math::floor(p_position.y / self_margin),
			(int32_t)Math::floor(p_position.z / self_margin),
		};
	};

	// Bucket node indices by the cell they occupy at the start of the solve.
	// Corrections applied below are smaller than one cell, so the buckets stay valid.
	HashMap<CellKey, LocalVector<uint32_t>, CellKeyHasher> grid;
	grid.reserve(nodes.size() * 2);
	for (uint32_t i = 0; i < nodes.size(); i++) {
		const CellKey cell = cell_of(nodes[i].position);
		LocalVector<uint32_t> *bucket = grid.getptr(cell);
		if (bucket == nullptr) {
			grid.insert(cell, LocalVector<uint32_t>());
			bucket = grid.getptr(cell);
		}
		bucket->push_back(i);
	}

	for (uint32_t i = 0; i < nodes.size(); i++) {
		const CellKey center = cell_of(nodes[i].position);
		// Two nodes closer than the margin always share a cell or sit in
		// directly adjacent cells, so the 27-cell neighborhood is exhaustive.
		for (int32_t dx = -1; dx <= 1; dx++) {
			for (int32_t dy = -1; dy <= 1; dy++) {
				for (int32_t dz = -1; dz <= 1; dz++) {
					const LocalVector<uint32_t> *bucket = grid.getptr(CellKey{ center.x + dx, center.y + dy, center.z + dz });
					if (bucket == nullptr) {
						continue;
					}
					for (const uint32_t j : *bucket) {
						// Each unordered pair is processed once, from the lower index.
						if (j <= i) {
							continue;
						}
						// Skip linked nodes (already constrained) and pinned-pinned pairs.
						if (linked_pairs.has((uint64_t)i << 32 | j)) {
							continue;
						}
						const real_t inv_mass = nodes[i].inverse_mass + nodes[j].inverse_mass;
						if (inv_mass <= CMP_EPSILON2) {
							continue;
						}
						const Vector3 delta = nodes[j].position - nodes[i].position;
						const real_t dist_sq = delta.length_squared();
						if (dist_sq >= self_margin_sq || dist_sq <= CMP_EPSILON2) {
							continue;
						}
						const real_t dist = Math::sqrt(dist_sq);
						const Vector3 dir = delta / dist;
						const real_t overlap = self_margin - dist;
						const Vector3 correction = dir * (overlap / inv_mass * 0.5);
						nodes[i].position -= correction * nodes[i].inverse_mass;
						nodes[j].position += correction * nodes[j].inverse_mass;
					}
				}
			}
		}
	}
}

void PhysXSoftBody3D::solve_contacts(real_t p_step) {
	const real_t inverse_step = (real_t)1.0 / p_step;
	for (Contact &contact : contacts) {
		Node &node = nodes[contact.node];
		ContactBody &body = contact_bodies[contact.body];

		// Push the node and the body apart. The total push never pulls them together.
		Vector3 body_motion = body.get_velocity(contact.body_offset) * p_step;
		const real_t distance = contact.normal.dot(node.position - body_motion) - contact.limit;
		const real_t new_push = MAX(contact.normal_push - distance / contact.inverse_mass, (real_t)0.0);
		const Vector3 push = contact.normal * (new_push - contact.normal_push);
		contact.normal_push = new_push;
		node.position += push * contact.node_inverse_mass;
		body.apply_impulse(push * -inverse_step, contact.body_offset);

		// Friction stops the sliding motion, limited by the strength of the push.
		body_motion = body.get_velocity(contact.body_offset) * p_step;
		const Vector3 sliding = (node.position - node.previous_position - body_motion).slide(contact.normal);
		const Vector3 new_friction = (contact.friction_push - sliding / contact.inverse_mass).limit_length(body.friction * contact.normal_push);
		const Vector3 friction = new_friction - contact.friction_push;
		contact.friction_push = new_friction;
		node.position += friction * contact.node_inverse_mass;
		body.apply_impulse(friction * -inverse_step, contact.body_offset);
	}
}

void PhysXSoftBody3D::apply_body_changes() {
	for (const ContactBody &contact_body : contact_bodies) {
		if (contact_body.inverse_mass <= 0.0) {
			continue;
		}
		physx::PxRigidDynamic *dynamic = static_cast<physx::PxRigidDynamic *>(contact_body.body->actor);
		if (dynamic->isSleeping() && contact_body.linear_change.length() < WAKE_UP_CHANGE && contact_body.angular_change.length() < WAKE_UP_CHANGE) {
			continue;
		}
		if (contact_body.linear_change != Vector3()) {
			dynamic->setLinearVelocity(dynamic->getLinearVelocity() + to_px(contact_body.linear_change));
		}
		if (contact_body.angular_change != Vector3()) {
			dynamic->setAngularVelocity(dynamic->getAngularVelocity() + to_px(contact_body.angular_change));
		}
	}
}

void PhysXSoftBody3D::step(PhysXPhysicsServer3D *p_server, const Vector3 &p_gravity, const LocalVector<PhysXWind3D> &p_winds, real_t p_step) {
	if (nodes.is_empty() || p_step <= CMP_EPSILON) {
		return;
	}

	apply_face_forces(p_winds);
	for (Node &node : nodes) {
		node.previous_position = node.position;
		if (node.inverse_mass > 0.0) {
			node.velocity += (p_gravity + node.force * node.inverse_mass) * p_step;
			node.position += node.velocity * p_step;
		}
		node.force = Vector3();
	}

	find_contacts(p_server, p_step);
	for (int i = 0; i < MAX(simulation_precision, 1); i++) {
		solve_links();
		solve_contacts(p_step);
		if (PhysXProjectSettings::enable_soft_body_self_collision) {
			solve_self_contacts();
		}
	}
	apply_body_changes();
	// Apply drag coefficient stored previously as line damping (approximation).
	if (drag_coefficient > CMP_EPSILON) {
		const real_t drag = CLAMP(drag_coefficient * p_step, 0.0, 1.0);
		for (Node &node : nodes) {
			node.velocity *= (1.0 - drag);
			node.position = node.previous_position + node.velocity * p_step;
		}
	}

	const real_t velocity_scale = ((real_t)1.0 - CLAMP(damping_coefficient, (real_t)0.0, (real_t)1.0)) / p_step;
	for (Node &node : nodes) {
		node.velocity = (node.position - node.previous_position) * velocity_scale;
	}
	update_normals();
	update_bounds();
}

void PhysXSoftBody3D::update_rendering_server(PhysicsServer3DRenderingServerHandler *p_handler) const {
	if (nodes.is_empty()) {
		return;
	}
	for (uint32_t i = 0; i < vertex_to_node.size(); i++) {
		const Node &node = nodes[vertex_to_node[i]];
		p_handler->set_vertex(i, node.position);
		p_handler->set_normal(i, node.normal);
	}
	p_handler->set_aabb(bounds);
}

bool PhysXSoftBody3D::intersect_ray(const Vector3 &p_from, const Vector3 &p_to, Vector3 &r_position, Vector3 &r_normal) const {
	if (nodes.is_empty() || !bounds.grow(CMP_EPSILON).intersects_segment(p_from, p_to)) {
		return false;
	}
	bool found = false;
	real_t closest = Math::INF;
	for (const Face &face : faces) {
		const Vector3 &a = nodes[face.nodes[0]].position;
		const Vector3 &b = nodes[face.nodes[1]].position;
		const Vector3 &c = nodes[face.nodes[2]].position;
		Vector3 position;
		if (!Geometry3D::segment_intersects_triangle(p_from, p_to, a, b, c, &position)) {
			continue;
		}
		const real_t distance = p_from.distance_squared_to(position);
		if (distance < closest) {
			found = true;
			closest = distance;
			r_position = position;
			r_normal = (a - c).cross(a - b).normalized();
		}
	}
	if (found && r_normal.dot(p_to - p_from) > 0.0) {
		r_normal = -r_normal;
	}
	return found;
}
