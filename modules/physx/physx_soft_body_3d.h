/**************************************************************************/
/*  physx_soft_body_3d.h                                                  */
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

#include "physx_globals.h"

#include "core/math/aabb.h"
#include "core/object/object_id.h"
#include "core/templates/hash_set.h"
#include "core/templates/local_vector.h"
#include "core/templates/rid.h"
#include "core/templates/vector.h"

class PhysicsServer3DRenderingServerHandler;
class PhysXPhysicsServer3D;
struct PhysXBody3D;
struct PhysXShape3D;
struct PhysXSpace3D;

// Wind of an area that a soft body is in.
struct PhysXWind3D {
	real_t force_magnitude = 0.0;
	real_t attenuation_factor = 0.0;
	Vector3 source;
	Vector3 direction;
};

// Deformable body made of point masses connected by links.
//
// PhysX only simulates deformable bodies on the GPU, so this is a position based solver that runs on the
// CPU. It uses PhysX to find the contacts with the other bodies, and exchanges impulses with them.
struct PhysXSoftBody3D {
	RID rid;
	ObjectID instance_id;
	PhysXSpace3D *space = nullptr;
	RID mesh;
	Transform3D transform;
	uint32_t collision_layer = 1;
	uint32_t collision_mask = 1;
	bool ray_pickable = true;
	HashSet<RID> collision_exceptions;
	real_t total_mass = 1.0;
	real_t linear_stiffness = 0.5;
	real_t shrinking_factor = 0.0;
	real_t pressure_coefficient = 0.0;
	real_t damping_coefficient = 0.01;
	// Stored only, like in the other Godot backends.
	real_t drag_coefficient = 0.0;
	int simulation_precision = 5;

private:
	struct Node {
		Vector3 position;
		Vector3 previous_position;
		Vector3 velocity;
		Vector3 force;
		Vector3 normal;
		real_t area = 0.0;
		real_t inverse_mass = 0.0;
	};

	struct Link {
		uint32_t nodes[2] = {};
		real_t rest_length = 0.0;
	};

	struct Face {
		uint32_t nodes[3] = {};
	};

	// A body touched by the soft body in the current step.
	struct ContactBody {
		PhysXBody3D *body = nullptr;
		real_t inverse_mass = 0.0;
		// Zero, unless the body can be moved by the soft body.
		Basis inverse_inertia{ Vector3(), Vector3(), Vector3() };
		Vector3 center;
		Vector3 linear_velocity;
		Vector3 angular_velocity;
		Vector3 linear_change;
		Vector3 angular_change;
		real_t friction = 0.0;

		Vector3 get_velocity(const Vector3 &p_offset) const { return linear_velocity + linear_change + (angular_velocity + angular_change).cross(p_offset); }
		void apply_impulse(const Vector3 &p_impulse, const Vector3 &p_offset) {
			linear_change += p_impulse * inverse_mass;
			angular_change += inverse_inertia.xform(p_offset.cross(p_impulse));
		}
	};

	struct Contact {
		uint32_t node = 0;
		uint32_t body = 0;
		Vector3 normal;
		// Smallest allowed distance of the node along the normal.
		real_t limit = 0.0;
		// Contact point relative to the center of mass of the body.
		Vector3 body_offset;
		// Inverse of the mass that resists the contact.
		real_t node_inverse_mass = 0.0;
		real_t inverse_mass = 0.0;
		real_t normal_push = 0.0;
		Vector3 friction_push;
	};

	LocalVector<Node> nodes;
	LocalVector<Link> links;
	LocalVector<Face> faces;
	// Vertices of the mesh that share a position are simulated as one node.
	LocalVector<uint32_t> vertex_to_node;
	HashSet<int> pinned_vertices;
	AABB bounds;

	LocalVector<ContactBody> contact_bodies;
	LocalVector<Contact> contacts;

	bool create_from_mesh(const Vector<int> &p_indices, const Vector<Vector3> &p_vertices);
	void add_link(uint32_t p_a, uint32_t p_b, HashSet<uint64_t> &r_existing);
	void update_masses();
	void update_rest_state();
	void update_normals();
	void update_bounds();
	void apply_face_forces(const LocalVector<PhysXWind3D> &p_winds);
	void find_contacts(PhysXPhysicsServer3D *p_server, real_t p_step);
	void add_shape_contacts(uint32_t p_body, const physx::PxGeometry &p_geometry, const physx::PxTransform &p_pose, real_t p_reach, bool p_reacts, real_t p_step);
	void solve_links();
	void solve_self_contacts();
	void solve_contacts(real_t p_step);
	void apply_body_changes();
	Node *get_vertex_node(int p_vertex);
	const Node *get_vertex_node(int p_vertex) const;

public:
	void set_mesh(RID p_mesh);
	void set_transform(const Transform3D &p_transform);
	void set_total_mass(real_t p_mass);
	void set_shrinking_factor(real_t p_factor);

	const AABB &get_bounds() const { return bounds; }
	bool is_simulated() const { return !nodes.is_empty(); }

	void set_vertex_position(int p_vertex, const Vector3 &p_position);
	Vector3 get_vertex_position(int p_vertex) const;
	void apply_vertex_impulse(int p_vertex, const Vector3 &p_impulse);
	void apply_vertex_force(int p_vertex, const Vector3 &p_force);
	void apply_central_impulse(const Vector3 &p_impulse);
	void apply_central_force(const Vector3 &p_force);
	void set_vertex_pinned(int p_vertex, bool p_pinned);
	void unpin_all_vertices();
	bool is_vertex_pinned(int p_vertex) const { return pinned_vertices.has(p_vertex); }

	void step(PhysXPhysicsServer3D *p_server, const Vector3 &p_gravity, const LocalVector<PhysXWind3D> &p_winds, real_t p_step);
	void update_rendering_server(PhysicsServer3DRenderingServerHandler *p_handler) const;
	bool intersect_ray(const Vector3 &p_from, const Vector3 &p_to, Vector3 &r_position, Vector3 &r_normal) const;
};
