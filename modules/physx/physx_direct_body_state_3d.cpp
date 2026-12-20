/**************************************************************************/
/*  physx_direct_body_state_3d.cpp                                        */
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

Vector3 PhysXDirectBodyState3D::get_total_gravity() const {
	if (body == nullptr || server == nullptr) {
		return Vector3();
	}
	if (body->total_environment_valid) {
		return body->total_gravity;
	}
	const Vector3 gravity = body->space != nullptr ? server->get_space_gravity(body->space) : Vector3(0, -9.81f, 0);
	return gravity * body->gravity_scale;
}

real_t PhysXDirectBodyState3D::get_total_linear_damp() const {
	if (body == nullptr) {
		return 0.0;
	}
	if (body->total_environment_valid) {
		return body->total_linear_damp;
	}
	real_t damp = body->linear_damp_mode == PS3DE::BODY_DAMP_MODE_COMBINE ? body->linear_damp : 0.0f;
	if (body->linear_damp_mode == PS3DE::BODY_DAMP_MODE_COMBINE && body->space != nullptr && body->space->default_area != nullptr) {
		damp += body->space->default_area->linear_damp;
	} else if (body->linear_damp_mode != PS3DE::BODY_DAMP_MODE_COMBINE) {
		damp = body->linear_damp;
	}
	return damp;
}

real_t PhysXDirectBodyState3D::get_total_angular_damp() const {
	if (body == nullptr) {
		return 0.0;
	}
	if (body->total_environment_valid) {
		return body->total_angular_damp;
	}
	real_t damp = body->angular_damp_mode == PS3DE::BODY_DAMP_MODE_COMBINE ? body->angular_damp : 0.0f;
	if (body->angular_damp_mode == PS3DE::BODY_DAMP_MODE_COMBINE && body->space != nullptr && body->space->default_area != nullptr) {
		damp += body->space->default_area->angular_damp;
	} else if (body->angular_damp_mode != PS3DE::BODY_DAMP_MODE_COMBINE) {
		damp = body->angular_damp;
	}
	return damp;
}

Vector3 PhysXDirectBodyState3D::get_center_of_mass() const {
	if (body == nullptr || body->actor == nullptr) {
		return body != nullptr ? server->get_body_transform(body).origin : Vector3();
	}
	if (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR) {
		return to_godot(body->actor->getGlobalPose().transform(static_cast<physx::PxRigidDynamic *>(body->actor)->getCMassLocalPose().p));
	}
	return server->get_body_transform(body).origin;
}

Vector3 PhysXDirectBodyState3D::get_center_of_mass_local() const {
	if (body == nullptr || body->actor == nullptr) {
		return Vector3();
	}
	if (body->mode == PS3DE::BODY_MODE_RIGID || body->mode == PS3DE::BODY_MODE_RIGID_LINEAR) {
		return to_godot(static_cast<physx::PxRigidDynamic *>(body->actor)->getCMassLocalPose().p);
	}
	return Vector3();
}

Basis PhysXDirectBodyState3D::get_principal_inertia_axes() const {
	if (body == nullptr || body->actor == nullptr || (body->mode != PS3DE::BODY_MODE_RIGID && body->mode != PS3DE::BODY_MODE_RIGID_LINEAR)) {
		return Basis();
	}
	// PhysX stores the principal axes rotation in the mass-space pose of the center of mass.
	const physx::PxTransform cmass_pose = static_cast<physx::PxRigidDynamic *>(body->actor)->getCMassLocalPose();
	return Basis(to_godot(cmass_pose.q)).orthonormalized();
}

real_t PhysXDirectBodyState3D::get_inverse_mass() const {
	if (body == nullptr || body->actor == nullptr || (body->mode != PS3DE::BODY_MODE_RIGID && body->mode != PS3DE::BODY_MODE_RIGID_LINEAR)) {
		return 0.0;
	}
	const physx::PxReal mass = static_cast<physx::PxRigidDynamic *>(body->actor)->getMass();
	return mass > 0.0f ? 1.0f / (real_t)mass : 0.0f;
}

Vector3 PhysXDirectBodyState3D::get_inverse_inertia() const {
	if (body == nullptr || body->actor == nullptr || (body->mode != PS3DE::BODY_MODE_RIGID && body->mode != PS3DE::BODY_MODE_RIGID_LINEAR)) {
		return Vector3();
	}
	const physx::PxVec3 inertia = static_cast<physx::PxRigidDynamic *>(body->actor)->getMassSpaceInvInertiaTensor();
	return to_godot(inertia);
}

Basis PhysXDirectBodyState3D::get_inverse_inertia_tensor() const {
	if (body == nullptr) {
		return Basis();
	}
	const Vector3 inv = get_inverse_inertia();
	const Basis axes = get_principal_inertia_axes();
	Basis tensor;
	tensor.set_column(0, axes.get_column(0) * inv.x);
	tensor.set_column(1, axes.get_column(1) * inv.y);
	tensor.set_column(2, axes.get_column(2) * inv.z);
	return tensor;
}

void PhysXDirectBodyState3D::set_linear_velocity(const Vector3 &p_velocity) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_set_state(body->rid, PS3DE::BODY_STATE_LINEAR_VELOCITY, p_velocity);
}

Vector3 PhysXDirectBodyState3D::get_linear_velocity() const {
	if (body == nullptr || server == nullptr) {
		return Vector3();
	}
	return server->get_body_linear_velocity(body);
}

void PhysXDirectBodyState3D::set_angular_velocity(const Vector3 &p_velocity) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_set_state(body->rid, PS3DE::BODY_STATE_ANGULAR_VELOCITY, p_velocity);
}

Vector3 PhysXDirectBodyState3D::get_angular_velocity() const {
	if (body == nullptr || server == nullptr) {
		return Vector3();
	}
	return server->get_body_angular_velocity(body);
}

void PhysXDirectBodyState3D::set_transform(const Transform3D &p_transform) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_set_state(body->rid, PS3DE::BODY_STATE_TRANSFORM, p_transform);
}

Transform3D PhysXDirectBodyState3D::get_transform() const {
	if (body == nullptr || server == nullptr) {
		return Transform3D();
	}
	return server->get_body_transform(body);
}

Vector3 PhysXDirectBodyState3D::get_velocity_at_local_position(const Vector3 &p_position) const {
	if (body == nullptr || server == nullptr) {
		return Vector3();
	}
	// Matches GodotPhysics/Jolt: the argument is an offset from the body origin.
	const Vector3 global_point = server->get_body_transform(body).origin + p_position;
	return server->get_body_velocity_at_point(body, global_point);
}

void PhysXDirectBodyState3D::apply_central_impulse(const Vector3 &p_impulse) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_apply_central_impulse(body->rid, p_impulse);
}

void PhysXDirectBodyState3D::apply_impulse(const Vector3 &p_impulse, const Vector3 &p_position) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_apply_impulse(body->rid, p_impulse, p_position);
}

void PhysXDirectBodyState3D::apply_torque_impulse(const Vector3 &p_impulse) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_apply_torque_impulse(body->rid, p_impulse);
}

void PhysXDirectBodyState3D::apply_central_force(const Vector3 &p_force) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_apply_central_force(body->rid, p_force);
}

void PhysXDirectBodyState3D::apply_force(const Vector3 &p_force, const Vector3 &p_position) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_apply_force(body->rid, p_force, p_position);
}

void PhysXDirectBodyState3D::apply_torque(const Vector3 &p_torque) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_apply_torque(body->rid, p_torque);
}

void PhysXDirectBodyState3D::add_constant_central_force(const Vector3 &p_force) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_add_constant_central_force(body->rid, p_force);
}

void PhysXDirectBodyState3D::add_constant_force(const Vector3 &p_force, const Vector3 &p_position) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_add_constant_force(body->rid, p_force, p_position);
}

void PhysXDirectBodyState3D::add_constant_torque(const Vector3 &p_torque) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_add_constant_torque(body->rid, p_torque);
}

void PhysXDirectBodyState3D::set_constant_force(const Vector3 &p_force) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_set_constant_force(body->rid, p_force);
}

Vector3 PhysXDirectBodyState3D::get_constant_force() const {
	if (body == nullptr || server == nullptr) {
		return Vector3();
	}
	return server->body_get_constant_force(body->rid);
}

void PhysXDirectBodyState3D::set_constant_torque(const Vector3 &p_torque) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_set_constant_torque(body->rid, p_torque);
}

Vector3 PhysXDirectBodyState3D::get_constant_torque() const {
	if (body == nullptr || server == nullptr) {
		return Vector3();
	}
	return server->body_get_constant_torque(body->rid);
}

void PhysXDirectBodyState3D::set_sleep_state(bool p_sleep) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_set_state(body->rid, PS3DE::BODY_STATE_SLEEPING, p_sleep);
}

bool PhysXDirectBodyState3D::is_sleeping() const {
	if (body == nullptr || server == nullptr) {
		return false;
	}
	return server->body_get_state(body->rid, PS3DE::BODY_STATE_SLEEPING);
}

void PhysXDirectBodyState3D::set_collision_layer(uint32_t p_layer) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_set_collision_layer(body->rid, p_layer);
}

uint32_t PhysXDirectBodyState3D::get_collision_layer() const {
	if (body == nullptr || server == nullptr) {
		return 0;
	}
	return server->body_get_collision_layer(body->rid);
}

void PhysXDirectBodyState3D::set_collision_mask(uint32_t p_mask) {
	if (body == nullptr || server == nullptr) {
		return;
	}
	server->body_set_collision_mask(body->rid, p_mask);
}

uint32_t PhysXDirectBodyState3D::get_collision_mask() const {
	if (body == nullptr || server == nullptr) {
		return 0;
	}
	return server->body_get_collision_mask(body->rid);
}

int PhysXDirectBodyState3D::get_contact_count() const {
	if (body == nullptr) {
		return 0;
	}
	return body->contacts.size();
}

Vector3 PhysXDirectBodyState3D::get_contact_local_position(int p_contact_idx) const {
	if (body == nullptr) {
		return Vector3();
	}
	ERR_FAIL_INDEX_V(p_contact_idx, body->contacts.size(), Vector3());
	return body->contacts[p_contact_idx].position;
}

Vector3 PhysXDirectBodyState3D::get_contact_local_normal(int p_contact_idx) const {
	if (body == nullptr) {
		return Vector3();
	}
	ERR_FAIL_INDEX_V(p_contact_idx, body->contacts.size(), Vector3());
	return body->contacts[p_contact_idx].normal;
}

Vector3 PhysXDirectBodyState3D::get_contact_impulse(int p_contact_idx) const {
	if (body == nullptr) {
		return Vector3();
	}
	ERR_FAIL_INDEX_V(p_contact_idx, body->contacts.size(), Vector3());
	return body->contacts[p_contact_idx].impulse;
}

int PhysXDirectBodyState3D::get_contact_local_shape(int p_contact_idx) const {
	if (body == nullptr) {
		return 0;
	}
	ERR_FAIL_INDEX_V(p_contact_idx, body->contacts.size(), 0);
	return body->contacts[p_contact_idx].local_shape;
}

Vector3 PhysXDirectBodyState3D::get_contact_local_velocity_at_position(int p_contact_idx) const {
	if (body == nullptr) {
		return Vector3();
	}
	ERR_FAIL_INDEX_V(p_contact_idx, body->contacts.size(), Vector3());
	return body->contacts[p_contact_idx].local_velocity;
}

RID PhysXDirectBodyState3D::get_contact_collider(int p_contact_idx) const {
	if (body == nullptr) {
		return RID();
	}
	ERR_FAIL_INDEX_V(p_contact_idx, body->contacts.size(), RID());
	return body->contacts[p_contact_idx].collider_rid;
}

Vector3 PhysXDirectBodyState3D::get_contact_collider_position(int p_contact_idx) const {
	if (body == nullptr) {
		return Vector3();
	}
	ERR_FAIL_INDEX_V(p_contact_idx, body->contacts.size(), Vector3());
	return body->contacts[p_contact_idx].position;
}

ObjectID PhysXDirectBodyState3D::get_contact_collider_id(int p_contact_idx) const {
	if (body == nullptr) {
		return ObjectID();
	}
	ERR_FAIL_INDEX_V(p_contact_idx, body->contacts.size(), ObjectID());
	return body->contacts[p_contact_idx].collider_id;
}

Object *PhysXDirectBodyState3D::get_contact_collider_object(int p_contact_idx) const {
	return ObjectDB::get_instance(get_contact_collider_id(p_contact_idx));
}

int PhysXDirectBodyState3D::get_contact_collider_shape(int p_contact_idx) const {
	if (body == nullptr) {
		return 0;
	}
	ERR_FAIL_INDEX_V(p_contact_idx, body->contacts.size(), 0);
	return body->contacts[p_contact_idx].collider_shape;
}

Vector3 PhysXDirectBodyState3D::get_contact_collider_velocity_at_position(int p_contact_idx) const {
	if (body == nullptr) {
		return Vector3();
	}
	ERR_FAIL_INDEX_V(p_contact_idx, body->contacts.size(), Vector3());
	return body->contacts[p_contact_idx].collider_velocity;
}

real_t PhysXDirectBodyState3D::get_step() const {
	if (server == nullptr) {
		return 0.0;
	}
	return server->get_last_step();
}

RequiredResult<PhysicsDirectSpaceState3D> PhysXDirectBodyState3D::get_space_state() {
	if (body == nullptr || body->space == nullptr || server == nullptr) {
		return nullptr;
	}
	return static_cast<PhysicsDirectSpaceState3D *>(server->space_get_direct_state(body->space->rid));
}
