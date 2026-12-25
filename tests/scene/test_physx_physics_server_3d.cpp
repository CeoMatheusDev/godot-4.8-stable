/**************************************************************************/
/*  test_physx_physics_server_3d.cpp                                      */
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

#include "tests/test_macros.h"

TEST_FORCE_LINK(test_physx_physics_server_3d)

#ifndef PHYSICS_3D_DISABLED

#include "core/config/project_settings.h"
#include "core/object/callable_mp.h"
#include "core/os/thread.h"
#include "scene/resources/3d/primitive_meshes.h"
#include "servers/physics_3d/physics_server_3d.h"
#include "servers/rendering/rendering_server.h"

#include "modules/physx/physx_project_settings.h"

#include <cfloat>

namespace TestPhysxPhysicsServer3D {

static Vector<int> area_monitor_statuses;
static bool area_monitor_callback_was_on_main_thread = false;

static void record_area_monitor_event(int p_status, RID p_other, ObjectID p_instance_id, int p_other_shape, int p_self_shape) {
	(void)p_other;
	(void)p_instance_id;
	(void)p_other_shape;
	(void)p_self_shape;
	area_monitor_statuses.push_back(p_status);
	area_monitor_callback_was_on_main_thread = Thread::is_main_thread();
}

static Vector<int> area_area_monitor_statuses;

static void record_area_area_monitor_event(int p_status, RID p_other, ObjectID p_instance_id, int p_other_shape, int p_self_shape) {
	(void)p_other;
	(void)p_instance_id;
	(void)p_other_shape;
	(void)p_self_shape;
	area_area_monitor_statuses.push_back(p_status);
}

static void step_and_flush(PhysicsServer3D *p_server) {
	p_server->step(1.0f / 60.0f);
	p_server->sync();
	p_server->flush_queries();
	p_server->end_sync();
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Joint parameter storage for each joint type") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);

	// Pin joint.
	RID pin_joint = server->joint_create();
	REQUIRE(pin_joint != RID());
	server->joint_make_pin(pin_joint, RID(), Vector3(0, 0, 0), RID(), Vector3(1, 0, 0));
	server->pin_joint_set_param(pin_joint, PS3DE::PIN_JOINT_BIAS, 0.5);
	server->pin_joint_set_param(pin_joint, PS3DE::PIN_JOINT_DAMPING, 0.25);
	server->pin_joint_set_param(pin_joint, PS3DE::PIN_JOINT_IMPULSE_CLAMP, 0.75);
	CHECK(server->pin_joint_get_param(pin_joint, PS3DE::PIN_JOINT_BIAS) == 0.5);
	CHECK(server->pin_joint_get_param(pin_joint, PS3DE::PIN_JOINT_DAMPING) == 0.25);
	CHECK(server->pin_joint_get_param(pin_joint, PS3DE::PIN_JOINT_IMPULSE_CLAMP) == 0.75);

	// Hinge joint.
	RID hinge_joint = server->joint_create();
	REQUIRE(hinge_joint != RID());
	server->joint_make_hinge(hinge_joint, RID(), Transform3D(), RID(), Transform3D());
	server->hinge_joint_set_param(hinge_joint, PS3DE::HINGE_JOINT_BIAS, 0.3);
	server->hinge_joint_set_param(hinge_joint, PS3DE::HINGE_JOINT_LIMIT_UPPER, 0.25);
	server->hinge_joint_set_param(hinge_joint, PS3DE::HINGE_JOINT_LIMIT_LOWER, -0.25);
	server->hinge_joint_set_param(hinge_joint, PS3DE::HINGE_JOINT_LIMIT_BIAS, 0.2);
	server->hinge_joint_set_param(hinge_joint, PS3DE::HINGE_JOINT_LIMIT_SOFTNESS, 0.9);
	server->hinge_joint_set_param(hinge_joint, PS3DE::HINGE_JOINT_LIMIT_RELAXATION, 1.0);
	server->hinge_joint_set_param(hinge_joint, PS3DE::HINGE_JOINT_MOTOR_TARGET_VELOCITY, 0.5);
	server->hinge_joint_set_param(hinge_joint, PS3DE::HINGE_JOINT_MOTOR_MAX_IMPULSE, 1.5);
	CHECK(server->hinge_joint_get_param(hinge_joint, PS3DE::HINGE_JOINT_LIMIT_UPPER) == 0.25);
	CHECK(server->hinge_joint_get_param(hinge_joint, PS3DE::HINGE_JOINT_LIMIT_LOWER) == -0.25);
	CHECK(server->hinge_joint_get_param(hinge_joint, PS3DE::HINGE_JOINT_MOTOR_MAX_IMPULSE) == 1.5);
	server->hinge_joint_set_flag(hinge_joint, PS3DE::HINGE_JOINT_FLAG_ENABLE_MOTOR, true);
	CHECK(server->hinge_joint_get_flag(hinge_joint, PS3DE::HINGE_JOINT_FLAG_ENABLE_MOTOR));

	// Slider joint.
	RID slider_joint = server->joint_create();
	REQUIRE(slider_joint != RID());
	server->joint_make_slider(slider_joint, RID(), Transform3D(), RID(), Transform3D());
	server->slider_joint_set_param(slider_joint, PS3DE::SLIDER_JOINT_LINEAR_LIMIT_UPPER, 1.0);
	server->slider_joint_set_param(slider_joint, PS3DE::SLIDER_JOINT_LINEAR_LIMIT_LOWER, -1.0);
	server->slider_joint_set_param(slider_joint, PS3DE::SLIDER_JOINT_LINEAR_LIMIT_RESTITUTION, 0.7);
	CHECK(server->slider_joint_get_param(slider_joint, PS3DE::SLIDER_JOINT_LINEAR_LIMIT_UPPER) == 1.0);

	// Cone twist joint.
	RID cone_joint = server->joint_create();
	REQUIRE(cone_joint != RID());
	server->joint_make_cone_twist(cone_joint, RID(), Transform3D(), RID(), Transform3D());
	server->cone_twist_joint_set_param(cone_joint, PS3DE::CONE_TWIST_JOINT_SWING_SPAN, 0.25);
	server->cone_twist_joint_set_param(cone_joint, PS3DE::CONE_TWIST_JOINT_TWIST_SPAN, Math::PI);
	CHECK(server->cone_twist_joint_get_param(cone_joint, PS3DE::CONE_TWIST_JOINT_SWING_SPAN) == 0.25);

	// 6DOF joint.
	RID dof_joint = server->joint_create();
	REQUIRE(dof_joint != RID());
	server->joint_make_generic_6dof(dof_joint, RID(), Transform3D(), RID(), Transform3D());
	server->generic_6dof_joint_set_param(dof_joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_LINEAR_UPPER_LIMIT, 1.0);
	server->generic_6dof_joint_set_param(dof_joint, Vector3::AXIS_Y, PS3DE::G6DOF_JOINT_LINEAR_UPPER_LIMIT, 2.0);
	server->generic_6dof_joint_set_param(dof_joint, Vector3::AXIS_Z, PS3DE::G6DOF_JOINT_LINEAR_UPPER_LIMIT, 3.0);
	CHECK(server->generic_6dof_joint_get_param(dof_joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_LINEAR_UPPER_LIMIT) == 1.0);
	CHECK(server->generic_6dof_joint_get_param(dof_joint, Vector3::AXIS_Z, PS3DE::G6DOF_JOINT_LINEAR_UPPER_LIMIT) == 3.0);
	// Drive force limit defaults to unlimited (FLT_MAX), matching other backends.
	CHECK(server->generic_6dof_joint_get_param(dof_joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_LINEAR_DRIVE_FORCE_LIMIT) == FLT_MAX);

	server->free_rid(pin_joint);
	server->free_rid(hinge_joint);
	server->free_rid(slider_joint);
	server->free_rid(cone_joint);
	server->free_rid(dof_joint);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Bodies fall under gravity") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);

	RID static_body = server->body_create();
	server->body_set_space(static_body, space);
	server->body_set_mode(static_body, PS3DE::BODY_MODE_STATIC);

	RID dynamic_body = server->body_create();
	server->body_set_space(dynamic_body, space);
	server->body_set_mode(dynamic_body, PS3DE::BODY_MODE_RIGID);
	server->body_set_state(dynamic_body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(0, 10, 0)));

	RID box_shape = server->box_shape_create();
	server->body_add_shape(static_body, box_shape, Transform3D());
	server->body_add_shape(dynamic_body, box_shape, Transform3D());

	step_and_flush(server);
	step_and_flush(server);

	Variant state = server->body_get_state(dynamic_body, PS3DE::BODY_STATE_TRANSFORM);
	Transform3D transform = state;
	// The dynamic box starts above the static one and must move down under gravity.
	CHECK(transform.origin.y < 10.0);

	// free_space() frees the bodies; free the shape and the space.
	server->free_rid(box_shape);
	server->free_rid(space);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Per-body solver iteration overrides round-trip and inherit by default") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);

	RID body = server->body_create();
	server->body_set_space(body, space);
	server->body_set_mode(body, PS3DE::BODY_MODE_RIGID);

	const int default_pos = PhysXProjectSettings::solver_position_iterations;
	const int default_vel = PhysXProjectSettings::solver_velocity_iterations;

	// 0 means "inherit the space/project defaults", which body_get_param
	// reports as the effective counts.
	CHECK((int)server->body_get_param(body, PS3DE::BODY_PARAM_SOLVER_ITERATIONS) == default_pos);
	CHECK((int)server->body_get_param(body, PS3DE::BODY_PARAM_SOLVER_VELOCITY_ITERATIONS) == default_vel);

	server->body_set_param(body, PS3DE::BODY_PARAM_SOLVER_ITERATIONS, 24);
	server->body_set_param(body, PS3DE::BODY_PARAM_SOLVER_VELOCITY_ITERATIONS, 3);
	CHECK((int)server->body_get_param(body, PS3DE::BODY_PARAM_SOLVER_ITERATIONS) == 24);
	CHECK((int)server->body_get_param(body, PS3DE::BODY_PARAM_SOLVER_VELOCITY_ITERATIONS) == 3);

	// Back to inherited values.
	server->body_set_param(body, PS3DE::BODY_PARAM_SOLVER_ITERATIONS, 0);
	server->body_set_param(body, PS3DE::BODY_PARAM_SOLVER_VELOCITY_ITERATIONS, 0);
	CHECK((int)server->body_get_param(body, PS3DE::BODY_PARAM_SOLVER_ITERATIONS) == default_pos);
	CHECK((int)server->body_get_param(body, PS3DE::BODY_PARAM_SOLVER_VELOCITY_ITERATIONS) == default_vel);

	server->free_rid(body);
	server->free_rid(space);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Shared shape updates rebuild every attached actor") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID shared_box = server->box_shape_create();

	RID bodies[2] = { server->body_create(), server->body_create() };
	const real_t body_positions[2] = { 0.0, 5.0 };
	for (int i = 0; i < 2; i++) {
		server->body_set_state(bodies[i], PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(body_positions[i], 0, 0)));
		server->body_set_space(bodies[i], space);
		server->body_add_shape(bodies[i], shared_box);
	}

	PhysicsDirectSpaceState3D *direct_state = server->space_get_direct_state(space);
	REQUIRE(direct_state != nullptr);
	PS3DT::ShapeResult results[4];
	PS3DT::PointParameters query;
	query.position = Vector3(0.75, 0, 0);
	CHECK(direct_state->intersect_point(query, results, 4) == 0);
	query.position = Vector3(5.75, 0, 0);
	CHECK(direct_state->intersect_point(query, results, 4) == 0);

	// Both actors share one shape RID. Editing it must invalidate and replace every
	// PxShape instance, not only the first actor visited during the next refresh.
	server->shape_set_data(shared_box, Vector3(1, 1, 1));
	query.position = Vector3(0.75, 0, 0);
	CHECK(direct_state->intersect_point(query, results, 4) == 1);
	query.position = Vector3(5.75, 0, 0);
	CHECK(direct_state->intersect_point(query, results, 4) == 1);

	server->free_rid(space);
	server->free_rid(shared_box);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Areas report bodies through PhysX trigger pairs") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);
	area_monitor_statuses.clear();
	area_monitor_callback_was_on_main_thread = false;

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID sphere_shape = server->sphere_shape_create();
	RID area = server->area_create();
	server->area_set_space(area, space);
	server->area_add_shape(area, sphere_shape);
	server->area_set_monitor_callback(area, callable_mp_static(&record_area_monitor_event));

	RID body = server->body_create();
	server->body_set_space(body, space);
	server->body_add_shape(body, sphere_shape);

	step_and_flush(server);
	REQUIRE(area_monitor_statuses.size() == 1);
	CHECK(area_monitor_statuses[0] == PS3DE::AREA_BODY_ADDED);
	CHECK(area_monitor_callback_was_on_main_thread);

	// Leaving the space destroys the trigger pair of the body.
	server->body_set_space(body, RID());
	step_and_flush(server);
	REQUIRE(area_monitor_statuses.size() == 2);
	CHECK(area_monitor_statuses[1] == PS3DE::AREA_BODY_REMOVED);
	CHECK(area_monitor_callback_was_on_main_thread);

	// Coming back creates a new pair.
	server->body_set_space(body, space);
	step_and_flush(server);
	REQUIRE(area_monitor_statuses.size() == 3);
	CHECK(area_monitor_statuses[2] == PS3DE::AREA_BODY_ADDED);

	// A disabled shape is detached, which leaves the pair; enabling it creates a new one.
	server->body_set_shape_disabled(body, 0, true);
	step_and_flush(server);
	REQUIRE(area_monitor_statuses.size() == 4);
	CHECK(area_monitor_statuses[3] == PS3DE::AREA_BODY_REMOVED);
	server->body_set_shape_disabled(body, 0, false);
	step_and_flush(server);
	REQUIRE(area_monitor_statuses.size() == 5);
	CHECK(area_monitor_statuses[4] == PS3DE::AREA_BODY_ADDED);

	server->free_rid(space);
	server->free_rid(sphere_shape);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Installing a monitor callback reports the bodies that are already inside") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);
	area_monitor_statuses.clear();
	area_monitor_callback_was_on_main_thread = false;

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID sphere_shape = server->sphere_shape_create();
	RID area = server->area_create();
	server->area_set_space(area, space);
	server->area_add_shape(area, sphere_shape);

	RID body = server->body_create();
	server->body_set_space(body, space);
	server->body_add_shape(body, sphere_shape);

	// The pair exists before anybody listens, so there is nothing to report yet.
	step_and_flush(server);
	CHECK(area_monitor_statuses.is_empty());

	// Installing the callback reports the body that is already inside, exactly once.
	server->area_set_monitor_callback(area, callable_mp_static(&record_area_monitor_event));
	step_and_flush(server);
	REQUIRE(area_monitor_statuses.size() == 1);
	CHECK(area_monitor_statuses[0] == PS3DE::AREA_BODY_ADDED);
	CHECK(area_monitor_callback_was_on_main_thread);

	step_and_flush(server);
	CHECK(area_monitor_statuses.size() == 1);

	// The recovery of the overlap does not swallow the removal that follows it.
	server->body_set_space(body, RID());
	step_and_flush(server);
	REQUIRE(area_monitor_statuses.size() == 2);
	CHECK(area_monitor_statuses[1] == PS3DE::AREA_BODY_REMOVED);

	server->free_rid(space);
	server->free_rid(sphere_shape);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Areas report other monitorable areas to the area monitor callback") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);
	area_monitor_statuses.clear();
	area_area_monitor_statuses.clear();

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID sphere_shape = server->sphere_shape_create();
	RID area_a = server->area_create();
	RID area_b = server->area_create();
	server->area_set_space(area_a, space);
	server->area_set_space(area_b, space);
	server->area_add_shape(area_a, sphere_shape);
	server->area_add_shape(area_b, sphere_shape);
	server->area_set_monitor_callback(area_a, callable_mp_static(&record_area_monitor_event));
	server->area_set_area_monitor_callback(area_a, callable_mp_static(&record_area_area_monitor_event));
	server->area_set_monitorable(area_b, false);

	// PhysX never reports trigger/trigger pairs, so this part of the callback is still queried, and it
	// respects monitorable.
	step_and_flush(server);
	CHECK(area_area_monitor_statuses.is_empty());

	server->area_set_monitorable(area_b, true);
	step_and_flush(server);
	REQUIRE(area_area_monitor_statuses.size() == 1);
	CHECK(area_area_monitor_statuses[0] == PS3DE::AREA_BODY_ADDED);

	server->area_set_monitorable(area_b, false);
	step_and_flush(server);
	REQUIRE(area_area_monitor_statuses.size() == 2);
	CHECK(area_area_monitor_statuses[1] == PS3DE::AREA_BODY_REMOVED);

	// Areas never reach the body callback of the area that monitors them.
	CHECK(area_monitor_statuses.is_empty());

	server->free_rid(space);
	server->free_rid(sphere_shape);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Area monitoring is main-thread dispatched and independent of monitorable") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);
	area_monitor_statuses.clear();
	area_monitor_callback_was_on_main_thread = false;

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID sphere_shape = server->sphere_shape_create();
	RID area = server->area_create();
	server->area_set_space(area, space);
	server->area_add_shape(area, sphere_shape);
	server->area_set_monitorable(area, false);
	server->area_set_monitor_callback(area, callable_mp_static(&record_area_monitor_event));

	RID body = server->body_create();
	server->body_set_space(body, space);
	server->body_add_shape(body, sphere_shape);

	step_and_flush(server);
	REQUIRE(area_monitor_statuses.size() == 1);
	CHECK(area_monitor_statuses[0] == PS3DE::AREA_BODY_ADDED);
	CHECK(area_monitor_callback_was_on_main_thread);

	server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(10, 0, 0)));
	step_and_flush(server);
	REQUIRE(area_monitor_statuses.size() == 2);
	CHECK(area_monitor_statuses[1] == PS3DE::AREA_BODY_REMOVED);
	CHECK(area_monitor_callback_was_on_main_thread);

	server->free_rid(space);
	server->free_rid(sphere_shape);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Area override priority and direct state totals are honored") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID area_shape = server->box_shape_create();
	server->shape_set_data(area_shape, Vector3(10, 10, 10));

	RID high_priority_area = server->area_create();
	server->area_set_space(high_priority_area, space);
	server->area_add_shape(high_priority_area, area_shape);
	server->area_set_param(high_priority_area, PS3DE::AREA_PARAM_PRIORITY, 10.0);
	server->area_set_param(high_priority_area, PS3DE::AREA_PARAM_GRAVITY_OVERRIDE_MODE, PS3DE::AREA_SPACE_OVERRIDE_REPLACE_COMBINE);
	server->area_set_param(high_priority_area, PS3DE::AREA_PARAM_GRAVITY_VECTOR, Vector3(0, 1, 0));
	server->area_set_param(high_priority_area, PS3DE::AREA_PARAM_GRAVITY, 2.0);
	server->area_set_param(high_priority_area, PS3DE::AREA_PARAM_LINEAR_DAMP_OVERRIDE_MODE, PS3DE::AREA_SPACE_OVERRIDE_REPLACE_COMBINE);
	server->area_set_param(high_priority_area, PS3DE::AREA_PARAM_LINEAR_DAMP, 0.5);

	RID low_priority_area = server->area_create();
	server->area_set_space(low_priority_area, space);
	server->area_add_shape(low_priority_area, area_shape);
	server->area_set_param(low_priority_area, PS3DE::AREA_PARAM_PRIORITY, 1.0);
	server->area_set_param(low_priority_area, PS3DE::AREA_PARAM_GRAVITY_OVERRIDE_MODE, PS3DE::AREA_SPACE_OVERRIDE_COMBINE);
	server->area_set_param(low_priority_area, PS3DE::AREA_PARAM_GRAVITY_VECTOR, Vector3(0, 1, 0));
	server->area_set_param(low_priority_area, PS3DE::AREA_PARAM_GRAVITY, 0.5);
	server->area_set_param(low_priority_area, PS3DE::AREA_PARAM_LINEAR_DAMP_OVERRIDE_MODE, PS3DE::AREA_SPACE_OVERRIDE_COMBINE);
	server->area_set_param(low_priority_area, PS3DE::AREA_PARAM_LINEAR_DAMP, 0.1);

	RID body = server->body_create();
	RID body_shape = server->sphere_shape_create();
	server->body_set_mode(body, PS3DE::BODY_MODE_RIGID);
	server->body_set_space(body, space);
	server->body_add_shape(body, body_shape);
	server->body_set_param(body, PS3DE::BODY_PARAM_LINEAR_DAMP_MODE, PS3DE::BODY_DAMP_MODE_COMBINE);
	server->body_set_param(body, PS3DE::BODY_PARAM_LINEAR_DAMP, 0.25);

	step_and_flush(server);
	PhysicsDirectBodyState3D *state = server->body_get_direct_state(body);
	REQUIRE(state != nullptr);
	// Neither area stops the space from adding its own gravity of 9.81. The body adds its own damping.
	CHECK(Math::is_equal_approx(state->get_total_gravity().y, real_t(2.5 - 9.81)));
	CHECK(Math::is_equal_approx(state->get_total_linear_damp(), real_t(0.85)));

	server->free_rid(space);
	server->free_rid(area_shape);
	server->free_rid(body_shape);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Point gravity follows its transformed center and inverse-square falloff") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID area_shape = server->box_shape_create();
	server->shape_set_data(area_shape, Vector3(5, 5, 5));

	RID area = server->area_create();
	server->area_set_space(area, space);
	server->area_add_shape(area, area_shape);
	server->area_set_transform(area, Transform3D(Basis(), Vector3(1, 0, 0)));
	server->area_set_param(area, PS3DE::AREA_PARAM_GRAVITY_OVERRIDE_MODE, PS3DE::AREA_SPACE_OVERRIDE_REPLACE);
	server->area_set_param(area, PS3DE::AREA_PARAM_GRAVITY_IS_POINT, true);
	server->area_set_param(area, PS3DE::AREA_PARAM_GRAVITY_VECTOR, Vector3());
	server->area_set_param(area, PS3DE::AREA_PARAM_GRAVITY, 4.0);
	server->area_set_param(area, PS3DE::AREA_PARAM_GRAVITY_POINT_UNIT_DISTANCE, 1.0);

	RID body = server->body_create();
	RID body_shape = server->sphere_shape_create();
	server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(3, 0, 0)));
	server->body_set_space(body, space);
	server->body_add_shape(body, body_shape);

	step_and_flush(server);
	PhysicsDirectBodyState3D *state = server->body_get_direct_state(body);
	REQUIRE(state != nullptr);
	CHECK(Math::is_equal_approx(state->get_total_gravity().x, real_t(-1.0)));
	CHECK(Math::is_equal_approx(state->get_total_gravity().y, real_t(0.0)));

	// Doubling the unit distance quadruples the field strength at the same point.
	server->area_set_param(area, PS3DE::AREA_PARAM_GRAVITY_POINT_UNIT_DISTANCE, 2.0);
	step_and_flush(server);
	CHECK(state->get_total_gravity().x == doctest::Approx(-4.0).epsilon(0.001));

	server->free_rid(space);
	server->free_rid(area_shape);
	server->free_rid(body_shape);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] CharacterBody-style motion tests stop at the first obstacle") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID box_shape = server->box_shape_create();
	RID wall = server->body_create();
	server->body_set_state(wall, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(3, 0, 0)));
	server->body_set_space(wall, space);
	server->body_add_shape(wall, box_shape);

	RID character = server->body_create();
	server->body_set_mode(character, PS3DE::BODY_MODE_KINEMATIC);
	server->body_set_space(character, space);
	server->body_add_shape(character, box_shape);

	PS3DT::MotionParameters parameters(Transform3D(), Vector3(5, 0, 0));
	PS3DT::MotionResult result;
	CHECK(server->body_test_motion(character, parameters, &result));
	CHECK(result.collision_count > 0);
	CHECK(result.collision_safe_fraction < 1.0);
	CHECK(result.collisions[0].normal.x < -0.9);
	CHECK(result.collisions[0].collider == wall);

	server->free_rid(space);
	server->free_rid(box_shape);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Shape collide inflates the query by its margin") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID box_shape = server->box_shape_create();
	server->shape_set_data(box_shape, Vector3(0.5, 0.5, 0.5));
	RID wall = server->body_create();
	server->body_set_mode(wall, PS3DE::BODY_MODE_STATIC);
	server->body_set_space(wall, space);
	server->body_add_shape(wall, box_shape);

	RID sphere_shape = server->sphere_shape_create();
	server->shape_set_data(sphere_shape, 0.1);

	// The sphere surface is 0.05 away from the box face at x = 0.5.
	PS3DT::ShapeParameters parameters;
	parameters.shape_rid = sphere_shape;
	parameters.transform = Transform3D(Basis(), Vector3(0.65, 0, 0));

	PhysicsDirectSpaceState3D *state = server->space_get_direct_state(space);
	REQUIRE(state != nullptr);
	Vector<Vector3> results;
	results.resize(64);
	int count = 0;

	parameters.margin = 0.01;
	CHECK_FALSE(state->collide_shape(parameters, results.ptrw(), 32, count));
	CHECK(count == 0);

	// With a margin larger than the gap, the inflated sphere touches the wall.
	parameters.margin = 0.1;
	CHECK(state->collide_shape(parameters, results.ptrw(), 32, count));
	CHECK(count == 1);
	CHECK(results[0].x < 0.65);
	CHECK(results[0].x > 0.4);

	server->free_rid(wall);
	server->free_rid(sphere_shape);
	server->free_rid(space);
	server->free_rid(box_shape);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Shape collide reports every overlapping pair") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID box_shape = server->box_shape_create();
	server->shape_set_data(box_shape, Vector3(0.5, 0.5, 0.5));

	// More overlapping bodies than the former fixed buffer of 256 hits.
	constexpr int body_count = 300;
	LocalVector<RID> bodies;
	for (int i = 0; i < body_count; i++) {
		RID body = server->body_create();
		server->body_set_mode(body, PS3DE::BODY_MODE_STATIC);
		server->body_set_space(body, space);
		server->body_add_shape(body, box_shape);
		bodies.push_back(body);
	}

	RID sphere_shape = server->sphere_shape_create();
	server->shape_set_data(sphere_shape, 0.1);
	PS3DT::ShapeParameters parameters;
	parameters.shape_rid = sphere_shape;
	parameters.transform = Transform3D();

	PhysicsDirectSpaceState3D *state = server->space_get_direct_state(space);
	REQUIRE(state != nullptr);
	Vector<Vector3> results;
	results.resize(2 * (body_count + 1));
	int count = 0;
	CHECK(state->collide_shape(parameters, results.ptrw(), body_count + 1, count));
	CHECK(count == body_count);

	for (RID body : bodies) {
		server->free_rid(body);
	}
	server->free_rid(sphere_shape);
	server->free_rid(space);
	server->free_rid(box_shape);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Convex polygon that fails to cook is disabled instead of using its bounds") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);

	// Two vertices cannot enclose a volume, so PhysX refuses to cook them even with tolerant
	// settings. A bounds fallback would span the segment from the origin to (1, 0, 0), which
	// the sphere at the origin would collide with.
	PackedVector3Array degenerate_points;
	degenerate_points.push_back(Vector3(0, 0, 0));
	degenerate_points.push_back(Vector3(1, 0, 0));
	RID degenerate_shape = server->convex_polygon_shape_create();
	ERR_PRINT_OFF;
	server->shape_set_data(degenerate_shape, degenerate_points);

	// A valid tetrahedron in the same space, so the query is known to work.
	PackedVector3Array tetrahedron_points;
	tetrahedron_points.push_back(Vector3(0, 0, 0));
	tetrahedron_points.push_back(Vector3(1, 0, 0));
	tetrahedron_points.push_back(Vector3(0, 1, 0));
	tetrahedron_points.push_back(Vector3(0, 0, 1));
	RID tetrahedron_shape = server->convex_polygon_shape_create();
	server->shape_set_data(tetrahedron_shape, tetrahedron_points);

	RID degenerate_body = server->body_create();
	server->body_set_mode(degenerate_body, PS3DE::BODY_MODE_STATIC);
	server->body_set_space(degenerate_body, space);
	server->body_add_shape(degenerate_body, degenerate_shape);
	ERR_PRINT_ON;

	RID tetrahedron_body = server->body_create();
	server->body_set_mode(tetrahedron_body, PS3DE::BODY_MODE_STATIC);
	server->body_set_space(tetrahedron_body, space);
	server->body_set_state(tetrahedron_body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(10, 0, 0)));
	server->body_add_shape(tetrahedron_body, tetrahedron_shape);

	RID sphere_shape = server->sphere_shape_create();
	server->shape_set_data(sphere_shape, 0.1);

	PhysicsDirectSpaceState3D *state = server->space_get_direct_state(space);
	REQUIRE(state != nullptr);
	Vector<Vector3> results;
	results.resize(8);
	int count = 0;

	// The failed cook is reported when the geometry is built, so the error is expected here.
	ERR_PRINT_OFF;
	PS3DT::ShapeParameters parameters;
	parameters.shape_rid = sphere_shape;
	parameters.transform = Transform3D(Basis(), Vector3(0, 0, 0));
	CHECK_FALSE(state->collide_shape(parameters, results.ptrw(), 4, count));
	CHECK(count == 0);
	ERR_PRINT_ON;

	// The valid hull still collides where it is placed.
	parameters.transform = Transform3D(Basis(), Vector3(10.2, 0.2, 0.2));
	CHECK(state->collide_shape(parameters, results.ptrw(), 4, count));
	CHECK(count > 0);

	server->free_rid(tetrahedron_body);
	server->free_rid(degenerate_body);
	server->free_rid(sphere_shape);
	server->free_rid(tetrahedron_shape);
	server->free_rid(degenerate_shape);
	server->free_rid(space);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Contact max allowed penetration sets how far resting bodies sink") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	// A dynamic box dropped onto a static box settles at a height set by the allowed penetration.
	const real_t penetrations[] = { 0.01, 0.2 };
	real_t rest_heights[2] = { 0, 0 };
	for (int p = 0; p < 2; p++) {
		RID space = server->space_create();
		server->space_set_active(space, true);
		server->space_set_param(space, PS3DE::SPACE_PARAM_CONTACT_MAX_ALLOWED_PENETRATION, penetrations[p]);

		RID floor = server->body_create();
		server->body_set_mode(floor, PS3DE::BODY_MODE_STATIC);
		server->body_set_space(floor, space);
		RID box_shape = server->box_shape_create();
		server->shape_set_data(box_shape, Vector3(0.5, 0.5, 0.5));
		server->body_add_shape(floor, box_shape, Transform3D());

		RID dynamic_body = server->body_create();
		server->body_set_mode(dynamic_body, PS3DE::BODY_MODE_RIGID);
		server->body_set_space(dynamic_body, space);
		server->body_set_state(dynamic_body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(0, 3, 0)));
		server->body_add_shape(dynamic_body, box_shape, Transform3D());

		for (int i = 0; i < 300; i++) {
			step_and_flush(server);
		}
		Transform3D transform = server->body_get_state(dynamic_body, PS3DE::BODY_STATE_TRANSFORM);
		rest_heights[p] = transform.origin.y;

		server->free_rid(dynamic_body);
		server->free_rid(floor);
		server->free_rid(box_shape);
		server->free_rid(space);
	}

	// Without the mapping, both rest heights would be the same. The box sits about 1.0 when
	// little penetration is allowed, and sinks noticeably further when more is allowed.
	CHECK(rest_heights[0] > 0.9);
	CHECK(rest_heights[0] - rest_heights[1] > 0.2);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Solver iterations change how far a stack sags, whether set before or after bodies exist") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	// Eight boxes stacked on a static floor. The top box's ideal height is 8.0.
	// Space A sets the iterations before its bodies exist, space B changes them afterwards.
	real_t top_heights[2] = { 0, 0 };
	for (int s = 0; s < 2; s++) {
		RID space = server->space_create();
		server->space_set_active(space, true);
		if (s == 0) {
			server->space_set_param(space, PS3DE::SPACE_PARAM_SOLVER_ITERATIONS, 64);
		}

		RID floor = server->body_create();
		server->body_set_mode(floor, PS3DE::BODY_MODE_STATIC);
		server->body_set_space(floor, space);
		RID box_shape = server->box_shape_create();
		server->shape_set_data(box_shape, Vector3(0.5, 0.5, 0.5));
		server->body_add_shape(floor, box_shape, Transform3D());

		LocalVector<RID> stack;
		for (int i = 0; i < 8; i++) {
			RID body = server->body_create();
			server->body_set_mode(body, PS3DE::BODY_MODE_RIGID);
			server->body_set_space(body, space);
			server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(0, 1.0 + i + 0.05, 0)));
			server->body_add_shape(body, box_shape, Transform3D());
			stack.push_back(body);
		}
		if (s == 1) {
			server->space_set_param(space, PS3DE::SPACE_PARAM_SOLVER_ITERATIONS, 1);
		}

		for (int i = 0; i < 300; i++) {
			step_and_flush(server);
		}
		Transform3D transform = server->body_get_state(stack[7], PS3DE::BODY_STATE_TRANSFORM);
		top_heights[s] = transform.origin.y;

		for (RID body : stack) {
			server->free_rid(body);
		}
		server->free_rid(floor);
		server->free_rid(box_shape);
		server->free_rid(space);
	}

	// Fewer iterations leave the stack sagging further.
	CHECK(top_heights[0] > 7.6);
	CHECK(top_heights[0] - top_heights[1] > 0.2);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Shape collide reports the other shape's surface point for penetrating pairs") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID box_shape = server->box_shape_create();
	server->shape_set_data(box_shape, Vector3(0.5, 0.5, 0.5));
	RID wall = server->body_create();
	server->body_set_mode(wall, PS3DE::BODY_MODE_STATIC);
	server->body_set_space(wall, space);
	server->body_add_shape(wall, box_shape);

	// The sphere surface reaches x = 0.45, which is 0.05 inside the box face at x = 0.5.
	RID sphere_shape = server->sphere_shape_create();
	server->shape_set_data(sphere_shape, 0.1);
	PS3DT::ShapeParameters parameters;
	parameters.shape_rid = sphere_shape;
	parameters.transform = Transform3D(Basis(), Vector3(0.55, 0, 0));

	PhysicsDirectSpaceState3D *state = server->space_get_direct_state(space);
	REQUIRE(state != nullptr);
	Vector<Vector3> results;
	results.resize(4);
	int count = 0;
	REQUIRE(state->collide_shape(parameters, results.ptrw(), 2, count));
	REQUIRE(count == 1);

	// The first point lies on the query sphere, the second on the box face it penetrates.
	CHECK(results[0].x == doctest::Approx(real_t(0.45)).epsilon(0.01));
	CHECK(results[1].x == doctest::Approx(real_t(0.5)).epsilon(0.01));

	server->free_rid(wall);
	server->free_rid(sphere_shape);
	server->free_rid(space);
	server->free_rid(box_shape);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Body scale scales its shapes and is kept on state read-back") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID box_shape = server->box_shape_create();
	server->shape_set_data(box_shape, Vector3(0.5, 0.5, 0.5));
	RID body = server->body_create();
	server->body_set_mode(body, PS3DE::BODY_MODE_STATIC);
	server->body_set_space(body, space);
	server->body_add_shape(body, box_shape);

	PhysicsDirectSpaceState3D *state = server->space_get_direct_state(space);
	REQUIRE(state != nullptr);
	PS3DT::PointParameters point;
	PS3DT::ShapeResult results[8];

	// Unscaled, the box face is at x = 0.5.
	point.position = Vector3(0.8, 0, 0);
	CHECK(state->intersect_point(point, results, 8) == 0);

	// A body scale of 2 doubles the half extent to 1, so the point at 0.8 is now inside.
	server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis::from_scale(Vector3(2, 2, 2)), Vector3()));
	step_and_flush(server);
	CHECK(state->intersect_point(point, results, 8) == 1);
	point.position = Vector3(1.2, 0, 0);
	CHECK(state->intersect_point(point, results, 8) == 0);

	// The node keeps its scale when the state is read back.
	const Transform3D transform = server->body_get_state(body, PS3DE::BODY_STATE_TRANSFORM);
	CHECK(transform.basis.get_scale().is_equal_approx(Vector3(2, 2, 2)));

	server->free_rid(body);
	server->free_rid(box_shape);
	server->free_rid(space);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Non-uniform body scale stretches box shapes per axis") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID box_shape = server->box_shape_create();
	server->shape_set_data(box_shape, Vector3(0.5, 0.5, 0.5));
	RID body = server->body_create();
	server->body_set_mode(body, PS3DE::BODY_MODE_STATIC);
	server->body_set_space(body, space);
	server->body_add_shape(body, box_shape);
	server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis::from_scale(Vector3(2, 1, 1)), Vector3()));
	step_and_flush(server);

	// The half extents become (1, 0.5, 0.5).
	PhysicsDirectSpaceState3D *state = server->space_get_direct_state(space);
	REQUIRE(state != nullptr);
	PS3DT::PointParameters point;
	PS3DT::ShapeResult results[8];
	point.position = Vector3(0.8, 0.4, 0);
	CHECK(state->intersect_point(point, results, 8) == 1);
	point.position = Vector3(0.8, 0.6, 0);
	CHECK(state->intersect_point(point, results, 8) == 0);
	point.position = Vector3(0, 0.6, 0.4);
	CHECK(state->intersect_point(point, results, 8) == 0);

	server->free_rid(body);
	server->free_rid(box_shape);
	server->free_rid(space);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Body scale also scales the offset of its shapes") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID box_shape = server->box_shape_create();
	server->shape_set_data(box_shape, Vector3(0.5, 0.5, 0.5));
	RID body = server->body_create();
	server->body_set_mode(body, PS3DE::BODY_MODE_STATIC);
	server->body_set_space(body, space);

	// The shape sits at local x = 1. With a body scale of 2 it sits at x = 2 and spans [1, 3].
	server->body_add_shape(body, box_shape, Transform3D(Basis(), Vector3(1, 0, 0)));
	server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis::from_scale(Vector3(2, 2, 2)), Vector3()));
	step_and_flush(server);

	PhysicsDirectSpaceState3D *state = server->space_get_direct_state(space);
	REQUIRE(state != nullptr);
	PS3DT::PointParameters point;
	PS3DT::ShapeResult results[8];
	point.position = Vector3(2.8, 0, 0);
	CHECK(state->intersect_point(point, results, 8) == 1);
	point.position = Vector3(0.7, 0, 0);
	CHECK(state->intersect_point(point, results, 8) == 0);

	server->free_rid(body);
	server->free_rid(box_shape);
	server->free_rid(space);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Non-uniformly scaled sphere approximates an ellipsoid") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID sphere_shape = server->sphere_shape_create();
	server->shape_set_data(sphere_shape, 0.5);
	RID body = server->body_create();
	server->body_set_mode(body, PS3DE::BODY_MODE_STATIC);
	server->body_set_space(body, space);
	server->body_add_shape(body, sphere_shape);
	server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis::from_scale(Vector3(2, 1, 1)), Vector3()));
	step_and_flush(server);

	// The semi-axes become (1, 0.5, 0.5). The hull is an inscribed approximation, so points near
	// the surface may be missed, but points well inside or outside are classified correctly.
	PhysicsDirectSpaceState3D *state = server->space_get_direct_state(space);
	REQUIRE(state != nullptr);
	PS3DT::PointParameters point;
	PS3DT::ShapeResult results[8];
	point.position = Vector3(0.9, 0, 0);
	CHECK(state->intersect_point(point, results, 8) == 1);
	point.position = Vector3(0, 0.7, 0);
	CHECK(state->intersect_point(point, results, 8) == 0);
	point.position = Vector3(1.1, 0, 0);
	CHECK(state->intersect_point(point, results, 8) == 0);

	server->free_rid(body);
	server->free_rid(sphere_shape);
	server->free_rid(space);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Scaled query shape collides at its scaled size") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID box_shape = server->box_shape_create();
	server->shape_set_data(box_shape, Vector3(0.5, 0.5, 0.5));
	RID wall = server->body_create();
	server->body_set_mode(wall, PS3DE::BODY_MODE_STATIC);
	server->body_set_space(wall, space);
	server->body_add_shape(wall, box_shape);

	// A query sphere of radius 0.1 centered at x = 0.75 misses the face at x = 0.5 ...
	RID sphere_shape = server->sphere_shape_create();
	server->shape_set_data(sphere_shape, 0.1);
	PS3DT::ShapeParameters parameters;
	parameters.shape_rid = sphere_shape;
	parameters.transform = Transform3D(Basis(), Vector3(0.75, 0, 0));

	PhysicsDirectSpaceState3D *state = server->space_get_direct_state(space);
	REQUIRE(state != nullptr);
	Vector<Vector3> results;
	results.resize(8);
	int count = 0;
	CHECK_FALSE(state->collide_shape(parameters, results.ptrw(), 4, count));
	CHECK(count == 0);

	// ... but scaled by 3 its radius is 0.3, which reaches the face.
	parameters.transform = Transform3D(Basis::from_scale(Vector3(3, 3, 3)), Vector3(0.75, 0, 0));
	CHECK(state->collide_shape(parameters, results.ptrw(), 4, count));
	CHECK(count > 0);

	server->free_rid(sphere_shape);
	server->free_rid(wall);
	server->free_rid(space);
	server->free_rid(box_shape);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Changing a body scale after its shapes exist rebuilds them") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID box_shape = server->box_shape_create();
	server->shape_set_data(box_shape, Vector3(0.5, 0.5, 0.5));
	RID body = server->body_create();
	server->body_set_mode(body, PS3DE::BODY_MODE_STATIC);
	server->body_set_space(body, space);
	server->body_add_shape(body, box_shape);

	PhysicsDirectSpaceState3D *state = server->space_get_direct_state(space);
	REQUIRE(state != nullptr);
	PS3DT::PointParameters point;
	PS3DT::ShapeResult results[8];
	point.position = Vector3(0.8, 0, 0);
	CHECK(state->intersect_point(point, results, 8) == 0);

	server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis::from_scale(Vector3(2, 2, 2)), Vector3()));
	step_and_flush(server);
	CHECK(state->intersect_point(point, results, 8) == 1);

	// Scaling back to 1 restores the original size.
	server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3()));
	step_and_flush(server);
	CHECK(state->intersect_point(point, results, 8) == 0);

	server->free_rid(body);
	server->free_rid(box_shape);
	server->free_rid(space);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Sphere sweep stops at a triangle mesh face") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);

	// A wall of two triangles in the plane x = 2.
	Dictionary mesh_data;
	PackedVector3Array faces;
	faces.push_back(Vector3(2, -5, -5));
	faces.push_back(Vector3(2, -5, 5));
	faces.push_back(Vector3(2, 5, 5));
	faces.push_back(Vector3(2, -5, -5));
	faces.push_back(Vector3(2, 5, 5));
	faces.push_back(Vector3(2, 5, -5));
	mesh_data["faces"] = faces;
	RID mesh_shape = server->concave_polygon_shape_create();
	server->shape_set_data(mesh_shape, mesh_data);
	RID wall = server->body_create();
	server->body_set_mode(wall, PS3DE::BODY_MODE_STATIC);
	server->body_set_space(wall, space);
	server->body_add_shape(wall, mesh_shape);

	RID sphere_shape = server->sphere_shape_create();
	server->shape_set_data(sphere_shape, 0.5);

	step_and_flush(server);

	PhysicsDirectSpaceState3D *state = server->space_get_direct_state(space);
	REQUIRE(state != nullptr);

	// The sphere surface reaches x = 1.5 after 1.5 of the 5 units of motion.
	PS3DT::ShapeParameters parameters;
	parameters.shape_rid = sphere_shape;
	parameters.transform = Transform3D(Basis(), Vector3());
	parameters.motion = Vector3(5, 0, 0);
	parameters.margin = 0.0;
	real_t safe = 0.0;
	real_t unsafe = 0.0;
	REQUIRE(state->cast_motion(parameters, safe, unsafe, nullptr));
	CHECK(unsafe == doctest::Approx(0.3).epsilon(0.01));

	// Motion that stops short of the wall is free.
	parameters.motion = Vector3(1, 0, 0);
	CHECK(state->cast_motion(parameters, safe, unsafe, nullptr));
	CHECK(safe == doctest::Approx(1.0));
	CHECK(unsafe == doctest::Approx(1.0));

	server->free_rid(wall);
	server->free_rid(mesh_shape);
	server->free_rid(sphere_shape);
	server->free_rid(space);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Sphere sweep onto a heightfield matches a flat box floor") {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	REQUIRE(server != nullptr);
	server->set_active(true);

	RID space = server->space_create();
	server->space_set_active(space, true);
	RID sphere_shape = server->sphere_shape_create();
	server->shape_set_data(sphere_shape, 0.5);

	PS3DT::ShapeParameters parameters;
	parameters.shape_rid = sphere_shape;
	parameters.transform = Transform3D(Basis(), Vector3(0, 5, 0));
	parameters.motion = Vector3(0, -10, 0);
	parameters.margin = 0.0;

	// Reference: a flat box floor whose top face is at y = 0.
	RID floor_box = server->box_shape_create();
	server->shape_set_data(floor_box, Vector3(5, 0.5, 5));
	RID floor_body = server->body_create();
	server->body_set_mode(floor_body, PS3DE::BODY_MODE_STATIC);
	server->body_set_space(floor_body, space);
	server->body_add_shape(floor_body, floor_box, Transform3D(Basis(), Vector3(0, -0.5, 0)));
	step_and_flush(server);

	PhysicsDirectSpaceState3D *state = server->space_get_direct_state(space);
	REQUIRE(state != nullptr);
	real_t box_safe = 0.0;
	real_t box_unsafe = 0.0;
	REQUIRE(state->cast_motion(parameters, box_safe, box_unsafe, nullptr));
	// The sphere bottom reaches y = 0 after 4.5 of the 10 units of motion.
	CHECK(box_unsafe == doctest::Approx(0.45).epsilon(0.01));

	// The same floor as a flat 3x3 heightfield at height 0, replacing the box body.
	server->body_set_space(floor_body, RID());
	PackedFloat32Array heights;
	for (int i = 0; i < 9; i++) {
		heights.push_back(0.0f);
	}
	Dictionary height_data;
	height_data["width"] = 3;
	height_data["depth"] = 3;
	height_data["heights"] = heights;
	height_data["min_height"] = 0.0f;
	height_data["max_height"] = 0.0f;
	RID heightmap_shape = server->heightmap_shape_create();
	server->shape_set_data(heightmap_shape, height_data);
	RID heightmap_body = server->body_create();
	server->body_set_mode(heightmap_body, PS3DE::BODY_MODE_STATIC);
	server->body_set_space(heightmap_body, space);
	server->body_add_shape(heightmap_body, heightmap_shape);
	step_and_flush(server);

	real_t height_safe = 0.0;
	real_t height_unsafe = 0.0;
	REQUIRE(state->cast_motion(parameters, height_safe, height_unsafe, nullptr));
	CHECK(height_unsafe == doctest::Approx(box_unsafe).epsilon(0.02));

	server->free_rid(heightmap_body);
	server->free_rid(heightmap_shape);
	server->free_rid(floor_body);
	server->free_rid(floor_box);
	server->free_rid(sphere_shape);
	server->free_rid(space);
}

// A space with helpers to fill it. Everything is freed when it goes out of scope.
struct TestSpace {
	PhysicsServer3D *server = PhysicsServer3D::get_singleton();
	RID space;
	LocalVector<RID> objects;

	TestSpace(const Vector3 &p_gravity = Vector3(0, -10, 0)) {
		server->set_active(true);
		space = server->space_create();
		server->space_set_active(space, true);
		server->area_set_param(space, PS3DE::AREA_PARAM_GRAVITY, p_gravity.length());
		server->area_set_param(space, PS3DE::AREA_PARAM_GRAVITY_VECTOR, p_gravity.normalized());
	}

	~TestSpace() {
		for (int i = (int)objects.size() - 1; i >= 0; i--) {
			server->free_rid(objects[i]);
		}
		server->free_rid(space);
	}

	RID shape(RID p_shape, const Variant &p_data) {
		server->shape_set_data(p_shape, p_data);
		objects.push_back(p_shape);
		return p_shape;
	}

	RID box(const Vector3 &p_half_extents) { return shape(server->box_shape_create(), p_half_extents); }
	RID sphere(real_t p_radius) { return shape(server->sphere_shape_create(), p_radius); }

	RID round_shape(RID p_shape, real_t p_radius, real_t p_height) {
		Dictionary data;
		data["radius"] = p_radius;
		data["height"] = p_height;
		return shape(p_shape, data);
	}

	// A horizontal grid of triangles facing up, with an optional wall at `p_wall_x` facing -X.
	RID floor_mesh(int p_cells, real_t p_wall_x = 0.0, bool p_backface_collision = false) {
		PackedVector3Array faces;
		for (int x = -p_cells; x < p_cells; x++) {
			for (int z = -p_cells; z < p_cells; z++) {
				faces.append_array(PackedVector3Array({ Vector3(x, 0, z), Vector3(x + 1, 0, z), Vector3(x, 0, z + 1) }));
				faces.append_array(PackedVector3Array({ Vector3(x + 1, 0, z), Vector3(x + 1, 0, z + 1), Vector3(x, 0, z + 1) }));
			}
		}
		if (p_wall_x > 0.0) {
			faces.append_array(PackedVector3Array({ Vector3(p_wall_x, 0, -5), Vector3(p_wall_x, 5, -5), Vector3(p_wall_x, 0, 5) }));
			faces.append_array(PackedVector3Array({ Vector3(p_wall_x, 5, -5), Vector3(p_wall_x, 5, 5), Vector3(p_wall_x, 0, 5) }));
		}
		Dictionary data;
		data["faces"] = faces;
		data["backface_collision"] = p_backface_collision;
		return shape(server->concave_polygon_shape_create(), data);
	}

	RID body(PS3DE::BodyMode p_mode, RID p_shape, const Vector3 &p_position = Vector3()) {
		RID rid = server->body_create();
		objects.push_back(rid);
		server->body_set_mode(rid, p_mode);
		server->body_set_state(rid, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), p_position));
		if (p_shape.is_valid()) {
			server->body_add_shape(rid, p_shape);
		}
		server->body_set_space(rid, space);
		return rid;
	}

	Transform3D transform(RID p_body) const { return server->body_get_state(p_body, PS3DE::BODY_STATE_TRANSFORM); }
	Vector3 velocity(RID p_body) const { return server->body_get_state(p_body, PS3DE::BODY_STATE_LINEAR_VELOCITY); }
	Vector3 angular_velocity(RID p_body) const { return server->body_get_state(p_body, PS3DE::BODY_STATE_ANGULAR_VELOCITY); }
	void set_velocity(RID p_body, const Vector3 &p_velocity) { server->body_set_state(p_body, PS3DE::BODY_STATE_LINEAR_VELOCITY, p_velocity); }

	void step(int p_count = 1) {
		for (int i = 0; i < p_count; i++) {
			step_and_flush(server);
		}
	}
};

static int state_sync_count = 0;

static void count_state_sync(PhysicsDirectBodyState3D *p_state) {
	state_sync_count++;
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Body motion stops right at the obstacle") {
	TestSpace space;
	RID wall = space.body(PS3DE::BODY_MODE_STATIC, space.box(Vector3(0.5, 5, 5)), Vector3(3, 0, 0));

	RID shapes[] = {
		space.box(Vector3(0.5, 0.5, 0.5)),
		space.sphere(0.5),
		space.round_shape(space.server->capsule_shape_create(), 0.5, 2.0),
		space.round_shape(space.server->cylinder_shape_create(), 0.5, 2.0),
	};
	for (RID shape : shapes) {
		RID character = space.body(PS3DE::BODY_MODE_KINEMATIC, shape);
		PS3DT::MotionParameters parameters(Transform3D(), Vector3(4, 0, 0));
		PS3DT::MotionResult result;
		REQUIRE(space.server->body_test_motion(character, parameters, &result));
		// The wall is at x = 2.5, so the shape can move by 2 before touching it.
		CHECK(result.travel.x == doctest::Approx(2.0).epsilon(0.001));
		CHECK(result.remainder.x == doctest::Approx(2.0).epsilon(0.001));
		CHECK(result.collision_safe_fraction <= result.collision_unsafe_fraction);
		CHECK(result.collision_unsafe_fraction == doctest::Approx(0.5).epsilon(0.001));
		REQUIRE(result.collision_count > 0);
		CHECK(result.collisions[0].collider == wall);
		CHECK(result.collisions[0].normal.is_equal_approx(Vector3(-1, 0, 0)));
		CHECK(result.collisions[0].position.x == doctest::Approx(2.5).epsilon(0.001));
		CHECK(result.collision_depth <= 0.0021);

		// Moving away from the wall is never blocked.
		parameters.from.origin = result.travel;
		parameters.motion = Vector3(-1, 0, 0);
		CHECK_FALSE(space.server->body_test_motion(character, parameters, &result));
		CHECK(result.travel.x < -0.99);
		CHECK(result.collision_count == 0);
		CHECK(result.collision_safe_fraction == 1.0);
		space.server->body_set_space(character, RID());
	}
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Body motion slides along a floor without being blocked by it") {
	TestSpace space;
	RID box_floor = space.body(PS3DE::BODY_MODE_STATIC, space.box(Vector3(20, 0.5, 20)), Vector3(0, -0.5, 0));
	RID mesh_floor = space.body(PS3DE::BODY_MODE_STATIC, space.floor_mesh(6, 4.0), Vector3(0, 100, 0));
	RID two_sided_floor = space.body(PS3DE::BODY_MODE_STATIC, space.floor_mesh(6, 4.0, true), Vector3(0, 200, 0));

	RID shapes[] = {
		space.box(Vector3(0.5, 1, 0.5)),
		space.round_shape(space.server->capsule_shape_create(), 0.5, 2.0),
		space.round_shape(space.server->cylinder_shape_create(), 0.5, 2.0),
	};
	for (RID shape : shapes) {
		RID character = space.body(PS3DE::BODY_MODE_KINEMATIC, shape);
		for (const real_t floor_height : { real_t(0.0), real_t(100.0), real_t(200.0) }) {
			PS3DT::MotionResult result;

			// Land on the floor.
			PS3DT::MotionParameters parameters(Transform3D(Basis(), Vector3(-3, floor_height + 1.5, 0.3)), Vector3(0, -1, 0));
			REQUIRE(space.server->body_test_motion(character, parameters, &result));
			CHECK(result.travel.y == doctest::Approx(-0.5).epsilon(0.005));
			CHECK(result.collisions[0].collider == (floor_height > 100.0 ? two_sided_floor : (floor_height > 0.0 ? mesh_floor : box_floor)));
			CHECK(result.collisions[0].normal.y == doctest::Approx(1.0).epsilon(0.001));
			parameters.from.origin += result.travel;

			// Slide along it for 5 meters, in steps like the ones of a walking character.
			parameters.motion = Vector3(0.1, 0, 0.013);
			for (int i = 0; i < 50; i++) {
				CHECK_FALSE(space.server->body_test_motion(character, parameters, &result));
				parameters.from.origin += result.travel;
			}
			CHECK(parameters.from.origin.x == doctest::Approx(2.0).epsilon(0.001));
			// The body keeps hovering within the margin.
			CHECK(parameters.from.origin.y - floor_height >= 1.0);
			CHECK(parameters.from.origin.y - floor_height <= 1.0015);

			if (floor_height > 0.0) {
				// The wall is part of the same mesh as the floor.
				parameters.motion = Vector3(5, 0, 0);
				REQUIRE(space.server->body_test_motion(character, parameters, &result));
				CHECK(result.travel.x == doctest::Approx(1.5).epsilon(0.005));
				CHECK(result.collisions[0].normal.x == doctest::Approx(-1.0).epsilon(0.001));
			}
		}
		space.server->body_set_space(character, RID());
	}
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Body motion recovers from overlaps") {
	TestSpace space;
	RID wall = space.body(PS3DE::BODY_MODE_STATIC, space.box(Vector3(1, 1, 1)));
	RID character = space.body(PS3DE::BODY_MODE_KINEMATIC, space.box(Vector3(0.5, 0.5, 0.5)), Vector3(0, 10, 0));

	// The box is 0.1 deep into the top of the wall.
	PS3DT::MotionParameters parameters(Transform3D(Basis(), Vector3(0, 1.4, 0)), Vector3());
	PS3DT::MotionResult result;
	CHECK_FALSE(space.server->body_test_motion(character, parameters, &result));
	CHECK(result.travel.y > 0.05);
	CHECK(result.travel.y < 0.11);
	CHECK(Math::abs(result.travel.x) < 0.0001);

	// Asking for it, the recovery is reported as a collision.
	parameters.recovery_as_collision = true;
	parameters.max_collisions = 4;
	CHECK(space.server->body_test_motion(character, parameters, &result));
	REQUIRE(result.collision_count > 0);
	CHECK(result.collisions[0].collider == wall);
	CHECK(result.collisions[0].normal.is_equal_approx(Vector3(0, 1, 0)));

	// Exceptions set on either of the bodies apply, and so do excluded bodies.
	parameters.recovery_as_collision = false;
	parameters.motion = Vector3(0, -3, 0);
	CHECK(space.server->body_test_motion(character, parameters, &result));
	parameters.exclude_bodies.insert(wall);
	CHECK_FALSE(space.server->body_test_motion(character, parameters, &result));
	CHECK(result.travel.is_equal_approx(parameters.motion));
	parameters.exclude_bodies.clear();
	space.server->body_add_collision_exception(character, wall);
	CHECK_FALSE(space.server->body_test_motion(character, parameters, &result));
	space.server->body_remove_collision_exception(character, wall);
	space.server->body_add_collision_exception(wall, character);
	CHECK_FALSE(space.server->body_test_motion(character, parameters, &result));
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Separation rays push the body out of the floor") {
	TestSpace space;
	space.body(PS3DE::BODY_MODE_STATIC, space.box(Vector3(5, 0.5, 5)), Vector3(0, -0.5, 0));
	Dictionary data;
	data["length"] = 1.0;
	data["slide_on_slope"] = false;
	RID ray = space.shape(space.server->separation_ray_shape_create(), data);
	RID character = space.body(PS3DE::BODY_MODE_KINEMATIC, RID());
	// The ray of a shape points along its Z axis. Make it point down.
	space.server->body_add_shape(character, ray, Transform3D(Basis(Vector3(1, 0, 0), Math::PI * 0.5), Vector3()));

	// The end of the ray is 0.2 below the floor.
	PS3DT::MotionParameters parameters(Transform3D(Basis(), Vector3(0, 0.8, 0)), Vector3());
	PS3DT::MotionResult result;
	space.server->body_test_motion(character, parameters, &result);
	CHECK(result.travel.y > 0.1);
	CHECK(result.travel.y < 0.21);

	parameters.from.origin.y = 2.0;
	parameters.motion = Vector3(0, -2, 0);
	parameters.collide_separation_ray = true;
	REQUIRE(space.server->body_test_motion(character, parameters, &result));
	CHECK(result.travel.y == doctest::Approx(-1.0).epsilon(0.001));
	CHECK(result.collisions[0].normal.is_equal_approx(Vector3(0, 1, 0)));
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Rays that start inside of a shape only skip that shape") {
	TestSpace space;
	RID box = space.box(Vector3(0.5, 0.5, 0.5));
	RID body = space.body(PS3DE::BODY_MODE_STATIC, box);
	space.server->body_add_shape(body, box, Transform3D(Basis(), Vector3(3, 0, 0)));

	PhysicsDirectSpaceState3D *state = space.server->space_get_direct_state(space.space);
	PS3DT::RayParameters parameters;
	parameters.from = Vector3();
	parameters.to = Vector3(10, 0, 0);
	PS3DT::RayResult result;
	REQUIRE(state->intersect_ray(parameters, result));
	CHECK(result.shape == 1);
	CHECK(result.position.x == doctest::Approx(2.5));
	CHECK(result.normal.is_equal_approx(Vector3(-1, 0, 0)));
	CHECK(result.face_index == -1);

	parameters.hit_from_inside = true;
	REQUIRE(state->intersect_ray(parameters, result));
	CHECK(result.shape == 0);
	CHECK(result.position.is_equal_approx(Vector3()));
	CHECK(result.normal == Vector3());
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Shape queries apply their margin to every kind of shape") {
	TestSpace space;
	RID wall = space.body(PS3DE::BODY_MODE_STATIC, space.box(Vector3(0.5, 0.5, 0.5)));
	PackedVector3Array points;
	for (int i = 0; i < 8; i++) {
		points.push_back(Vector3(i & 1 ? 0.5 : -0.5, i & 2 ? 0.5 : -0.5, i & 4 ? 0.5 : -0.5));
	}
	RID convex = space.shape(space.server->convex_polygon_shape_create(), points);

	PhysicsDirectSpaceState3D *state = space.server->space_get_direct_state(space.space);
	PS3DT::ShapeParameters parameters;
	parameters.shape_rid = convex;
	parameters.transform.origin = Vector3(1.05, 0, 0);
	PS3DT::ShapeResult hit;
	CHECK(state->intersect_shape(parameters, &hit, 1) == 0);
	PS3DT::ShapeRestInfo info;
	CHECK_FALSE(state->rest_info(parameters, &info));

	parameters.margin = 0.1;
	REQUIRE(state->intersect_shape(parameters, &hit, 1) == 1);
	CHECK(hit.rid == wall);
	REQUIRE(state->rest_info(parameters, &info));
	CHECK(info.rid == wall);
	CHECK(info.normal.is_equal_approx(Vector3(1, 0, 0)));
	CHECK(info.point.x == doctest::Approx(0.5).epsilon(0.001));

	// Shapes that already overlap at the start do not block a cast.
	parameters.margin = 0.0;
	parameters.transform.origin = Vector3();
	parameters.motion = Vector3(5, 0, 0);
	real_t safe = 0.0;
	real_t unsafe = 0.0;
	REQUIRE(state->cast_motion(parameters, safe, unsafe));
	CHECK(safe == 1.0);
	CHECK(unsafe == 1.0);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Concave polygons hold bodies on the front of their faces") {
	TestSpace space;
	RID box = space.box(Vector3(0.4, 0.4, 0.4));
	space.body(PS3DE::BODY_MODE_STATIC, space.floor_mesh(4));
	RID above = space.body(PS3DE::BODY_MODE_RIGID, box, Vector3(0.3, 0.6, 0.3));

	// The back of the faces only collides if asked to.
	RID ceiling = space.body(PS3DE::BODY_MODE_STATIC, space.floor_mesh(4), Vector3(100, 0, 0));
	RID passing = space.body(PS3DE::BODY_MODE_RIGID, box, Vector3(100.3, -0.6, 0.3));
	RID two_sided_ceiling = space.body(PS3DE::BODY_MODE_STATIC, space.floor_mesh(4, 0.0, true), Vector3(200, 0, 0));
	RID held = space.body(PS3DE::BODY_MODE_RIGID, box, Vector3(200.3, -0.6, 0.3));
	space.server->body_set_param(passing, PS3DE::BODY_PARAM_GRAVITY_SCALE, -1.0);
	space.server->body_set_param(held, PS3DE::BODY_PARAM_GRAVITY_SCALE, -1.0);
	space.step(120);
	CHECK(space.transform(above).origin.y == doctest::Approx(0.4).epsilon(0.06));
	CHECK(space.transform(passing).origin.y > 1.0);
	CHECK(space.transform(held).origin.y == doctest::Approx(-0.4).epsilon(0.06));

	// Both kinds of mesh report the index of the original face.
	PhysicsDirectSpaceState3D *state = space.server->space_get_direct_state(space.space);
	for (const RID &body : { ceiling, two_sided_ceiling }) {
		const Vector3 center = space.transform(body).origin;
		PS3DT::RayParameters parameters;
		parameters.from = center + Vector3(-3.8, 5, -2.9);
		parameters.to = center + Vector3(-3.8, -5, -2.9);
		PS3DT::RayResult result;
		REQUIRE(state->intersect_ray(parameters, result));
		CHECK(result.rid == body);
		CHECK(result.face_index == 2);
		CHECK(result.normal.is_equal_approx(Vector3(0, 1, 0)));
	}
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] A body is only affected by the layers in its mask") {
	TestSpace space{ Vector3() };
	RID sphere = space.sphere(0.5);
	RID ghost = space.body(PS3DE::BODY_MODE_RIGID, sphere, Vector3(-2, 0, 0));
	RID target = space.body(PS3DE::BODY_MODE_RIGID, sphere);
	space.server->body_set_collision_layer(ghost, 1);
	space.server->body_set_collision_mask(ghost, 0);
	space.server->body_set_collision_layer(target, 2);
	space.server->body_set_collision_mask(target, 1);
	space.set_velocity(ghost, Vector3(4, 0, 0));
	space.step(60);

	// The target is pushed, while the other body keeps moving as if nothing happened.
	CHECK(space.velocity(ghost).x == doctest::Approx(4.0).epsilon(0.001));
	CHECK(space.velocity(target).x > 3.9);
	CHECK(space.transform(target).origin.x > 1.0);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Continuous collision detection prevents tunneling") {
	TestSpace space{ Vector3() };
	space.body(PS3DE::BODY_MODE_STATIC, space.box(Vector3(0.02, 2, 2)));
	RID sphere = space.sphere(0.05);
	RID bullet = space.body(PS3DE::BODY_MODE_RIGID, sphere, Vector3(-3.1, 0, 0));
	RID ccd_bullet = space.body(PS3DE::BODY_MODE_RIGID, sphere, Vector3(-3.1, 1, 0));
	space.server->body_set_enable_continuous_collision_detection(ccd_bullet, true);
	space.set_velocity(bullet, Vector3(120, 0, 0));
	space.set_velocity(ccd_bullet, Vector3(120, 0, 0));
	space.step(10);
	CHECK(space.transform(bullet).origin.x > 1.0);
	CHECK(space.transform(ccd_bullet).origin.x < 0.0);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Impulses are applied at an offset from the body") {
	TestSpace space{ Vector3() };
	RID body = space.body(PS3DE::BODY_MODE_RIGID, space.sphere(0.5), Vector3(100, 0, 0));

	// The inertia of a sphere is 2/5 * m * r^2 = 0.1.
	space.server->body_apply_impulse(body, Vector3(0, 0, -0.1), Vector3(0.5, 0, 0));
	CHECK(space.velocity(body).is_equal_approx(Vector3(0, 0, -0.1)));
	CHECK(space.angular_velocity(body).is_equal_approx(Vector3(0, 0.5, 0)));

	// Setting the velocity of an axis keeps the rest of the velocity.
	space.set_velocity(body, Vector3(1, 2, 3));
	space.server->body_set_axis_velocity(body, Vector3(0, 5, 0));
	CHECK(space.velocity(body).is_equal_approx(Vector3(1, 5, 3)));
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Mass properties follow the shapes and the custom values") {
	TestSpace space{ Vector3() };
	RID body = space.body(PS3DE::BODY_MODE_RIGID, space.round_shape(space.server->cylinder_shape_create(), 0.5, 2.0));
	space.server->body_set_param(body, PS3DE::BODY_PARAM_MASS, 2.0);
	PhysicsDirectBodyState3D *state = space.server->body_get_direct_state(body);
	CHECK(state->get_inverse_mass() == doctest::Approx(0.5));

	// A cylinder has m * r^2 / 2 around its axis and m * (3 * r^2 + h^2) / 12 around the others. The
	// shape is a prism, so it has slightly less.
	const Basis inverse_inertia = state->get_inverse_inertia_tensor();
	CHECK(1.0 / inverse_inertia[1][1] == doctest::Approx(0.25).epsilon(0.03));
	CHECK(1.0 / inverse_inertia[0][0] == doctest::Approx(0.7917).epsilon(0.03));

	space.server->body_set_param(body, PS3DE::BODY_PARAM_INERTIA, Vector3(3, 4, 5));
	CHECK(state->get_inverse_inertia().is_equal_approx(Vector3(1.0 / 3.0, 0.25, 0.2)));

	space.server->body_set_param(body, PS3DE::BODY_PARAM_CENTER_OF_MASS, Vector3(1, 0, 0));
	space.server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(Vector3(0, 0, 1), Math::PI * 0.5), Vector3(10, 20, 30)));
	CHECK(state->get_center_of_mass_local().is_equal_approx(Vector3(1, 0, 0)));
	CHECK(state->get_center_of_mass().is_equal_approx(Vector3(0, 1, 0)));

	space.server->body_reset_mass_properties(body);
	CHECK(state->get_center_of_mass_local().length() < 0.0001);
	CHECK(1.0 / state->get_inverse_inertia_tensor()[0][0] == doctest::Approx(0.25).epsilon(0.03));
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Kinematic bodies push others after being queried") {
	TestSpace space{ Vector3() };
	RID box = space.box(Vector3(0.5, 0.5, 0.5));
	RID pusher = space.body(PS3DE::BODY_MODE_KINEMATIC, box, Vector3(-1.1, 0, 0));
	RID body = space.body(PS3DE::BODY_MODE_RIGID, box);
	PhysicsDirectSpaceState3D *state = space.server->space_get_direct_state(space.space);
	for (int i = 1; i <= 30; i++) {
		const Vector3 position(-1.1 + i * 0.05, 0, 0);
		space.server->body_set_state(pusher, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), position));
		// The query sees the new transform before it is simulated.
		PS3DT::PointParameters parameters;
		parameters.position = position + Vector3(-0.49, 0, 0);
		PS3DT::ShapeResult result;
		REQUIRE(state->intersect_point(parameters, &result, 1) == 1);
		CHECK(result.rid == pusher);
		space.step();
		CHECK(space.velocity(pusher).x == doctest::Approx(3.0).epsilon(0.001));
	}
	CHECK(space.transform(body).origin.x > 1.35);
	CHECK(space.velocity(body).x > 2.9);

	space.step();
	CHECK(space.velocity(pusher) == Vector3());
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Constant velocities of static bodies move what is on them") {
	TestSpace space;
	RID floor = space.body(PS3DE::BODY_MODE_STATIC, space.box(Vector3(50, 0.5, 50)), Vector3(0, -0.5, 0));
	// Creating the boxes in both orders covers both orders of the bodies in the contact pairs.
	RID box = space.body(PS3DE::BODY_MODE_RIGID, space.box(Vector3(0.5, 0.5, 0.5)), Vector3(0, 0.5, 0));
	RID kinematic_floor = space.body(PS3DE::BODY_MODE_KINEMATIC, space.box(Vector3(50, 0.5, 50)), Vector3(0, 99.5, 0));
	RID other_box = space.body(PS3DE::BODY_MODE_RIGID, space.box(Vector3(0.5, 0.5, 0.5)), Vector3(0, 100.5, 0));
	space.set_velocity(floor, Vector3(2, 0, 0));
	space.set_velocity(kinematic_floor, Vector3(2, 0, 0));
	space.step(120);
	CHECK(space.velocity(box).x == doctest::Approx(2.0).epsilon(0.05));
	CHECK(space.velocity(other_box).x == doctest::Approx(2.0).epsilon(0.05));
	CHECK(space.transform(floor).origin.x == 0.0);
	CHECK(space.velocity(floor).is_equal_approx(Vector3(2, 0, 0)));
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Resting bodies fall asleep and stop being synchronized") {
	TestSpace space;
	space.body(PS3DE::BODY_MODE_STATIC, space.box(Vector3(5, 0.5, 5)), Vector3(0, -0.5, 0));
	RID body = space.body(PS3DE::BODY_MODE_RIGID, space.box(Vector3(0.5, 0.5, 0.5)), Vector3(0, 0.5, 0));
	// A gravity that differs from the one of the space must not keep the body awake.
	space.server->body_set_param(body, PS3DE::BODY_PARAM_GRAVITY_SCALE, 0.5);
	space.server->body_set_state_sync_callback(body, callable_mp_static(&count_state_sync));

	state_sync_count = 0;
	space.step(10);
	CHECK(state_sync_count == 10);
	space.step(290);
	CHECK(bool(space.server->body_get_state(body, PS3DE::BODY_STATE_SLEEPING)));
	CHECK(space.server->get_process_info(PS3DE::INFO_ACTIVE_OBJECTS) == 0);
	state_sync_count = 0;
	space.step(10);
	CHECK(state_sync_count == 0);

	// A change of the environment wakes it up again.
	space.server->area_set_param(space.space, PS3DE::AREA_PARAM_GRAVITY_VECTOR, Vector3(0, 1, 0));
	space.step(10);
	CHECK(state_sync_count > 0);
	CHECK(space.velocity(body).y > 0.1);
	space.server->body_set_state_sync_callback(body, Callable());
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Bounce of both bodies adds up") {
	// TGS restitution is only fully applied with enough substeps; the default of 8 loses about 40% of the rebound at 6 m/s.
	const int old_pos_iters = PhysXProjectSettings::solver_position_iterations;
	PhysXProjectSettings::solver_position_iterations = 16;
	TestSpace space;
	RID floor = space.body(PS3DE::BODY_MODE_STATIC, space.box(Vector3(5, 0.5, 5)), Vector3(0, -0.5, 0));
	RID body = space.body(PS3DE::BODY_MODE_RIGID, space.sphere(0.5), Vector3(0, 2.5, 0));
	space.server->body_set_param(floor, PS3DE::BODY_PARAM_BOUNCE, 0.5);
	space.server->body_set_param(body, PS3DE::BODY_PARAM_BOUNCE, 0.5);
	real_t highest = 0.0;
	for (int i = 0; i < 90; i++) {
		space.step();
		if (i > 45) {
			highest = MAX(highest, space.transform(body).origin.y);
		}
	}
	CHECK(highest > 2.0);

	// An absorbent material, which has a negative bounce, cancels the bounce of the other one.
	space.server->body_set_param(floor, PS3DE::BODY_PARAM_BOUNCE, -0.5);
	space.step(300);
	CHECK(space.transform(body).origin.y < 0.55);
	PhysXProjectSettings::solver_position_iterations = old_pos_iters;
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Hinge joints use the angles of the other backends") {
	TestSpace space{ Vector3() };
	RID box = space.box(Vector3(0.5, 0.5, 0.5));
	RID body_a = space.body(PS3DE::BODY_MODE_STATIC, box);
	RID body_b = space.body(PS3DE::BODY_MODE_RIGID, box);
	RID joint = space.server->joint_create();
	space.objects.push_back(joint);
	space.server->joint_make_hinge(joint, body_a, Transform3D(), body_b, Transform3D());
	space.server->joint_disable_collisions_between_bodies(joint, true);
	space.server->hinge_joint_set_flag(joint, PS3DE::HINGE_JOINT_FLAG_ENABLE_MOTOR, true);
	space.server->hinge_joint_set_param(joint, PS3DE::HINGE_JOINT_MOTOR_TARGET_VELOCITY, 2.0);
	space.server->hinge_joint_set_param(joint, PS3DE::HINGE_JOINT_MOTOR_MAX_IMPULSE, 100.0);
	space.step(30);

	// Body B turns clockwise around the Z axis of the joint.
	CHECK(space.angular_velocity(body_b).z == doctest::Approx(-2.0).epsilon(0.01));

	space.server->hinge_joint_set_flag(joint, PS3DE::HINGE_JOINT_FLAG_USE_LIMIT, true);
	space.server->hinge_joint_set_param(joint, PS3DE::HINGE_JOINT_LIMIT_LOWER, -0.5);
	space.server->hinge_joint_set_param(joint, PS3DE::HINGE_JOINT_LIMIT_UPPER, 1.25);
	space.step(120);
	CHECK(space.transform(body_b).basis.get_euler().z == doctest::Approx(-1.25).epsilon(0.05));

	space.server->hinge_joint_set_param(joint, PS3DE::HINGE_JOINT_MOTOR_TARGET_VELOCITY, -2.0);
	space.step(120);
	CHECK(space.transform(body_b).basis.get_euler().z == doctest::Approx(0.5).epsilon(0.05));
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] 6DOF joints use the angles of the other backends") {
	for (int axis = 0; axis < 3; axis++) {
		TestSpace space{ Vector3() };
		RID box = space.box(Vector3(0.5, 0.5, 0.5));
		RID body_a = space.body(PS3DE::BODY_MODE_STATIC, box);
		RID body_b = space.body(PS3DE::BODY_MODE_RIGID, box);
		RID joint = space.server->joint_create();
		space.objects.push_back(joint);
		space.server->joint_make_generic_6dof(joint, body_a, Transform3D(), body_b, Transform3D());
		space.server->joint_disable_collisions_between_bodies(joint, true);
		for (int i = 0; i < 3; i++) {
			space.server->generic_6dof_joint_set_flag(joint, Vector3::Axis(i), PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT, true);
			space.server->generic_6dof_joint_set_flag(joint, Vector3::Axis(i), PS3DE::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT, true);
		}
		const Vector3::Axis joint_axis = Vector3::Axis(axis);
		space.server->generic_6dof_joint_set_param(joint, joint_axis, PS3DE::G6DOF_JOINT_ANGULAR_LOWER_LIMIT, -0.4);
		space.server->generic_6dof_joint_set_param(joint, joint_axis, PS3DE::G6DOF_JOINT_ANGULAR_UPPER_LIMIT, 0.8);
		space.server->generic_6dof_joint_set_flag(joint, joint_axis, PS3DE::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_MOTOR, true);
		space.server->generic_6dof_joint_set_param(joint, joint_axis, PS3DE::G6DOF_JOINT_ANGULAR_MOTOR_FORCE_LIMIT, 50.0);

		space.server->generic_6dof_joint_set_param(joint, joint_axis, PS3DE::G6DOF_JOINT_ANGULAR_MOTOR_TARGET_VELOCITY, 1.0);
		space.step(10);
		CHECK(space.angular_velocity(body_b)[axis] == doctest::Approx(-1.0).epsilon(0.05));
		space.step(120);
		CHECK(space.transform(body_b).basis.get_euler()[axis] == doctest::Approx(-0.8).epsilon(0.05));

		space.server->generic_6dof_joint_set_param(joint, joint_axis, PS3DE::G6DOF_JOINT_ANGULAR_MOTOR_TARGET_VELOCITY, -1.0);
		space.step(180);
		CHECK(space.transform(body_b).basis.get_euler()[axis] == doctest::Approx(0.4).epsilon(0.05));

		// A spring pulls towards its equilibrium angle, which has the same sign as the limits.
		space.server->generic_6dof_joint_set_flag(joint, joint_axis, PS3DE::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_MOTOR, false);
		space.server->generic_6dof_joint_set_flag(joint, joint_axis, PS3DE::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_SPRING, true);
		space.server->generic_6dof_joint_set_param(joint, joint_axis, PS3DE::G6DOF_JOINT_ANGULAR_SPRING_STIFFNESS, 100.0);
		space.server->generic_6dof_joint_set_param(joint, joint_axis, PS3DE::G6DOF_JOINT_ANGULAR_SPRING_DAMPING, 10.0);
		space.server->generic_6dof_joint_set_param(joint, joint_axis, PS3DE::G6DOF_JOINT_ANGULAR_SPRING_EQUILIBRIUM_POINT, 0.3);
		space.step(120);
		CHECK(space.transform(body_b).basis.get_euler()[axis] == doctest::Approx(-0.3).epsilon(0.05));
	}
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] 6DOF joints move body B along the axes of the joint") {
	TestSpace space{ Vector3() };
	RID box = space.box(Vector3(0.5, 0.5, 0.5));
	RID body_a = space.body(PS3DE::BODY_MODE_STATIC, box);
	RID body_b = space.body(PS3DE::BODY_MODE_RIGID, box);
	RID joint = space.server->joint_create();
	space.objects.push_back(joint);
	space.server->joint_make_generic_6dof(joint, body_a, Transform3D(), body_b, Transform3D());
	space.server->joint_disable_collisions_between_bodies(joint, true);
	for (int i = 0; i < 3; i++) {
		space.server->generic_6dof_joint_set_flag(joint, Vector3::Axis(i), PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_LIMIT, true);
		space.server->generic_6dof_joint_set_flag(joint, Vector3::Axis(i), PS3DE::G6DOF_JOINT_FLAG_ENABLE_ANGULAR_LIMIT, true);
	}
	space.server->generic_6dof_joint_set_param(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_LINEAR_LOWER_LIMIT, -1.0);
	space.server->generic_6dof_joint_set_param(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_LINEAR_UPPER_LIMIT, 2.0);
	space.server->generic_6dof_joint_set_flag(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_MOTOR, true);
	space.server->generic_6dof_joint_set_param(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_LINEAR_MOTOR_FORCE_LIMIT, 100.0);
	space.server->generic_6dof_joint_set_param(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_LINEAR_MOTOR_TARGET_VELOCITY, 2.0);
	space.step(30);
	CHECK(space.velocity(body_b).x == doctest::Approx(2.0).epsilon(0.02));
	space.step(90);
	CHECK(space.transform(body_b).origin.is_equal_approx(Vector3(2, 0, 0)));

	space.server->generic_6dof_joint_set_flag(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_MOTOR, false);
	space.server->generic_6dof_joint_set_flag(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_FLAG_ENABLE_LINEAR_SPRING, true);
	space.server->generic_6dof_joint_set_param(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_LINEAR_SPRING_STIFFNESS, 100.0);
	space.server->generic_6dof_joint_set_param(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_LINEAR_SPRING_DAMPING, 20.0);
	space.server->generic_6dof_joint_set_param(joint, Vector3::AXIS_X, PS3DE::G6DOF_JOINT_LINEAR_SPRING_EQUILIBRIUM_POINT, -0.5);
	space.step(180);
	CHECK(space.transform(body_b).origin.x == doctest::Approx(-0.5).epsilon(0.01));
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Heightmaps are centered and can have holes") {
	TestSpace space;
	Dictionary data;
	data["width"] = 5;
	data["depth"] = 3;
	data["min_height"] = 1.0;
	data["max_height"] = 2.0;
	PackedFloat32Array heights;
	for (int z = 0; z < 3; z++) {
		for (int x = 0; x < 5; x++) {
			heights.push_back(x == 4 ? 2.0 : 1.0);
		}
	}
	heights.set(0, NAN);
	data["heights"] = heights;
	space.body(PS3DE::BODY_MODE_STATIC, space.shape(space.server->heightmap_shape_create(), data));

	PhysicsDirectSpaceState3D *state = space.server->space_get_direct_state(space.space);
	auto height_at = [&](real_t p_x, real_t p_z) -> real_t {
		PS3DT::RayParameters parameters;
		parameters.from = Vector3(p_x, 10, p_z);
		parameters.to = Vector3(p_x, -10, p_z);
		PS3DT::RayResult result;
		return state->intersect_ray(parameters, result) ? result.position.y : -100.0;
	};
	// The surface covers -2 to 2 along X and -1 to 1 along Z.
	CHECK(height_at(0.0, 0.0) == doctest::Approx(1.0).epsilon(0.001));
	CHECK(height_at(1.95, 0.9) == doctest::Approx(1.95).epsilon(0.001));
	CHECK(height_at(1.5, -0.9) == doctest::Approx(1.5).epsilon(0.001));
	CHECK(height_at(-1.9, 0.9) == doctest::Approx(1.0).epsilon(0.001));
	CHECK(height_at(2.1, 0.0) == -100.0);
	CHECK(height_at(0.0, 1.1) == -100.0);
	// Only the triangle that uses the missing sample is a hole.
	CHECK(height_at(-1.8, -0.8) == -100.0);
	CHECK(height_at(-1.2, -0.2) == doctest::Approx(1.0).epsilon(0.001));
}

// A soft body made of a square grid of vertices in the XZ plane. Vertex `x + z * (p_cells + 1)` is at
// column `x` and row `z`.
static RID create_cloth(TestSpace &p_space, RID &r_mesh, int p_cells, real_t p_size, const Vector3 &p_position) {
	PackedVector3Array vertices;
	PackedInt32Array indices;
	const int row = p_cells + 1;
	for (int z = 0; z < row; z++) {
		for (int x = 0; x < row; x++) {
			vertices.push_back(Vector3((real_t)x / p_cells - 0.5, 0, (real_t)z / p_cells - 0.5) * p_size);
			if (x < p_cells && z < p_cells) {
				const int i = x + z * row;
				indices.append_array(PackedInt32Array({ i, i + 1, i + row, i + 1, i + row + 1, i + row }));
			}
		}
	}
	Array arrays;
	arrays.resize(RSE::ARRAY_MAX);
	arrays[RSE::ARRAY_VERTEX] = vertices;
	arrays[RSE::ARRAY_INDEX] = indices;
	r_mesh = RenderingServer::get_singleton()->mesh_create();
	RenderingServer::get_singleton()->mesh_add_surface_from_arrays(r_mesh, RSE::PRIMITIVE_TRIANGLES, arrays);

	RID cloth = p_space.server->soft_body_create();
	p_space.objects.push_back(cloth);
	p_space.server->soft_body_set_mesh(cloth, r_mesh);
	p_space.server->soft_body_set_transform(cloth, Transform3D(Basis(), p_position));
	p_space.server->soft_body_set_space(cloth, p_space.space);
	return cloth;
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Soft bodies fall and drape over other bodies") {
	TestSpace space;
	space.body(PS3DE::BODY_MODE_STATIC, space.floor_mesh(5));
	space.body(PS3DE::BODY_MODE_STATIC, space.sphere(0.5), Vector3(0, 0.5, 0));
	RID mesh;
	RID cloth = create_cloth(space, mesh, 16, 3.0, Vector3(0, 2, 0));
	CHECK(space.server->soft_body_get_bounds(cloth).is_equal_approx(AABB(Vector3(-1.5, 2, -1.5), Vector3(3, 0, 3))));
	CHECK(space.server->soft_body_get_point_global_position(cloth, 0).is_equal_approx(Vector3(-1.5, 2, -1.5)));

	space.step(10);
	// Free fall for 10 steps of 1/60 s.
	CHECK(space.server->soft_body_get_point_global_position(cloth, 0).y == doctest::Approx(1.85).epsilon(0.02));

	space.step(400);
	const AABB bounds = space.server->soft_body_get_bounds(cloth);
	// The center lies on top of the sphere, and the border hangs down to the floor.
	CHECK(bounds.get_end().y > 0.95);
	CHECK(bounds.get_end().y < 1.15);
	CHECK(bounds.position.y > -0.01);
	CHECK(bounds.position.y < 0.3);
	CHECK(space.server->soft_body_get_point_global_position(cloth, 8 + 8 * 17).y > 0.95);

	// It can be hit by rays.
	PhysicsDirectSpaceState3D *state = space.server->space_get_direct_state(space.space);
	PS3DT::RayParameters parameters;
	parameters.from = Vector3(0.05, 5, 0.03);
	parameters.to = Vector3(0.05, -5, 0.03);
	PS3DT::RayResult result;
	REQUIRE(state->intersect_ray(parameters, result));
	CHECK(result.rid == cloth);
	CHECK(result.normal.y > 0.9);
	parameters.exclude.insert(cloth);
	REQUIRE(state->intersect_ray(parameters, result));
	CHECK(result.rid != cloth);
	RenderingServer::get_singleton()->free_rid(mesh);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Pinned soft bodies carry rigid bodies") {
	TestSpace space;
	RID mesh;
	RID cloth = create_cloth(space, mesh, 12, 3.0, Vector3(0, 2, 0));
	space.server->soft_body_set_simulation_precision(cloth, 20);
	space.server->soft_body_set_linear_stiffness(cloth, 1.0);
	for (int i = 0; i < 13; i++) {
		for (const int vertex : { i, i * 13, i + 12 * 13, i * 13 + 12 }) {
			space.server->soft_body_pin_point(cloth, vertex, true);
		}
	}
	CHECK(space.server->soft_body_is_point_pinned(cloth, 0));
	CHECK_FALSE(space.server->soft_body_is_point_pinned(cloth, 14));
	RID box = space.body(PS3DE::BODY_MODE_RIGID, space.box(Vector3(0.4, 0.4, 0.4)), Vector3(0, 3, 0));
	// This one is not affected by the layer of the cloth, and the cloth is not affected by it either.
	RID ghost = space.body(PS3DE::BODY_MODE_RIGID, space.box(Vector3(0.4, 0.4, 0.4)), Vector3(0.1, 5, 0));
	space.server->body_set_collision_mask(ghost, 0);
	space.server->body_set_collision_layer(ghost, 0);

	space.step(300);
	CHECK(space.server->soft_body_get_point_global_position(cloth, 0).is_equal_approx(Vector3(-1.5, 2, -1.5)));
	const real_t box_height = space.transform(box).origin.y;
	CHECK(box_height > 1.5);
	CHECK(box_height < 2.5);
	CHECK(space.velocity(box).length() < 0.3);
	CHECK(space.transform(ghost).origin.y < -20.0);

	// Without the pins, both fall.
	space.server->soft_body_remove_all_pinned_points(cloth);
	space.step(60);
	CHECK(space.transform(box).origin.y < box_height - 2.0);
	RenderingServer::get_singleton()->free_rid(mesh);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Forces, impulses and wind move soft bodies") {
	TestSpace space{ Vector3() };
	RID mesh;
	RID cloth = create_cloth(space, mesh, 4, 1.0, Vector3());
	space.server->soft_body_set_damping_coefficient(cloth, 0.0);
	space.server->soft_body_set_total_mass(cloth, 2.0);
	space.server->soft_body_apply_central_impulse(cloth, Vector3(4, 0, 0));
	space.step(60);
	CHECK(space.server->soft_body_get_bounds(cloth).get_center().x == doctest::Approx(2.0).epsilon(0.001));

	// The impulse of a force of 6 for one step is 0.1.
	space.server->soft_body_apply_central_impulse(cloth, Vector3(-4, 0, 0));
	space.server->soft_body_apply_central_force(cloth, Vector3(0, 0, 6));
	space.step(60);
	CHECK(space.server->soft_body_get_bounds(cloth).get_center().is_equal_approx(Vector3(2, 0, 0.05)));

	RID area = space.server->area_create();
	space.objects.push_back(area);
	space.server->area_add_shape(area, space.box(Vector3(10, 10, 10)));
	space.server->area_set_space(area, space.space);
	space.server->area_set_param(area, PS3DE::AREA_PARAM_WIND_FORCE_MAGNITUDE, 5.0);
	space.server->area_set_param(area, PS3DE::AREA_PARAM_WIND_DIRECTION, Vector3(0, 1, 0));
	CHECK(real_t(space.server->area_get_param(area, PS3DE::AREA_PARAM_WIND_FORCE_MAGNITUDE)) == real_t(5.0));
	space.step(30);
	CHECK(space.server->soft_body_get_bounds(cloth).get_center().y > 0.1);
	RenderingServer::get_singleton()->free_rid(mesh);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Joints attach to the world and survive changes of their bodies") {
	TestSpace space;
	RID box = space.box(Vector3(0.25, 0.25, 0.25));
	RID body = space.body(PS3DE::BODY_MODE_RIGID, box, Vector3(0, -1, 0));
	RID joint = space.server->joint_create();
	space.objects.push_back(joint);
	space.server->joint_make_pin(joint, body, Vector3(0, 1, 0), RID(), Vector3());
	space.set_velocity(body, Vector3(1, 0, 0));
	space.step(60);
	CHECK(space.transform(body).xform(Vector3(0, 1, 0)).length() < 0.02);

	// The other body of a joint can be the missing one as well.
	space.server->joint_make_pin(joint, RID(), Vector3(0, 5, 0), body, Vector3(0, 1, 0));
	space.server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(0, 4, 0)));
	space.step(60);
	CHECK(space.transform(body).xform(Vector3(0, 1, 0)).distance_to(Vector3(0, 5, 0)) < 0.02);

	// The joint is kept when the body is replaced by one of another mode and back.
	space.server->body_set_mode(body, PS3DE::BODY_MODE_STATIC);
	space.step();
	space.server->body_set_mode(body, PS3DE::BODY_MODE_RIGID);
	space.step(60);
	CHECK(space.transform(body).xform(Vector3(0, 1, 0)).distance_to(Vector3(0, 5, 0)) < 0.02);

	// It must not hold on to the world when one of its two bodies is freed.
	RID anchor = space.server->body_create();
	space.server->body_set_mode(anchor, PS3DE::BODY_MODE_STATIC);
	space.server->body_set_space(anchor, space.space);
	space.server->joint_make_pin(joint, anchor, Vector3(0, 5, 0), body, Vector3(0, 1, 0));
	space.step(30);
	CHECK(space.transform(body).origin.y > 3.5);
	space.server->free_rid(anchor);
	space.step(60);
	CHECK(space.transform(body).origin.y < 1.0);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Closed soft bodies are inflated by pressure and stay above the floor") {
	Ref<SphereMesh> sphere;
	sphere.instantiate();
	sphere->set_radial_segments(24);
	sphere->set_rings(12);
	// The large floor has its center far away from the contacts.
	real_t heights[2] = {};
	const real_t pressures[2] = { 0.0, 100.0 };
	for (int i = 0; i < 2; i++) {
		TestSpace space;
		space.body(PS3DE::BODY_MODE_STATIC, space.box(Vector3(50, 0.5, 50)), Vector3(40, -0.5, 0));
		RID ball = space.server->soft_body_create();
		space.objects.push_back(ball);
		space.server->soft_body_set_mesh(ball, sphere->get_rid());
		space.server->soft_body_set_transform(ball, Transform3D(Basis(), Vector3(0, 3, 0)));
		space.server->soft_body_set_pressure_coefficient(ball, pressures[i]);
		space.server->soft_body_set_space(ball, space.space);
		real_t lowest = 10.0;
		for (int j = 0; j < 600; j++) {
			space.step();
			lowest = MIN(lowest, space.server->soft_body_get_bounds(ball).position.y);
		}
		CHECK(lowest > -0.005);
		heights[i] = space.server->soft_body_get_bounds(ball).size.y;
	}
	// Only the pressure keeps the ball in shape.
	CHECK(heights[0] < 0.6);
	CHECK(heights[1] > 0.8);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Angular and time-before-sleep space parameters reach PhysX") {
	// Zero gravity, so only the thresholds decide when the bodies sleep. PhysX sums up the motion of
	// the whole sleep window into one energy value, so a body that keeps travelling never sleeps; a
	// body that only spins slowly is the case in which the angular threshold decides.
	{
		TestSpace space{ Vector3() };
		RID body = space.body(PS3DE::BODY_MODE_RIGID, space.sphere(0.5));
		space.server->body_set_state(body, PS3DE::BODY_STATE_ANGULAR_VELOCITY, Vector3(0, 1, 0));
		// Godot has a linear and an angular velocity threshold, PhysX a single energy per mass: the
		// larger of the two speeds is the one that decides whether the body may sleep.
		space.server->space_set_param(space.space, PS3DE::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD, 6.0);
		CHECK(space.server->space_get_param(space.space, PS3DE::SPACE_PARAM_BODY_ANGULAR_VELOCITY_SLEEP_THRESHOLD) == real_t(6.0));
		space.step(120);
		CHECK(bool(space.server->body_get_state(body, PS3DE::BODY_STATE_SLEEPING)));
	}
	{
		// The same spin with the default thresholds must stay awake.
		TestSpace space{ Vector3() };
		RID body = space.body(PS3DE::BODY_MODE_RIGID, space.sphere(0.5));
		space.server->body_set_state(body, PS3DE::BODY_STATE_ANGULAR_VELOCITY, Vector3(0, 1, 0));
		space.step(120);
		CHECK_FALSE(bool(space.server->body_get_state(body, PS3DE::BODY_STATE_SLEEPING)));
	}
	{
		// A long time before sleep keeps a motionless body awake for that long.
		TestSpace space{ Vector3() };
		RID body = space.body(PS3DE::BODY_MODE_RIGID, space.sphere(0.5));
		space.server->space_set_param(space.space, PS3DE::SPACE_PARAM_BODY_TIME_TO_SLEEP, 5.0);
		CHECK(space.server->space_get_param(space.space, PS3DE::SPACE_PARAM_BODY_TIME_TO_SLEEP) == real_t(5.0));
		space.step(120);
		CHECK_FALSE(bool(space.server->body_get_state(body, PS3DE::BODY_STATE_SLEEPING)));
		// ... and it sleeps once that time has passed.
		space.step(190);
		CHECK(bool(space.server->body_get_state(body, PS3DE::BODY_STATE_SLEEPING)));
	}
	{
		// ... and a short one lets it sleep well within the same amount of simulated time.
		TestSpace space{ Vector3() };
		RID body = space.body(PS3DE::BODY_MODE_RIGID, space.sphere(0.5));
		space.server->space_set_param(space.space, PS3DE::SPACE_PARAM_BODY_TIME_TO_SLEEP, 0.05);
		space.step(120);
		CHECK(bool(space.server->body_get_state(body, PS3DE::BODY_STATE_SLEEPING)));
	}
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] New spaces use the project settings") {
	ProjectSettings *settings = ProjectSettings::get_singleton();
	const Variant old_iterations = settings->get_setting("physics/3d/solver/solver_iterations");
	const Variant old_threshold = settings->get_setting("physics/3d/sleep_threshold_linear");
	settings->set_setting("physics/3d/solver/solver_iterations", 24);
	settings->set_setting("physics/3d/sleep_threshold_linear", 0.5);
	{
		TestSpace space{ Vector3() };
		CHECK(space.server->space_get_param(space.space, PS3DE::SPACE_PARAM_SOLVER_ITERATIONS) == real_t(24));
		RID slow = space.body(PS3DE::BODY_MODE_RIGID, space.sphere(0.5));
		RID fast = space.body(PS3DE::BODY_MODE_RIGID, space.sphere(0.5), Vector3(0, 5, 0));
		space.set_velocity(slow, Vector3(0.01, 0, 0));
		space.set_velocity(fast, Vector3(0.55, 0, 0));
		space.step(120);
		CHECK(bool(space.server->body_get_state(slow, PS3DE::BODY_STATE_SLEEPING)));
		CHECK_FALSE(bool(space.server->body_get_state(fast, PS3DE::BODY_STATE_SLEEPING)));
	}
	settings->set_setting("physics/3d/solver/solver_iterations", old_iterations);
	settings->set_setting("physics/3d/sleep_threshold_linear", old_threshold);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] GPU dynamics request falls back to CPU dynamics") {
	// This build has no CUDA context, so the request must not break scene creation: bodies still simulate.
	ProjectSettings *settings = ProjectSettings::get_singleton();
	const Variant old_gpu = settings->get_setting("physics/physx_3d/enable_gpu_dynamics");
	settings->set_setting("physics/physx_3d/enable_gpu_dynamics", true);
	{
		// Default gravity (-10 on Y): after 30 steps the sphere must have fallen clearly below its start height.
		TestSpace space;
		RID falling = space.body(PS3DE::BODY_MODE_RIGID, space.sphere(0.5), Vector3(0, 10, 0));
		space.step(30);
		Transform3D transform = space.server->body_get_state(falling, PS3DE::BODY_STATE_TRANSFORM);
		CHECK(transform.origin.y < 9.5);
	}
	settings->set_setting("physics/physx_3d/enable_gpu_dynamics", old_gpu);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] A joint never rebinds to a body that recycles a freed RID") {
	TestSpace space;
	RID box = space.box(Vector3(0.25, 0.25, 0.25));
	RID body = space.body(PS3DE::BODY_MODE_RIGID, box, Vector3(0, 4, 0));
	// Falling has to be observable below, and a joint release does not wake a sleeping body.
	space.server->body_set_state(body, PS3DE::BODY_STATE_CAN_SLEEP, false);
	// Created outside TestSpace::body() because the test frees it itself. The anchor sits at the
	// world pin point, so its local offset is the origin; the body hangs from its top face.
	RID anchor = space.server->body_create();
	space.server->body_set_mode(anchor, PS3DE::BODY_MODE_STATIC);
	space.server->body_set_state(anchor, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(0, 5, 0)));
	space.server->body_set_space(anchor, space.space);
	RID joint = space.server->joint_create();
	space.objects.push_back(joint);
	space.server->joint_make_pin(joint, anchor, Vector3(), body, Vector3(0, 1, 0));
	space.step(30);
	CHECK(space.transform(body).origin.y > 3.5);

	// Freeing one body has to detach the joint for good: the RID of the freed body is handed out
	// again by the owner, and a joint that only kept the RID would silently grab the new body.
	space.server->free_rid(anchor);
	RID replacement = space.body(PS3DE::BODY_MODE_STATIC, RID(), Vector3(0, 5, 0));
	space.step(90);
	CHECK(space.transform(body).origin.y < 1.0);

	// Reconfiguring the joint works again with the replacement body.
	space.server->joint_make_pin(joint, replacement, Vector3(), body, Vector3(0, 1, 0));
	space.server->body_set_state(body, PS3DE::BODY_STATE_TRANSFORM, Transform3D(Basis(), Vector3(0, 4, 0)));
	space.step(30);
	CHECK(space.transform(body).origin.y > 3.5);
}

TEST_CASE("[SceneTree][PhysicsServer3D][PhysX] Process info reports the counters of the last completed step") {
	TestSpace space;
	RID box = space.box(Vector3(0.25, 0.25, 0.25));
	RID first = space.body(PS3DE::BODY_MODE_RIGID, box, Vector3(0, 2, 0));
	RID second = space.body(PS3DE::BODY_MODE_RIGID, box, Vector3(0, 6, 0));
	(void)first;
	(void)second;
	space.step();
	// The counters are cached while the space is stepped, so reading them never walks the scene
	// graph from the main thread (which would race the physics thread when it runs separately).
	CHECK(space.server->get_process_info(PS3DE::INFO_ACTIVE_OBJECTS) >= 2);
	CHECK(space.server->get_process_info(PS3DE::INFO_COLLISION_PAIRS) >= 0);
}

} // namespace TestPhysxPhysicsServer3D

#endif // PHYSICS_3D_DISABLED
