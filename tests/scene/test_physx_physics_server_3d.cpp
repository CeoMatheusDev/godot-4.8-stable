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

#include "core/object/callable_mp.h"
#include "core/os/thread.h"
#include "servers/physics_3d/physics_server_3d.h"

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
	CHECK(Math::is_equal_approx(state->get_total_gravity().y, real_t(2.5)));
	CHECK(Math::is_equal_approx(state->get_total_linear_damp(), real_t(0.6)));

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
	CHECK(Math::is_equal_approx(state->get_total_gravity().x, real_t(-4.0)));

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
	CHECK(count == 2);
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
	CHECK(count == 2 * body_count);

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
	REQUIRE(count == 2);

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

} // namespace TestPhysxPhysicsServer3D

#endif // PHYSICS_3D_DISABLED
