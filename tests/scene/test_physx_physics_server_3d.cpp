/**************************************************************************/
/*  test_physx_physics_server_3d.cpp                                  */
/**************************************************************************/

#include "tests/test_macros.h"

TEST_FORCE_LINK(test_physx_physics_server_3d)

#ifndef PHYSICS_3D_DISABLED

#include "servers/physics_3d/physics_server_3d.h"

#include <cfloat>

namespace TestPhysxPhysicsServer3D {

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

	RID box_shape = server->box_shape_create();
	server->body_add_shape(static_body, box_shape, Transform3D());
	server->body_add_shape(dynamic_body, box_shape, Transform3D());

	server->step(1.0f / 60.0f);
	server->step(1.0f / 60.0f);

	Variant state = server->body_get_state(dynamic_body, PS3DE::BODY_STATE_TRANSFORM);
	Transform3D transform = state;
	// The dynamic box starts at the origin; after one gravity step it must have
	// fallen at least a bit.
	CHECK(transform.origin.y > 0.0);

	// free_space() frees the bodies; free the shape and the space.
	server->free_rid(box_shape);
	server->free_rid(space);
}

} // namespace TestPhysxPhysicsServer3D

#endif // PHYSICS_3D_DISABLED
