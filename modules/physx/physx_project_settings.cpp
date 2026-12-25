/**************************************************************************/
/*  physx_project_settings.cpp                                            */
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

#include "physx_project_settings.h"

#include "core/config/project_settings.h"
#include "core/object/callable_mp.h"

void PhysXProjectSettings::register_settings() {
	GLOBAL_DEF("physics/physx_3d/dispatcher_threads", 0);
	ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::INT, "physics/physx_3d/dispatcher_threads", PROPERTY_HINT_RANGE, "-1,256,1,or_greater"));
	GLOBAL_DEF("physics/physx_3d/solver_position_iterations", 8);
	ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::INT, "physics/physx_3d/solver_position_iterations", PROPERTY_HINT_RANGE, "1,32,1,or_greater"));
	GLOBAL_DEF("physics/physx_3d/solver_velocity_iterations", 1);
	ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::INT, "physics/physx_3d/solver_velocity_iterations", PROPERTY_HINT_RANGE, "1,32,1,or_greater"));
	GLOBAL_DEF("physics/physx_3d/contact_bias", 0.0);
	ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::FLOAT, "physics/physx_3d/contact_bias", PROPERTY_HINT_RANGE, "0,1,0.01,or_greater"));
	GLOBAL_DEF("physics/physx_3d/contact_recycle_radius", 0.0);
	ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::FLOAT, "physics/physx_3d/contact_recycle_radius", PROPERTY_HINT_RANGE, "0,1,0.01,or_greater"));
	GLOBAL_DEF("physics/physx_3d/sleep_angular_threshold", 0.0);
	ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::FLOAT, "physics/physx_3d/sleep_angular_threshold", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater"));
	// 0 keeps the space parameter (physics/3d/time_before_sleep); a positive value overrides it.
	GLOBAL_DEF("physics/physx_3d/sleep_time_before_sleep", 0.0);
	ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::FLOAT, "physics/physx_3d/sleep_time_before_sleep", PROPERTY_HINT_RANGE, "0,10,0.01,or_greater"));
	GLOBAL_DEF("physics/physx_3d/enable_soft_body_self_collision", true);
	GLOBAL_DEF("physics/physx_3d/enable_gpu_dynamics", false);
	GLOBAL_DEF("physics/physx_3d/omnipvd_enable", false);
	GLOBAL_DEF("physics/physx_3d/omnipvd_file", "user://physx_omnipvd.omni");
	ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::STRING, "physics/physx_3d/omnipvd_file", PROPERTY_HINT_FILE, "*.omni"));
	GLOBAL_DEF("physics/physx_3d/pvd_enable", false);
	GLOBAL_DEF("physics/physx_3d/pvd_host", "127.0.0.1");
	GLOBAL_DEF("physics/physx_3d/pvd_port", 5425);
	ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::INT, "physics/physx_3d/pvd_port", PROPERTY_HINT_RANGE, "1,65535,1"));
	GLOBAL_DEF("physics/physx_3d/pvd_timeout_ms", 100);
	ProjectSettings::get_singleton()->set_custom_property_info(PropertyInfo(Variant::INT, "physics/physx_3d/pvd_timeout_ms", PROPERTY_HINT_RANGE, "0,10000,1,or_greater"));

	ProjectSettings::get_singleton()->connect("settings_changed", callable_mp_static(&PhysXProjectSettings::read_settings));
	read_settings();
}

void PhysXProjectSettings::read_settings() {
	dispatcher_threads = GLOBAL_GET("physics/physx_3d/dispatcher_threads");
	solver_position_iterations = GLOBAL_GET("physics/physx_3d/solver_position_iterations");
	solver_velocity_iterations = GLOBAL_GET("physics/physx_3d/solver_velocity_iterations");
	contact_bias = GLOBAL_GET("physics/physx_3d/contact_bias");
	contact_recycle_radius = GLOBAL_GET("physics/physx_3d/contact_recycle_radius");
	sleep_angular_threshold = GLOBAL_GET("physics/physx_3d/sleep_angular_threshold");
	sleep_time_before_sleep = GLOBAL_GET("physics/physx_3d/sleep_time_before_sleep");
	enable_soft_body_self_collision = GLOBAL_GET("physics/physx_3d/enable_soft_body_self_collision");
	enable_gpu_dynamics = GLOBAL_GET("physics/physx_3d/enable_gpu_dynamics");
	omnipvd_enable = GLOBAL_GET("physics/physx_3d/omnipvd_enable");
	omnipvd_file = GLOBAL_GET("physics/physx_3d/omnipvd_file");
	pvd_enable = GLOBAL_GET("physics/physx_3d/pvd_enable");
	pvd_host = GLOBAL_GET("physics/physx_3d/pvd_host");
	pvd_port = GLOBAL_GET("physics/physx_3d/pvd_port");
	pvd_timeout_ms = GLOBAL_GET("physics/physx_3d/pvd_timeout_ms");
}
