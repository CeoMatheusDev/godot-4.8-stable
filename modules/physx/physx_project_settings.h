/**************************************************************************/
/*  physx_project_settings.h                                              */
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

#include "core/string/ustring.h"

class PhysXProjectSettings {
public:
	static inline int dispatcher_threads = 0;
	static inline int solver_velocity_iterations = 1;
	static inline float contact_bias = 0.0f;
	static inline float contact_recycle_radius = 0.0f;
	// Overrides for the space parameters; 0 means "use the space value" (which is initialised from
	// physics/3d/sleep_threshold_angular and physics/3d/time_before_sleep).
	static inline float sleep_angular_threshold = 0.0f;
	static inline float sleep_time_before_sleep = 0.0f;
	// Spatial-hash broadphase keeps self-collision near-linear, so it is on by default.
	static inline bool enable_soft_body_self_collision = true;
	static inline bool enable_gpu_dynamics = false;
	// PhysX Visual Debugger (PVD) connection, established once at startup.
	static inline bool omnipvd_enable = false;
	static inline String omnipvd_file = "user://physx_omnipvd.omni";
	static inline bool pvd_enable = false;
	static inline String pvd_host = "127.0.0.1";
	static inline int pvd_port = 5425;
	static inline int pvd_timeout_ms = 100;
	static inline int solver_position_iterations = 8;

	static void register_settings();
	static void read_settings();
};
