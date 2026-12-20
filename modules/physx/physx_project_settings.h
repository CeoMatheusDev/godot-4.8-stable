#pragma once

class PhysXProjectSettings {
public:
	static inline int dispatcher_threads = 0;

	static void register_settings();
	static void read_settings();
};
