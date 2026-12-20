def can_build(env, platform):
	# PhysX is built from the vendored sources in thirdparty/physx (SDK 5.13).
	# The SCsub selects the platform foundation sources (Unix/Windows).
	return platform in ["linuxbsd", "macos", "android", "ios", "windows"] and not env["disable_physics_3d"]


def configure(env):
	pass
