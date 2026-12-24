def can_build(env, platform):
    # PhysX is built from the vendored sources in thirdparty/physx (SDK 5.13).
    # The SCsub selects the platform foundation sources (Unix/Windows).
    # The vendored PhysX SDK does not build for Web/WASM (see README "Known limitations").
    if platform == "web":
        return False
    return not env["disable_physics_3d"]


def configure(env):
    pass
