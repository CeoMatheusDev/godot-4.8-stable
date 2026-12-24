def can_build(env, platform):
    # PhysX is built from the vendored sources in thirdparty/physx (SDK 5.13).
    # The SCsub selects the platform foundation sources (Unix/Windows).
    # Web/WASM stays excluded: the vendored SDK ships no Emscripten foundation
    # (only `unix` and `windows` under source/foundation), and upstream PhysX
    # does not target WASM. See README "Known limitations".
    if platform == "web":
        return False
    return not env["disable_physics_3d"]


def configure(env):
    pass
