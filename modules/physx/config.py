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


def get_opts(platform):
    from SCons.Variables import BoolVariable

    return [
        BoolVariable("physx_gpu", "Build PhysX with CUDA GPU dynamics (requires the CUDA toolkit nvcc)", False),
        # Plain tuple: an untyped string option (SCons has no StringVariable).
        ("physx_cuda_arch", "CUDA architecture for the PhysX GPU kernels (e.g. sm_70, sm_86)", "sm_70"),
    ]
