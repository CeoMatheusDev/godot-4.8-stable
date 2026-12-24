def can_build(env, platform):
    return platform == "linuxbsd" and env["arch"] == "x86_64"


def configure(env):
    pass
