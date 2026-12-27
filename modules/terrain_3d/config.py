def can_build(env, platform):
    env.module_add_dependencies("terrain_3d", ["noise"])
    # The pinned godot-cpp API is single precision and uses Godot 4.5 compatibility functions.
    return not env["disable_3d"] and env["precision"] == "single" and env["deprecated"]


def configure(env):
    pass
