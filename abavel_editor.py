# Build settings of the Godot editor for Abavel. Usage: scons profile=abavel_editor.py
# Off: whatever neither the game, phantom_camera, Terrain3D nor the tools use.
platform = "linuxbsd"
target = "editor"
arch = "x86_64"
extra_suffix = "abavel"

# Compiler
use_llvm = "yes"
linker = "lld"
lto = "thin"
# ThinLTO inlines a lot. Less of it, merging equal functions and packed relocations keep the file small.
linkflags = "-Wl,--gc-sections -Wl,--icf=safe -Wl,-z,pack-relative-relocs -Wl,-mllvm,-import-instr-limit=30"
scu_build = "yes"  # Compiles several source files at once: much faster from scratch.

# Renderers and drivers. The project uses Forward+ on Vulkan only.
opengl3 = "no"
forward_mobile_renderer = "no"

# Features
disable_xr = "yes"
accesskit = "no"
speechd = "no"
graphite = "no"
engine_update_check = "no"

# Modules
module_astcenc_enabled = "no"  # ASTC is for phones.
module_basis_universal_enabled = "no"
module_camera_enabled = "no"
module_csg_enabled = "no"  # Only the example scenes of phantom_camera have CSG shapes.
module_fbx_enabled = "no"
module_godot_physics_3d_enabled = "no"  # The project uses Jolt.
module_gridmap_enabled = "no"
module_interactive_music_enabled = "no"
module_ktx_enabled = "no"
module_mobile_vr_enabled = "no"
module_msdfgen_enabled = "no"
module_navigation_2d_enabled = "no"
module_navigation_3d_enabled = "no"  # Only the navmesh baker of Terrain3D needs it.
module_openxr_enabled = "no"
module_text_server_fb_enabled = "no"
module_texture_streaming_enabled = "no"
module_theora_enabled = "no"
module_upnp_enabled = "no"
module_visual_shader_enabled = "no"
module_webrtc_enabled = "no"
module_webxr_enabled = "no"
# Keep godot_physics_2d: the engine warns at every start without a 2D physics server.
# Keep vhacd: create_convex_shape(true, true) in the import scripts and bake tools needs it.
# Keep jsonrpc and websocket: the GDScript language server needs them.
