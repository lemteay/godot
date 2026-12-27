# Built-in Terrain3D

This module links Terrain3D v1.1.0 and its pinned godot-cpp into the editor
and export templates. Initialize both submodules from the engine root before
building.

```sh
git submodule update --init --recursive modules/terrain_3d/upstream
scons platform=linuxbsd target=editor
scons platform=linuxbsd target=template_debug
scons platform=linuxbsd target=template_release
```

Use matching custom export templates. The module requires 3D, single
precision, the noise module and the compatibility API (`deprecated=yes`).
Use `module_terrain_3d_enabled=no` to build without it.

The engine registers `libgodot://terrain_3d_init` through its function loader.
A project extension with the same entry symbol is skipped during loading and
its shared libraries are omitted from exports. Projects can remove the
Terrain3D addon entirely if they only use the native classes. The GDScript
brush UI and optional assets such as the default ocean material are separate.

When updating the upstream revision, update its nested submodule too.
`build_profile.json` limits the generated godot-cpp bindings to the API
needed by Terrain3D. Recheck this list when upgrading.
