/**************************************************************************/
/*  xpbd_cloth_data.h                                                     */
/**************************************************************************/
/*  Part of the Abavel XPBD Cloth Godot 4.8 module.                       */
/**************************************************************************/

#pragma once

#include "core/io/resource.h"
#include "core/variant/variant.h"

class XPBDClothData : public Resource {
	GDCLASS(XPBDClothData, Resource);

	// Shared by instances of this garment. Only the main thread reads or
	// populates this derived cache. The source arrays below invalidate it.
	friend class XPBDClothSimulator3D;
	PackedFloat32Array cached_layer_sep;

	// Skeleton bone names indexed by pin_bone_indices.
	PackedStringArray bone_names;

	// Proxy particle data (count = N_p).
	PackedVector3Array rest_positions;
	PackedVector3Array rest_normals;
	PackedFloat32Array inv_masses;
	PackedInt32Array pin_bone_indices; // count = 4 * N_p, -1 if unused
	PackedFloat32Array pin_bone_weights; // count = 4 * N_p
	PackedFloat32Array max_distances; // < 0 means unlimited
	PackedFloat32Array backstop_distances; // < 0 means disabled
	PackedInt32Array particle_layers; // 0 = inner, 1, 2 = outer
	PackedFloat32Array particle_radii;

	// Proxy topology (count = 3 * N_t).
	PackedInt32Array proxy_triangles;

	// Stretch constraints (count = N_s; indices = 2 * N_s).
	PackedInt32Array stretch_indices;
	PackedFloat32Array stretch_rest_lengths;
	PackedFloat32Array stretch_compliances;

	// Dihedral bending constraints (count = N_b; indices = 4 * N_b).
	// (p0, p1) is shared edge, p2 opposite in tri A, p3 opposite in tri B.
	PackedInt32Array bend_indices;
	PackedFloat32Array bend_rest_angles; // signed dihedral angle in [-PI, PI]
	PackedFloat32Array bend_compliances;

	// Tether (Long-Range Attachment) constraints (count = N_teth).
	PackedInt32Array tether_particle_indices;
	PackedInt32Array tether_anchor_indices;
	PackedFloat32Array tether_max_lengths;

	// Per-layer physics parameters (length = layer count).
	PackedFloat32Array layer_drag;
	PackedFloat32Array layer_lift;
	PackedFloat32Array layer_damping;
	PackedFloat32Array layer_gravity_scale;
	PackedFloat32Array layer_friction;
	PackedFloat32Array layer_separation_margin;

	// Render mesh split & proxy-to-render binding (for source_surface = 0).
	int source_vertex_count = 0;
	PackedInt32Array cloth_vertex_indices; // count = N_r
	PackedInt32Array cloth_triangle_indices; // remapped 0..N_r-1
	PackedInt32Array static_vertex_indices;
	PackedInt32Array static_triangle_indices; // remapped into static_vertex_indices
	PackedInt32Array bind_triangle_indices; // count = N_r, 0..N_t-1
	PackedVector3Array bind_barycentrics; // count = N_r
	PackedVector3Array bind_local_offsets; // count = N_r, (tx, by, nz)
	PackedVector3Array bind_rest_normal_local; // count = N_r
	PackedByteArray bind_is_rigid; // count = N_r; 0 = smooth, 1 = rigid flat

protected:
	static void _bind_methods();

public:
	void set_bone_names(const PackedStringArray &p_names);
	PackedStringArray get_bone_names() const;

	void set_rest_positions(const PackedVector3Array &p_positions);
	PackedVector3Array get_rest_positions() const;

	void set_rest_normals(const PackedVector3Array &p_normals);
	PackedVector3Array get_rest_normals() const;

	void set_inv_masses(const PackedFloat32Array &p_inv_masses);
	PackedFloat32Array get_inv_masses() const;

	void set_pin_bone_indices(const PackedInt32Array &p_indices);
	PackedInt32Array get_pin_bone_indices() const;

	void set_pin_bone_weights(const PackedFloat32Array &p_weights);
	PackedFloat32Array get_pin_bone_weights() const;

	void set_max_distances(const PackedFloat32Array &p_distances);
	PackedFloat32Array get_max_distances() const;

	void set_backstop_distances(const PackedFloat32Array &p_distances);
	PackedFloat32Array get_backstop_distances() const;

	void set_particle_layers(const PackedInt32Array &p_layers);
	PackedInt32Array get_particle_layers() const;

	void set_particle_radii(const PackedFloat32Array &p_radii);
	PackedFloat32Array get_particle_radii() const;

	void set_proxy_triangles(const PackedInt32Array &p_triangles);
	PackedInt32Array get_proxy_triangles() const;

	void set_stretch_indices(const PackedInt32Array &p_indices);
	PackedInt32Array get_stretch_indices() const;

	void set_stretch_rest_lengths(const PackedFloat32Array &p_lengths);
	PackedFloat32Array get_stretch_rest_lengths() const;

	void set_stretch_compliances(const PackedFloat32Array &p_compliances);
	PackedFloat32Array get_stretch_compliances() const;

	void set_bend_indices(const PackedInt32Array &p_indices);
	PackedInt32Array get_bend_indices() const;

	void set_bend_rest_angles(const PackedFloat32Array &p_angles);
	PackedFloat32Array get_bend_rest_angles() const;

	void set_bend_compliances(const PackedFloat32Array &p_compliances);
	PackedFloat32Array get_bend_compliances() const;

	void set_tether_particle_indices(const PackedInt32Array &p_indices);
	PackedInt32Array get_tether_particle_indices() const;

	void set_tether_anchor_indices(const PackedInt32Array &p_indices);
	PackedInt32Array get_tether_anchor_indices() const;

	void set_tether_max_lengths(const PackedFloat32Array &p_lengths);
	PackedFloat32Array get_tether_max_lengths() const;

	void set_layer_drag(const PackedFloat32Array &p_values);
	PackedFloat32Array get_layer_drag() const;

	void set_layer_lift(const PackedFloat32Array &p_values);
	PackedFloat32Array get_layer_lift() const;

	void set_layer_damping(const PackedFloat32Array &p_values);
	PackedFloat32Array get_layer_damping() const;

	void set_layer_gravity_scale(const PackedFloat32Array &p_values);
	PackedFloat32Array get_layer_gravity_scale() const;

	void set_layer_friction(const PackedFloat32Array &p_values);
	PackedFloat32Array get_layer_friction() const;

	void set_layer_separation_margin(const PackedFloat32Array &p_values);
	PackedFloat32Array get_layer_separation_margin() const;

	void set_source_vertex_count(int p_count);
	int get_source_vertex_count() const;

	void set_cloth_vertex_indices(const PackedInt32Array &p_indices);
	PackedInt32Array get_cloth_vertex_indices() const;

	void set_cloth_triangle_indices(const PackedInt32Array &p_indices);
	PackedInt32Array get_cloth_triangle_indices() const;

	void set_static_vertex_indices(const PackedInt32Array &p_indices);
	PackedInt32Array get_static_vertex_indices() const;

	void set_static_triangle_indices(const PackedInt32Array &p_indices);
	PackedInt32Array get_static_triangle_indices() const;

	void set_bind_triangle_indices(const PackedInt32Array &p_indices);
	PackedInt32Array get_bind_triangle_indices() const;

	void set_bind_barycentrics(const PackedVector3Array &p_barys);
	PackedVector3Array get_bind_barycentrics() const;

	void set_bind_local_offsets(const PackedVector3Array &p_offsets);
	PackedVector3Array get_bind_local_offsets() const;

	void set_bind_rest_normal_local(const PackedVector3Array &p_normals);
	PackedVector3Array get_bind_rest_normal_local() const;

	void set_bind_is_rigid(const PackedByteArray &p_flags);
	PackedByteArray get_bind_is_rigid() const;

	// Fast internal read-only accessors for the simulator.
	const PackedStringArray &bone_names_ref() const { return bone_names; }
	const PackedVector3Array &rest_positions_ref() const { return rest_positions; }
	const PackedVector3Array &rest_normals_ref() const { return rest_normals; }
	const PackedFloat32Array &inv_masses_ref() const { return inv_masses; }
	const PackedInt32Array &pin_bone_indices_ref() const { return pin_bone_indices; }
	const PackedFloat32Array &pin_bone_weights_ref() const { return pin_bone_weights; }
	const PackedFloat32Array &max_distances_ref() const { return max_distances; }
	const PackedFloat32Array &backstop_distances_ref() const { return backstop_distances; }
	const PackedInt32Array &particle_layers_ref() const { return particle_layers; }
	const PackedFloat32Array &particle_radii_ref() const { return particle_radii; }
	const PackedInt32Array &proxy_triangles_ref() const { return proxy_triangles; }
	const PackedInt32Array &stretch_indices_ref() const { return stretch_indices; }
	const PackedFloat32Array &stretch_rest_lengths_ref() const { return stretch_rest_lengths; }
	const PackedFloat32Array &stretch_compliances_ref() const { return stretch_compliances; }
	const PackedInt32Array &bend_indices_ref() const { return bend_indices; }
	const PackedFloat32Array &bend_rest_angles_ref() const { return bend_rest_angles; }
	const PackedFloat32Array &bend_compliances_ref() const { return bend_compliances; }
	const PackedInt32Array &tether_particle_indices_ref() const { return tether_particle_indices; }
	const PackedInt32Array &tether_anchor_indices_ref() const { return tether_anchor_indices; }
	const PackedFloat32Array &tether_max_lengths_ref() const { return tether_max_lengths; }
	const PackedFloat32Array &layer_drag_ref() const { return layer_drag; }
	const PackedFloat32Array &layer_lift_ref() const { return layer_lift; }
	const PackedFloat32Array &layer_damping_ref() const { return layer_damping; }
	const PackedFloat32Array &layer_gravity_scale_ref() const { return layer_gravity_scale; }
	const PackedFloat32Array &layer_friction_ref() const { return layer_friction; }
	const PackedFloat32Array &layer_separation_margin_ref() const { return layer_separation_margin; }
	const PackedInt32Array &cloth_vertex_indices_ref() const { return cloth_vertex_indices; }
	const PackedInt32Array &cloth_triangle_indices_ref() const { return cloth_triangle_indices; }
	const PackedInt32Array &static_vertex_indices_ref() const { return static_vertex_indices; }
	const PackedInt32Array &static_triangle_indices_ref() const { return static_triangle_indices; }
	const PackedInt32Array &bind_triangle_indices_ref() const { return bind_triangle_indices; }
	const PackedVector3Array &bind_barycentrics_ref() const { return bind_barycentrics; }
	const PackedVector3Array &bind_local_offsets_ref() const { return bind_local_offsets; }
	const PackedVector3Array &bind_rest_normal_local_ref() const { return bind_rest_normal_local; }
	const PackedByteArray &bind_is_rigid_ref() const { return bind_is_rigid; }
};
