/**************************************************************************/
/*  xpbd_cloth_data.cpp                                                   */
/**************************************************************************/
/*  Part of the Abavel XPBD Cloth Godot 4.8 module.                       */
/**************************************************************************/

#include "xpbd_cloth_data.h"

#include "core/object/class_db.h"

void XPBDClothData::_bind_methods() {
	ClassDB::bind_method(D_METHOD("set_bone_names", "bone_names"), &XPBDClothData::set_bone_names);
	ClassDB::bind_method(D_METHOD("get_bone_names"), &XPBDClothData::get_bone_names);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_STRING_ARRAY, "bone_names"), "set_bone_names", "get_bone_names");

	ClassDB::bind_method(D_METHOD("set_rest_positions", "rest_positions"), &XPBDClothData::set_rest_positions);
	ClassDB::bind_method(D_METHOD("get_rest_positions"), &XPBDClothData::get_rest_positions);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_VECTOR3_ARRAY, "rest_positions"), "set_rest_positions", "get_rest_positions");

	ClassDB::bind_method(D_METHOD("set_rest_normals", "rest_normals"), &XPBDClothData::set_rest_normals);
	ClassDB::bind_method(D_METHOD("get_rest_normals"), &XPBDClothData::get_rest_normals);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_VECTOR3_ARRAY, "rest_normals"), "set_rest_normals", "get_rest_normals");

	ClassDB::bind_method(D_METHOD("set_inv_masses", "inv_masses"), &XPBDClothData::set_inv_masses);
	ClassDB::bind_method(D_METHOD("get_inv_masses"), &XPBDClothData::get_inv_masses);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "inv_masses"), "set_inv_masses", "get_inv_masses");

	ClassDB::bind_method(D_METHOD("set_pin_bone_indices", "pin_bone_indices"), &XPBDClothData::set_pin_bone_indices);
	ClassDB::bind_method(D_METHOD("get_pin_bone_indices"), &XPBDClothData::get_pin_bone_indices);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "pin_bone_indices"), "set_pin_bone_indices", "get_pin_bone_indices");

	ClassDB::bind_method(D_METHOD("set_pin_bone_weights", "pin_bone_weights"), &XPBDClothData::set_pin_bone_weights);
	ClassDB::bind_method(D_METHOD("get_pin_bone_weights"), &XPBDClothData::get_pin_bone_weights);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "pin_bone_weights"), "set_pin_bone_weights", "get_pin_bone_weights");

	ClassDB::bind_method(D_METHOD("set_max_distances", "max_distances"), &XPBDClothData::set_max_distances);
	ClassDB::bind_method(D_METHOD("get_max_distances"), &XPBDClothData::get_max_distances);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "max_distances"), "set_max_distances", "get_max_distances");

	ClassDB::bind_method(D_METHOD("set_backstop_distances", "backstop_distances"), &XPBDClothData::set_backstop_distances);
	ClassDB::bind_method(D_METHOD("get_backstop_distances"), &XPBDClothData::get_backstop_distances);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "backstop_distances"), "set_backstop_distances", "get_backstop_distances");

	ClassDB::bind_method(D_METHOD("set_particle_layers", "particle_layers"), &XPBDClothData::set_particle_layers);
	ClassDB::bind_method(D_METHOD("get_particle_layers"), &XPBDClothData::get_particle_layers);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "particle_layers"), "set_particle_layers", "get_particle_layers");

	ClassDB::bind_method(D_METHOD("set_particle_radii", "particle_radii"), &XPBDClothData::set_particle_radii);
	ClassDB::bind_method(D_METHOD("get_particle_radii"), &XPBDClothData::get_particle_radii);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "particle_radii"), "set_particle_radii", "get_particle_radii");

	ClassDB::bind_method(D_METHOD("set_proxy_triangles", "proxy_triangles"), &XPBDClothData::set_proxy_triangles);
	ClassDB::bind_method(D_METHOD("get_proxy_triangles"), &XPBDClothData::get_proxy_triangles);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "proxy_triangles"), "set_proxy_triangles", "get_proxy_triangles");

	ClassDB::bind_method(D_METHOD("set_stretch_indices", "stretch_indices"), &XPBDClothData::set_stretch_indices);
	ClassDB::bind_method(D_METHOD("get_stretch_indices"), &XPBDClothData::get_stretch_indices);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "stretch_indices"), "set_stretch_indices", "get_stretch_indices");

	ClassDB::bind_method(D_METHOD("set_stretch_rest_lengths", "stretch_rest_lengths"), &XPBDClothData::set_stretch_rest_lengths);
	ClassDB::bind_method(D_METHOD("get_stretch_rest_lengths"), &XPBDClothData::get_stretch_rest_lengths);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "stretch_rest_lengths"), "set_stretch_rest_lengths", "get_stretch_rest_lengths");

	ClassDB::bind_method(D_METHOD("set_stretch_compliances", "stretch_compliances"), &XPBDClothData::set_stretch_compliances);
	ClassDB::bind_method(D_METHOD("get_stretch_compliances"), &XPBDClothData::get_stretch_compliances);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "stretch_compliances"), "set_stretch_compliances", "get_stretch_compliances");

	ClassDB::bind_method(D_METHOD("set_bend_indices", "bend_indices"), &XPBDClothData::set_bend_indices);
	ClassDB::bind_method(D_METHOD("get_bend_indices"), &XPBDClothData::get_bend_indices);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "bend_indices"), "set_bend_indices", "get_bend_indices");

	ClassDB::bind_method(D_METHOD("set_bend_rest_angles", "bend_rest_angles"), &XPBDClothData::set_bend_rest_angles);
	ClassDB::bind_method(D_METHOD("get_bend_rest_angles"), &XPBDClothData::get_bend_rest_angles);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "bend_rest_angles"), "set_bend_rest_angles", "get_bend_rest_angles");

	ClassDB::bind_method(D_METHOD("set_bend_compliances", "bend_compliances"), &XPBDClothData::set_bend_compliances);
	ClassDB::bind_method(D_METHOD("get_bend_compliances"), &XPBDClothData::get_bend_compliances);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "bend_compliances"), "set_bend_compliances", "get_bend_compliances");

	ClassDB::bind_method(D_METHOD("set_tether_particle_indices", "tether_particle_indices"), &XPBDClothData::set_tether_particle_indices);
	ClassDB::bind_method(D_METHOD("get_tether_particle_indices"), &XPBDClothData::get_tether_particle_indices);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "tether_particle_indices"), "set_tether_particle_indices", "get_tether_particle_indices");

	ClassDB::bind_method(D_METHOD("set_tether_anchor_indices", "tether_anchor_indices"), &XPBDClothData::set_tether_anchor_indices);
	ClassDB::bind_method(D_METHOD("get_tether_anchor_indices"), &XPBDClothData::get_tether_anchor_indices);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "tether_anchor_indices"), "set_tether_anchor_indices", "get_tether_anchor_indices");

	ClassDB::bind_method(D_METHOD("set_tether_max_lengths", "tether_max_lengths"), &XPBDClothData::set_tether_max_lengths);
	ClassDB::bind_method(D_METHOD("get_tether_max_lengths"), &XPBDClothData::get_tether_max_lengths);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "tether_max_lengths"), "set_tether_max_lengths", "get_tether_max_lengths");

	ClassDB::bind_method(D_METHOD("set_layer_drag", "layer_drag"), &XPBDClothData::set_layer_drag);
	ClassDB::bind_method(D_METHOD("get_layer_drag"), &XPBDClothData::get_layer_drag);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "layer_drag"), "set_layer_drag", "get_layer_drag");

	ClassDB::bind_method(D_METHOD("set_layer_lift", "layer_lift"), &XPBDClothData::set_layer_lift);
	ClassDB::bind_method(D_METHOD("get_layer_lift"), &XPBDClothData::get_layer_lift);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "layer_lift"), "set_layer_lift", "get_layer_lift");

	ClassDB::bind_method(D_METHOD("set_layer_damping", "layer_damping"), &XPBDClothData::set_layer_damping);
	ClassDB::bind_method(D_METHOD("get_layer_damping"), &XPBDClothData::get_layer_damping);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "layer_damping"), "set_layer_damping", "get_layer_damping");

	ClassDB::bind_method(D_METHOD("set_layer_gravity_scale", "layer_gravity_scale"), &XPBDClothData::set_layer_gravity_scale);
	ClassDB::bind_method(D_METHOD("get_layer_gravity_scale"), &XPBDClothData::get_layer_gravity_scale);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "layer_gravity_scale"), "set_layer_gravity_scale", "get_layer_gravity_scale");

	ClassDB::bind_method(D_METHOD("set_layer_friction", "layer_friction"), &XPBDClothData::set_layer_friction);
	ClassDB::bind_method(D_METHOD("get_layer_friction"), &XPBDClothData::get_layer_friction);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "layer_friction"), "set_layer_friction", "get_layer_friction");

	ClassDB::bind_method(D_METHOD("set_layer_separation_margin", "layer_separation_margin"), &XPBDClothData::set_layer_separation_margin);
	ClassDB::bind_method(D_METHOD("get_layer_separation_margin"), &XPBDClothData::get_layer_separation_margin);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_FLOAT32_ARRAY, "layer_separation_margin"), "set_layer_separation_margin", "get_layer_separation_margin");

	ClassDB::bind_method(D_METHOD("set_source_vertex_count", "source_vertex_count"), &XPBDClothData::set_source_vertex_count);
	ClassDB::bind_method(D_METHOD("get_source_vertex_count"), &XPBDClothData::get_source_vertex_count);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "source_vertex_count"), "set_source_vertex_count", "get_source_vertex_count");

	ClassDB::bind_method(D_METHOD("set_cloth_vertex_indices", "cloth_vertex_indices"), &XPBDClothData::set_cloth_vertex_indices);
	ClassDB::bind_method(D_METHOD("get_cloth_vertex_indices"), &XPBDClothData::get_cloth_vertex_indices);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "cloth_vertex_indices"), "set_cloth_vertex_indices", "get_cloth_vertex_indices");

	ClassDB::bind_method(D_METHOD("set_cloth_triangle_indices", "cloth_triangle_indices"), &XPBDClothData::set_cloth_triangle_indices);
	ClassDB::bind_method(D_METHOD("get_cloth_triangle_indices"), &XPBDClothData::get_cloth_triangle_indices);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "cloth_triangle_indices"), "set_cloth_triangle_indices", "get_cloth_triangle_indices");

	ClassDB::bind_method(D_METHOD("set_static_vertex_indices", "static_vertex_indices"), &XPBDClothData::set_static_vertex_indices);
	ClassDB::bind_method(D_METHOD("get_static_vertex_indices"), &XPBDClothData::get_static_vertex_indices);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "static_vertex_indices"), "set_static_vertex_indices", "get_static_vertex_indices");

	ClassDB::bind_method(D_METHOD("set_static_triangle_indices", "static_triangle_indices"), &XPBDClothData::set_static_triangle_indices);
	ClassDB::bind_method(D_METHOD("get_static_triangle_indices"), &XPBDClothData::get_static_triangle_indices);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "static_triangle_indices"), "set_static_triangle_indices", "get_static_triangle_indices");

	ClassDB::bind_method(D_METHOD("set_bind_triangle_indices", "bind_triangle_indices"), &XPBDClothData::set_bind_triangle_indices);
	ClassDB::bind_method(D_METHOD("get_bind_triangle_indices"), &XPBDClothData::get_bind_triangle_indices);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_INT32_ARRAY, "bind_triangle_indices"), "set_bind_triangle_indices", "get_bind_triangle_indices");

	ClassDB::bind_method(D_METHOD("set_bind_barycentrics", "bind_barycentrics"), &XPBDClothData::set_bind_barycentrics);
	ClassDB::bind_method(D_METHOD("get_bind_barycentrics"), &XPBDClothData::get_bind_barycentrics);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_VECTOR3_ARRAY, "bind_barycentrics"), "set_bind_barycentrics", "get_bind_barycentrics");

	ClassDB::bind_method(D_METHOD("set_bind_local_offsets", "bind_local_offsets"), &XPBDClothData::set_bind_local_offsets);
	ClassDB::bind_method(D_METHOD("get_bind_local_offsets"), &XPBDClothData::get_bind_local_offsets);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_VECTOR3_ARRAY, "bind_local_offsets"), "set_bind_local_offsets", "get_bind_local_offsets");

	ClassDB::bind_method(D_METHOD("set_bind_rest_normal_local", "bind_rest_normal_local"), &XPBDClothData::set_bind_rest_normal_local);
	ClassDB::bind_method(D_METHOD("get_bind_rest_normal_local"), &XPBDClothData::get_bind_rest_normal_local);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_VECTOR3_ARRAY, "bind_rest_normal_local"), "set_bind_rest_normal_local", "get_bind_rest_normal_local");

	ClassDB::bind_method(D_METHOD("set_bind_is_rigid", "bind_is_rigid"), &XPBDClothData::set_bind_is_rigid);
	ClassDB::bind_method(D_METHOD("get_bind_is_rigid"), &XPBDClothData::get_bind_is_rigid);
	ADD_PROPERTY(PropertyInfo(Variant::PACKED_BYTE_ARRAY, "bind_is_rigid"), "set_bind_is_rigid", "get_bind_is_rigid");
}

void XPBDClothData::set_bone_names(const PackedStringArray &p_names) { bone_names = p_names; }
PackedStringArray XPBDClothData::get_bone_names() const { return bone_names; }

void XPBDClothData::set_rest_positions(const PackedVector3Array &p_positions) {
	rest_positions = p_positions;
	cached_layer_sep.clear();
}
PackedVector3Array XPBDClothData::get_rest_positions() const { return rest_positions; }

void XPBDClothData::set_rest_normals(const PackedVector3Array &p_normals) {
	rest_normals = p_normals;
	cached_layer_sep.clear();
}
PackedVector3Array XPBDClothData::get_rest_normals() const { return rest_normals; }

void XPBDClothData::set_inv_masses(const PackedFloat32Array &p_inv_masses) { inv_masses = p_inv_masses; }
PackedFloat32Array XPBDClothData::get_inv_masses() const { return inv_masses; }

void XPBDClothData::set_pin_bone_indices(const PackedInt32Array &p_indices) { pin_bone_indices = p_indices; }
PackedInt32Array XPBDClothData::get_pin_bone_indices() const { return pin_bone_indices; }

void XPBDClothData::set_pin_bone_weights(const PackedFloat32Array &p_weights) { pin_bone_weights = p_weights; }
PackedFloat32Array XPBDClothData::get_pin_bone_weights() const { return pin_bone_weights; }

void XPBDClothData::set_max_distances(const PackedFloat32Array &p_distances) { max_distances = p_distances; }
PackedFloat32Array XPBDClothData::get_max_distances() const { return max_distances; }

void XPBDClothData::set_backstop_distances(const PackedFloat32Array &p_distances) { backstop_distances = p_distances; }
PackedFloat32Array XPBDClothData::get_backstop_distances() const { return backstop_distances; }

void XPBDClothData::set_particle_layers(const PackedInt32Array &p_layers) {
	particle_layers = p_layers;
	cached_layer_sep.clear();
}
PackedInt32Array XPBDClothData::get_particle_layers() const { return particle_layers; }

void XPBDClothData::set_particle_radii(const PackedFloat32Array &p_radii) { particle_radii = p_radii; }
PackedFloat32Array XPBDClothData::get_particle_radii() const { return particle_radii; }

void XPBDClothData::set_proxy_triangles(const PackedInt32Array &p_triangles) {
	proxy_triangles = p_triangles;
	cached_layer_sep.clear();
}
PackedInt32Array XPBDClothData::get_proxy_triangles() const { return proxy_triangles; }

void XPBDClothData::set_stretch_indices(const PackedInt32Array &p_indices) { stretch_indices = p_indices; }
PackedInt32Array XPBDClothData::get_stretch_indices() const { return stretch_indices; }

void XPBDClothData::set_stretch_rest_lengths(const PackedFloat32Array &p_lengths) { stretch_rest_lengths = p_lengths; }
PackedFloat32Array XPBDClothData::get_stretch_rest_lengths() const { return stretch_rest_lengths; }

void XPBDClothData::set_stretch_compliances(const PackedFloat32Array &p_compliances) { stretch_compliances = p_compliances; }
PackedFloat32Array XPBDClothData::get_stretch_compliances() const { return stretch_compliances; }

void XPBDClothData::set_bend_indices(const PackedInt32Array &p_indices) { bend_indices = p_indices; }
PackedInt32Array XPBDClothData::get_bend_indices() const { return bend_indices; }

void XPBDClothData::set_bend_rest_angles(const PackedFloat32Array &p_angles) { bend_rest_angles = p_angles; }
PackedFloat32Array XPBDClothData::get_bend_rest_angles() const { return bend_rest_angles; }

void XPBDClothData::set_bend_compliances(const PackedFloat32Array &p_compliances) { bend_compliances = p_compliances; }
PackedFloat32Array XPBDClothData::get_bend_compliances() const { return bend_compliances; }

void XPBDClothData::set_tether_particle_indices(const PackedInt32Array &p_indices) { tether_particle_indices = p_indices; }
PackedInt32Array XPBDClothData::get_tether_particle_indices() const { return tether_particle_indices; }

void XPBDClothData::set_tether_anchor_indices(const PackedInt32Array &p_indices) { tether_anchor_indices = p_indices; }
PackedInt32Array XPBDClothData::get_tether_anchor_indices() const { return tether_anchor_indices; }

void XPBDClothData::set_tether_max_lengths(const PackedFloat32Array &p_lengths) { tether_max_lengths = p_lengths; }
PackedFloat32Array XPBDClothData::get_tether_max_lengths() const { return tether_max_lengths; }

void XPBDClothData::set_layer_drag(const PackedFloat32Array &p_values) { layer_drag = p_values; }
PackedFloat32Array XPBDClothData::get_layer_drag() const { return layer_drag; }

void XPBDClothData::set_layer_lift(const PackedFloat32Array &p_values) { layer_lift = p_values; }
PackedFloat32Array XPBDClothData::get_layer_lift() const { return layer_lift; }

void XPBDClothData::set_layer_damping(const PackedFloat32Array &p_values) { layer_damping = p_values; }
PackedFloat32Array XPBDClothData::get_layer_damping() const { return layer_damping; }

void XPBDClothData::set_layer_gravity_scale(const PackedFloat32Array &p_values) { layer_gravity_scale = p_values; }
PackedFloat32Array XPBDClothData::get_layer_gravity_scale() const { return layer_gravity_scale; }

void XPBDClothData::set_layer_friction(const PackedFloat32Array &p_values) { layer_friction = p_values; }
PackedFloat32Array XPBDClothData::get_layer_friction() const { return layer_friction; }

void XPBDClothData::set_layer_separation_margin(const PackedFloat32Array &p_values) {
	layer_separation_margin = p_values;
	cached_layer_sep.clear();
}
PackedFloat32Array XPBDClothData::get_layer_separation_margin() const { return layer_separation_margin; }

void XPBDClothData::set_source_vertex_count(int p_count) { source_vertex_count = p_count; }
int XPBDClothData::get_source_vertex_count() const { return source_vertex_count; }

void XPBDClothData::set_cloth_vertex_indices(const PackedInt32Array &p_indices) { cloth_vertex_indices = p_indices; }
PackedInt32Array XPBDClothData::get_cloth_vertex_indices() const { return cloth_vertex_indices; }

void XPBDClothData::set_cloth_triangle_indices(const PackedInt32Array &p_indices) { cloth_triangle_indices = p_indices; }
PackedInt32Array XPBDClothData::get_cloth_triangle_indices() const { return cloth_triangle_indices; }

void XPBDClothData::set_static_vertex_indices(const PackedInt32Array &p_indices) { static_vertex_indices = p_indices; }
PackedInt32Array XPBDClothData::get_static_vertex_indices() const { return static_vertex_indices; }

void XPBDClothData::set_static_triangle_indices(const PackedInt32Array &p_indices) { static_triangle_indices = p_indices; }
PackedInt32Array XPBDClothData::get_static_triangle_indices() const { return static_triangle_indices; }

void XPBDClothData::set_bind_triangle_indices(const PackedInt32Array &p_indices) { bind_triangle_indices = p_indices; }
PackedInt32Array XPBDClothData::get_bind_triangle_indices() const { return bind_triangle_indices; }

void XPBDClothData::set_bind_barycentrics(const PackedVector3Array &p_barys) { bind_barycentrics = p_barys; }
PackedVector3Array XPBDClothData::get_bind_barycentrics() const { return bind_barycentrics; }

void XPBDClothData::set_bind_local_offsets(const PackedVector3Array &p_offsets) { bind_local_offsets = p_offsets; }
PackedVector3Array XPBDClothData::get_bind_local_offsets() const { return bind_local_offsets; }

void XPBDClothData::set_bind_rest_normal_local(const PackedVector3Array &p_normals) { bind_rest_normal_local = p_normals; }
PackedVector3Array XPBDClothData::get_bind_rest_normal_local() const { return bind_rest_normal_local; }

void XPBDClothData::set_bind_is_rigid(const PackedByteArray &p_flags) { bind_is_rigid = p_flags; }
PackedByteArray XPBDClothData::get_bind_is_rigid() const { return bind_is_rigid; }
