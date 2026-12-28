/**************************************************************************/
/*  xpbd_cloth_simulator_3d.h                                             */
/**************************************************************************/
/*  Part of the Abavel XPBD Cloth Godot 4.8 module.                       */
/**************************************************************************/

#pragma once

#include "xpbd_cloth_data.h"
#include "xpbd_step.h"

#include "core/templates/local_vector.h"
#include "scene/3d/mesh_instance_3d.h"
#include "scene/3d/skeleton_modifier_3d.h"
#include "scene/resources/mesh.h"

class XPBDClothSimulator3D : public SkeletonModifier3D {
	GDCLASS(XPBDClothSimulator3D, SkeletonModifier3D);

	struct TaperedCapsule {
		String bone_a_name;
		String bone_b_name;
		int bone_a = -1;
		int bone_b = -1;
		Vector3 offset_a;
		Vector3 offset_b;
		float radius_a = 0.05f;
		float radius_b = 0.05f;

		Vector3 prev_a;
		Vector3 prev_b;
		Vector3 curr_a;
		Vector3 curr_b;
		bool initialized = false;
	};

	struct TriAABB {
		Vector3 min_v;
		Vector3 max_v;
		int tri_index = 0;
		int layer = 0;
		Vector3 normal;
	};

	// Properties.
	Ref<XPBDClothData> cloth_data;
	struct Settings {
		int substeps = 6;
		float max_substep_dt = 1.0f / 360.0f;
		int constraint_iterations = 1;
		Vector3 gravity = Vector3(0.0f, -9.81f, 0.0f);
		Vector3 wind_velocity = Vector3(0.0f, 0.0f, 0.0f);
		float air_density = 1.2f;
		float fabric_areal_density = 0.32f;
		float linear_inertia = 0.45f;
		float angular_inertia = 0.40f;
		float max_linear_acceleration = 12.0f;
		float max_angular_velocity = 8.0f;
		float bend_damping = 0.25f;
		float edge_damping = 22.0f;
		float neighbor_damping = 26.0f;
		float collision_velocity_transfer = 0.35f;
		float max_collision_velocity = 2.2f;
		float max_pelvis_shift_per_frame = 0.045f;
		float max_pelvis_rot_per_frame = 0.26f;
		float max_anchor_lift = 0.035f;
		float teleport_distance = 1.5f;
		float collision_margin = 0.002f;
		bool layer_collision_enabled = true;
		float layer_capture_depth = 0.045f;
		bool floor_enabled = true;
		float floor_height = 0.008f;
		bool seat_enabled = false;
		float seat_height = 0.43f;
		float seat_edge_radius = 0.28f;
		bool backrest_enabled = false;
		Vector3 backrest_point;
		Vector3 backrest_normal = Vector3(0.0f, 1.0f, 0.0f);
	} settings;

	// One producer per garment. The owner joins before accessing simulation state.
	struct Step;
	Step *step;
	XPBDStep scheduler;
	int simulation_fps = 0;
	void _simulate();
	void _begin_deform();
	void _finish_deform();
	void _finish_step();
	void _notification(int p_what);

	// Target mesh & RS surface cache.
	ObjectID target_mesh_id;
	Ref<ArrayMesh> runtime_mesh;
	RID mesh_rid;
	Vector<uint8_t> vertex_buffer;
	uint32_t vertex_stride = 0;
	uint32_t normal_stride = 0;
	uint32_t offset_vertices = 0;
	uint32_t offset_normal = 0;
	uint32_t offset_tangent = 0;
	bool has_normal = false;
	bool has_tangent = false;
	AABB static_aabb;
	bool has_static_aabb = false;
	AABB cached_custom_aabb;
	bool has_cached_custom_aabb = false;

	// Cached skeleton mapping.
	LocalVector<int> data_bone_to_skel;
	LocalVector<Transform3D> data_bone_rest_inv;
	LocalVector<Transform3D> data_skin_xforms;
	bool bones_dirty = true;
	int pelvis_bone = -1;
	int spine_bone = -1;

	// Colliders.
	LocalVector<TaperedCapsule> capsules;

	// Proxy particle state (count = N_p).
	LocalVector<Vector3> pos;
	LocalVector<Vector3> pred;
	LocalVector<Vector3> pre_col_pred;
	LocalVector<Vector3> col_disp_accum;
	LocalVector<float> col_v_allow;
	LocalVector<Vector3> vel;
	LocalVector<Vector3> prev_ref_pos;
	LocalVector<Vector3> curr_ref_pos;
	LocalVector<Vector3> sub_ref_pos;
	LocalVector<Vector3> prev_ref_nrm;
	LocalVector<Vector3> curr_ref_nrm;
	LocalVector<Vector3> sub_ref_nrm;
	LocalVector<Vector3> proxy_normals;
	LocalVector<Vector3> aero_forces;

	// Triangle orientation signs (+1 / -1) matching rest_normals.
	LocalVector<float> tri_sign;
	LocalVector<int> tri_layer;
	LocalVector<int> inner_layer_tris; // Triangles whose layer < max_layer.
	LocalVector<TriAABB> tri_aabbs;
	LocalVector<Vector3> tri_e1;
	LocalVector<Vector3> tri_fn_unit;
	LocalVector<float> vertex_area; // Voronoi/barycentric rest area per particle (m^2).
	LocalVector<uint8_t> tether_below_anchor; // 1 if tether particle sits below its anchor in rest pose.
	LocalVector<float> tether_rest_drop; // Rest-pose vertical drop (anchor.y - particle.y), >= 0.
	PackedFloat32Array effective_layer_sep; // Rest-clearance-clamped separation margin per particle.
	int max_layer = 0;

	// Lagrange multipliers (reset each substep).
	LocalVector<float> lambda_stretch;

	// Cached deformed render vertex positions.
	PackedVector3Array deformed_vertices;

	// World-space inertia state (exponentially low-pass filtered).
	Transform3D prev_skel_global;
	Vector3 filtered_v_skel_world;
	Vector3 filtered_a_skel_world;
	Vector3 filtered_omega_local;
	Vector3 filtered_alpha_local;
	Vector3 prev_pelvis_pos;
	Basis prev_pelvis_basis;
	bool pelvis_pos_initialized = false;
	Vector3 prev_spine_pos;
	bool spine_pos_initialized = false;
	int idle_frame_counter = 0;
	bool state_initialized = false;
	uint64_t last_step_time_usec = 0;

	Skeleton3D *_resolve_skeleton() const;
	void _cache_bones(Skeleton3D *p_skeleton);
	void _rebuild_proxy_topology_cache();
	void _sample_skin_transforms(Skeleton3D *p_skeleton);
	void _compute_reference_pose();
	void _compute_capsule_endpoints(Skeleton3D *p_skeleton, bool p_curr);
	void _apply_plane_collision(Vector3 &r_pred, const Vector3 &p_prev_pos, const Vector3 &p_normal, float p_pen, float p_friction);

protected:
	static void _bind_methods();
	virtual void _skeleton_changed(Skeleton3D *p_old, Skeleton3D *p_new) override;
	virtual void _validate_bone_names() override;
	virtual void _process_modification(double p_delta) override;

public:
	virtual bool has_process() const override { return true; }

	Ref<ArrayMesh> setup(MeshInstance3D *p_target, const Ref<Mesh> &p_source_mesh, const Ref<XPBDClothData> &p_data);
	void clear();
	void reset();

	void clear_colliders();
	void add_tapered_capsule(const String &p_bone_a, const Vector3 &p_offset_a, float p_radius_a, const String &p_bone_b, const Vector3 &p_offset_b, float p_radius_b);
	void add_tapered_capsule_rest(const String &p_bone_a, const Vector3 &p_rest_point_a, float p_radius_a, const String &p_bone_b, const Vector3 &p_rest_point_b, float p_radius_b);

	PackedVector3Array get_proxy_positions() const;
	PackedVector3Array get_deformed_vertices() const;
	uint64_t get_last_step_time_usec() const;

	void set_cloth_data(const Ref<XPBDClothData> &p_data);
	Ref<XPBDClothData> get_cloth_data() const;

	void set_simulation_fps(int p_fps);
	int get_simulation_fps() const;

	void set_substeps(int p_substeps);
	int get_substeps() const;

	void set_max_substep_dt(float p_dt);
	float get_max_substep_dt() const;

	void set_constraint_iterations(int p_iterations);
	int get_constraint_iterations() const;

	void set_gravity(const Vector3 &p_gravity);
	Vector3 get_gravity() const;

	void set_wind_velocity(const Vector3 &p_wind);
	Vector3 get_wind_velocity() const;

	void set_air_density(float p_density);
	float get_air_density() const;

	void set_fabric_areal_density(float p_density);
	float get_fabric_areal_density() const;

	void set_linear_inertia(float p_inertia);
	float get_linear_inertia() const;

	void set_angular_inertia(float p_inertia);
	float get_angular_inertia() const;

	void set_max_linear_acceleration(float p_accel);
	float get_max_linear_acceleration() const;

	void set_max_angular_velocity(float p_omega);
	float get_max_angular_velocity() const;

	void set_bend_damping(float p_damping);
	float get_bend_damping() const;

	void set_edge_damping(float p_damping);
	float get_edge_damping() const;

	void set_neighbor_damping(float p_damping);
	float get_neighbor_damping() const;

	void set_collision_velocity_transfer(float p_transfer);
	float get_collision_velocity_transfer() const;

	void set_max_collision_velocity(float p_max_vel);
	float get_max_collision_velocity() const;

	void set_max_pelvis_shift_per_frame(float p_shift);
	float get_max_pelvis_shift_per_frame() const;

	void set_max_pelvis_rot_per_frame(float p_rot);
	float get_max_pelvis_rot_per_frame() const;

	void set_max_anchor_lift(float p_lift);
	float get_max_anchor_lift() const;

	void set_teleport_distance(float p_dist);
	float get_teleport_distance() const;

	void set_collision_margin(float p_margin);
	float get_collision_margin() const;

	void set_layer_collision_enabled(bool p_enabled);
	bool is_layer_collision_enabled() const;

	void set_layer_capture_depth(float p_depth);
	float get_layer_capture_depth() const;

	void set_floor_enabled(bool p_enabled);
	bool is_floor_enabled() const;

	void set_floor_height(float p_height);
	float get_floor_height() const;

	void set_seat_enabled(bool p_enabled);
	bool is_seat_enabled() const;

	void set_seat_height(float p_height);
	float get_seat_height() const;

	void set_seat_edge_radius(float p_radius);
	float get_seat_edge_radius() const;

	void set_backrest_enabled(bool p_enabled);
	bool is_backrest_enabled() const;

	void set_backrest_point(const Vector3 &p_point);
	Vector3 get_backrest_point() const;

	void set_backrest_normal(const Vector3 &p_normal);
	Vector3 get_backrest_normal() const;

	XPBDClothSimulator3D();
	~XPBDClothSimulator3D() override;
};
