/**************************************************************************/
/*  xpbd_hair_simulator_3d.h                                              */
/**************************************************************************/
/*  Part of the Abavel XPBD Cloth Godot 4.8 module.                       */
/**************************************************************************/

#pragma once

#include "xpbd_step.h"

#include "core/math/quaternion.h"
#include "core/math/transform_3d.h"
#include "core/math/vector3.h"
#include "core/templates/local_vector.h"
#include "core/variant/typed_array.h"
#include "scene/3d/skeleton_modifier_3d.h"
#include "scene/3d/spring_bone_collision_3d.h"
#include "scene/3d/spring_bone_collision_capsule_3d.h"
#include "scene/3d/spring_bone_collision_plane_3d.h"
#include "scene/3d/spring_bone_collision_sphere_3d.h"
#include "scene/3d/spring_bone_simulator_3d.h"

class XPBDHairSimulator3D : public SkeletonModifier3D {
	GDCLASS(XPBDHairSimulator3D, SkeletonModifier3D);

public:
	enum ColliderType {
		COLLIDER_CAPSULE = 0,
		COLLIDER_SPHERE = 1,
		COLLIDER_PLANE = 2,
	};

private:
	struct ChainColliderRef {
		int col_idx = -1;
		bool augmented = false; // If true, cap effective particle radius to MIN(p_rad, 0.022f).
	};

	struct Chain {
		String root_name;
		String end_name;
		int root_bone = -1;
		int end_bone = -1;
		int root_parent_bone = -1;
		bool extend_end = false;
		LocalVector<int> bones;
		LocalVector<ChainColliderRef> collider_refs;
		int p_start = 0;
		int p_count = 0;
		int seg_start = 0;
		int seg_count = 0;
		Quaternion prev_root_parent_q;
		Quaternion curr_root_parent_q;
	};

	struct ColliderEntry {
		ObjectID node_id;
		int type = COLLIDER_SPHERE;
		int synth_bone_a = -1;
		int synth_bone_b = -1;
		Vector3 synth_off_a;
		Vector3 synth_off_b;
		float synth_radius = 0.0f;
		float radius_pad = 0.0f;
		Vector3 prev_a;
		Vector3 prev_b;
		Vector3 curr_a;
		Vector3 curr_b;
		float prev_r = 0.0f;
		float curr_r = 0.0f;
		Vector3 prev_nrm = Vector3(0.0f, 1.0f, 0.0f);
		Vector3 curr_nrm = Vector3(0.0f, 1.0f, 0.0f);
		bool inside = false;
		bool initialized = false;
	};

	struct LateralLink {
		int p_a = -1;
		int p_b = -1;
		float rest_len = 0.0f;
		float t_depth = 0.0f;
	};

	struct LayerSepLink {
		int out_p = -1;
		int out_chain = 0;
		int in_a = -1;
		int in_b = -1;
		int in_a_parent = -1;
		float sign = 1.0f;
		float rest_sep = 0.008f;
		Vector3 rest_out_in_parent;
	};

	// User-configured properties.
	int substeps = 6;
	float max_substep_dt = 1.0f / 360.0f;
	int constraint_iterations = 2;
	int simulation_fps = 0;
	Vector3 gravity = Vector3(0.0f, -9.81f, 0.0f);
	float gravity_scale = 1.0f;
	Vector3 wind_velocity = Vector3(0.0f, 0.0f, 0.0f);
	bool air_uses_skeleton_velocity = true;
	float aero_drag = 0.72f;
	float stiffness_scale = 1.0f;
	float damping_scale = 18.0f;
	float lateral_stiffness = 0.80f;
	float layer_separation_strength = 0.70f;
	float linear_inertia = 0.0f;
	float angular_inertia = 0.0f;
	float max_linear_acceleration = 6.0f;
	float max_angular_velocity = 4.0f;
	float edge_damping = 20.0f;
	float neighbor_damping = 26.0f;
	float collision_velocity_transfer = 0.08f;
	float max_collision_velocity = 0.70f;
	float collision_friction = 0.20f;
	float collision_margin = 0.002f;
	float max_head_shift_per_frame = 0.030f;
	float max_head_rot_per_frame = 0.18f;
	float max_tip_speed = 4.2f;
	float teleport_distance = 1.5f;

	// Topology & source tracking.
	ObjectID source_id;
	int head_bone = -1;
	LocalVector<Chain> chains;
	LocalVector<ColliderEntry> colliders;
	LocalVector<LateralLink> lateral_links;
	LocalVector<LayerSepLink> layer_sep_links;

	// Per-particle buffers (total = sum of chain.p_count).
	LocalVector<Vector3> pos;
	LocalVector<Vector3> pred;
	LocalVector<Vector3> vel;
	LocalVector<Vector3> rest_pos;
	LocalVector<Vector3> prev_ref_pos;
	LocalVector<Vector3> curr_ref_pos;
	LocalVector<Vector3> pre_col_pred;
	LocalVector<Vector3> col_disp_accum;
	LocalVector<float> col_v_allow;
	LocalVector<uint8_t> col_hit_flag;
	LocalVector<float> inv_masses;
	LocalVector<float> particle_radii;
	LocalVector<float> particle_drag;
	LocalVector<float> particle_gravity;

	// Per-segment buffers (total = sum of chain.seg_count).
	LocalVector<Vector3> forward_vec;
	LocalVector<Vector3> anim_dir_in_parent;
	LocalVector<Quaternion> anim_local_rot;
	LocalVector<Quaternion> prev_bone_rot;
	LocalVector<Quaternion> last_local_rot;
	LocalVector<float> rest_lengths;
	LocalVector<float> seg_stiffness;
	LocalVector<float> seg_drag;
	LocalVector<float> seg_gravity;
	LocalVector<float> seg_radius;
	LocalVector<Vector3> lambda_bend_vec;

	// Reusable per-step scratch buffers (avoid per-frame heap allocations).
	LocalVector<Vector3> sub_col_a;
	LocalVector<Vector3> sub_col_b;
	LocalVector<Vector3> sub_col_va;
	LocalVector<Vector3> sub_col_vb;
	LocalVector<Vector3> sub_col_mid;
	LocalVector<Vector3> sub_col_nrm;
	LocalVector<float> sub_col_r;
	LocalVector<float> sub_col_bound_r;
	LocalVector<Quaternion> sub_root_q;
	LocalVector<Vector3> writeback_root_origin;
	LocalVector<float> particle_damp_exp;

	// Frame / temporal state.
	XPBDStep scheduler;
	bool state_initialized = false;
	bool skel_xform_initialized = false;
	Transform3D prev_skel_global;
	bool head_pose_initialized = false;
	Vector3 prev_head_pos;
	Basis prev_head_basis;
	Vector3 filtered_v_skel_world;
	Vector3 filtered_a_skel_world;
	Vector3 filtered_omega_local;
	Vector3 filtered_alpha_local;
	float idle_elapsed = 0.0f;
	uint64_t last_step_time_usec = 0;

	Skeleton3D *_resolve_skeleton() const;
	void _cache_head_bone(Skeleton3D *p_skeleton);
	void _build_lateral_and_layer_links(Skeleton3D *p_skeleton);
	void _sample_anim_local_poses(Skeleton3D *p_skeleton);
	void _sample_collider(Skeleton3D *p_skeleton, const Transform3D &p_skel_inv, ColliderEntry &r_entry, bool p_snap_prev) const;
	void _apply_last_pose(Skeleton3D *p_skeleton);
	void _writeback_pose(Skeleton3D *p_skeleton);

protected:
	static void _bind_methods();
	virtual void _skeleton_changed(Skeleton3D *p_old, Skeleton3D *p_new) override;
	virtual void _process_modification(double p_delta) override;

public:
	virtual bool has_process() const override { return true; }

	void sync_from_spring_bone_simulator(SpringBoneSimulator3D *p_source);
	void clear();
	void reset();

	int get_chain_count() const;
	int get_particle_count() const;
	PackedVector3Array get_particle_positions() const;
	uint64_t get_last_step_time_usec() const;

	void set_substeps(int p_substeps);
	int get_substeps() const;

	void set_max_substep_dt(float p_dt);
	float get_max_substep_dt() const;

	void set_constraint_iterations(int p_iterations);
	int get_constraint_iterations() const;

	void set_simulation_fps(int p_fps);
	int get_simulation_fps() const;

	void set_gravity(const Vector3 &p_gravity);
	Vector3 get_gravity() const;

	void set_gravity_scale(float p_scale);
	float get_gravity_scale() const;

	void set_wind_velocity(const Vector3 &p_wind);
	Vector3 get_wind_velocity() const;

	void set_air_uses_skeleton_velocity(bool p_enabled);
	bool get_air_uses_skeleton_velocity() const;

	void set_aero_drag(float p_drag);
	float get_aero_drag() const;

	void set_stiffness_scale(float p_scale);
	float get_stiffness_scale() const;

	void set_damping_scale(float p_scale);
	float get_damping_scale() const;

	void set_lateral_stiffness(float p_stiffness);
	float get_lateral_stiffness() const;

	void set_layer_separation_strength(float p_strength);
	float get_layer_separation_strength() const;

	void set_linear_inertia(float p_inertia);
	float get_linear_inertia() const;

	void set_angular_inertia(float p_inertia);
	float get_angular_inertia() const;

	void set_max_linear_acceleration(float p_max_accel);
	float get_max_linear_acceleration() const;

	void set_max_angular_velocity(float p_max_vel);
	float get_max_angular_velocity() const;

	void set_edge_damping(float p_damping);
	float get_edge_damping() const;

	void set_neighbor_damping(float p_damping);
	float get_neighbor_damping() const;

	void set_collision_velocity_transfer(float p_transfer);
	float get_collision_velocity_transfer() const;

	void set_max_collision_velocity(float p_max_vel);
	float get_max_collision_velocity() const;

	void set_collision_friction(float p_friction);
	float get_collision_friction() const;

	void set_collision_margin(float p_margin);
	float get_collision_margin() const;

	void set_max_head_shift_per_frame(float p_shift);
	float get_max_head_shift_per_frame() const;

	void set_max_head_rot_per_frame(float p_rot);
	float get_max_head_rot_per_frame() const;

	void set_max_tip_speed(float p_speed);
	float get_max_tip_speed() const;

	void set_teleport_distance(float p_distance);
	float get_teleport_distance() const;

	XPBDHairSimulator3D();
};
