/**************************************************************************/
/*  xpbd_hair_simulator_3d.cpp                                            */
/**************************************************************************/
/*  Part of the Abavel XPBD Cloth Godot 4.8 module.                       */
/**************************************************************************/

#include "xpbd_hair_simulator_3d.h"

#include "core/math/math_funcs.h"
#include "core/object/class_db.h"
#include "core/os/time.h"
#include "core/templates/hash_map.h"
#include "core/templates/sort_array.h"
#include "scene/resources/curve.h"

#include <cstring>

namespace {

static _FORCE_INLINE_ bool _xpbd_hair_is_digits(const String &p_str) {
	if (p_str.is_empty()) {
		return false;
	}
	for (int i = 0; i < p_str.length(); i++) {
		char32_t ch = p_str[i];
		if (ch < '0' || ch > '9') {
			return false;
		}
	}
	return true;
}

static bool _xpbd_hair_parse_chain_name(const String &p_name, String &r_stem, int &r_idx) {
	Vector<String> parts = p_name.split("_");
	int n = parts.size();
	if (n < 2) {
		return false;
	}

	int trailing_digits = 0;
	for (int i = n - 1; i >= 0; i--) {
		if (_xpbd_hair_is_digits(parts[i])) {
			trailing_digits++;
		} else {
			break;
		}
	}

	int idx_pos = -1;
	int stem_end = -1;
	if (trailing_digits >= 2) {
		idx_pos = n - 2;
		stem_end = n - 2;
	} else if (trailing_digits == 1) {
		idx_pos = n - 1;
		stem_end = n - 1;
	} else {
		return false;
	}

	if (stem_end <= 0) {
		return false;
	}

	String stem;
	for (int i = 0; i < stem_end; i++) {
		if (i > 0) {
			stem += "_";
		}
		stem += parts[i];
	}
	r_stem = stem;
	r_idx = parts[idx_pos].to_int();
	return true;
}

struct _XPBDHairIndexedChain {
	int chain_idx = -1;
	int name_idx = 0;
};

struct _XPBDHairIndexedChainCmp {
	_FORCE_INLINE_ bool operator()(const _XPBDHairIndexedChain &p_a, const _XPBDHairIndexedChain &p_b) const {
		return p_a.name_idx < p_b.name_idx;
	}
};

static _FORCE_INLINE_ Quaternion _xpbd_hair_from_to_rotation(const Vector3 &p_from, const Vector3 &p_to, const Quaternion &p_prev_rot) {
	float d = p_from.dot(p_to);
	if (d >= 1.0f - 1e-6f) {
		return Quaternion();
	}
	if (d <= -1.0f + 1e-6f) {
		if (p_prev_rot.length_squared() > 0.5f && p_prev_rot != Quaternion()) {
			return p_prev_rot;
		}
		Vector3 ortho = (Math::abs(p_from.x) < 0.9f) ? Vector3(1.0f, 0.0f, 0.0f) : Vector3(0.0f, 1.0f, 0.0f);
		return Quaternion(p_from.cross(ortho).normalized(), Math::PI);
	}
	Vector3 c = p_from.cross(p_to);
	float w = 1.0f + d;
	float norm_sq = c.x * c.x + c.y * c.y + c.z * c.z + w * w;
	if (norm_sq < 1e-12f) {
		return Quaternion();
	}
	float inv_norm = 1.0f / Math::sqrt(norm_sq);
	return Quaternion(c.x * inv_norm, c.y * inv_norm, c.z * inv_norm, w * inv_norm);
}

static _FORCE_INLINE_ void _xpbd_hair_capsule_query(
		const Vector3 &p_point,
		const Vector3 &p_a,
		const Vector3 &p_b,
		float p_r,
		bool p_inside,
		float &r_sdf,
		Vector3 &r_nrm,
		float &r_t) {
	Vector3 ab = p_b - p_a;
	float ab_len_sq = ab.length_squared();
	float t = 0.0f;
	if (ab_len_sq > 1e-12f) {
		t = CLAMP((p_point - p_a).dot(ab) / ab_len_sq, 0.0f, 1.0f);
	}
	Vector3 q = p_a + ab * t;
	Vector3 diff = p_point - q;
	float dist = diff.length();
	Vector3 out_nrm;
	if (dist > 1e-6f) {
		out_nrm = diff / dist;
	} else {
		Vector3 fallback = (Math::abs(ab.x) < 0.9f * Math::sqrt(MAX(ab_len_sq, 1e-12f))) ? Vector3(1.0f, 0.0f, 0.0f) : Vector3(0.0f, 1.0f, 0.0f);
		out_nrm = (ab_len_sq > 1e-12f) ? ab.cross(fallback).normalized() : Vector3(0.0f, 1.0f, 0.0f);
	}
	r_t = t;
	if (p_inside) {
		r_sdf = p_r - dist;
		r_nrm = -out_nrm;
	} else {
		r_sdf = dist - p_r;
		r_nrm = out_nrm;
	}
}

static _FORCE_INLINE_ void _xpbd_hair_sphere_query(
		const Vector3 &p_point,
		const Vector3 &p_center,
		float p_r,
		bool p_inside,
		float &r_sdf,
		Vector3 &r_nrm) {
	Vector3 diff = p_point - p_center;
	float dist = diff.length();
	Vector3 out_nrm = (dist > 1e-6f) ? (diff / dist) : Vector3(0.0f, 1.0f, 0.0f);
	if (p_inside) {
		r_sdf = p_r - dist;
		r_nrm = -out_nrm;
	} else {
		r_sdf = dist - p_r;
		r_nrm = out_nrm;
	}
}

// Ericson Real-Time Collision Detection 5.1.9: closest points between segments [p1,q1] and [p2,q2].
static _FORCE_INLINE_ void _xpbd_hair_seg_seg_closest(
		const Vector3 &p_p1,
		const Vector3 &p_q1,
		const Vector3 &p_p2,
		const Vector3 &p_q2,
		float &r_s,
		float &r_t) {
	constexpr float EPS = 1e-12f;
	Vector3 d1 = p_q1 - p_p1;
	Vector3 d2 = p_q2 - p_p2;
	Vector3 r = p_p1 - p_p2;
	float a = d1.dot(d1);
	float e = d2.dot(d2);
	float f = d2.dot(r);
	float s = 0.0f;
	float t = 0.0f;
	if (a <= EPS && e <= EPS) {
		r_s = 0.0f;
		r_t = 0.0f;
		return;
	}
	if (a <= EPS) {
		s = 0.0f;
		t = CLAMP(f / e, 0.0f, 1.0f);
	} else {
		float c = d1.dot(r);
		if (e <= EPS) {
			t = 0.0f;
			s = CLAMP(-c / a, 0.0f, 1.0f);
		} else {
			float b = d1.dot(d2);
			float denom = a * e - b * b;
			if (denom > EPS) {
				s = CLAMP((b * f - c * e) / denom, 0.0f, 1.0f);
			} else {
				s = 0.0f;
			}
			t = (b * s + f) / e;
			if (t < 0.0f) {
				t = 0.0f;
				s = CLAMP(-c / a, 0.0f, 1.0f);
			} else if (t > 1.0f) {
				t = 1.0f;
				s = CLAMP((b - c) / a, 0.0f, 1.0f);
			}
		}
	}
	r_s = s;
	r_t = t;
}

static _FORCE_INLINE_ float _xpbd_hair_sample_curve(const Ref<Curve> &p_curve, float p_t) {
	if (p_curve.is_null()) {
		return 1.0f;
	}
	return p_curve->sample_baked(p_t);
}

static _FORCE_INLINE_ Vector3 _xpbd_hair_rotate_around(const Vector3 &p_point, const Vector3 &p_pivot, const Quaternion &p_q) {
	return p_pivot + p_q.xform(p_point - p_pivot);
}

} // namespace

XPBDHairSimulator3D::XPBDHairSimulator3D() {
}

Skeleton3D *XPBDHairSimulator3D::_resolve_skeleton() const {
	return get_skeleton();
}

void XPBDHairSimulator3D::_cache_head_bone(Skeleton3D *p_skeleton) {
	head_bone = -1;
	if (!p_skeleton) {
		return;
	}
	static const char *head_candidates[] = { "Head", "head", "neck_01", "pelvis", nullptr };
	for (int i = 0; head_candidates[i] != nullptr; i++) {
		int idx = p_skeleton->find_bone(head_candidates[i]);
		if (idx >= 0) {
			head_bone = idx;
			return;
		}
	}
}

void XPBDHairSimulator3D::_skeleton_changed(Skeleton3D *p_old, Skeleton3D *p_new) {
	SkeletonModifier3D::_skeleton_changed(p_old, p_new);
	_cache_head_bone(p_new);
	if (p_old != p_new) {
		state_initialized = false;
		skel_xform_initialized = false;
		head_pose_initialized = false;
	}
}

void XPBDHairSimulator3D::clear() {
	source_id = ObjectID();
	chains.clear();
	colliders.clear();
	lateral_links.clear();
	layer_sep_links.clear();

	pos.clear();
	pred.clear();
	vel.clear();
	rest_pos.clear();
	prev_ref_pos.clear();
	curr_ref_pos.clear();
	pre_col_pred.clear();
	col_disp_accum.clear();
	col_v_allow.clear();
	col_hit_flag.clear();
	inv_masses.clear();
	particle_radii.clear();
	particle_drag.clear();
	particle_gravity.clear();

	forward_vec.clear();
	anim_dir_in_parent.clear();
	anim_local_rot.clear();
	prev_bone_rot.clear();
	last_local_rot.clear();
	rest_lengths.clear();
	seg_stiffness.clear();
	seg_drag.clear();
	seg_gravity.clear();
	seg_radius.clear();
	lambda_bend_vec.clear();

	sub_col_a.clear();
	sub_col_b.clear();
	sub_col_va.clear();
	sub_col_vb.clear();
	sub_col_mid.clear();
	sub_col_nrm.clear();
	sub_col_r.clear();
	sub_col_bound_r.clear();
	sub_root_q.clear();
	writeback_root_origin.clear();
	particle_damp_exp.clear();

	scheduler.reset_clock();
	state_initialized = false;
	skel_xform_initialized = false;
	prev_skel_global = Transform3D();
	head_pose_initialized = false;
	prev_head_pos = Vector3();
	prev_head_basis = Basis();
	filtered_v_skel_world = Vector3();
	filtered_a_skel_world = Vector3();
	filtered_omega_local = Vector3();
	filtered_alpha_local = Vector3();
	idle_elapsed = 0.0f;
	last_step_time_usec = 0;
}

void XPBDHairSimulator3D::_sample_anim_local_poses(Skeleton3D *p_skeleton) {
	if (!p_skeleton || chains.is_empty()) {
		return;
	}
	int bone_count = p_skeleton->get_bone_count();
	const Vector3 *fwd_ptr = forward_vec.ptr();
	Quaternion *anim_q_ptr = anim_local_rot.ptr();
	Vector3 *anim_dir_ptr = anim_dir_in_parent.ptr();

	for (uint32_t c = 0; c < chains.size(); c++) {
		const Chain &ch = chains[c];
		for (int k = 0; k < ch.seg_count; k++) {
			int bone = ch.bones[k];
			if (bone < 0 || bone >= bone_count) {
				continue;
			}
			int s_idx = ch.seg_start + k;
			Quaternion q = p_skeleton->get_bone_pose_rotation(bone).normalized();
			anim_q_ptr[s_idx] = q;
			Vector3 dir_p = q.xform(fwd_ptr[s_idx]);
			float dp_len_sq = dir_p.length_squared();
			anim_dir_ptr[s_idx] = (dp_len_sq > 1e-12f) ? (dir_p / Math::sqrt(dp_len_sq)) : fwd_ptr[s_idx];
		}
	}
}

void XPBDHairSimulator3D::_build_lateral_and_layer_links(Skeleton3D *p_skeleton) {
	lateral_links.clear();
	layer_sep_links.clear();

	HashMap<String, LocalVector<_XPBDHairIndexedChain>> stem_groups;
	for (uint32_t c = 0; c < chains.size(); c++) {
		String stem;
		int idx = 0;
		if (!_xpbd_hair_parse_chain_name(chains[c].root_name, stem, idx)) {
			continue;
		}
		_XPBDHairIndexedChain item;
		item.chain_idx = (int)c;
		item.name_idx = idx;
		stem_groups[stem].push_back(item);
	}

	for (KeyValue<String, LocalVector<_XPBDHairIndexedChain>> &E : stem_groups) {
		LocalVector<_XPBDHairIndexedChain> &group = E.value;
		if (group.size() > 1) {
			SortArray<_XPBDHairIndexedChain, _XPBDHairIndexedChainCmp> sorter;
			sorter.sort(group.ptr(), (int)group.size());
		}
	}

	// Cross-chain lateral sibling links.
	for (const KeyValue<String, LocalVector<_XPBDHairIndexedChain>> &E : stem_groups) {
		const String &stem = E.key;
		const LocalVector<_XPBDHairIndexedChain> &group = E.value;
		int gn = (int)group.size();
		if (gn < 2) {
			continue;
		}

		bool wrap_tubular = (gn == 3) && (stem == "hair_tail" || stem == "hair_pony" || stem.begins_with("hair_tail_") || stem.begins_with("hair_pony_"));
		int pair_count = wrap_tubular ? gn : (gn - 1);
		for (int g = 0; g < pair_count; g++) {
			const Chain &ch_a = chains[group[g].chain_idx];
			const Chain &ch_b = chains[group[(g + 1) % gn].chain_idx];
			int common_m = MIN(ch_a.p_count, ch_b.p_count);
			for (int j = 1; j < common_m; j++) {
				int pa = ch_a.p_start + j;
				int pb = ch_b.p_start + j;
				float rlen = (rest_pos[pb] - rest_pos[pa]).length();
				if (rlen < 1e-5f) {
					continue;
				}
				LateralLink link;
				link.p_a = pa;
				link.p_b = pb;
				link.rest_len = rlen;
				link.t_depth = (common_m > 1) ? (float(j) / float(common_m - 1)) : 1.0f;
				lateral_links.push_back(link);
			}
		}
	}

	// Two-layer separation links: *_over outside matching inner curtain.
	for (const KeyValue<String, LocalVector<_XPBDHairIndexedChain>> &E : stem_groups) {
		const String &stem = E.key;
		if (!stem.ends_with("_over")) {
			continue;
		}
		String inner_stem = stem.substr(0, stem.length() - 5);
		const LocalVector<_XPBDHairIndexedChain> *inner_ptr = stem_groups.getptr(inner_stem);
		if (!inner_ptr || inner_ptr->size() < 2) {
			continue;
		}

		const LocalVector<_XPBDHairIndexedChain> &outer_group = E.value;
		const LocalVector<_XPBDHairIndexedChain> &inner_group = *inner_ptr;
		int n_in = (int)inner_group.size();
		for (uint32_t k = 0; k < outer_group.size(); k++) {
			int i0 = CLAMP((int)k, 0, n_in - 1);
			int i1 = CLAMP((int)k + 1, 0, n_in - 1);
			if (i0 == i1) {
				i0 = n_in - 2;
				i1 = n_in - 1;
			}
			const Chain &ch_out = chains[outer_group[k].chain_idx];
			const Chain &ch_in0 = chains[inner_group[i0].chain_idx];
			const Chain &ch_in1 = chains[inner_group[i1].chain_idx];
			Quaternion root_parent_rest_q;
			if (p_skeleton && ch_out.root_parent_bone >= 0 && ch_out.root_parent_bone < p_skeleton->get_bone_count()) {
				root_parent_rest_q = p_skeleton->get_bone_global_rest(ch_out.root_parent_bone).basis.orthonormalized().get_rotation_quaternion().normalized();
			}
			Quaternion root_parent_rest_inv = root_parent_rest_q.inverse();

			int common_m = MIN(ch_out.p_count, MIN(ch_in0.p_count, ch_in1.p_count));
			for (int j = 1; j < common_m; j++) {
				int out_p = ch_out.p_start + j;
				int in_a = ch_in0.p_start + j;
				int in_b = ch_in1.p_start + j;
				int in_a_parent = in_a - 1;

				Vector3 mid = (rest_pos[in_a] + rest_pos[in_b]) * 0.5f;
				Vector3 u = rest_pos[in_b] - rest_pos[in_a];
				Vector3 v = rest_pos[in_a] - rest_pos[in_a_parent];
				Vector3 n = u.cross(v);
				float n_len_sq = n.length_squared();
				if (n_len_sq < 1e-12f) {
					continue;
				}
				Vector3 n_unit = n / Math::sqrt(n_len_sq);
				float raw_d = (rest_pos[out_p] - mid).dot(n_unit);
				float sign = (raw_d >= 0.0f) ? 1.0f : -1.0f;

				LayerSepLink link;
				link.out_p = out_p;
				link.out_chain = outer_group[k].chain_idx;
				link.in_a = in_a;
				link.in_b = in_b;
				link.in_a_parent = in_a_parent;
				link.sign = sign;
				link.rest_sep = CLAMP(raw_d * sign, 0.004f, 0.018f);
				link.rest_out_in_parent = root_parent_rest_inv.xform(n_unit * sign).normalized();
				layer_sep_links.push_back(link);
			}
		}
	}
}

void XPBDHairSimulator3D::_sample_collider(Skeleton3D *p_skeleton, const Transform3D &p_skel_inv, ColliderEntry &r_entry, bool p_snap_prev) const {
	if (r_entry.node_id.is_null()) {
		if (!p_skeleton || r_entry.synth_bone_a < 0) {
			return;
		}
		int bc = p_skeleton->get_bone_count();
		if (r_entry.synth_bone_a >= bc) {
			return;
		}
		Transform3D tr_a = p_skeleton->get_bone_global_pose(r_entry.synth_bone_a);
		r_entry.curr_a = tr_a.xform(r_entry.synth_off_a);
		if (r_entry.synth_bone_b >= 0 && r_entry.synth_bone_b < bc) {
			Transform3D tr_b = p_skeleton->get_bone_global_pose(r_entry.synth_bone_b);
			r_entry.curr_b = tr_b.xform(r_entry.synth_off_b);
		} else {
			r_entry.curr_b = tr_a.xform(r_entry.synth_off_b);
		}
		r_entry.curr_r = r_entry.synth_radius;
		r_entry.inside = false;
		if (p_snap_prev || !r_entry.initialized) {
			r_entry.prev_a = r_entry.curr_a;
			r_entry.prev_b = r_entry.curr_b;
			r_entry.prev_r = r_entry.curr_r;
			r_entry.prev_nrm = r_entry.curr_nrm;
			r_entry.initialized = true;
		}
		return;
	}

	Object *obj = ObjectDB::get_instance(r_entry.node_id);
	SpringBoneCollision3D *col = Object::cast_to<SpringBoneCollision3D>(obj);
	if (!col) {
		return;
	}

	Transform3D tr;
	int bone = col->get_bone();
	if (bone >= 0 && p_skeleton && bone < p_skeleton->get_bone_count()) {
		tr = p_skeleton->get_bone_global_pose(bone);
		tr.origin += tr.basis.get_rotation_quaternion().xform(col->get_position_offset());
		tr.basis *= Basis(col->get_rotation_offset());
	} else {
		tr = p_skel_inv * col->get_global_transform();
	}

	if (r_entry.type == COLLIDER_CAPSULE) {
		SpringBoneCollisionCapsule3D *cap = Object::cast_to<SpringBoneCollisionCapsule3D>(col);
		if (!cap) {
			return;
		}
		float r = MAX(0.0f, cap->get_radius()) + r_entry.radius_pad;
		float h_total = MAX(0.0f, cap->get_height());
		float half_mid = MAX(0.0f, h_total * 0.5f - MAX(0.0f, cap->get_radius()));
		Vector3 up = tr.basis.xform(Vector3(0.0f, 1.0f, 0.0f));
		r_entry.curr_a = tr.origin + up * half_mid;
		r_entry.curr_b = tr.origin - up * half_mid;
		r_entry.curr_r = r;
		r_entry.inside = cap->is_inside();
	} else if (r_entry.type == COLLIDER_SPHERE) {
		SpringBoneCollisionSphere3D *sph = Object::cast_to<SpringBoneCollisionSphere3D>(col);
		if (!sph) {
			return;
		}
		r_entry.curr_a = tr.origin;
		r_entry.curr_b = tr.origin;
		r_entry.curr_r = MAX(0.0f, sph->get_radius());
		r_entry.inside = sph->is_inside();
	} else {
		r_entry.curr_a = tr.origin;
		r_entry.curr_b = tr.origin;
		r_entry.curr_r = 0.0f;
		Vector3 nrm = tr.basis.get_rotation_quaternion().xform(Vector3(0.0f, 1.0f, 0.0f));
		float n_len_sq = nrm.length_squared();
		r_entry.curr_nrm = (n_len_sq > 1e-12f) ? (nrm / Math::sqrt(n_len_sq)) : Vector3(0.0f, 1.0f, 0.0f);
		r_entry.inside = false;
	}

	if (p_snap_prev || !r_entry.initialized) {
		r_entry.prev_a = r_entry.curr_a;
		r_entry.prev_b = r_entry.curr_b;
		r_entry.prev_r = r_entry.curr_r;
		r_entry.prev_nrm = r_entry.curr_nrm;
		r_entry.initialized = true;
	}
}

void XPBDHairSimulator3D::sync_from_spring_bone_simulator(SpringBoneSimulator3D *p_source) {
	if (!p_source) {
		clear();
		return;
	}

	Skeleton3D *sk = _resolve_skeleton();
	if (!sk) {
		clear();
		source_id = p_source->get_instance_id();
		return;
	}

	_cache_head_bone(sk);
	source_id = p_source->get_instance_id();

	struct PendingChain {
		String root_name;
		String end_name;
		int root_bone = -1;
		int end_bone = -1;
		int root_parent_bone = -1;
		bool extend_end = false;
		int setting_index = -1;
		LocalVector<int> bones;
	};

	LocalVector<PendingChain> pending;
	int setting_count = p_source->get_setting_count();
	int bone_count = sk->get_bone_count();

	for (int i = 0; i < setting_count; i++) {
		String root_name = p_source->get_root_bone_name(i);
		String end_name = p_source->get_end_bone_name(i);
		int root_bone = sk->find_bone(root_name);
		int end_bone = sk->find_bone(end_name);
		if (root_bone < 0 || end_bone < 0 || root_bone >= bone_count || end_bone >= bone_count) {
			continue;
		}

		// Walk parent links from end_bone up to root_bone.
		LocalVector<int> rev_bones;
		int cur = end_bone;
		bool reached = false;
		int guard = 0;
		while (cur >= 0 && guard < bone_count + 1) {
			rev_bones.push_back(cur);
			if (cur == root_bone) {
				reached = true;
				break;
			}
			cur = sk->get_bone_parent(cur);
			guard++;
		}
		if (!reached) {
			continue;
		}

		bool extend_end = p_source->is_end_bone_extended(i) && (p_source->get_end_bone_length(i) > 1e-5f);
		int p_count = (int)rev_bones.size() + (extend_end ? 1 : 0);
		if (p_count < 2) {
			continue;
		}

		PendingChain pc;
		pc.root_name = root_name;
		pc.end_name = end_name;
		pc.root_bone = root_bone;
		pc.end_bone = end_bone;
		pc.root_parent_bone = sk->get_bone_parent(root_bone);
		pc.extend_end = extend_end;
		pc.setting_index = i;
		pc.bones.resize(rev_bones.size());
		for (uint32_t j = 0; j < rev_bones.size(); j++) {
			pc.bones[j] = rev_bones[rev_bones.size() - 1 - j];
		}
		pending.push_back(pc);
	}

	// Check if ordered chain topology matches existing state to preserve simulation without popping.
	bool topology_matches = state_initialized && (pending.size() == chains.size());
	if (topology_matches) {
		for (uint32_t c = 0; c < pending.size(); c++) {
			if (pending[c].root_bone != chains[c].root_bone ||
					pending[c].end_bone != chains[c].end_bone ||
					pending[c].extend_end != chains[c].extend_end ||
					pending[c].bones.size() != chains[c].bones.size()) {
				topology_matches = false;
				break;
			}
		}
	}

	// Save previous collider states by ObjectID / synth bone-pair so preserving state won't snap velocities.
	HashMap<ObjectID, ColliderEntry> old_colliders;
	HashMap<uint64_t, ColliderEntry> old_synth_colliders;
	if (topology_matches) {
		for (uint32_t k = 0; k < colliders.size(); k++) {
			if (colliders[k].node_id.is_valid()) {
				old_colliders[colliders[k].node_id] = colliders[k];
			} else if (colliders[k].synth_bone_a >= 0) {
				uint64_t key = (uint64_t(uint32_t(colliders[k].synth_bone_a)) << 32) | uint64_t(uint32_t(colliders[k].synth_bone_b));
				old_synth_colliders[key] = colliders[k];
			}
		}
	}

	// Deduplicate colliders across all pending chains.
	colliders.clear();
	HashMap<ObjectID, int> collider_map;

	auto register_collider_node = [&](Node *p_node) -> int {
		SpringBoneCollision3D *col = Object::cast_to<SpringBoneCollision3D>(p_node);
		if (!col) {
			return -1;
		}
		int col_type = -1;
		if (Object::cast_to<SpringBoneCollisionCapsule3D>(col)) {
			col_type = COLLIDER_CAPSULE;
		} else if (Object::cast_to<SpringBoneCollisionSphere3D>(col)) {
			col_type = COLLIDER_SPHERE;
		} else if (Object::cast_to<SpringBoneCollisionPlane3D>(col)) {
			col_type = COLLIDER_PLANE;
		} else {
			return -1;
		}

		ObjectID id = col->get_instance_id();
		int idx = -1;
		if (const int *existing = collider_map.getptr(id)) {
			idx = *existing;
		} else {
			ColliderEntry entry;
			entry.node_id = id;
			entry.type = col_type;
			if (const ColliderEntry *old = old_colliders.getptr(id)) {
				entry = *old;
				entry.type = col_type;
			}
			// Apply targeted padding ONLY on Shoulders and Body_upperarm_l/r.
			String cname = col->get_name();
			if (cname == "Shoulders") {
				entry.radius_pad = 0.006f;
			} else if (cname == "Body_upperarm_l" || cname == "Body_upperarm_r") {
				entry.radius_pad = 0.002f;
			} else {
				entry.radius_pad = 0.0f;
			}
			idx = (int)colliders.size();
			colliders.push_back(entry);
			collider_map[id] = idx;
		}
		return idx;
	};

	auto add_collider_node = [&](Node *p_node, LocalVector<ChainColliderRef> &r_chain_cols) {
		int idx = register_collider_node(p_node);
		if (idx < 0) {
			return;
		}
		for (uint32_t m = 0; m < r_chain_cols.size(); m++) {
			if (r_chain_cols[m].col_idx == idx) {
				return;
			}
		}
		ChainColliderRef ref;
		ref.col_idx = idx;
		ref.augmented = false;
		r_chain_cols.push_back(ref);
	};

	LocalVector<Chain> new_chains;
	new_chains.resize(pending.size());
	int total_particles = 0;
	int total_segments = 0;

	for (uint32_t c = 0; c < pending.size(); c++) {
		const PendingChain &pc = pending[c];
		int i = pc.setting_index;
		Chain &ch = new_chains[c];
		ch.root_name = pc.root_name;
		ch.end_name = pc.end_name;
		ch.root_bone = pc.root_bone;
		ch.end_bone = pc.end_bone;
		ch.root_parent_bone = pc.root_parent_bone;
		ch.extend_end = pc.extend_end;
		ch.bones = pc.bones;
		ch.p_start = total_particles;
		ch.p_count = (int)pc.bones.size() + (pc.extend_end ? 1 : 0);
		ch.seg_start = total_segments;
		ch.seg_count = ch.p_count - 1;
		total_particles += ch.p_count;
		total_segments += ch.seg_count;

		if (topology_matches) {
			ch.prev_root_parent_q = chains[c].prev_root_parent_q;
			ch.curr_root_parent_q = chains[c].curr_root_parent_q;
		}

		// Collect colliders for setting i.
		if (p_source->are_all_child_collisions_enabled(i)) {
			HashMap<ObjectID, bool> excluded;
			int ex_count = p_source->get_exclude_collision_count(i);
			for (int k = 0; k < ex_count; k++) {
				Node *ex_node = p_source->get_node_or_null(p_source->get_exclude_collision_path(i, k));
				if (ex_node) {
					excluded[ex_node->get_instance_id()] = true;
				}
			}
			int child_count = p_source->get_child_count();
			for (int k = 0; k < child_count; k++) {
				Node *child = p_source->get_child(k);
				if (excluded.has(child->get_instance_id())) {
					continue;
				}
				add_collider_node(child, ch.collider_refs);
			}
		} else {
			int col_count = p_source->get_collision_count(i);
			for (int k = 0; k < col_count; k++) {
				Node *col_node = p_source->get_node_or_null(p_source->get_collision_path(i, k));
				add_collider_node(col_node, ch.collider_refs);
			}
		}
	}

	chains = new_chains;

	// Resize per-particle and per-segment buffers.
	if (!topology_matches) {
		pos.resize(total_particles);
		vel.resize(total_particles);
		prev_ref_pos.resize(total_particles);
		prev_bone_rot.resize(total_segments);
		last_local_rot.resize(total_segments);
		lambda_bend_vec.resize(total_segments);
	}
	pred.resize(total_particles);
	rest_pos.resize(total_particles);
	curr_ref_pos.resize(total_particles);
	pre_col_pred.resize(total_particles);
	col_disp_accum.resize(total_particles);
	col_v_allow.resize(total_particles);
	col_hit_flag.resize(total_particles);
	inv_masses.resize(total_particles);
	particle_radii.resize(total_particles);
	particle_drag.resize(total_particles);
	particle_gravity.resize(total_particles);

	forward_vec.resize(total_segments);
	anim_dir_in_parent.resize(total_segments);
	anim_local_rot.resize(total_segments);
	rest_lengths.resize(total_segments);
	seg_stiffness.resize(total_segments);
	seg_drag.resize(total_segments);
	seg_gravity.resize(total_segments);
	seg_radius.resize(total_segments);

	// Populate rest geometry & per-joint physics parameters from SpringBoneSimulator3D.
	for (uint32_t c = 0; c < chains.size(); c++) {
		const Chain &ch = chains[c];
		int i = pending[c].setting_index;

		Ref<Curve> stiff_curve = p_source->get_stiffness_damping_curve(i);
		Ref<Curve> drag_curve = p_source->get_drag_damping_curve(i);
		Ref<Curve> grav_curve = p_source->get_gravity_damping_curve(i);
		Ref<Curve> rad_curve = p_source->get_radius_damping_curve(i);
		bool individual = p_source->is_config_individual(i);
		int ind_count = individual ? p_source->get_joint_count(i) : 0;

		float base_stiff = p_source->get_stiffness(i);
		float base_drag = p_source->get_drag(i);
		float base_grav = p_source->get_gravity(i);
		float base_rad = p_source->get_radius(i);

		int m = ch.p_count;
		int seg_count = ch.seg_count;

		for (int j = 0; j < m; j++) {
			int p_idx = ch.p_start + j;
			if (j == 0) {
				inv_masses[p_idx] = 0.0f;
			} else {
				float frac = (m > 2) ? (float(j - 1) / float(m - 2)) : 0.0f;
				inv_masses[p_idx] = Math::lerp(1.0f, 1.35f, frac);
			}
			particle_radii[p_idx] = 0.0f;
			particle_drag[p_idx] = base_drag;
			particle_gravity[p_idx] = base_grav;

			if (j < (int)ch.bones.size()) {
				rest_pos[p_idx] = sk->get_bone_global_rest(ch.bones[j]).origin;
			} else {
				// Virtual end bone tip in skeleton rest space.
				Transform3D end_gr = sk->get_bone_global_rest(ch.end_bone);
				Vector3 axis = p_source->get_end_bone_axis(ch.end_bone, p_source->get_end_bone_direction(i));
				float axis_len = axis.length();
				Vector3 axis_n = (axis_len > 1e-6f) ? (axis / axis_len) : Vector3(0.0f, 1.0f, 0.0f);
				rest_pos[p_idx] = end_gr.xform(axis_n * p_source->get_end_bone_length(i));
			}
		}

		for (int k = 0; k < seg_count; k++) {
			int s_idx = ch.seg_start + k;
			int bone = ch.bones[k];
			float t = (seg_count > 1) ? (float(k) / float(seg_count - 1)) : 0.0f;

			float stiff = 0.0f;
			float drag = 0.0f;
			float grav = 0.0f;
			float rad = 0.0f;
			if (individual && k < ind_count) {
				stiff = p_source->get_joint_stiffness(i, k);
				drag = p_source->get_joint_drag(i, k);
				grav = p_source->get_joint_gravity(i, k);
				rad = p_source->get_joint_radius(i, k);
			} else {
				stiff = base_stiff * _xpbd_hair_sample_curve(stiff_curve, t);
				drag = base_drag * _xpbd_hair_sample_curve(drag_curve, t);
				grav = base_grav * _xpbd_hair_sample_curve(grav_curve, t);
				rad = base_rad * _xpbd_hair_sample_curve(rad_curve, t);
			}

			seg_stiffness[s_idx] = MAX(0.0f, stiff);
			seg_drag[s_idx] = MAX(0.0f, drag);
			seg_gravity[s_idx] = grav;
			seg_radius[s_idx] = MAX(0.0f, rad);

			// Assign segment properties to tip particle p_start + k + 1.
			int tip_p = ch.p_start + k + 1;
			particle_radii[tip_p] = MAX(0.0f, rad);
			particle_drag[tip_p] = MAX(0.0f, drag);
			particle_gravity[tip_p] = grav;

			Vector3 fwd;
			float rlen = 0.0f;
			if (k < (int)ch.bones.size() - 1) {
				Vector3 child_origin = sk->get_bone_rest(ch.bones[k + 1]).origin;
				rlen = child_origin.length();
				fwd = (rlen > 1e-6f) ? (child_origin / rlen) : Vector3(0.0f, 1.0f, 0.0f);
			} else {
				Vector3 axis = p_source->get_end_bone_axis(ch.end_bone, p_source->get_end_bone_direction(i));
				float axis_len = axis.length();
				fwd = (axis_len > 1e-6f) ? (axis / axis_len) : Vector3(0.0f, 1.0f, 0.0f);
				rlen = p_source->get_end_bone_length(i);
			}

			forward_vec[s_idx] = fwd;
			rest_lengths[s_idx] = MAX(rlen, 1e-5f);

			Transform3D rest_local = sk->get_bone_rest(bone);
			Basis rest_b = rest_local.basis.orthonormalized();
			anim_local_rot[s_idx] = rest_b.get_rotation_quaternion().normalized();
			Vector3 dir_p = rest_b.xform(fwd);
			float dp_len = dir_p.length();
			anim_dir_in_parent[s_idx] = (dp_len > 1e-6f) ? (dir_p / dp_len) : fwd;
		}
		if (seg_count > 0) {
			particle_radii[ch.p_start] = seg_radius[ch.seg_start];
		}
	}

	// Part 1: Auto-augment complete upper-body & limb colliders (rest-safe!).
	{
		LocalVector<int> candidate_cols;
		bool found_shoulders = false;
		bool found_upperarm_l = false;
		bool found_upperarm_r = false;

		static const char *upper_body_names[] = {
			"Shoulders",
			"Body_spine_03",
			"Body_spine_01",
			"Body_pelvis",
			"Body_Head",
			"Body_upperarm_l",
			"Body_upperarm_r",
			nullptr
		};
		int child_count = p_source->get_child_count();
		for (int k = 0; k < child_count; k++) {
			Node *child = p_source->get_child(k);
			String cname = child->get_name();
			bool is_candidate = false;
			for (int n = 0; upper_body_names[n] != nullptr; n++) {
				if (cname == upper_body_names[n]) {
					is_candidate = true;
					break;
				}
			}
			if (!is_candidate) {
				continue;
			}
			int ci = register_collider_node(child);
			if (ci >= 0) {
				candidate_cols.push_back(ci);
				if (cname == "Shoulders") {
					found_shoulders = true;
				} else if (cname == "Body_upperarm_l") {
					found_upperarm_l = true;
				} else if (cname == "Body_upperarm_r") {
					found_upperarm_r = true;
				}
			}
		}

		auto add_synth_capsule = [&](int p_ba, int p_bb, const Vector3 &p_oa, const Vector3 &p_ob, float p_r) {
			ColliderEntry entry;
			entry.type = COLLIDER_CAPSULE;
			entry.synth_bone_a = p_ba;
			entry.synth_bone_b = p_bb;
			entry.synth_off_a = p_oa;
			entry.synth_off_b = p_ob;
			entry.synth_radius = p_r;
			uint64_t key = (uint64_t(uint32_t(p_ba)) << 32) | uint64_t(uint32_t(p_bb));
			if (const ColliderEntry *old = old_synth_colliders.getptr(key)) {
				entry.prev_a = old->prev_a;
				entry.prev_b = old->prev_b;
				entry.prev_r = old->prev_r;
				entry.curr_a = old->curr_a;
				entry.curr_b = old->curr_b;
				entry.curr_r = old->curr_r;
				entry.initialized = old->initialized;
			}
			int ci = (int)colliders.size();
			colliders.push_back(entry);
			candidate_cols.push_back(ci);
		};

		int b_spine_03 = sk->find_bone("spine_03");
		int b_upperarm_l = sk->find_bone("upperarm_l");
		int b_upperarm_r = sk->find_bone("upperarm_r");
		int b_lowerarm_l = sk->find_bone("lowerarm_l");
		int b_lowerarm_r = sk->find_bone("lowerarm_r");
		int b_neck_01 = sk->find_bone("neck_01");
		int b_head = sk->find_bone("Head");

		if (!found_shoulders && b_spine_03 >= 0) {
			Transform3D sp3_rest_inv = sk->get_bone_global_rest(b_spine_03).affine_inverse();
			add_synth_capsule(b_spine_03, -1, sp3_rest_inv.xform(Vector3(-0.16f, 1.303f, 0.005f)), sp3_rest_inv.xform(Vector3(0.16f, 1.303f, 0.005f)), 0.073f);
		}
		if (!found_upperarm_l && b_upperarm_l >= 0 && b_lowerarm_l >= 0) {
			add_synth_capsule(b_upperarm_l, b_lowerarm_l, Vector3(), Vector3(), 0.057f);
		}
		if (!found_upperarm_r && b_upperarm_r >= 0 && b_lowerarm_r >= 0) {
			add_synth_capsule(b_upperarm_r, b_lowerarm_r, Vector3(), Vector3(), 0.057f);
		}
		if (b_neck_01 >= 0 && b_head >= 0) {
			add_synth_capsule(b_neck_01, b_head, Vector3(), Vector3(), 0.052f);
		}

		if (!candidate_cols.is_empty()) {
			Transform3D skel_rest_inv = sk->get_global_transform().affine_inverse();
			struct RestColGeom {
				int col_idx = -1;
				int type = COLLIDER_SPHERE;
				Vector3 a;
				Vector3 b;
				float r = 0.0f;
				bool inside = false;
			};
			LocalVector<RestColGeom> rest_geoms;
			for (uint32_t m = 0; m < candidate_cols.size(); m++) {
				int ci = candidate_cols[m];
				const ColliderEntry &ce = colliders[ci];
				RestColGeom rg;
				rg.col_idx = ci;
				rg.type = ce.type;
				if (ce.node_id.is_null()) {
					if (ce.synth_bone_a < 0) {
						continue;
					}
					Transform3D tr_a = sk->get_bone_global_rest(ce.synth_bone_a);
					rg.a = tr_a.xform(ce.synth_off_a);
					rg.b = (ce.synth_bone_b >= 0) ? sk->get_bone_global_rest(ce.synth_bone_b).xform(ce.synth_off_b) : tr_a.xform(ce.synth_off_b);
					rg.r = ce.synth_radius;
					rg.inside = false;
				} else {
					SpringBoneCollision3D *col = Object::cast_to<SpringBoneCollision3D>(ObjectDB::get_instance(ce.node_id));
					if (!col) {
						continue;
					}
					Transform3D tr;
					int cb = col->get_bone();
					if (cb >= 0 && cb < bone_count) {
						tr = sk->get_bone_global_rest(cb);
						tr.origin += tr.basis.get_rotation_quaternion().xform(col->get_position_offset());
						tr.basis *= Basis(col->get_rotation_offset());
					} else {
						tr = skel_rest_inv * col->get_global_transform();
					}
					if (ce.type == COLLIDER_CAPSULE) {
						SpringBoneCollisionCapsule3D *cap = Object::cast_to<SpringBoneCollisionCapsule3D>(col);
						if (!cap) {
							continue;
						}
						float base_r = MAX(0.0f, cap->get_radius());
						float half_mid = MAX(0.0f, MAX(0.0f, cap->get_height()) * 0.5f - base_r);
						Vector3 up = tr.basis.xform(Vector3(0.0f, 1.0f, 0.0f));
						rg.a = tr.origin + up * half_mid;
						rg.b = tr.origin - up * half_mid;
						rg.r = base_r + ce.radius_pad;
						rg.inside = cap->is_inside();
					} else if (ce.type == COLLIDER_SPHERE) {
						SpringBoneCollisionSphere3D *sph = Object::cast_to<SpringBoneCollisionSphere3D>(col);
						if (!sph) {
							continue;
						}
						rg.a = tr.origin;
						rg.b = tr.origin;
						rg.r = MAX(0.0f, sph->get_radius());
						rg.inside = sph->is_inside();
					} else {
						continue;
					}
				}
				rest_geoms.push_back(rg);
			}

			for (uint32_t c = 0; c < chains.size(); c++) {
				Chain &ch = chains[c];
				if (ch.root_name.begins_with("hair_fringe")) {
					continue;
				}
				for (uint32_t g = 0; g < rest_geoms.size(); g++) {
					const RestColGeom &rg = rest_geoms[g];
					bool already = false;
					for (uint32_t m = 0; m < ch.collider_refs.size(); m++) {
						if (ch.collider_refs[m].col_idx == rg.col_idx) {
							already = true;
							break;
						}
					}
					if (already) {
						continue;
					}
					bool safe = true;
					for (int j = 1; j < ch.p_count; j++) {
						int p = ch.p_start + j;
						float eff_rad = MIN(particle_radii[p], 0.022f);
						float sdf = 0.0f;
						Vector3 nrm;
						if (rg.type == COLLIDER_CAPSULE) {
							float t_tmp = 0.0f;
							_xpbd_hair_capsule_query(rest_pos[p], rg.a, rg.b, rg.r, rg.inside, sdf, nrm, t_tmp);
						} else {
							_xpbd_hair_sphere_query(rest_pos[p], rg.a, rg.r, rg.inside, sdf, nrm);
						}
						if (sdf < eff_rad - 0.004f) {
							safe = false;
							break;
						}
						if (j >= 2) {
							Vector3 mid = (rest_pos[p - 1] + rest_pos[p]) * 0.5f;
							float sdf_m = 0.0f;
							if (rg.type == COLLIDER_CAPSULE) {
								float t_tmp = 0.0f;
								_xpbd_hair_capsule_query(mid, rg.a, rg.b, rg.r, rg.inside, sdf_m, nrm, t_tmp);
							} else {
								_xpbd_hair_sphere_query(mid, rg.a, rg.r, rg.inside, sdf_m, nrm);
							}
							if (sdf_m < eff_rad - 0.006f) {
								safe = false;
								break;
							}
						}
					}
					if (safe) {
						ChainColliderRef ref;
						ref.col_idx = rg.col_idx;
						ref.augmented = true;
						ch.collider_refs.push_back(ref);
					}
				}
			}
		}
	}

	_build_lateral_and_layer_links(sk);

	if (!topology_matches) {
		reset();
	}
}

void XPBDHairSimulator3D::reset() {
	Skeleton3D *sk = _resolve_skeleton();
	int np = (int)pos.size();
	int ns = (int)rest_lengths.size();

	scheduler.reset_clock();
	idle_elapsed = 0.0f;
	filtered_v_skel_world = Vector3();
	filtered_a_skel_world = Vector3();
	filtered_omega_local = Vector3();
	filtered_alpha_local = Vector3();

	if (ns > 0) {
		std::memset(lambda_bend_vec.ptr(), 0, sizeof(Vector3) * ns);
	}
	for (int s = 0; s < ns; s++) {
		prev_bone_rot[s] = Quaternion();
	}

	if (!sk || chains.is_empty()) {
		for (int i = 0; i < np; i++) {
			pos[i] = rest_pos[i];
			pred[i] = rest_pos[i];
			vel[i] = Vector3();
			prev_ref_pos[i] = rest_pos[i];
			curr_ref_pos[i] = rest_pos[i];
		}
		state_initialized = false;
		skel_xform_initialized = false;
		head_pose_initialized = false;
		return;
	}

	_cache_head_bone(sk);
	_sample_anim_local_poses(sk);
	Transform3D skel_global = sk->get_global_transform();
	Transform3D skel_inv = skel_global.affine_inverse();
	prev_skel_global = skel_global;
	skel_xform_initialized = true;

	if (head_bone >= 0 && head_bone < sk->get_bone_count()) {
		Transform3D head_gp = sk->get_bone_global_pose(head_bone);
		prev_head_pos = head_gp.origin;
		prev_head_basis = head_gp.basis.orthonormalized();
		head_pose_initialized = true;
	} else {
		head_pose_initialized = false;
	}

	for (uint32_t c = 0; c < chains.size(); c++) {
		Chain &ch = chains[c];
		Quaternion parent_q;
		if (ch.root_parent_bone >= 0 && ch.root_parent_bone < sk->get_bone_count()) {
			parent_q = sk->get_bone_global_pose(ch.root_parent_bone).basis.orthonormalized().get_rotation_quaternion().normalized();
		}
		ch.prev_root_parent_q = parent_q;
		ch.curr_root_parent_q = parent_q;

		Vector3 root_origin = sk->get_bone_global_pose(ch.root_bone).origin;
		pos[ch.p_start] = root_origin;
		pred[ch.p_start] = root_origin;
		vel[ch.p_start] = Vector3();
		prev_ref_pos[ch.p_start] = root_origin;
		curr_ref_pos[ch.p_start] = root_origin;

		Quaternion chain_q = parent_q;
		for (int k = 0; k < ch.seg_count; k++) {
			int s_idx = ch.seg_start + k;
			int tip_p = ch.p_start + k + 1;
			Vector3 dir_w = chain_q.xform(anim_dir_in_parent[s_idx]);
			Vector3 tip = pos[tip_p - 1] + dir_w * rest_lengths[s_idx];
			pos[tip_p] = tip;
			pred[tip_p] = tip;
			vel[tip_p] = Vector3();
			prev_ref_pos[tip_p] = tip;
			curr_ref_pos[tip_p] = tip;
			chain_q = (chain_q * anim_local_rot[s_idx]).normalized();
			last_local_rot[s_idx] = anim_local_rot[s_idx];
		}
	}

	for (uint32_t k = 0; k < colliders.size(); k++) {
		_sample_collider(sk, skel_inv, colliders[k], true);
	}

	state_initialized = true;
}

void XPBDHairSimulator3D::_apply_last_pose(Skeleton3D *p_skeleton) {
	if (!p_skeleton || last_local_rot.is_empty()) {
		return;
	}
	int bone_count = p_skeleton->get_bone_count();
	const Quaternion *last_ptr = last_local_rot.ptr();
	for (uint32_t c = 0; c < chains.size(); c++) {
		const Chain &ch = chains[c];
		for (int k = 0; k < ch.seg_count; k++) {
			int bone = ch.bones[k];
			if (bone >= 0 && bone < bone_count) {
				p_skeleton->set_bone_pose_rotation(bone, last_ptr[ch.seg_start + k]);
			}
		}
	}
}

void XPBDHairSimulator3D::_writeback_pose(Skeleton3D *p_skeleton) {
	if (!p_skeleton || chains.is_empty()) {
		return;
	}
	int bone_count = p_skeleton->get_bone_count();
	uint32_t chain_count = chains.size();
	if (sub_root_q.size() < chain_count) {
		sub_root_q.resize(chain_count);
	}
	if (writeback_root_origin.size() < chain_count) {
		writeback_root_origin.resize(chain_count);
	}

	// Read all chain root parent orientations and root origins BEFORE mutating any bone poses
	// so Skeleton3D does not repeatedly recompute dirty subtrees per hair joint.
	for (uint32_t c = 0; c < chain_count; c++) {
		const Chain &ch = chains[c];
		if (ch.root_parent_bone >= 0 && ch.root_parent_bone < bone_count) {
			sub_root_q[c] = p_skeleton->get_bone_global_pose(ch.root_parent_bone).basis.orthonormalized().get_rotation_quaternion().normalized();
		} else {
			sub_root_q[c] = Quaternion();
		}
		if (ch.root_bone >= 0 && ch.root_bone < bone_count) {
			writeback_root_origin[c] = p_skeleton->get_bone_global_pose(ch.root_bone).origin;
		} else {
			writeback_root_origin[c] = pos[ch.p_start];
		}
	}

	const Vector3 *pos_ptr = pos.ptr();
	const Vector3 *anim_dir_ptr = anim_dir_in_parent.ptr();
	const Quaternion *anim_q_ptr = anim_local_rot.ptr();
	const float *rest_len_ptr = rest_lengths.ptr();
	Quaternion *prev_rot_ptr = prev_bone_rot.ptr();
	Quaternion *last_local_ptr = last_local_rot.ptr();

	for (uint32_t c = 0; c < chain_count; c++) {
		const Chain &ch = chains[c];
		Quaternion parent_q = sub_root_q[c];
		Vector3 bone_origin = writeback_root_origin[c];

		for (int k = 0; k < ch.seg_count; k++) {
			int bone = ch.bones[k];
			if (bone < 0 || bone >= bone_count) {
				continue;
			}
			int s_idx = ch.seg_start + k;
			int tip_p = ch.p_start + k + 1;
			float rlen = rest_len_ptr[s_idx];

			Vector3 to_v = pos_ptr[tip_p] - bone_origin;
			float to_len_sq = to_v.length_squared();
			Quaternion base_q = (parent_q * anim_q_ptr[s_idx]).normalized();
			Vector3 from_v = parent_q.xform(anim_dir_ptr[s_idx]);
			if (to_len_sq < 1e-12f) {
				last_local_ptr[s_idx] = anim_q_ptr[s_idx];
				p_skeleton->set_bone_pose_rotation(bone, anim_q_ptr[s_idx]);
				parent_q = base_q;
				bone_origin += from_v * rlen;
				continue;
			}
			to_v /= Math::sqrt(to_len_sq);
			Quaternion q_ft = _xpbd_hair_from_to_rotation(from_v, to_v, prev_rot_ptr[s_idx]);
			prev_rot_ptr[s_idx] = q_ft;
			Quaternion target_global_q = (q_ft * base_q).normalized();
			Quaternion local_rot = (parent_q.inverse() * target_global_q).normalized();
			last_local_ptr[s_idx] = local_rot;
			p_skeleton->set_bone_pose_rotation(bone, local_rot);
			parent_q = target_global_q;
			bone_origin += to_v * rlen;
		}
	}
}

void XPBDHairSimulator3D::_process_modification(double p_delta) {
	Skeleton3D *sk = _resolve_skeleton();
	if (!sk || chains.is_empty()) {
		return;
	}

	int np = (int)pos.size();
	int ns = (int)rest_lengths.size();
	if (np == 0 || ns == 0) {
		return;
	}

	if (!state_initialized) {
		reset();
	}

	// Zero-delta pose snap check (e.g. animation seek / initial pose after setup).
	if (p_delta <= 0.0) {
		bool moved = false;
		for (uint32_t c = 0; c < chains.size(); c++) {
			const Chain &ch = chains[c];
			Vector3 root_origin = sk->get_bone_global_pose(ch.root_bone).origin;
			if ((root_origin - pos[ch.p_start]).length_squared() > 1e-8f) {
				moved = true;
				break;
			}
		}
		if (moved) {
			reset();
		}
		_apply_last_pose(sk);
		return;
	}

	double step_delta = scheduler.advance(p_delta, simulation_fps, get_instance_id());
	if (step_delta <= 0.0) {
		// Hold last solved pose on skipped frames instead of snapping back to rest.
		_apply_last_pose(sk);
		return;
	}

	uint64_t t_start = Time::get_singleton()->get_ticks_usec();

	float dt = (float)MIN(step_delta, 1.0 / 30.0);
	if (dt < 1e-6f) {
		_apply_last_pose(sk);
		return;
	}

	Transform3D curr_skel_global = sk->get_global_transform();
	Transform3D curr_skel_inv = curr_skel_global.affine_inverse();
	Basis curr_basis_inv = curr_skel_global.basis.orthonormalized().transposed();

	int bone_count = sk->get_bone_count();
	bool has_head = (head_bone >= 0 && head_bone < bone_count);
	Vector3 curr_head_pos;
	Basis curr_head_basis;
	if (has_head) {
		Transform3D head_gp = sk->get_bone_global_pose(head_bone);
		curr_head_pos = head_gp.origin;
		curr_head_basis = head_gp.basis.orthonormalized();
	}

	// Refresh live local bone poses so upstream modifiers (e.g. AnimeVeil) are respected every frame.
	_sample_anim_local_poses(sk);

	// Sample chain roots and parent rotations.
	for (uint32_t c = 0; c < chains.size(); c++) {
		Chain &ch = chains[c];
		if (ch.root_parent_bone >= 0 && ch.root_parent_bone < bone_count) {
			ch.curr_root_parent_q = sk->get_bone_global_pose(ch.root_parent_bone).basis.orthonormalized().get_rotation_quaternion().normalized();
		} else {
			ch.curr_root_parent_q = Quaternion();
		}
		curr_ref_pos[ch.p_start] = sk->get_bone_global_pose(ch.root_bone).origin;
	}

	// Sample live colliders.
	int n_col = (int)colliders.size();
	for (int k = 0; k < n_col; k++) {
		_sample_collider(sk, curr_skel_inv, colliders[k], false);
	}

	Vector3 *pos_ptr = pos.ptr();
	Vector3 *pred_ptr = pred.ptr();
	Vector3 *vel_ptr = vel.ptr();
	Vector3 *prev_ref_ptr = prev_ref_pos.ptr();
	Vector3 *curr_ref_ptr = curr_ref_pos.ptr();
	Vector3 *pre_col_ptr = pre_col_pred.ptr();
	Vector3 *col_disp_ptr = col_disp_accum.ptr();
	float *col_v_allow_ptr = col_v_allow.ptr();
	uint8_t *col_hit_flag_ptr = col_hit_flag.ptr();
	const float *inv_m_ptr = inv_masses.ptr();
	const float *p_rad_ptr = particle_radii.ptr();
	const float *p_drag_ptr = particle_drag.ptr();
	const float *p_grav_ptr = particle_gravity.ptr();
	const Vector3 *anim_dir_ptr = anim_dir_in_parent.ptr();
	const Quaternion *anim_q_ptr = anim_local_rot.ptr();
	const float *rest_len_ptr = rest_lengths.ptr();
	const float *seg_stiff_ptr = seg_stiffness.ptr();
	Vector3 *lam_bend_ptr = lambda_bend_vec.ptr();

	// Teleport check.
	float skel_move_sq = skel_xform_initialized ? (curr_skel_global.origin - prev_skel_global.origin).length_squared() : 0.0f;
	bool teleported = skel_xform_initialized && (skel_move_sq > teleport_distance * teleport_distance);

	if (teleported) {
		for (uint32_t c = 0; c < chains.size(); c++) {
			Chain &ch = chains[c];
			ch.prev_root_parent_q = ch.curr_root_parent_q;
			pos_ptr[ch.p_start] = curr_ref_ptr[ch.p_start];
			prev_ref_ptr[ch.p_start] = curr_ref_ptr[ch.p_start];
			vel_ptr[ch.p_start] = Vector3();

			Quaternion chain_q = ch.curr_root_parent_q;
			for (int k = 0; k < ch.seg_count; k++) {
				int s_idx = ch.seg_start + k;
				int tip_p = ch.p_start + k + 1;
				Vector3 tip = pos_ptr[tip_p - 1] + chain_q.xform(anim_dir_ptr[s_idx]) * rest_len_ptr[s_idx];
				pos_ptr[tip_p] = tip;
				prev_ref_ptr[tip_p] = tip;
				vel_ptr[tip_p] = Vector3();
				chain_q = (chain_q * anim_q_ptr[s_idx]).normalized();
			}
		}
		for (int k = 0; k < n_col; k++) {
			colliders[k].prev_a = colliders[k].curr_a;
			colliders[k].prev_b = colliders[k].curr_b;
			colliders[k].prev_r = colliders[k].curr_r;
			colliders[k].prev_nrm = colliders[k].curr_nrm;
		}
		filtered_v_skel_world = Vector3();
		filtered_a_skel_world = Vector3();
		filtered_omega_local = Vector3();
		filtered_alpha_local = Vector3();
		prev_head_pos = curr_head_pos;
		prev_head_basis = curr_head_basis;
		head_pose_initialized = has_head;
		prev_skel_global = curr_skel_global;
		idle_elapsed = 0.0f;
		_writeback_pose(sk);
		last_step_time_usec = Time::get_singleton()->get_ticks_usec() - t_start;
		return;
	}

	// Head rotational + linear discontinuity guard (prevents combat snaps whipping hair).
	if (has_head && head_pose_initialized) {
		if (max_head_rot_per_frame > 0.0f) {
			Basis head_delta_b = curr_head_basis * prev_head_basis.transposed();
			Quaternion q_head = head_delta_b.get_rotation_quaternion().normalized();
			if (q_head.w < 0.0f) {
				q_head = -q_head;
			}
			float head_ang = q_head.get_angle();
			if (head_ang > max_head_rot_per_frame) {
				Vector3 axis = q_head.get_axis();
				Quaternion q_carry(axis, head_ang - max_head_rot_per_frame);
				for (int i = 0; i < np; i++) {
					pos_ptr[i] = _xpbd_hair_rotate_around(pos_ptr[i], prev_head_pos, q_carry);
					prev_ref_ptr[i] = _xpbd_hair_rotate_around(prev_ref_ptr[i], prev_head_pos, q_carry);
					vel_ptr[i] = q_carry.xform(vel_ptr[i]);
				}
				for (uint32_t c = 0; c < chains.size(); c++) {
					chains[c].prev_root_parent_q = (q_carry * chains[c].prev_root_parent_q).normalized();
				}
				for (int k = 0; k < n_col; k++) {
					ColliderEntry &ce = colliders[k];
					ce.prev_a = _xpbd_hair_rotate_around(ce.prev_a, prev_head_pos, q_carry);
					ce.prev_b = _xpbd_hair_rotate_around(ce.prev_b, prev_head_pos, q_carry);
					if (ce.type == COLLIDER_PLANE) {
						ce.prev_nrm = q_carry.xform(ce.prev_nrm).normalized();
					}
				}
				if (head_ang > 0.30f) {
					float damp = (head_ang > 0.55f) ? 0.30f : 0.50f;
					for (int i = 0; i < np; i++) {
						if (inv_m_ptr[i] > 0.0f) {
							vel_ptr[i] *= damp;
						}
					}
				}
			}
		}

		if (max_head_shift_per_frame > 0.0f) {
			Vector3 h_delta = curr_head_pos - prev_head_pos;
			float h_len = h_delta.length();
			if (h_len > max_head_shift_per_frame) {
				Vector3 carry = h_delta * (1.0f - max_head_shift_per_frame / h_len);
				for (int i = 0; i < np; i++) {
					pos_ptr[i] += carry;
					prev_ref_ptr[i] += carry;
				}
				for (int k = 0; k < n_col; k++) {
					colliders[k].prev_a += carry;
					colliders[k].prev_b += carry;
				}
				if (h_len > 0.055f) {
					float damp = (h_len > 0.10f) ? 0.30f : 0.50f;
					for (int i = 0; i < np; i++) {
						if (inv_m_ptr[i] > 0.0f) {
							vel_ptr[i] *= damp;
						}
					}
				}
			}
		}
	}

	// Compute two-stage low-pass filtered skeleton linear & angular inertia.
	Vector3 inertia_lin_accel;
	Vector3 v_air_local;
	Vector3 omega_used;
	Vector3 alpha_used;
	Quaternion q_rot_inv;
	bool apply_rot_vel = false;

	if (skel_xform_initialized) {
		float v_alpha = 1.0f - Math::exp(-dt * 12.0f);
		float a_alpha = 1.0f - Math::exp(-dt * 8.0f);

		Vector3 raw_v = (curr_skel_global.origin - prev_skel_global.origin) / dt;
		Vector3 next_v = filtered_v_skel_world.lerp(raw_v, v_alpha);
		Vector3 raw_a = (next_v - filtered_v_skel_world) / dt;
		filtered_v_skel_world = next_v;
		filtered_a_skel_world = filtered_a_skel_world.lerp(raw_a, a_alpha);

		Vector3 a_clamped = filtered_a_skel_world;
		float a_len_sq = a_clamped.length_squared();
		if (a_len_sq > max_linear_acceleration * max_linear_acceleration && a_len_sq > 1e-12f) {
			a_clamped *= max_linear_acceleration / Math::sqrt(a_len_sq);
		}
		inertia_lin_accel = curr_basis_inv.xform(a_clamped) * (-linear_inertia);

		Basis prev_basis = prev_skel_global.basis.orthonormalized();
		Basis curr_basis = curr_skel_global.basis.orthonormalized();
		Basis delta_b = prev_basis.transposed() * curr_basis;
		Quaternion q_delta = delta_b.get_rotation_quaternion().normalized();
		if (q_delta.w < 0.0f) {
			q_delta = -q_delta;
		}
		float ang = q_delta.get_angle();
		Vector3 raw_omega;
		if (ang > 1e-5f) {
			Vector3 axis = q_delta.get_axis();
			float w_mag = MIN(ang / dt, max_angular_velocity);
			raw_omega = axis * w_mag;
			if (angular_inertia > 0.0f) {
				q_rot_inv = Quaternion().slerp(q_delta.inverse(), angular_inertia);
				apply_rot_vel = true;
			}
		}
		Vector3 next_omega = filtered_omega_local.lerp(raw_omega, v_alpha);
		Vector3 raw_alpha = (next_omega - filtered_omega_local) / dt;
		filtered_omega_local = next_omega;
		filtered_alpha_local = filtered_alpha_local.lerp(raw_alpha, a_alpha);

		omega_used = filtered_omega_local;
		alpha_used = filtered_alpha_local;
		float al_sq = alpha_used.length_squared();
		if (al_sq > 40.0f * 40.0f) {
			alpha_used *= 40.0f / Math::sqrt(al_sq);
		}

		v_air_local = curr_basis_inv.xform(air_uses_skeleton_velocity ? (wind_velocity - filtered_v_skel_world) : wind_velocity);
	} else {
		v_air_local = curr_basis_inv.xform(wind_velocity);
	}

	if (apply_rot_vel) {
		for (int i = 0; i < np; i++) {
			if (inv_m_ptr[i] > 0.0f) {
				vel_ptr[i] = q_rot_inv.xform(vel_ptr[i]);
			}
		}
	}

	// Determine adaptive substep count with automatic idle scaling.
	int actual_substeps = substeps;
	if (max_substep_dt > 0.0f) {
		int needed = (int)Math::ceil(dt / max_substep_dt);
		actual_substeps = CLAMP(needed, 2, substeps);
	}

	float max_drive_sq = 0.0f;
	for (uint32_t c = 0; c < chains.size(); c++) {
		int p0 = chains[c].p_start;
		float d_sq = (curr_ref_ptr[p0] - prev_ref_ptr[p0]).length_squared();
		if (d_sq > max_drive_sq) {
			max_drive_sq = d_sq;
		}
	}
	for (int k = 0; k < n_col; k++) {
		float da = (colliders[k].curr_a - colliders[k].prev_a).length_squared();
		float db = (colliders[k].curr_b - colliders[k].prev_b).length_squared();
		max_drive_sq = MAX(max_drive_sq, MAX(da, db));
	}
	float max_vel_sq = 0.0f;
	for (int i = 0; i < np; i++) {
		if (inv_m_ptr[i] > 0.0f) {
			float v_sq = vel_ptr[i].length_squared();
			if (v_sq > max_vel_sq) {
				max_vel_sq = v_sq;
			}
		}
	}
	float drive_thresh = 0.12f * dt;
	float skel_thresh = 0.24f * dt;
	if (max_drive_sq < drive_thresh * drive_thresh && skel_move_sq < skel_thresh * skel_thresh && max_vel_sq < 0.25f * 0.25f && wind_velocity.length_squared() < 2.5f * 2.5f) {
		idle_elapsed += dt;
		if (idle_elapsed >= 0.16f) {
			actual_substeps = MIN(actual_substeps, 2);
		}
	} else {
		idle_elapsed = 0.0f;
	}

	float h = dt / float(actual_substeps);
	float inv_h = 1.0f / h;
	float inv_h2 = inv_h * inv_h;
	Vector3 gravity_local = curr_basis_inv.xform(gravity);
	Vector3 pivot = has_head ? curr_head_pos : (chains.is_empty() ? Vector3() : curr_ref_ptr[chains[0].p_start]);

	int n_lat = (int)lateral_links.size();
	int n_sep = (int)layer_sep_links.size();
	const LateralLink *lat_ptr = n_lat > 0 ? lateral_links.ptr() : nullptr;
	const LayerSepLink *sep_ptr = n_sep > 0 ? layer_sep_links.ptr() : nullptr;
	ColliderEntry *col_ptr = n_col > 0 ? colliders.ptr() : nullptr;

	// Reuse member scratch buffers to avoid per-frame heap allocations.
	if ((int)sub_col_a.size() < n_col) {
		sub_col_a.resize(n_col);
		sub_col_b.resize(n_col);
		sub_col_va.resize(n_col);
		sub_col_vb.resize(n_col);
		sub_col_mid.resize(n_col);
		sub_col_nrm.resize(n_col);
		sub_col_r.resize(n_col);
		sub_col_bound_r.resize(n_col);
	}
	uint32_t n_chains = chains.size();
	if (sub_root_q.size() < n_chains) {
		sub_root_q.resize(n_chains);
	}
	if ((int)particle_damp_exp.size() < np) {
		particle_damp_exp.resize(np);
	}

	int iters = MAX(1, constraint_iterations);
	float inv_substeps = 1.0f / float(actual_substeps);
	float lat_stiff_safe = MAX(lateral_stiffness, 0.01f);
	float damp_l = (edge_damping > 0.0f) ? MIN(0.35f, 1.0f - Math::exp(-edge_damping * h)) : 0.0f;
	float damp_t = (neighbor_damping > 0.0f) ? MIN(0.25f, 1.0f - Math::exp(-neighbor_damping * h)) : 0.0f;
	float sep_rate = (layer_separation_strength > 0.0f) ? (1.0f - Math::exp(-layer_separation_strength * 18.0f * h)) : 0.0f;

	float *p_damp_exp_ptr = particle_damp_exp.ptr();
	for (int i = 0; i < np; i++) {
		p_damp_exp_ptr[i] = Math::exp(-CLAMP(p_drag_ptr[i] * damping_scale, 0.0f, 30.0f) * h);
	}

	Vector3 *sub_a_ptr = n_col > 0 ? sub_col_a.ptr() : nullptr;
	Vector3 *sub_b_ptr = n_col > 0 ? sub_col_b.ptr() : nullptr;
	Vector3 *sub_va_ptr = n_col > 0 ? sub_col_va.ptr() : nullptr;
	Vector3 *sub_vb_ptr = n_col > 0 ? sub_col_vb.ptr() : nullptr;
	Vector3 *sub_mid_ptr = n_col > 0 ? sub_col_mid.ptr() : nullptr;
	Vector3 *sub_nrm_ptr = n_col > 0 ? sub_col_nrm.ptr() : nullptr;
	float *sub_r_ptr = n_col > 0 ? sub_col_r.ptr() : nullptr;
	float *sub_br_ptr = n_col > 0 ? sub_col_bound_r.ptr() : nullptr;

	for (int s = 0; s < actual_substeps; s++) {
		float alpha = float(s + 1) * inv_substeps;
		float alpha_prev = float(s) * inv_substeps;

		// Interpolate colliders & bounding spheres for this substep.
		for (int k = 0; k < n_col; k++) {
			const ColliderEntry &ce = col_ptr[k];
			Vector3 a_prev = ce.prev_a.lerp(ce.curr_a, alpha_prev);
			Vector3 b_prev = ce.prev_b.lerp(ce.curr_b, alpha_prev);
			Vector3 a_sub = ce.prev_a.lerp(ce.curr_a, alpha);
			Vector3 b_sub = ce.prev_b.lerp(ce.curr_b, alpha);
			float r_sub = Math::lerp(ce.prev_r, ce.curr_r, alpha);
			sub_a_ptr[k] = a_sub;
			sub_b_ptr[k] = b_sub;
			sub_va_ptr[k] = a_sub - a_prev;
			sub_vb_ptr[k] = b_sub - b_prev;
			sub_r_ptr[k] = r_sub;
			if (ce.type == COLLIDER_CAPSULE) {
				sub_mid_ptr[k] = (a_sub + b_sub) * 0.5f;
				sub_br_ptr[k] = (b_sub - a_sub).length() * 0.5f + r_sub;
			} else if (ce.type == COLLIDER_SPHERE) {
				sub_mid_ptr[k] = a_sub;
				sub_br_ptr[k] = r_sub;
			} else {
				Vector3 n = ce.prev_nrm.lerp(ce.curr_nrm, alpha);
				float n_len_sq = n.length_squared();
				sub_nrm_ptr[k] = (n_len_sq > 1e-12f) ? (n / Math::sqrt(n_len_sq)) : Vector3(0.0f, 1.0f, 0.0f);
			}
		}

		// Step 1: Predict free particles and interpolate pinned roots.
		for (uint32_t c = 0; c < chains.size(); c++) {
			const Chain &ch = chains[c];
			sub_root_q[c] = ch.prev_root_parent_q.slerp(ch.curr_root_parent_q, alpha).normalized();
			Vector3 root_p_prev = prev_ref_ptr[ch.p_start].lerp(curr_ref_ptr[ch.p_start], alpha_prev);
			Vector3 root_p = prev_ref_ptr[ch.p_start].lerp(curr_ref_ptr[ch.p_start], alpha);
			Vector3 v_root = (root_p - root_p_prev) * inv_h;
			float vr_root_sq = v_root.length_squared();
			if (vr_root_sq > 36.0f) {
				v_root *= 6.0f / Math::sqrt(vr_root_sq);
			}
			pos_ptr[ch.p_start] = root_p;
			pred_ptr[ch.p_start] = root_p;
			vel_ptr[ch.p_start] = v_root;

			for (int j = 1; j < ch.p_count; j++) {
				int p = ch.p_start + j;
				float g_mul = CLAMP(p_grav_ptr[p] / 0.28f, 0.0f, 3.0f) * gravity_scale;
				Vector3 accel = gravity_local * g_mul + inertia_lin_accel;

				if (angular_inertia > 0.0f) {
					Vector3 r = pos_ptr[p] - pivot;
					Vector3 a_rot = (-omega_used.cross(omega_used.cross(r)) - alpha_used.cross(r)) * angular_inertia;
					float ar_sq = a_rot.length_squared();
					if (ar_sq > max_linear_acceleration * max_linear_acceleration && ar_sq > 1e-12f) {
						a_rot *= max_linear_acceleration / Math::sqrt(ar_sq);
					}
					accel += a_rot;
				}

				if (aero_drag > 0.0f) {
					Vector3 seg_vec = pos_ptr[p] - pos_ptr[p - 1];
					float seg_len_sq = seg_vec.length_squared();
					if (seg_len_sq > 1e-10f) {
						Vector3 t_dir = seg_vec / Math::sqrt(seg_len_sq);
						Vector3 v_seg = (vel_ptr[p - 1] + vel_ptr[p]) * 0.5f;
						Vector3 v_rel = v_air_local - v_seg;
						float vr_sq = v_rel.length_squared();
						if (vr_sq > 1e-8f) {
							if (vr_sq > 12.0f * 12.0f) {
								v_rel *= 12.0f / Math::sqrt(vr_sq);
							}
							Vector3 v_par = t_dir * v_rel.dot(t_dir);
							Vector3 v_perp = v_rel - v_par;
							float vp_len = v_perp.length();
							float vpar_len = v_par.length();
							float vp_sat = (vp_len + 0.5f) / (1.0f + (vp_len * vp_len) / 36.0f);
							float vpar_sat = 0.15f * (vpar_len + 0.5f) / (1.0f + (vpar_len * vpar_len) / 36.0f);
							Vector3 a_aero = (v_perp * vp_sat + v_par * vpar_sat) * aero_drag;
							float aa_sq = a_aero.length_squared();
							if (aa_sq > 16.5f * 16.5f) {
								a_aero *= 16.5f / Math::sqrt(aa_sq);
							}
							accel += a_aero;
						}
					}
				}

				float damp_exp = p_damp_exp_ptr[p];
				float root_follow = 1.0f / (1.0f + 0.35f * float(j - 1));
				Vector3 v_ref = v_root * root_follow;
				Vector3 v_un = vel_ptr[p] + accel * h;
				Vector3 v = v_ref + (v_un - v_ref) * damp_exp;
				pred_ptr[p] = pos_ptr[p] + v * h;
			}
		}

		// Reset Lagrange multipliers and collision accumulators for this substep.
		std::memset(lam_bend_ptr, 0, sizeof(Vector3) * ns);
		std::memset(col_disp_ptr, 0, sizeof(Vector3) * np);
		std::memset(col_v_allow_ptr, 0, sizeof(float) * np);

		bool has_any_col = (n_col > 0) || (n_sep > 0);

		for (int it = 0; it < iters; it++) {
			// 4a. Exact distance constraints (root-to-tip).
			for (uint32_t c = 0; c < chains.size(); c++) {
				const Chain &ch = chains[c];
				for (int k = 0; k < ch.seg_count; k++) {
					int p0 = ch.p_start + k;
					int p1 = p0 + 1;
					float rlen = rest_len_ptr[ch.seg_start + k];
					float w0 = inv_m_ptr[p0];
					float w1 = inv_m_ptr[p1];
					float w_sum = w0 + w1;
					if (w_sum <= 0.0f) {
						continue;
					}
					Vector3 d = pred_ptr[p1] - pred_ptr[p0];
					float len_sq = d.length_squared();
					if (len_sq < 1e-12f) {
						continue;
					}
					float len = Math::sqrt(len_sq);
					float corr = (len - rlen) / (len * w_sum);
					if (w0 > 0.0f) {
						pred_ptr[p0] += d * (w0 * corr);
					}
					pred_ptr[p1] -= d * (w1 * corr);
				}
			}

			// 4b. Parent-relative Cosserat/rest-direction XPBD bend constraints.
			for (uint32_t c = 0; c < chains.size(); c++) {
				const Chain &ch = chains[c];
				Quaternion parent_q = sub_root_q[c];
				for (int k = 0; k < ch.seg_count; k++) {
					int s_idx = ch.seg_start + k;
					int p0 = ch.p_start + k;
					int p1 = p0 + 1;
					float rlen = rest_len_ptr[s_idx];
					float w = inv_m_ptr[p1];

					Vector3 target_dir = parent_q.xform(anim_dir_ptr[s_idx]);
					Vector3 target = pred_ptr[p0] + target_dir * rlen;
					float eff_stiff = MAX(0.05f, seg_stiff_ptr[s_idx] * stiffness_scale);
					float g_abs = Math::abs(p_grav_ptr[p1]);
					float firm_boost = (k == 0) ? (1.0f + 7.0f * CLAMP((eff_stiff - 0.95f) / 0.35f, 0.0f, 1.0f) * CLAMP((0.10f - g_abs) / 0.10f, 0.0f, 1.0f)) : 1.0f;
					float comp = 1.0f / (eff_stiff * eff_stiff * 45.0f * firm_boost);
					float alpha_tilde = comp * inv_h2;
					float denom = w + alpha_tilde;
					if (denom > 1e-12f) {
						Vector3 diff = pred_ptr[p1] - target;
						Vector3 dlam = (-diff - lam_bend_ptr[s_idx] * alpha_tilde) / denom;
						lam_bend_ptr[s_idx] += dlam;
						pred_ptr[p1] += dlam * w;
					}

					// Re-enforce exact bone length so bending never stretches the chain.
					Vector3 seg_d = pred_ptr[p1] - pred_ptr[p0];
					float seg_len_sq = seg_d.length_squared();
					if (seg_len_sq > 1e-12f) {
						Vector3 to_dir = seg_d / Math::sqrt(seg_len_sq);
						pred_ptr[p1] = pred_ptr[p0] + to_dir * rlen;

						// Per-segment bend cone limit around target_dir.
						float cos_max = (k < 3) ? 0.743145f : 0.669131f; // 42 deg root/mid, 48 deg tips (total ~270 deg over 6 segs, no kinks/face flips)
						if (ch.seg_count == 1 && g_abs < 0.06f) {
							cos_max = 0.866025f; // 30 deg for single-segment bangs / bob
						} else if (ch.seg_count <= 3 && eff_stiff >= 1.15f && g_abs < 0.08f) {
							cos_max = 0.788011f; // 38 deg per joint for cheek side locks
						}
						float td_dot = to_dir.dot(target_dir);
						if (td_dot < cos_max) {
							Vector3 perp = to_dir - target_dir * td_dot;
							float perp_sq = perp.length_squared();
							if (perp_sq > 1e-12f) {
								float sin_max = Math::sqrt(MAX(0.0f, 1.0f - cos_max * cos_max));
								to_dir = (target_dir * cos_max + (perp / Math::sqrt(perp_sq)) * sin_max).normalized();
							} else {
								to_dir = target_dir;
							}
							pred_ptr[p1] = pred_ptr[p0] + to_dir * rlen;
						}

						Quaternion base_q = (parent_q * anim_q_ptr[s_idx]).normalized();
						parent_q = (_xpbd_hair_from_to_rotation(target_dir, to_dir, Quaternion()) * base_q).normalized();
					} else {
						parent_q = (parent_q * anim_q_ptr[s_idx]).normalized();
					}
				}
			}

			// 4c. Cross-chain lateral cohesion.
			if (lateral_stiffness > 0.0f && n_lat > 0) {
				for (int l = 0; l < n_lat; l++) {
					const LateralLink &link = lat_ptr[l];
					Vector3 d = pred_ptr[link.p_b] - pred_ptr[link.p_a];
					float len_sq = d.length_squared();
					if (len_sq < 1e-12f) {
						continue;
					}
					float len = Math::sqrt(len_sq);
					if (len > 3.5f * link.rest_len) {
						continue;
					}
					float w_a = inv_m_ptr[link.p_a];
					float w_b = inv_m_ptr[link.p_b];
					float w_sum = w_a + w_b;
					if (w_sum <= 0.0f) {
						continue;
					}
					float c_err = len - link.rest_len;
					float c_base = (0.0025f / lat_stiff_safe) * (1.0f + 2.5f * link.t_depth);
					float comp = (c_err < 0.0f) ? (0.5f * c_base) : (1.2f * c_base);
					float alpha_tilde = comp * inv_h2;
					float dlam = -c_err / (w_sum + alpha_tilde);
					Vector3 corr = d * (dlam / len);
					if (w_a > 0.0f) {
						pred_ptr[link.p_a] -= corr * w_a;
					}
					if (w_b > 0.0f) {
						pred_ptr[link.p_b] += corr * w_b;
					}
				}
			}

			// 4d. Snapshot pre-collision positions & resolve interpolated colliders.
			if (has_any_col) {
				std::memcpy(pre_col_ptr, pred_ptr, sizeof(Vector3) * np);
				std::memset(col_hit_flag_ptr, 0, sizeof(uint8_t) * np);
			}

			if (n_col > 0) {
				for (uint32_t c = 0; c < chains.size(); c++) {
					const Chain &ch = chains[c];
					int cc = (int)ch.collider_refs.size();
					if (cc == 0) {
						continue;
					}
					const ChainColliderRef *cref_ptr = ch.collider_refs.ptr();

					for (int j = 1; j < ch.p_count; j++) {
						int p = ch.p_start + j;
						for (int m = 0; m < cc; m++) {
							const ChainColliderRef &cr = cref_ptr[m];
							int ci = cr.col_idx;
							const ColliderEntry &ce = col_ptr[ci];
							float p_r = cr.augmented ? MIN(p_rad_ptr[p], 0.022f) : p_rad_ptr[p];
							float eff_margin = MIN(collision_margin, p_r * 0.10f);
							float threshold = p_r + eff_margin;
							float sdf = 0.0f;
							Vector3 nrm;
							Vector3 dx_col;
							bool hit = false;
							float pen = 0.0f;

							if (ce.type == COLLIDER_CAPSULE) {
								if (!ce.inside) {
									float br = sub_br_ptr[ci] + threshold;
									if ((pred_ptr[p] - sub_mid_ptr[ci]).length_squared() >= br * br) {
										continue;
									}
								}
								float t_seg = 0.0f;
								float r_sub = sub_r_ptr[ci];
								_xpbd_hair_capsule_query(pred_ptr[p], sub_a_ptr[ci], sub_b_ptr[ci], r_sub, ce.inside, sdf, nrm, t_seg);
								if (sdf < threshold) {
									hit = true;
									dx_col = sub_va_ptr[ci].lerp(sub_vb_ptr[ci], t_seg);
									if (!ce.inside && sdf < 0.0f) {
										Vector3 a_prev = ce.prev_a.lerp(ce.curr_a, alpha_prev);
										Vector3 b_prev = ce.prev_b.lerp(ce.curr_b, alpha_prev);
										float r_prev = Math::lerp(ce.prev_r, ce.curr_r, alpha_prev);
										float sdf_prev = 0.0f;
										Vector3 nrm_prev;
										float t_prev = 0.0f;
										_xpbd_hair_capsule_query(pos_ptr[p], a_prev, b_prev, r_prev, false, sdf_prev, nrm_prev, t_prev);
										if (sdf_prev >= -0.012f && nrm.dot(nrm_prev) < 0.0f) {
											Vector3 q_axis = sub_a_ptr[ci].lerp(sub_b_ptr[ci], t_seg);
											Vector3 target_p = q_axis + nrm_prev * (r_sub + threshold);
											nrm = nrm_prev;
											pen = (target_p - pred_ptr[p]).dot(nrm);
											pred_ptr[p] = target_p;
										} else {
											pen = threshold - sdf;
											pred_ptr[p] += nrm * pen;
										}
									} else {
										pen = threshold - sdf;
										pred_ptr[p] += nrm * pen;
									}
								}
							} else if (ce.type == COLLIDER_SPHERE) {
								if (!ce.inside) {
									float br = sub_br_ptr[ci] + threshold;
									if ((pred_ptr[p] - sub_mid_ptr[ci]).length_squared() >= br * br) {
										continue;
									}
								}
								_xpbd_hair_sphere_query(pred_ptr[p], sub_a_ptr[ci], sub_r_ptr[ci], ce.inside, sdf, nrm);
								if (sdf < threshold) {
									hit = true;
									dx_col = sub_va_ptr[ci];
									pen = threshold - sdf;
									pred_ptr[p] += nrm * pen;
								}
							} else {
								nrm = sub_nrm_ptr[ci];
								sdf = (pred_ptr[p] - sub_a_ptr[ci]).dot(nrm);
								if (sdf < threshold) {
									hit = true;
									dx_col = sub_va_ptr[ci];
									pen = threshold - sdf;
									pred_ptr[p] += nrm * pen;
								}
							}

							if (hit && pen > 0.0f) {
								col_hit_flag_ptr[p] = 1;
								float v_col_out = CLAMP(dx_col.dot(nrm) * inv_h * collision_velocity_transfer, 0.0f, max_collision_velocity);
								if (v_col_out > col_v_allow_ptr[p]) {
									col_v_allow_ptr[p] = v_col_out;
								}
								if (collision_friction > 0.0f) {
									Vector3 dx = (pred_ptr[p] - pos_ptr[p]) - dx_col * 0.25f;
									Vector3 dx_t = dx - nrm * dx.dot(nrm);
									float t_len = dx_t.length();
									if (t_len > 1e-6f) {
										float f_scale = MIN(0.45f, collision_friction * pen / t_len);
										pred_ptr[p] -= dx_t * f_scale;
									}
								}
							}
						}
					}

					// 4d-seg: Continuous interior segment-vs-capsule collision.
					for (int k = 0; k < ch.seg_count; k++) {
						int p0 = ch.p_start + k;
						int p1 = p0 + 1;
						Vector3 seg_mid = (pred_ptr[p0] + pred_ptr[p1]) * 0.5f;
						float seg_half = (pred_ptr[p1] - pred_ptr[p0]).length() * 0.5f;
						float r_pair_max = MAX(p_rad_ptr[p0], p_rad_ptr[p1]);
						float seg_pad = seg_half + r_pair_max + collision_margin;
						for (int m = 0; m < cc; m++) {
							const ChainColliderRef &cr = cref_ptr[m];
							int ci = cr.col_idx;
							const ColliderEntry &ce = col_ptr[ci];
							if (ce.type != COLLIDER_CAPSULE || ce.inside) {
								continue;
							}
							float br = sub_br_ptr[ci] + seg_pad;
							if ((seg_mid - sub_mid_ptr[ci]).length_squared() >= br * br) {
								continue;
							}
							float s_seg = 0.0f;
							float t_cap = 0.0f;
							_xpbd_hair_seg_seg_closest(pred_ptr[p0], pred_ptr[p1], sub_a_ptr[ci], sub_b_ptr[ci], s_seg, t_cap);
							if (s_seg <= 0.02f || s_seg >= 0.98f) {
								continue;
							}
							Vector3 q_hair = pred_ptr[p0] + (pred_ptr[p1] - pred_ptr[p0]) * s_seg;
							Vector3 q_cap = sub_a_ptr[ci] + (sub_b_ptr[ci] - sub_a_ptr[ci]) * t_cap;
							float r0 = cr.augmented ? MIN(p_rad_ptr[p0], 0.022f) : p_rad_ptr[p0];
							float r1 = cr.augmented ? MIN(p_rad_ptr[p1], 0.022f) : p_rad_ptr[p1];
							float r_hair = Math::lerp(r0, r1, s_seg);
							float eff_margin = MIN(collision_margin, r_hair * 0.10f);
							float r_sub = sub_r_ptr[ci];
							float threshold = r_sub + r_hair + eff_margin;
							Vector3 diff = q_hair - q_cap;
							float dist_sq = diff.length_squared();
							if (dist_sq >= threshold * threshold) {
								continue;
							}
							float dist = Math::sqrt(dist_sq);
							Vector3 nrm;
							if (dist > 1e-6f) {
								nrm = diff / dist;
							} else {
								Vector3 ab = sub_b_ptr[ci] - sub_a_ptr[ci];
								Vector3 fb = (Math::abs(ab.x) < 0.9f) ? Vector3(1.0f, 0.0f, 0.0f) : Vector3(0.0f, 1.0f, 0.0f);
								nrm = (ab.length_squared() > 1e-12f) ? ab.cross(fb).normalized() : Vector3(0.0f, 1.0f, 0.0f);
							}
							float pen = 0.0f;
							if (dist < r_sub) {
								Vector3 pos_mid = pos_ptr[p0].lerp(pos_ptr[p1], s_seg);
								Vector3 a_prev = ce.prev_a.lerp(ce.curr_a, alpha_prev);
								Vector3 b_prev = ce.prev_b.lerp(ce.curr_b, alpha_prev);
								float r_prev = Math::lerp(ce.prev_r, ce.curr_r, alpha_prev);
								float sdf_prev = 0.0f;
								Vector3 nrm_prev;
								float t_prev = 0.0f;
								_xpbd_hair_capsule_query(pos_mid, a_prev, b_prev, r_prev, false, sdf_prev, nrm_prev, t_prev);
								if (sdf_prev >= -0.012f && nrm.dot(nrm_prev) < 0.0f) {
									nrm = nrm_prev;
									pen = (q_cap + nrm_prev * threshold - q_hair).dot(nrm_prev);
								} else {
									pen = threshold - dist;
								}
							} else {
								pen = threshold - dist;
							}
							if (pen > 0.0f) {
								float s_eff = (inv_m_ptr[p0] <= 0.0f) ? MAX(s_seg, 0.30f) : s_seg;
								float w0 = (1.0f - s_eff) * (1.0f - s_eff) * inv_m_ptr[p0];
								float w1 = s_eff * s_eff * inv_m_ptr[p1];
								float w_sum = w0 + w1;
								if (w_sum > 1e-8f) {
									Vector3 dx_col = sub_va_ptr[ci].lerp(sub_vb_ptr[ci], t_cap);
									float v_col_out = CLAMP(dx_col.dot(nrm) * inv_h * collision_velocity_transfer, 0.0f, max_collision_velocity);
									if (inv_m_ptr[p0] > 0.0f) {
										pred_ptr[p0] += nrm * (pen * (1.0f - s_eff) * inv_m_ptr[p0] / w_sum);
										col_hit_flag_ptr[p0] = 1;
										if (v_col_out > col_v_allow_ptr[p0]) {
											col_v_allow_ptr[p0] = v_col_out;
										}
									}
									pred_ptr[p1] += nrm * (pen * s_eff * inv_m_ptr[p1] / w_sum);
									col_hit_flag_ptr[p1] = 1;
									if (v_col_out > col_v_allow_ptr[p1]) {
										col_v_allow_ptr[p1] = v_col_out;
									}
									seg_mid = (pred_ptr[p0] + pred_ptr[p1]) * 0.5f;
									seg_half = (pred_ptr[p1] - pred_ptr[p0]).length() * 0.5f;
									seg_pad = seg_half + r_pair_max + collision_margin;
								}
							}
						}
					}
				}
			}

			// 4e. Two-layer separation (_over_ outside inner curtain) on last iteration.
			if (it == iters - 1 && layer_separation_strength > 0.0f && n_sep > 0) {
				for (int l = 0; l < n_sep; l++) {
					const LayerSepLink &link = sep_ptr[l];
					Vector3 n_ref = sub_root_q[link.out_chain].xform(link.rest_out_in_parent);
					Vector3 mid = (pred_ptr[link.in_a] + pred_ptr[link.in_b]) * 0.5f;
					Vector3 u = pred_ptr[link.in_b] - pred_ptr[link.in_a];
					Vector3 v = pred_ptr[link.in_a] - pred_ptr[link.in_a_parent];
					Vector3 n = u.cross(v) * link.sign;
					float n_len_sq = n.length_squared();
					if (n_len_sq < 1e-10f) {
						continue;
					}
					Vector3 n_unit = n / Math::sqrt(n_len_sq);
					float dot_n = n_unit.dot(n_ref);
					float w_n = CLAMP((dot_n - 0.35f) / 0.35f, 0.0f, 1.0f);
					if (w_n <= 0.0f) {
						continue;
					}
					Vector3 rel = pred_ptr[link.out_p] - mid;
					float d_out = rel.dot(n_unit);
					if (d_out >= link.rest_sep) {
						continue;
					}
					float w_d = CLAMP((d_out + 0.045f) / 0.025f, 0.0f, 1.0f);
					if (w_d <= 0.0f) {
						continue;
					}
					Vector3 rel_t = rel - n_unit * d_out;
					float prox = 0.5f * u.length() + 0.025f;
					float rel_t_len = rel_t.length();
					float w_p = CLAMP((prox - rel_t_len) / 0.025f, 0.0f, 1.0f);
					if (w_p <= 0.0f) {
						continue;
					}
					float push = MIN(0.003f, w_n * w_d * w_p * sep_rate * (link.rest_sep - d_out));
					if (push > 0.0f) {
						pred_ptr[link.out_p] += n_unit * push;
						col_hit_flag_ptr[link.out_p] = 1;
					}
				}
			}

			// 4f. Final root-to-tip exact length projection (ensures zero bone stretch after collisions).
			for (uint32_t c = 0; c < chains.size(); c++) {
				const Chain &ch = chains[c];
				for (int k = 0; k < ch.seg_count; k++) {
					int p0 = ch.p_start + k;
					int p1 = p0 + 1;
					float rlen = rest_len_ptr[ch.seg_start + k];
					Vector3 d = pred_ptr[p1] - pred_ptr[p0];
					float len_sq = d.length_squared();
					if (len_sq > 1e-12f) {
						pred_ptr[p1] = pred_ptr[p0] + d * (rlen / Math::sqrt(len_sq));
					} else {
						pred_ptr[p1] = pred_ptr[p0] + Vector3(0.0f, -rlen, 0.0f);
					}
				}
			}

			// Part 3: Post-4f tangent-preserving collision-on-sphere projection (zero re-penetration + zero stretch).
			if (n_col > 0) {
				for (uint32_t c = 0; c < n_chains; c++) {
					const Chain &ch = chains[c];
					int cc = (int)ch.collider_refs.size();
					if (cc == 0) {
						continue;
					}
					const ChainColliderRef *cref_ptr = ch.collider_refs.ptr();
					for (int pass = 0; pass < 2; pass++) {
						bool chain_hit = false;
						bool prev_moved = false;
						for (int k = 0; k < ch.seg_count; k++) {
							int p0 = ch.p_start + k;
							int p1 = p0 + 1;
							float rlen = rest_len_ptr[ch.seg_start + k];

							// Re-enforce exact segment length only if p0 moved on previous joint k-1.
							if (prev_moved) {
								Vector3 d = pred_ptr[p1] - pred_ptr[p0];
								float len_sq = d.length_squared();
								if (len_sq > 1e-12f) {
									pred_ptr[p1] = pred_ptr[p0] + d * (rlen / Math::sqrt(len_sq));
								} else {
									pred_ptr[p1] = pred_ptr[p0] + Vector3(0.0f, -rlen, 0.0f);
								}
							}
							bool cur_moved = prev_moved;
							float r_pair_max = MAX(p_rad_ptr[p0], p_rad_ptr[p1]);

							for (int m = 0; m < cc; m++) {
								const ChainColliderRef &cr = cref_ptr[m];
								int ci = cr.col_idx;
								const ColliderEntry &ce = col_ptr[ci];
								float p_r1 = cr.augmented ? MIN(p_rad_ptr[p1], 0.022f) : p_rad_ptr[p1];
								float eff_margin = MIN(collision_margin, p_r1 * 0.10f);
								float threshold = p_r1 + eff_margin;

								if (!ce.inside && ce.type != COLLIDER_PLANE) {
									float max_reach = (ce.type == COLLIDER_CAPSULE) ? (r_pair_max + collision_margin + rlen) : threshold;
									float br = sub_br_ptr[ci] + max_reach;
									if ((pred_ptr[p1] - sub_mid_ptr[ci]).length_squared() >= br * br) {
										continue;
									}
								}

								float sdf = 0.0f;
								Vector3 nrm;
								float pen = 0.0f;
								if (ce.type == COLLIDER_CAPSULE) {
									float t_seg = 0.0f;
									_xpbd_hair_capsule_query(pred_ptr[p1], sub_a_ptr[ci], sub_b_ptr[ci], sub_r_ptr[ci], ce.inside, sdf, nrm, t_seg);
									pen = threshold - sdf;
								} else if (ce.type == COLLIDER_SPHERE) {
									_xpbd_hair_sphere_query(pred_ptr[p1], sub_a_ptr[ci], sub_r_ptr[ci], ce.inside, sdf, nrm);
									pen = threshold - sdf;
								} else {
									nrm = sub_nrm_ptr[ci];
									sdf = (pred_ptr[p1] - sub_a_ptr[ci]).dot(nrm);
									pen = threshold - sdf;
								}

								// For non-inside capsules, also check interior segment closest point
								// (skipped via triangle inequality when p1 is farther than rlen + r_max + margin).
								if (ce.type == COLLIDER_CAPSULE && !ce.inside && sdf < r_pair_max + collision_margin + rlen) {
									float s_seg = 0.0f;
									float t_cap = 0.0f;
									_xpbd_hair_seg_seg_closest(pred_ptr[p0], pred_ptr[p1], sub_a_ptr[ci], sub_b_ptr[ci], s_seg, t_cap);
									if (s_seg > 0.05f && s_seg < 0.95f) {
										Vector3 q_hair = pred_ptr[p0] + (pred_ptr[p1] - pred_ptr[p0]) * s_seg;
										Vector3 q_cap = sub_a_ptr[ci] + (sub_b_ptr[ci] - sub_a_ptr[ci]) * t_cap;
										float r0 = cr.augmented ? MIN(p_rad_ptr[p0], 0.022f) : p_rad_ptr[p0];
										float r_hair = Math::lerp(r0, p_r1, s_seg);
										float m_seg = MIN(collision_margin, r_hair * 0.10f);
										float thr_seg = sub_r_ptr[ci] + r_hair + m_seg;
										Vector3 diff = q_hair - q_cap;
										float dist_sq = diff.length_squared();
										if (dist_sq < thr_seg * thr_seg) {
											float dist = Math::sqrt(dist_sq);
											float pen_seg = thr_seg - dist;
											if (pen_seg > pen) {
												if (dist > 1e-6f) {
													nrm = diff / dist;
												} else {
													Vector3 ab = sub_b_ptr[ci] - sub_a_ptr[ci];
													Vector3 fb = (Math::abs(ab.x) < 0.9f) ? Vector3(1.0f, 0.0f, 0.0f) : Vector3(0.0f, 1.0f, 0.0f);
													nrm = (ab.length_squared() > 1e-12f) ? ab.cross(fb).normalized() : Vector3(0.0f, 1.0f, 0.0f);
												}
												pen = MIN(2.5f * pen_seg, pen_seg / MAX(s_seg, 0.35f));
											}
										}
									}
								}

								if (pen > 1e-4f) {
									Vector3 u = pred_ptr[p1] - pred_ptr[p0];
									float u_len = u.length();
									if (u_len > 1e-6f) {
										u /= u_len;
										Vector3 n_tan = nrm - u * nrm.dot(u);
										float tan_sq = n_tan.length_squared();
										if (tan_sq > 0.04f) {
											pred_ptr[p1] += n_tan * (pen / MAX(0.35f, tan_sq));
										} else {
											pred_ptr[p1] += nrm * pen;
										}
										Vector3 d_new = pred_ptr[p1] - pred_ptr[p0];
										float d_len = d_new.length();
										if (d_len > 1e-6f) {
											pred_ptr[p1] = pred_ptr[p0] + d_new * (rlen / d_len);
										}
									}
									col_hit_flag_ptr[p1] = 1;
									cur_moved = true;
									chain_hit = true;
								}
							}
							prev_moved = cur_moved;
						}
						if (!chain_hit) {
							break;
						}
					}
				}
			}

			// Accumulate collision displacement AFTER 4f and propagate downstream so 4f slingshots are clamped.
			if (has_any_col) {
				for (uint32_t c = 0; c < chains.size(); c++) {
					const Chain &ch = chains[c];
					bool hit_above = false;
					float allow_above = 0.0f;
					for (int j = 1; j < ch.p_count; j++) {
						int p = ch.p_start + j;
						if (col_hit_flag_ptr[p]) {
							hit_above = true;
							if (col_v_allow_ptr[p] > allow_above) {
								allow_above = col_v_allow_ptr[p];
							}
						}
						if (hit_above) {
							col_disp_ptr[p] += pred_ptr[p] - pre_col_ptr[p];
							if (allow_above > col_v_allow_ptr[p]) {
								col_v_allow_ptr[p] = allow_above;
							}
						}
					}
				}
			}
		}

		// Once-per-substep outward collision velocity cap.
		if (has_any_col) {
			for (int i = 0; i < np; i++) {
				if (inv_m_ptr[i] <= 0.0f) {
					continue;
				}
				Vector3 d_col = col_disp_ptr[i];
				float d_len_sq = d_col.length_squared();
				if (d_len_sq > 1e-12f) {
					Vector3 n_col = d_col / Math::sqrt(d_len_sq);
					float v_out = (pred_ptr[i] - pos_ptr[i]).dot(n_col) * inv_h;
					float v_allow = col_v_allow_ptr[i];
					if (v_out > v_allow) {
						pos_ptr[i] += n_col * ((v_out - v_allow) * h);
					}
				}
			}
		}

		// Step 5: Velocity update & position commit (clamped relative to v_root by max_tip_speed).
		float max_rel_sq = max_tip_speed * max_tip_speed;
		for (uint32_t c = 0; c < chains.size(); c++) {
			const Chain &ch = chains[c];
			Vector3 v_root = vel_ptr[ch.p_start];
			for (int j = 1; j < ch.p_count; j++) {
				int p = ch.p_start + j;
				Vector3 v = (pred_ptr[p] - pos_ptr[p]) * inv_h;
				Vector3 v_rel = v - v_root;
				float vr_sq = v_rel.length_squared();
				if (vr_sq > max_rel_sq) {
					v = v_root + v_rel * (max_tip_speed / Math::sqrt(vr_sq));
				}
				vel_ptr[p] = v;
				pos_ptr[p] = pred_ptr[p];
			}
			// Preserve v_root set in Step 1 so Step 5b damps relative to root motion.
			pos_ptr[ch.p_start] = pred_ptr[ch.p_start];
		}

		// Step 5b: Momentum-conserving chain viscosity (+ 0.60x along lateral links).
		if (damp_l > 0.0f || damp_t > 0.0f) {
			for (uint32_t c = 0; c < chains.size(); c++) {
				const Chain &ch = chains[c];
				for (int k = 0; k < ch.seg_count; k++) {
					int i = ch.p_start + k;
					int j = i + 1;
					float wi = inv_m_ptr[i];
					float wj = inv_m_ptr[j];
					float w_sum = wi + wj;
					if (w_sum <= 0.0f) {
						continue;
					}
					Vector3 d = pos_ptr[j] - pos_ptr[i];
					float len_sq = d.length_squared();
					if (len_sq < 1e-12f) {
						continue;
					}
					Vector3 dir = d / Math::sqrt(len_sq);
					Vector3 dv = vel_ptr[j] - vel_ptr[i];
					Vector3 dv_long = dir * dv.dot(dir);
					Vector3 imp_vec;
					if (wi > 0.0f && wj > 0.0f) {
						Vector3 dv_trans = dv - dv_long;
						imp_vec = (dv_long * damp_l + dv_trans * damp_t) / w_sum;
						vel_ptr[i] += imp_vec * wi;
						vel_ptr[j] -= imp_vec * wj;
					} else {
						imp_vec = dv_long * (damp_l / w_sum);
						if (wi > 0.0f) {
							vel_ptr[i] += imp_vec * wi;
						}
						if (wj > 0.0f) {
							vel_ptr[j] -= imp_vec * wj;
						}
					}
				}
			}

			if (n_lat > 0) {
				float lat_damp_l = damp_l * 0.60f;
				float lat_damp_t = damp_t * 0.60f;
				for (int l = 0; l < n_lat; l++) {
					const LateralLink &link = lat_ptr[l];
					int i = link.p_a;
					int j = link.p_b;
					float wi = inv_m_ptr[i];
					float wj = inv_m_ptr[j];
					if (wi <= 0.0f || wj <= 0.0f) {
						continue;
					}
					Vector3 d = pos_ptr[j] - pos_ptr[i];
					float len_sq = d.length_squared();
					if (len_sq < 1e-12f || len_sq > (3.5f * link.rest_len) * (3.5f * link.rest_len)) {
						continue;
					}
					Vector3 dir = d / Math::sqrt(len_sq);
					Vector3 dv = vel_ptr[j] - vel_ptr[i];
					Vector3 dv_long = dir * dv.dot(dir);
					Vector3 dv_trans = dv - dv_long;
					Vector3 imp_vec = (dv_long * lat_damp_l + dv_trans * lat_damp_t) / (wi + wj);
					vel_ptr[i] += imp_vec * wi;
					vel_ptr[j] -= imp_vec * wj;
				}
			}
		}
	}

	// Store prev state for next frame.
	for (uint32_t c = 0; c < chains.size(); c++) {
		Chain &ch = chains[c];
		ch.prev_root_parent_q = ch.curr_root_parent_q;
		prev_ref_ptr[ch.p_start] = curr_ref_ptr[ch.p_start];
	}
	for (int k = 0; k < n_col; k++) {
		ColliderEntry &ce = col_ptr[k];
		ce.prev_a = ce.curr_a;
		ce.prev_b = ce.curr_b;
		ce.prev_r = ce.curr_r;
		ce.prev_nrm = ce.curr_nrm;
	}
	prev_skel_global = curr_skel_global;
	skel_xform_initialized = true;
	if (has_head) {
		prev_head_pos = curr_head_pos;
		prev_head_basis = curr_head_basis;
		head_pose_initialized = true;
	}

	_writeback_pose(sk);
	last_step_time_usec = Time::get_singleton()->get_ticks_usec() - t_start;
}

int XPBDHairSimulator3D::get_chain_count() const {
	return (int)chains.size();
}

int XPBDHairSimulator3D::get_particle_count() const {
	return (int)pos.size();
}

PackedVector3Array XPBDHairSimulator3D::get_particle_positions() const {
	PackedVector3Array out;
	int n = (int)pos.size();
	out.resize(n);
	if (n > 0) {
		std::memcpy(out.ptrw(), pos.ptr(), sizeof(Vector3) * n);
	}
	return out;
}

uint64_t XPBDHairSimulator3D::get_last_step_time_usec() const {
	return last_step_time_usec;
}

void XPBDHairSimulator3D::set_substeps(int p_substeps) {
	substeps = MAX(1, p_substeps);
}

int XPBDHairSimulator3D::get_substeps() const {
	return substeps;
}

void XPBDHairSimulator3D::set_max_substep_dt(float p_dt) {
	max_substep_dt = MAX(0.0f, p_dt);
}

float XPBDHairSimulator3D::get_max_substep_dt() const {
	return max_substep_dt;
}

void XPBDHairSimulator3D::set_constraint_iterations(int p_iterations) {
	constraint_iterations = MAX(1, p_iterations);
}

int XPBDHairSimulator3D::get_constraint_iterations() const {
	return constraint_iterations;
}

void XPBDHairSimulator3D::set_simulation_fps(int p_fps) {
	simulation_fps = (p_fps <= 0) ? 0 : MAX(30, p_fps);
}

int XPBDHairSimulator3D::get_simulation_fps() const {
	return simulation_fps;
}

void XPBDHairSimulator3D::set_gravity(const Vector3 &p_gravity) {
	gravity = p_gravity;
}

Vector3 XPBDHairSimulator3D::get_gravity() const {
	return gravity;
}

void XPBDHairSimulator3D::set_gravity_scale(float p_scale) {
	gravity_scale = p_scale;
}

float XPBDHairSimulator3D::get_gravity_scale() const {
	return gravity_scale;
}

void XPBDHairSimulator3D::set_wind_velocity(const Vector3 &p_wind) {
	wind_velocity = p_wind;
}

Vector3 XPBDHairSimulator3D::get_wind_velocity() const {
	return wind_velocity;
}

void XPBDHairSimulator3D::set_air_uses_skeleton_velocity(bool p_enabled) {
	air_uses_skeleton_velocity = p_enabled;
}

bool XPBDHairSimulator3D::get_air_uses_skeleton_velocity() const {
	return air_uses_skeleton_velocity;
}

void XPBDHairSimulator3D::set_aero_drag(float p_drag) {
	aero_drag = MAX(0.0f, p_drag);
}

float XPBDHairSimulator3D::get_aero_drag() const {
	return aero_drag;
}

void XPBDHairSimulator3D::set_stiffness_scale(float p_scale) {
	stiffness_scale = MAX(0.0f, p_scale);
}

float XPBDHairSimulator3D::get_stiffness_scale() const {
	return stiffness_scale;
}

void XPBDHairSimulator3D::set_damping_scale(float p_scale) {
	damping_scale = MAX(0.0f, p_scale);
}

float XPBDHairSimulator3D::get_damping_scale() const {
	return damping_scale;
}

void XPBDHairSimulator3D::set_lateral_stiffness(float p_stiffness) {
	lateral_stiffness = MAX(0.0f, p_stiffness);
}

float XPBDHairSimulator3D::get_lateral_stiffness() const {
	return lateral_stiffness;
}

void XPBDHairSimulator3D::set_layer_separation_strength(float p_strength) {
	layer_separation_strength = CLAMP(p_strength, 0.0f, 1.0f);
}

float XPBDHairSimulator3D::get_layer_separation_strength() const {
	return layer_separation_strength;
}

void XPBDHairSimulator3D::set_linear_inertia(float p_inertia) {
	linear_inertia = CLAMP(p_inertia, 0.0f, 1.0f);
}

float XPBDHairSimulator3D::get_linear_inertia() const {
	return linear_inertia;
}

void XPBDHairSimulator3D::set_angular_inertia(float p_inertia) {
	angular_inertia = CLAMP(p_inertia, 0.0f, 1.0f);
}

float XPBDHairSimulator3D::get_angular_inertia() const {
	return angular_inertia;
}

void XPBDHairSimulator3D::set_max_linear_acceleration(float p_max_accel) {
	max_linear_acceleration = MAX(0.0f, p_max_accel);
}

float XPBDHairSimulator3D::get_max_linear_acceleration() const {
	return max_linear_acceleration;
}

void XPBDHairSimulator3D::set_max_angular_velocity(float p_max_vel) {
	max_angular_velocity = MAX(0.0f, p_max_vel);
}

float XPBDHairSimulator3D::get_max_angular_velocity() const {
	return max_angular_velocity;
}

void XPBDHairSimulator3D::set_edge_damping(float p_damping) {
	edge_damping = MAX(0.0f, p_damping);
}

float XPBDHairSimulator3D::get_edge_damping() const {
	return edge_damping;
}

void XPBDHairSimulator3D::set_neighbor_damping(float p_damping) {
	neighbor_damping = MAX(0.0f, p_damping);
}

float XPBDHairSimulator3D::get_neighbor_damping() const {
	return neighbor_damping;
}

void XPBDHairSimulator3D::set_collision_velocity_transfer(float p_transfer) {
	collision_velocity_transfer = CLAMP(p_transfer, 0.0f, 1.0f);
}

float XPBDHairSimulator3D::get_collision_velocity_transfer() const {
	return collision_velocity_transfer;
}

void XPBDHairSimulator3D::set_max_collision_velocity(float p_max_vel) {
	max_collision_velocity = MAX(0.0f, p_max_vel);
}

float XPBDHairSimulator3D::get_max_collision_velocity() const {
	return max_collision_velocity;
}

void XPBDHairSimulator3D::set_collision_friction(float p_friction) {
	collision_friction = CLAMP(p_friction, 0.0f, 1.0f);
}

float XPBDHairSimulator3D::get_collision_friction() const {
	return collision_friction;
}

void XPBDHairSimulator3D::set_collision_margin(float p_margin) {
	collision_margin = MAX(0.0f, p_margin);
}

float XPBDHairSimulator3D::get_collision_margin() const {
	return collision_margin;
}

void XPBDHairSimulator3D::set_max_head_shift_per_frame(float p_shift) {
	max_head_shift_per_frame = MAX(0.0f, p_shift);
}

float XPBDHairSimulator3D::get_max_head_shift_per_frame() const {
	return max_head_shift_per_frame;
}

void XPBDHairSimulator3D::set_max_head_rot_per_frame(float p_rot) {
	max_head_rot_per_frame = MAX(0.0f, p_rot);
}

float XPBDHairSimulator3D::get_max_head_rot_per_frame() const {
	return max_head_rot_per_frame;
}

void XPBDHairSimulator3D::set_max_tip_speed(float p_speed) {
	max_tip_speed = MAX(0.5f, p_speed);
}

float XPBDHairSimulator3D::get_max_tip_speed() const {
	return max_tip_speed;
}

void XPBDHairSimulator3D::set_teleport_distance(float p_distance) {
	teleport_distance = MAX(0.0f, p_distance);
}

float XPBDHairSimulator3D::get_teleport_distance() const {
	return teleport_distance;
}

void XPBDHairSimulator3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("sync_from_spring_bone_simulator", "source"), &XPBDHairSimulator3D::sync_from_spring_bone_simulator);
	ClassDB::bind_method(D_METHOD("clear"), &XPBDHairSimulator3D::clear);
	ClassDB::bind_method(D_METHOD("reset"), &XPBDHairSimulator3D::reset);
	ClassDB::bind_method(D_METHOD("get_chain_count"), &XPBDHairSimulator3D::get_chain_count);
	ClassDB::bind_method(D_METHOD("get_particle_count"), &XPBDHairSimulator3D::get_particle_count);
	ClassDB::bind_method(D_METHOD("get_particle_positions"), &XPBDHairSimulator3D::get_particle_positions);
	ClassDB::bind_method(D_METHOD("get_last_step_time_usec"), &XPBDHairSimulator3D::get_last_step_time_usec);

	ClassDB::bind_method(D_METHOD("set_substeps", "substeps"), &XPBDHairSimulator3D::set_substeps);
	ClassDB::bind_method(D_METHOD("get_substeps"), &XPBDHairSimulator3D::get_substeps);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "substeps", PROPERTY_HINT_RANGE, "1,24,1"), "set_substeps", "get_substeps");

	ClassDB::bind_method(D_METHOD("set_max_substep_dt", "dt"), &XPBDHairSimulator3D::set_max_substep_dt);
	ClassDB::bind_method(D_METHOD("get_max_substep_dt"), &XPBDHairSimulator3D::get_max_substep_dt);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_substep_dt", PROPERTY_HINT_RANGE, "0.0,0.0333,0.0001"), "set_max_substep_dt", "get_max_substep_dt");

	ClassDB::bind_method(D_METHOD("set_constraint_iterations", "iterations"), &XPBDHairSimulator3D::set_constraint_iterations);
	ClassDB::bind_method(D_METHOD("get_constraint_iterations"), &XPBDHairSimulator3D::get_constraint_iterations);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "constraint_iterations", PROPERTY_HINT_RANGE, "1,8,1"), "set_constraint_iterations", "get_constraint_iterations");

	ClassDB::bind_method(D_METHOD("set_simulation_fps", "fps"), &XPBDHairSimulator3D::set_simulation_fps);
	ClassDB::bind_method(D_METHOD("get_simulation_fps"), &XPBDHairSimulator3D::get_simulation_fps);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "simulation_fps", PROPERTY_HINT_RANGE, "0,240,1"), "set_simulation_fps", "get_simulation_fps");

	ClassDB::bind_method(D_METHOD("set_gravity", "gravity"), &XPBDHairSimulator3D::set_gravity);
	ClassDB::bind_method(D_METHOD("get_gravity"), &XPBDHairSimulator3D::get_gravity);
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "gravity"), "set_gravity", "get_gravity");

	ClassDB::bind_method(D_METHOD("set_gravity_scale", "scale"), &XPBDHairSimulator3D::set_gravity_scale);
	ClassDB::bind_method(D_METHOD("get_gravity_scale"), &XPBDHairSimulator3D::get_gravity_scale);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "gravity_scale", PROPERTY_HINT_RANGE, "0.0,4.0,0.01"), "set_gravity_scale", "get_gravity_scale");

	ClassDB::bind_method(D_METHOD("set_wind_velocity", "wind"), &XPBDHairSimulator3D::set_wind_velocity);
	ClassDB::bind_method(D_METHOD("get_wind_velocity"), &XPBDHairSimulator3D::get_wind_velocity);
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "wind_velocity"), "set_wind_velocity", "get_wind_velocity");

	ClassDB::bind_method(D_METHOD("set_air_uses_skeleton_velocity", "enabled"), &XPBDHairSimulator3D::set_air_uses_skeleton_velocity);
	ClassDB::bind_method(D_METHOD("get_air_uses_skeleton_velocity"), &XPBDHairSimulator3D::get_air_uses_skeleton_velocity);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "air_uses_skeleton_velocity"), "set_air_uses_skeleton_velocity", "get_air_uses_skeleton_velocity");

	ClassDB::bind_method(D_METHOD("set_aero_drag", "drag"), &XPBDHairSimulator3D::set_aero_drag);
	ClassDB::bind_method(D_METHOD("get_aero_drag"), &XPBDHairSimulator3D::get_aero_drag);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "aero_drag", PROPERTY_HINT_RANGE, "0.0,4.0,0.01"), "set_aero_drag", "get_aero_drag");

	ClassDB::bind_method(D_METHOD("set_stiffness_scale", "scale"), &XPBDHairSimulator3D::set_stiffness_scale);
	ClassDB::bind_method(D_METHOD("get_stiffness_scale"), &XPBDHairSimulator3D::get_stiffness_scale);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "stiffness_scale", PROPERTY_HINT_RANGE, "0.0,4.0,0.01"), "set_stiffness_scale", "get_stiffness_scale");

	ClassDB::bind_method(D_METHOD("set_damping_scale", "scale"), &XPBDHairSimulator3D::set_damping_scale);
	ClassDB::bind_method(D_METHOD("get_damping_scale"), &XPBDHairSimulator3D::get_damping_scale);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "damping_scale", PROPERTY_HINT_RANGE, "0.0,40.0,0.1"), "set_damping_scale", "get_damping_scale");

	ClassDB::bind_method(D_METHOD("set_lateral_stiffness", "stiffness"), &XPBDHairSimulator3D::set_lateral_stiffness);
	ClassDB::bind_method(D_METHOD("get_lateral_stiffness"), &XPBDHairSimulator3D::get_lateral_stiffness);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "lateral_stiffness", PROPERTY_HINT_RANGE, "0.0,4.0,0.01"), "set_lateral_stiffness", "get_lateral_stiffness");

	ClassDB::bind_method(D_METHOD("set_layer_separation_strength", "strength"), &XPBDHairSimulator3D::set_layer_separation_strength);
	ClassDB::bind_method(D_METHOD("get_layer_separation_strength"), &XPBDHairSimulator3D::get_layer_separation_strength);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "layer_separation_strength", PROPERTY_HINT_RANGE, "0.0,1.0,0.01"), "set_layer_separation_strength", "get_layer_separation_strength");

	ClassDB::bind_method(D_METHOD("set_linear_inertia", "inertia"), &XPBDHairSimulator3D::set_linear_inertia);
	ClassDB::bind_method(D_METHOD("get_linear_inertia"), &XPBDHairSimulator3D::get_linear_inertia);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "linear_inertia", PROPERTY_HINT_RANGE, "0.0,1.0,0.01"), "set_linear_inertia", "get_linear_inertia");

	ClassDB::bind_method(D_METHOD("set_angular_inertia", "inertia"), &XPBDHairSimulator3D::set_angular_inertia);
	ClassDB::bind_method(D_METHOD("get_angular_inertia"), &XPBDHairSimulator3D::get_angular_inertia);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "angular_inertia", PROPERTY_HINT_RANGE, "0.0,1.0,0.01"), "set_angular_inertia", "get_angular_inertia");

	ClassDB::bind_method(D_METHOD("set_max_linear_acceleration", "max_accel"), &XPBDHairSimulator3D::set_max_linear_acceleration);
	ClassDB::bind_method(D_METHOD("get_max_linear_acceleration"), &XPBDHairSimulator3D::get_max_linear_acceleration);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_linear_acceleration", PROPERTY_HINT_RANGE, "0.0,100.0,0.1"), "set_max_linear_acceleration", "get_max_linear_acceleration");

	ClassDB::bind_method(D_METHOD("set_max_angular_velocity", "max_vel"), &XPBDHairSimulator3D::set_max_angular_velocity);
	ClassDB::bind_method(D_METHOD("get_max_angular_velocity"), &XPBDHairSimulator3D::get_max_angular_velocity);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_angular_velocity", PROPERTY_HINT_RANGE, "0.0,50.0,0.1"), "set_max_angular_velocity", "get_max_angular_velocity");

	ClassDB::bind_method(D_METHOD("set_edge_damping", "damping"), &XPBDHairSimulator3D::set_edge_damping);
	ClassDB::bind_method(D_METHOD("get_edge_damping"), &XPBDHairSimulator3D::get_edge_damping);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "edge_damping", PROPERTY_HINT_RANGE, "0.0,80.0,0.5"), "set_edge_damping", "get_edge_damping");

	ClassDB::bind_method(D_METHOD("set_neighbor_damping", "damping"), &XPBDHairSimulator3D::set_neighbor_damping);
	ClassDB::bind_method(D_METHOD("get_neighbor_damping"), &XPBDHairSimulator3D::get_neighbor_damping);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "neighbor_damping", PROPERTY_HINT_RANGE, "0.0,80.0,0.5"), "set_neighbor_damping", "get_neighbor_damping");

	ClassDB::bind_method(D_METHOD("set_collision_velocity_transfer", "transfer"), &XPBDHairSimulator3D::set_collision_velocity_transfer);
	ClassDB::bind_method(D_METHOD("get_collision_velocity_transfer"), &XPBDHairSimulator3D::get_collision_velocity_transfer);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "collision_velocity_transfer", PROPERTY_HINT_RANGE, "0.0,1.0,0.01"), "set_collision_velocity_transfer", "get_collision_velocity_transfer");

	ClassDB::bind_method(D_METHOD("set_max_collision_velocity", "max_vel"), &XPBDHairSimulator3D::set_max_collision_velocity);
	ClassDB::bind_method(D_METHOD("get_max_collision_velocity"), &XPBDHairSimulator3D::get_max_collision_velocity);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_collision_velocity", PROPERTY_HINT_RANGE, "0.0,20.0,0.1"), "set_max_collision_velocity", "get_max_collision_velocity");

	ClassDB::bind_method(D_METHOD("set_collision_friction", "friction"), &XPBDHairSimulator3D::set_collision_friction);
	ClassDB::bind_method(D_METHOD("get_collision_friction"), &XPBDHairSimulator3D::get_collision_friction);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "collision_friction", PROPERTY_HINT_RANGE, "0.0,1.0,0.01"), "set_collision_friction", "get_collision_friction");

	ClassDB::bind_method(D_METHOD("set_collision_margin", "margin"), &XPBDHairSimulator3D::set_collision_margin);
	ClassDB::bind_method(D_METHOD("get_collision_margin"), &XPBDHairSimulator3D::get_collision_margin);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "collision_margin", PROPERTY_HINT_RANGE, "0.0,0.05,0.0005"), "set_collision_margin", "get_collision_margin");

	ClassDB::bind_method(D_METHOD("set_max_head_shift_per_frame", "shift"), &XPBDHairSimulator3D::set_max_head_shift_per_frame);
	ClassDB::bind_method(D_METHOD("get_max_head_shift_per_frame"), &XPBDHairSimulator3D::get_max_head_shift_per_frame);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_head_shift_per_frame", PROPERTY_HINT_RANGE, "0.0,0.5,0.005"), "set_max_head_shift_per_frame", "get_max_head_shift_per_frame");

	ClassDB::bind_method(D_METHOD("set_max_head_rot_per_frame", "rot"), &XPBDHairSimulator3D::set_max_head_rot_per_frame);
	ClassDB::bind_method(D_METHOD("get_max_head_rot_per_frame"), &XPBDHairSimulator3D::get_max_head_rot_per_frame);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_head_rot_per_frame", PROPERTY_HINT_RANGE, "0.0,3.1416,0.01"), "set_max_head_rot_per_frame", "get_max_head_rot_per_frame");

	ClassDB::bind_method(D_METHOD("set_max_tip_speed", "speed"), &XPBDHairSimulator3D::set_max_tip_speed);
	ClassDB::bind_method(D_METHOD("get_max_tip_speed"), &XPBDHairSimulator3D::get_max_tip_speed);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_tip_speed", PROPERTY_HINT_RANGE, "0.5,20.0,0.1"), "set_max_tip_speed", "get_max_tip_speed");

	ClassDB::bind_method(D_METHOD("set_teleport_distance", "distance"), &XPBDHairSimulator3D::set_teleport_distance);
	ClassDB::bind_method(D_METHOD("get_teleport_distance"), &XPBDHairSimulator3D::get_teleport_distance);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "teleport_distance", PROPERTY_HINT_RANGE, "0.0,10.0,0.05"), "set_teleport_distance", "get_teleport_distance");
}
