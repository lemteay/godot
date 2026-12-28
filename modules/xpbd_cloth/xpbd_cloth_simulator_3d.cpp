/**************************************************************************/
/*  xpbd_cloth_simulator_3d.cpp                                           */
/**************************************************************************/
/*  Part of the Abavel XPBD Cloth Godot 4.8 module.                       */
/**************************************************************************/

#include "xpbd_cloth_simulator_3d.h"

#include "core/math/math_funcs.h"
#include "core/math/math_funcs_binary.h"
#include "core/object/class_db.h"
#include "core/os/time.h"
#include "servers/rendering/rendering_server.h"

#include <cstring>

namespace {

// Each bit represents an inner triangle. Index its expanded AABB separately
// along each axis, then intersect three masks and a layer mask per particle.
// Range endpoints and a prefix XOR keep construction independent of box size.
class XPBDLayerGrid {
	static constexpr int BINS = 64;
	static constexpr int LAYERS = 8;
	static constexpr int STRIDE = BINS + 1; // Includes the exclusive interval end.
	LocalVector<uint64_t> masks;
	int words = 0;
	Vector3 origin;
	Vector3 scale;

	_FORCE_INLINE_ int bin(real_t p_x, int p_axis) const {
		const real_t value = (p_x - origin[p_axis]) * scale[p_axis];
		return value > 0 ? (int)MIN(value, BINS - 1) : 0;
	}

public:
	void begin(const Vector3 *p_points, int p_count, int p_triangles) {
		Vector3 lo = p_points[0];
		Vector3 hi = lo;
		for (int i = 1; i < p_count; i++) {
			lo = lo.min(p_points[i]);
			hi = hi.max(p_points[i]);
		}
		origin = lo;
		for (int axis = 0; axis < 3; axis++) {
			scale[axis] = BINS / MAX(hi[axis] - lo[axis], 0.001f);
		}
		words = (p_triangles + 63) / 64;
		masks.resize((3 * STRIDE + LAYERS) * words);
		memset(masks.ptr(), 0, masks.size() * sizeof(uint64_t));
	}

	_FORCE_INLINE_ void insert(int p_k, const Vector3 &p_min, const Vector3 &p_max, int p_layer) {
		uint64_t *word = masks.ptr() + (p_k >> 6);
		const uint64_t bit = uint64_t(1) << (p_k & 63);
		for (int axis = 0; axis < 3; axis++) {
			word[bin(p_min[axis], axis) * words] |= bit;
			word[(bin(p_max[axis], axis) + 1) * words] |= bit;
			word += STRIDE * words;
		}
		// Layer N becomes a candidate starting at N+1. Higher layers use
		// the exact layer check alone, so the grid is bounded in memory.
		if (p_layer < LAYERS - 1) {
			word[MAX(p_layer + 1, 0) * words] |= bit;
		}
	}

	void finish() {
		for (int axis = 0; axis < 4; axis++) {
			uint64_t *row = masks.ptr() + axis * STRIDE * words;
			int end = (axis == 3 ? LAYERS : BINS) * words;
			for (int i = words; i < end; i++) {
				row[i] ^= row[i - words];
			}
		}
	}

	template <typename F>
	_FORCE_INLINE_ void query(const Vector3 &p, int p_layer, F p_test) const {
		const uint64_t *x = masks.ptr() + bin(p.x, 0) * words;
		const uint64_t *y = masks.ptr() + (STRIDE + bin(p.y, 1)) * words;
		const uint64_t *z = masks.ptr() + (2 * STRIDE + bin(p.z, 2)) * words;
		const uint64_t *layers = p_layer < LAYERS ? masks.ptr() + (3 * STRIDE + p_layer) * words : nullptr;
		// Descending triangle order preserves the tie break at shared edges.
		for (int w = words - 1; w >= 0; w--) {
			uint64_t bits = x[w] & y[w] & z[w];
			if (layers) {
				bits &= layers[w];
			}
			while (bits) {
#if defined(__GNUC__) || defined(__clang__)
				const int b = 63 - __builtin_clzll(bits);
#else
				const int b = Math::floor_log2(bits) - 1;
#endif
				p_test(w * 64 + b);
				bits ^= uint64_t(1) << b;
			}
		}
	}
};

_FORCE_INLINE_ float _xpbd_wrap_angle(float p_angle) {
	while (p_angle > (float)Math::PI) {
		p_angle -= (float)(Math::TAU);
	}
	while (p_angle < -(float)Math::PI) {
		p_angle += (float)(Math::TAU);
	}
	return p_angle;
}

_FORCE_INLINE_ float _xpbd_layer_param(const PackedFloat32Array &p_arr, int p_layer, float p_default) {
	if (p_arr.is_empty()) {
		return p_default;
	}
	int idx = CLAMP(p_layer, 0, (int)p_arr.size() - 1);
	return p_arr[idx];
}

// Fast minimax atan2 accurate to < 0.00014 rad across all 4 quadrants with zero libm calls.
_FORCE_INLINE_ float _xpbd_fast_atan2(float p_y, float p_x) {
	float ax = Math::abs(p_x);
	float ay = Math::abs(p_y);
	float mn = MIN(ax, ay);
	float mx = MAX(ax, ay);
	if (mx < 1e-12f) {
		return 0.0f;
	}
	float a = mn / mx;
	float s = a * a;
	float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
	if (ay > ax) {
		r = 1.5707963268f - r;
	}
	if (p_x < 0.0f) {
		r = 3.1415926536f - r;
	}
	return (p_y < 0.0f) ? -r : r;
}

_FORCE_INLINE_ void _xpbd_write_oct_normal(uint8_t *p_dst, const Vector3 &p_n) {
	float inv_l1 = 1.0f / (Math::abs(p_n.x) + Math::abs(p_n.y) + Math::abs(p_n.z) + 1e-12f);
	float ox = p_n.x * inv_l1;
	float oy = p_n.y * inv_l1;
	if (p_n.z < 0.0f) {
		float tx = (1.0f - Math::abs(oy)) * (ox >= 0.0f ? 1.0f : -1.0f);
		float ty = (1.0f - Math::abs(ox)) * (oy >= 0.0f ? 1.0f : -1.0f);
		ox = tx;
		oy = ty;
	}
	uint16_t vec[2] = {
		(uint16_t)CLAMP((ox * 0.5f + 0.5f) * 65535.0f, 0.0f, 65535.0f),
		(uint16_t)CLAMP((oy * 0.5f + 0.5f) * 65535.0f, 0.0f, 65535.0f),
	};
	memcpy(p_dst, vec, 4);
}

_FORCE_INLINE_ void _xpbd_write_oct_tangent(uint8_t *p_dst, const Vector3 &p_t, float p_sign) {
	float inv_l1 = 1.0f / (Math::abs(p_t.x) + Math::abs(p_t.y) + Math::abs(p_t.z) + 1e-12f);
	float ox = p_t.x * inv_l1;
	float oy = p_t.y * inv_l1;
	if (p_t.z < 0.0f) {
		float tx = (1.0f - Math::abs(oy)) * (ox >= 0.0f ? 1.0f : -1.0f);
		float ty = (1.0f - Math::abs(ox)) * (oy >= 0.0f ? 1.0f : -1.0f);
		ox = tx;
		oy = ty;
	}
	float res_x = ox * 0.5f + 0.5f;
	float res_y = MAX(oy * 0.5f + 0.5f, 1.0f / 32767.0f) * 0.5f + 0.5f;
	res_y = (p_sign >= 0.0f) ? res_y : (1.0f - res_y);
	uint16_t vec[2] = {
		(uint16_t)CLAMP(res_x * 65535.0f, 0.0f, 65535.0f),
		(uint16_t)CLAMP(res_y * 65535.0f, 0.0f, 65535.0f),
	};
	if (vec[0] == 0 && vec[1] == 65535) {
		// Sanitize per RenderingServer convention.
		vec[0] = 65535;
	}
	memcpy(p_dst, vec, 4);
}

_FORCE_INLINE_ Vector3 _xpbd_arbitrary_perp(const Vector3 &p_v) {
	Vector3 ref = (Math::abs(p_v.y) < 0.9f) ? Vector3(0.0f, 1.0f, 0.0f) : Vector3(1.0f, 0.0f, 0.0f);
	Vector3 perp = p_v.cross(ref);
	float len_sq = perp.length_squared();
	if (len_sq < 1e-12f) {
		return Vector3(1.0f, 0.0f, 0.0f);
	}
	return perp * (1.0f / Math::sqrt(len_sq));
}

// Exact C1-continuous tapered capsule SDF, outward normal, and axial segment factor [0..1].
_FORCE_INLINE_ void _xpbd_tapered_capsule_query(
		const Vector3 &p_point,
		const Vector3 &p_a, float p_ra,
		const Vector3 &p_b, float p_rb,
		float &r_sdf, Vector3 &r_normal, float &r_t_seg) {
	Vector3 ab = p_b - p_a;
	float len = ab.length();
	if (len < 1e-6f) {
		float r = MAX(p_ra, p_rb);
		Vector3 diff = p_point - p_a;
		float d = diff.length();
		r_sdf = d - r;
		r_normal = (d > 1e-6f) ? (diff / d) : Vector3(0.0f, 1.0f, 0.0f);
		r_t_seg = 0.0f;
		return;
	}

	float rr = p_ra - p_rb;
	if (Math::abs(rr) >= len) {
		// One sphere fully encloses the other.
		if (p_ra >= p_rb) {
			Vector3 diff = p_point - p_a;
			float d = diff.length();
			r_sdf = d - p_ra;
			r_normal = (d > 1e-6f) ? (diff / d) : Vector3(0.0f, 1.0f, 0.0f);
			r_t_seg = 0.0f;
		} else {
			Vector3 diff = p_point - p_b;
			float d = diff.length();
			r_sdf = d - p_rb;
			r_normal = (d > 1e-6f) ? (diff / d) : Vector3(0.0f, 1.0f, 0.0f);
			r_t_seg = 1.0f;
		}
		return;
	}

	Vector3 d_hat = ab / len;
	Vector3 pa = p_point - p_a;
	float x = pa.dot(d_hat);
	Vector3 p_perp = pa - d_hat * x;
	float y = p_perp.length();

	float n_x = rr / len;
	float n_y = Math::sqrt(MAX(0.0f, 1.0f - n_x * n_x));
	float s = x * n_y - y * n_x;
	float s_max = len * n_y;

	if (s <= 0.0f) {
		float d = pa.length();
		r_sdf = d - p_ra;
		r_normal = (d > 1e-6f) ? (pa / d) : -d_hat;
		r_t_seg = 0.0f;
	} else if (s >= s_max) {
		Vector3 pb = p_point - p_b;
		float d = pb.length();
		r_sdf = d - p_rb;
		r_normal = (d > 1e-6f) ? (pb / d) : d_hat;
		r_t_seg = 1.0f;
	} else {
		Vector3 u_perp = (y > 1e-6f) ? (p_perp / y) : _xpbd_arbitrary_perp(d_hat);
		r_sdf = x * n_x + y * n_y - p_ra;
		r_normal = d_hat * n_x + u_perp * n_y;
		r_t_seg = (s_max > 1e-6f) ? CLAMP(s / s_max, 0.0f, 1.0f) : 0.0f;
	}
}

// Closest point on triangle (a, b, c) using Ericson's Voronoi region algorithm.
// Returns closest point; r_bary receives barycentric coords (u, v, w).
_FORCE_INLINE_ Vector3 _xpbd_closest_point_on_triangle(
		const Vector3 &p_p,
		const Vector3 &p_a, const Vector3 &p_b, const Vector3 &p_c,
		Vector3 &r_bary) {
	Vector3 ab = p_b - p_a;
	Vector3 ac = p_c - p_a;
	Vector3 ap = p_p - p_a;
	float d1 = ab.dot(ap);
	float d2 = ac.dot(ap);
	if (d1 <= 0.0f && d2 <= 0.0f) {
		r_bary = Vector3(1.0f, 0.0f, 0.0f);
		return p_a;
	}

	Vector3 bp = p_p - p_b;
	float d3 = ab.dot(bp);
	float d4 = ac.dot(bp);
	if (d3 >= 0.0f && d4 <= d3) {
		r_bary = Vector3(0.0f, 1.0f, 0.0f);
		return p_b;
	}

	float vc = d1 * d4 - d3 * d2;
	if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
		float v = d1 / (d1 - d3);
		r_bary = Vector3(1.0f - v, v, 0.0f);
		return p_a + ab * v;
	}

	Vector3 cp = p_p - p_c;
	float d5 = ab.dot(cp);
	float d6 = ac.dot(cp);
	if (d6 >= 0.0f && d5 <= d6) {
		r_bary = Vector3(0.0f, 0.0f, 1.0f);
		return p_c;
	}

	float vb = d5 * d2 - d1 * d6;
	if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
		float w = d2 / (d2 - d6);
		r_bary = Vector3(1.0f - w, 0.0f, w);
		return p_a + ac * w;
	}

	float va = d3 * d6 - d5 * d4;
	if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
		float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
		r_bary = Vector3(0.0f, 1.0f - w, w);
		return p_b + (p_c - p_b) * w;
	}

	float sum = va + vb + vc;
	if (sum < 1e-12f) {
		r_bary = Vector3(1.0f, 0.0f, 0.0f);
		return p_a;
	}
	float denom = 1.0f / sum;
	float v = vb * denom;
	float w = vc * denom;
	r_bary = Vector3(1.0f - v - w, v, w);
	return p_a + ab * v + ac * w;
}

template <typename T>
Vector<T> _xpbd_gather_array(const Vector<T> &p_src, const PackedInt32Array &p_indices) {
	Vector<T> dst;
	int count = p_indices.size();
	int src_len = p_src.size();
	dst.resize(count);
	T *w = dst.ptrw();
	const T *r = p_src.ptr();
	const int32_t *idx = p_indices.ptr();
	for (int i = 0; i < count; i++) {
		int si = idx[i];
		w[i] = (si >= 0 && si < src_len) ? r[si] : T();
	}
	return dst;
}

template <typename T>
Vector<T> _xpbd_gather_strided(const Vector<T> &p_src, const PackedInt32Array &p_indices, int p_stride) {
	Vector<T> dst;
	int count = p_indices.size();
	int src_verts = (p_stride > 0) ? (p_src.size() / p_stride) : 0;
	dst.resize(count * p_stride);
	T *w = dst.ptrw();
	const T *r = p_src.ptr();
	const int32_t *idx = p_indices.ptr();
	for (int i = 0; i < count; i++) {
		int si = idx[i];
		if (si >= 0 && si < src_verts) {
			for (int k = 0; k < p_stride; k++) {
				w[i * p_stride + k] = r[si * p_stride + k];
			}
		} else {
			for (int k = 0; k < p_stride; k++) {
				w[i * p_stride + k] = T();
			}
		}
	}
	return dst;
}

struct XPBDDeformBatch {
	const Vector3 *pos_ptr = nullptr;
	const Vector3 *pn_ptr = nullptr;
	const Vector3 *tri_e1_ptr = nullptr;
	const Vector3 *tri_fn_ptr = nullptr;
	const int32_t *tris_ptr = nullptr;
	const int32_t *bind_tri_ptr = nullptr;
	const Vector3 *bind_bary_ptr = nullptr;
	const Vector3 *bind_off_ptr = nullptr;
	const Vector3 *bind_nl_ptr = nullptr;
	const uint8_t *bind_rig_ptr = nullptr;
	Vector3 *def_ptr = nullptr;
	uint8_t *vw = nullptr;
	uint32_t buf_size = 0;
	uint32_t vertex_stride = 0;
	uint32_t normal_stride = 0;
	uint32_t offset_vertices = 0;
	uint32_t offset_normal = 0;
	uint32_t offset_tangent = 0;
	int np = 0;
	int nt = 0;
	int nr = 0;
	int chunk_size = 1024;
	bool has_bary = false;
	bool has_off = false;
	bool has_nl = false;
	bool has_rig = false;
	bool has_normal = false;
	bool has_tangent = false;
};

static void _xpbd_deform_range(const XPBDDeformBatch &p_batch, int p_start, int p_end) {
	const Vector3 *pos_ptr = p_batch.pos_ptr;
	const Vector3 *pn_ptr = p_batch.pn_ptr;
	const Vector3 *tri_e1_ptr = p_batch.tri_e1_ptr;
	const Vector3 *tri_fn_ptr = p_batch.tri_fn_ptr;
	const int32_t *tris_ptr = p_batch.tris_ptr;
	const int32_t *bind_tri_ptr = p_batch.bind_tri_ptr;
	const Vector3 *bind_bary_ptr = p_batch.bind_bary_ptr;
	const Vector3 *bind_off_ptr = p_batch.bind_off_ptr;
	const Vector3 *bind_nl_ptr = p_batch.bind_nl_ptr;
	const uint8_t *bind_rig_ptr = p_batch.bind_rig_ptr;
	Vector3 *def_ptr = p_batch.def_ptr;
	uint8_t *vw = p_batch.vw;
	const uint32_t buf_size = p_batch.buf_size;
	const uint32_t vertex_stride = p_batch.vertex_stride;
	const uint32_t normal_stride = p_batch.normal_stride;
	const uint32_t offset_vertices = p_batch.offset_vertices;
	const uint32_t offset_normal = p_batch.offset_normal;
	const uint32_t offset_tangent = p_batch.offset_tangent;
	const int np = p_batch.np;
	const int nt = p_batch.nt;
	const bool has_bary = p_batch.has_bary;
	const bool has_off = p_batch.has_off;
	const bool has_nl = p_batch.has_nl;
	const bool has_rig = p_batch.has_rig;
	const bool has_normal = p_batch.has_normal;
	const bool has_tangent = p_batch.has_tangent;

	for (int v = p_start; v < p_end; v++) {
		int t = bind_tri_ptr[v];
		if (t < 0 || t >= nt) {
			continue;
		}
		int i0 = tris_ptr[t * 3 + 0];
		int i1 = tris_ptr[t * 3 + 1];
		int i2 = tris_ptr[t * 3 + 2];
		if (i0 < 0 || i0 >= np || i1 < 0 || i1 >= np || i2 < 0 || i2 >= np) {
			continue;
		}
		const Vector3 &p0 = pos_ptr[i0];
		const Vector3 &p1 = pos_ptr[i1];
		const Vector3 &p2 = pos_ptr[i2];

		Vector3 b = has_bary ? bind_bary_ptr[v] : Vector3(1.0f / 3.0f, 1.0f / 3.0f, 1.0f / 3.0f);
		Vector3 off = has_off ? bind_off_ptr[v] : Vector3();
		Vector3 nl = has_nl ? bind_nl_ptr[v] : Vector3(0.0f, 0.0f, 1.0f);
		bool is_rigid = has_rig && (bind_rig_ptr[v] != 0);

		Vector3 base_p = p0 * b.x + p1 * b.y + p2 * b.z;
		const Vector3 &e1 = tri_e1_ptr[t];

		Vector3 N;
		if (is_rigid) {
			N = tri_fn_ptr[t];
		} else {
			Vector3 sn = pn_ptr[i0] * b.x + pn_ptr[i1] * b.y + pn_ptr[i2] * b.z;
			float sn_len_sq = sn.length_squared();
			N = (sn_len_sq > 1e-16f) ? (sn * (1.0f / Math::sqrt(sn_len_sq))) : pn_ptr[i0];
		}

		Vector3 T = e1 - N * e1.dot(N);
		float t_len_sq = T.length_squared();
		if (t_len_sq < 1e-10f) {
			T = _xpbd_arbitrary_perp(N);
		} else {
			T *= (1.0f / Math::sqrt(t_len_sq));
		}
		Vector3 B = N.cross(T);

		Vector3 out_pos = base_p + T * off.x + B * off.y + N * off.z;
		Vector3 out_nrm = T * nl.x + B * nl.y + N * nl.z;
		if (!has_nl) {
			float out_n_len_sq = out_nrm.length_squared();
			out_nrm = (out_n_len_sq > 1e-16f) ? (out_nrm * (1.0f / Math::sqrt(out_n_len_sq))) : N;
		}

		if (def_ptr) {
			def_ptr[v] = out_pos;
		}

		if (vw) {
			uint32_t v_off = offset_vertices + (uint32_t)v * vertex_stride;
			if (v_off + 12 <= buf_size) {
				float *fp = reinterpret_cast<float *>(vw + v_off);
				fp[0] = (float)out_pos.x;
				fp[1] = (float)out_pos.y;
				fp[2] = (float)out_pos.z;
			}
			if (has_normal && normal_stride >= 4) {
				uint32_t n_off = offset_normal + (uint32_t)v * normal_stride;
				if (n_off + 4 <= buf_size) {
					_xpbd_write_oct_normal(vw + n_off, out_nrm);
				}
			}
			if (has_tangent && normal_stride >= 8) {
				uint32_t t_off = offset_tangent + (uint32_t)v * normal_stride;
				if (t_off + 4 <= buf_size) {
					Vector3 tan = T - out_nrm * T.dot(out_nrm);
					float tan_len_sq = tan.length_squared();
					if (tan_len_sq < 1e-10f) {
						tan = _xpbd_arbitrary_perp(out_nrm);
					} else {
						tan *= (1.0f / Math::sqrt(tan_len_sq));
					}
					_xpbd_write_oct_tangent(vw + t_off, tan, 1.0f);
				}
			}
		}
	}
}

static void _xpbd_deform_chunk_cb(void *p_userdata, uint32_t p_chunk) {
	const XPBDDeformBatch *batch = static_cast<const XPBDDeformBatch *>(p_userdata);
	int start = (int)p_chunk * batch->chunk_size;
	int end = MIN(start + batch->chunk_size, batch->nr);
	if (start < end) {
		_xpbd_deform_range(*batch, start, end);
	}
}

} // namespace

// Keep the inputs and deformation descriptors alive until both stages have finished.
// Packed arrays share their storage until a script replaces or edits the resource.
struct XPBDClothSimulator3D::Step {
	Settings settings;
	Transform3D skel_global;
	Vector3 pelvis_pos;
	Basis pelvis_basis;
	bool has_pelvis = false;
	Vector3 spine_pos;
	bool has_spine = false;
	bool parallel_deform = false;
	float dt = 0.0f;
	uint64_t start_usec = 0;

	PackedVector3Array rest_positions;
	PackedVector3Array rest_normals;
	PackedInt32Array pin_indices;
	PackedFloat32Array pin_weights;
	PackedFloat32Array inv_masses;
	PackedFloat32Array max_distances;
	PackedFloat32Array backstop_distances;
	PackedInt32Array particle_layers;
	PackedFloat32Array particle_radii;
	PackedInt32Array stretch_indices;
	PackedFloat32Array stretch_rest_lengths;
	PackedFloat32Array stretch_compliances;
	PackedInt32Array bend_indices;
	PackedFloat32Array bend_rest_angles;
	PackedFloat32Array bend_compliances;
	PackedInt32Array tether_particle_indices;
	PackedInt32Array tether_anchor_indices;
	PackedFloat32Array tether_max_lengths;
	PackedFloat32Array layer_drag;
	PackedFloat32Array layer_lift;
	PackedFloat32Array layer_damping;
	PackedFloat32Array layer_gravity_scale;
	PackedFloat32Array layer_friction;
	PackedFloat32Array layer_separation_margin;

	PackedInt32Array proxy_triangles;
	PackedInt32Array bind_triangle_indices;
	PackedVector3Array bind_barycentrics;
	PackedVector3Array bind_local_offsets;
	PackedVector3Array bind_rest_normal_local;
	PackedByteArray bind_is_rigid;

	XPBDLayerGrid layer_grid;
	XPBDDeformBatch batch;
	WorkerThreadPool::GroupID deform_group = WorkerThreadPool::INVALID_TASK_ID;
	AABB cloth_aabb;

	void capture_mesh(const XPBDClothData &p_data) {
		proxy_triangles = p_data.get_proxy_triangles();
		bind_triangle_indices = p_data.get_bind_triangle_indices();
		bind_barycentrics = p_data.get_bind_barycentrics();
		bind_local_offsets = p_data.get_bind_local_offsets();
		bind_rest_normal_local = p_data.get_bind_rest_normal_local();
		bind_is_rigid = p_data.get_bind_is_rigid();
	}

	void capture_solver(const XPBDClothData &p_data) {
		inv_masses = p_data.get_inv_masses();
		max_distances = p_data.get_max_distances();
		backstop_distances = p_data.get_backstop_distances();
		particle_layers = p_data.get_particle_layers();
		particle_radii = p_data.get_particle_radii();
		stretch_indices = p_data.get_stretch_indices();
		stretch_rest_lengths = p_data.get_stretch_rest_lengths();
		stretch_compliances = p_data.get_stretch_compliances();
		bend_indices = p_data.get_bend_indices();
		bend_rest_angles = p_data.get_bend_rest_angles();
		bend_compliances = p_data.get_bend_compliances();
		tether_particle_indices = p_data.get_tether_particle_indices();
		tether_anchor_indices = p_data.get_tether_anchor_indices();
		tether_max_lengths = p_data.get_tether_max_lengths();
		layer_drag = p_data.get_layer_drag();
		layer_lift = p_data.get_layer_lift();
		layer_damping = p_data.get_layer_damping();
		layer_gravity_scale = p_data.get_layer_gravity_scale();
		layer_friction = p_data.get_layer_friction();
		layer_separation_margin = p_data.get_layer_separation_margin();
	}
};

XPBDClothSimulator3D::XPBDClothSimulator3D() {
	step = memnew(Step);
}

XPBDClothSimulator3D::~XPBDClothSimulator3D() {
	_finish_step();
	memdelete(step);
}

void XPBDClothSimulator3D::_notification(int p_what) {
	if (p_what == NOTIFICATION_EXIT_TREE) {
		_finish_step();
		scheduler.reset_clock();
	}
}

void XPBDClothSimulator3D::_bind_methods() {
	ClassDB::bind_method(D_METHOD("setup", "target", "source_mesh", "data"), &XPBDClothSimulator3D::setup);
	ClassDB::bind_method(D_METHOD("clear"), &XPBDClothSimulator3D::clear);
	ClassDB::bind_method(D_METHOD("reset"), &XPBDClothSimulator3D::reset);

	ClassDB::bind_method(D_METHOD("clear_colliders"), &XPBDClothSimulator3D::clear_colliders);
	ClassDB::bind_method(D_METHOD("add_tapered_capsule", "bone_a", "offset_a", "radius_a", "bone_b", "offset_b", "radius_b"), &XPBDClothSimulator3D::add_tapered_capsule);
	ClassDB::bind_method(D_METHOD("add_tapered_capsule_rest", "bone_a", "rest_point_a", "radius_a", "bone_b", "rest_point_b", "radius_b"), &XPBDClothSimulator3D::add_tapered_capsule_rest);

	ClassDB::bind_method(D_METHOD("get_proxy_positions"), &XPBDClothSimulator3D::get_proxy_positions);
	ClassDB::bind_method(D_METHOD("get_deformed_vertices"), &XPBDClothSimulator3D::get_deformed_vertices);
	ClassDB::bind_method(D_METHOD("get_last_step_time_usec"), &XPBDClothSimulator3D::get_last_step_time_usec);

	ClassDB::bind_method(D_METHOD("set_cloth_data", "data"), &XPBDClothSimulator3D::set_cloth_data);
	ClassDB::bind_method(D_METHOD("get_cloth_data"), &XPBDClothSimulator3D::get_cloth_data);
	ADD_PROPERTY(PropertyInfo(Variant::OBJECT, "cloth_data", PROPERTY_HINT_RESOURCE_TYPE, "XPBDClothData"), "set_cloth_data", "get_cloth_data");

	ClassDB::bind_method(D_METHOD("set_simulation_fps", "fps"), &XPBDClothSimulator3D::set_simulation_fps);
	ClassDB::bind_method(D_METHOD("get_simulation_fps"), &XPBDClothSimulator3D::get_simulation_fps);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "simulation_fps", PROPERTY_HINT_RANGE, "0,240,1,or_greater"), "set_simulation_fps", "get_simulation_fps");

	ClassDB::bind_method(D_METHOD("set_substeps", "substeps"), &XPBDClothSimulator3D::set_substeps);
	ClassDB::bind_method(D_METHOD("get_substeps"), &XPBDClothSimulator3D::get_substeps);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "substeps", PROPERTY_HINT_RANGE, "1,32,1"), "set_substeps", "get_substeps");

	ClassDB::bind_method(D_METHOD("set_max_substep_dt", "max_substep_dt"), &XPBDClothSimulator3D::set_max_substep_dt);
	ClassDB::bind_method(D_METHOD("get_max_substep_dt"), &XPBDClothSimulator3D::get_max_substep_dt);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_substep_dt"), "set_max_substep_dt", "get_max_substep_dt");

	ClassDB::bind_method(D_METHOD("set_constraint_iterations", "iterations"), &XPBDClothSimulator3D::set_constraint_iterations);
	ClassDB::bind_method(D_METHOD("get_constraint_iterations"), &XPBDClothSimulator3D::get_constraint_iterations);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "constraint_iterations", PROPERTY_HINT_RANGE, "1,16,1"), "set_constraint_iterations", "get_constraint_iterations");

	ClassDB::bind_method(D_METHOD("set_gravity", "gravity"), &XPBDClothSimulator3D::set_gravity);
	ClassDB::bind_method(D_METHOD("get_gravity"), &XPBDClothSimulator3D::get_gravity);
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "gravity"), "set_gravity", "get_gravity");

	ClassDB::bind_method(D_METHOD("set_wind_velocity", "wind_velocity"), &XPBDClothSimulator3D::set_wind_velocity);
	ClassDB::bind_method(D_METHOD("get_wind_velocity"), &XPBDClothSimulator3D::get_wind_velocity);
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "wind_velocity"), "set_wind_velocity", "get_wind_velocity");

	ClassDB::bind_method(D_METHOD("set_air_density", "air_density"), &XPBDClothSimulator3D::set_air_density);
	ClassDB::bind_method(D_METHOD("get_air_density"), &XPBDClothSimulator3D::get_air_density);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "air_density"), "set_air_density", "get_air_density");

	ClassDB::bind_method(D_METHOD("set_fabric_areal_density", "fabric_areal_density"), &XPBDClothSimulator3D::set_fabric_areal_density);
	ClassDB::bind_method(D_METHOD("get_fabric_areal_density"), &XPBDClothSimulator3D::get_fabric_areal_density);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "fabric_areal_density"), "set_fabric_areal_density", "get_fabric_areal_density");

	ClassDB::bind_method(D_METHOD("set_linear_inertia", "linear_inertia"), &XPBDClothSimulator3D::set_linear_inertia);
	ClassDB::bind_method(D_METHOD("get_linear_inertia"), &XPBDClothSimulator3D::get_linear_inertia);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "linear_inertia"), "set_linear_inertia", "get_linear_inertia");

	ClassDB::bind_method(D_METHOD("set_angular_inertia", "angular_inertia"), &XPBDClothSimulator3D::set_angular_inertia);
	ClassDB::bind_method(D_METHOD("get_angular_inertia"), &XPBDClothSimulator3D::get_angular_inertia);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "angular_inertia"), "set_angular_inertia", "get_angular_inertia");

	ClassDB::bind_method(D_METHOD("set_max_linear_acceleration", "max_linear_acceleration"), &XPBDClothSimulator3D::set_max_linear_acceleration);
	ClassDB::bind_method(D_METHOD("get_max_linear_acceleration"), &XPBDClothSimulator3D::get_max_linear_acceleration);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_linear_acceleration"), "set_max_linear_acceleration", "get_max_linear_acceleration");

	ClassDB::bind_method(D_METHOD("set_max_angular_velocity", "max_angular_velocity"), &XPBDClothSimulator3D::set_max_angular_velocity);
	ClassDB::bind_method(D_METHOD("get_max_angular_velocity"), &XPBDClothSimulator3D::get_max_angular_velocity);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_angular_velocity"), "set_max_angular_velocity", "get_max_angular_velocity");

	ClassDB::bind_method(D_METHOD("set_bend_damping", "bend_damping"), &XPBDClothSimulator3D::set_bend_damping);
	ClassDB::bind_method(D_METHOD("get_bend_damping"), &XPBDClothSimulator3D::get_bend_damping);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "bend_damping", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_bend_damping", "get_bend_damping");

	ClassDB::bind_method(D_METHOD("set_edge_damping", "edge_damping"), &XPBDClothSimulator3D::set_edge_damping);
	ClassDB::bind_method(D_METHOD("get_edge_damping"), &XPBDClothSimulator3D::get_edge_damping);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "edge_damping"), "set_edge_damping", "get_edge_damping");

	ClassDB::bind_method(D_METHOD("set_neighbor_damping", "neighbor_damping"), &XPBDClothSimulator3D::set_neighbor_damping);
	ClassDB::bind_method(D_METHOD("get_neighbor_damping"), &XPBDClothSimulator3D::get_neighbor_damping);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "neighbor_damping"), "set_neighbor_damping", "get_neighbor_damping");

	ClassDB::bind_method(D_METHOD("set_collision_velocity_transfer", "collision_velocity_transfer"), &XPBDClothSimulator3D::set_collision_velocity_transfer);
	ClassDB::bind_method(D_METHOD("get_collision_velocity_transfer"), &XPBDClothSimulator3D::get_collision_velocity_transfer);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "collision_velocity_transfer", PROPERTY_HINT_RANGE, "0,1,0.01"), "set_collision_velocity_transfer", "get_collision_velocity_transfer");

	ClassDB::bind_method(D_METHOD("set_max_collision_velocity", "max_collision_velocity"), &XPBDClothSimulator3D::set_max_collision_velocity);
	ClassDB::bind_method(D_METHOD("get_max_collision_velocity"), &XPBDClothSimulator3D::get_max_collision_velocity);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_collision_velocity"), "set_max_collision_velocity", "get_max_collision_velocity");

	ClassDB::bind_method(D_METHOD("set_max_pelvis_shift_per_frame", "max_pelvis_shift_per_frame"), &XPBDClothSimulator3D::set_max_pelvis_shift_per_frame);
	ClassDB::bind_method(D_METHOD("get_max_pelvis_shift_per_frame"), &XPBDClothSimulator3D::get_max_pelvis_shift_per_frame);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_pelvis_shift_per_frame"), "set_max_pelvis_shift_per_frame", "get_max_pelvis_shift_per_frame");

	ClassDB::bind_method(D_METHOD("set_max_pelvis_rot_per_frame", "max_pelvis_rot_per_frame"), &XPBDClothSimulator3D::set_max_pelvis_rot_per_frame);
	ClassDB::bind_method(D_METHOD("get_max_pelvis_rot_per_frame"), &XPBDClothSimulator3D::get_max_pelvis_rot_per_frame);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_pelvis_rot_per_frame"), "set_max_pelvis_rot_per_frame", "get_max_pelvis_rot_per_frame");

	ClassDB::bind_method(D_METHOD("set_max_anchor_lift", "max_anchor_lift"), &XPBDClothSimulator3D::set_max_anchor_lift);
	ClassDB::bind_method(D_METHOD("get_max_anchor_lift"), &XPBDClothSimulator3D::get_max_anchor_lift);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "max_anchor_lift"), "set_max_anchor_lift", "get_max_anchor_lift");

	ClassDB::bind_method(D_METHOD("set_teleport_distance", "teleport_distance"), &XPBDClothSimulator3D::set_teleport_distance);
	ClassDB::bind_method(D_METHOD("get_teleport_distance"), &XPBDClothSimulator3D::get_teleport_distance);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "teleport_distance"), "set_teleport_distance", "get_teleport_distance");

	ClassDB::bind_method(D_METHOD("set_collision_margin", "collision_margin"), &XPBDClothSimulator3D::set_collision_margin);
	ClassDB::bind_method(D_METHOD("get_collision_margin"), &XPBDClothSimulator3D::get_collision_margin);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "collision_margin"), "set_collision_margin", "get_collision_margin");

	ClassDB::bind_method(D_METHOD("set_layer_collision_enabled", "enabled"), &XPBDClothSimulator3D::set_layer_collision_enabled);
	ClassDB::bind_method(D_METHOD("is_layer_collision_enabled"), &XPBDClothSimulator3D::is_layer_collision_enabled);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "layer_collision_enabled"), "set_layer_collision_enabled", "is_layer_collision_enabled");

	ClassDB::bind_method(D_METHOD("set_layer_capture_depth", "depth"), &XPBDClothSimulator3D::set_layer_capture_depth);
	ClassDB::bind_method(D_METHOD("get_layer_capture_depth"), &XPBDClothSimulator3D::get_layer_capture_depth);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "layer_capture_depth"), "set_layer_capture_depth", "get_layer_capture_depth");

	ClassDB::bind_method(D_METHOD("set_floor_enabled", "enabled"), &XPBDClothSimulator3D::set_floor_enabled);
	ClassDB::bind_method(D_METHOD("is_floor_enabled"), &XPBDClothSimulator3D::is_floor_enabled);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "floor_enabled"), "set_floor_enabled", "is_floor_enabled");

	ClassDB::bind_method(D_METHOD("set_floor_height", "height"), &XPBDClothSimulator3D::set_floor_height);
	ClassDB::bind_method(D_METHOD("get_floor_height"), &XPBDClothSimulator3D::get_floor_height);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "floor_height"), "set_floor_height", "get_floor_height");

	ClassDB::bind_method(D_METHOD("set_seat_enabled", "enabled"), &XPBDClothSimulator3D::set_seat_enabled);
	ClassDB::bind_method(D_METHOD("is_seat_enabled"), &XPBDClothSimulator3D::is_seat_enabled);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "seat_enabled"), "set_seat_enabled", "is_seat_enabled");

	ClassDB::bind_method(D_METHOD("set_seat_height", "height"), &XPBDClothSimulator3D::set_seat_height);
	ClassDB::bind_method(D_METHOD("get_seat_height"), &XPBDClothSimulator3D::get_seat_height);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "seat_height"), "set_seat_height", "get_seat_height");

	ClassDB::bind_method(D_METHOD("set_seat_edge_radius", "radius"), &XPBDClothSimulator3D::set_seat_edge_radius);
	ClassDB::bind_method(D_METHOD("get_seat_edge_radius"), &XPBDClothSimulator3D::get_seat_edge_radius);
	ADD_PROPERTY(PropertyInfo(Variant::FLOAT, "seat_edge_radius"), "set_seat_edge_radius", "get_seat_edge_radius");

	ClassDB::bind_method(D_METHOD("set_backrest_enabled", "enabled"), &XPBDClothSimulator3D::set_backrest_enabled);
	ClassDB::bind_method(D_METHOD("is_backrest_enabled"), &XPBDClothSimulator3D::is_backrest_enabled);
	ADD_PROPERTY(PropertyInfo(Variant::BOOL, "backrest_enabled"), "set_backrest_enabled", "is_backrest_enabled");

	ClassDB::bind_method(D_METHOD("set_backrest_point", "point"), &XPBDClothSimulator3D::set_backrest_point);
	ClassDB::bind_method(D_METHOD("get_backrest_point"), &XPBDClothSimulator3D::get_backrest_point);
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "backrest_point"), "set_backrest_point", "get_backrest_point");

	ClassDB::bind_method(D_METHOD("set_backrest_normal", "normal"), &XPBDClothSimulator3D::set_backrest_normal);
	ClassDB::bind_method(D_METHOD("get_backrest_normal"), &XPBDClothSimulator3D::get_backrest_normal);
	ADD_PROPERTY(PropertyInfo(Variant::VECTOR3, "backrest_normal"), "set_backrest_normal", "get_backrest_normal");
}

Skeleton3D *XPBDClothSimulator3D::_resolve_skeleton() const {
	Skeleton3D *sk = get_skeleton();
	if (!sk) {
		sk = Object::cast_to<Skeleton3D>(get_parent());
	}
	return sk;
}

void XPBDClothSimulator3D::_skeleton_changed(Skeleton3D *p_old, Skeleton3D *p_new) {
	SkeletonModifier3D::_skeleton_changed(p_old, p_new);
	bones_dirty = true;
}

void XPBDClothSimulator3D::_validate_bone_names() {
	SkeletonModifier3D::_validate_bone_names();
	bones_dirty = true;
}

void XPBDClothSimulator3D::_cache_bones(Skeleton3D *p_skeleton) {
	data_bone_to_skel.clear();
	data_bone_rest_inv.clear();
	data_skin_xforms.clear();
	pelvis_bone = -1;
	spine_bone = -1;

	if (!p_skeleton) {
		return;
	}

	if (cloth_data.is_valid()) {
		const PackedStringArray &bnames = cloth_data->bone_names_ref();
		int nb = bnames.size();
		data_bone_to_skel.resize(nb);
		data_bone_rest_inv.resize(nb);
		data_skin_xforms.resize(nb);
		for (int i = 0; i < nb; i++) {
			int idx = p_skeleton->find_bone(bnames[i]);
			data_bone_to_skel[i] = idx;
			if (idx >= 0) {
				data_bone_rest_inv[i] = p_skeleton->get_bone_global_rest(idx).affine_inverse();
			} else {
				data_bone_rest_inv[i] = Transform3D();
			}
			data_skin_xforms[i] = Transform3D();
		}
	}

	for (TaperedCapsule &cap : capsules) {
		cap.bone_a = p_skeleton->find_bone(cap.bone_a_name);
		if (cap.bone_b_name.is_empty()) {
			cap.bone_b = cap.bone_a;
		} else {
			cap.bone_b = p_skeleton->find_bone(cap.bone_b_name);
		}
	}

	// Best-effort pelvis lookup for seat XZ center.
	static const char *pelvis_candidates[] = { "Hips", "hips", "Pelvis", "pelvis", "Root", "root" };
	for (const char *cname : pelvis_candidates) {
		int idx = p_skeleton->find_bone(cname);
		if (idx >= 0) {
			pelvis_bone = idx;
			break;
		}
	}

	// Best-effort spine lookup for torso-axis anti-flip barrier.
	static const char *spine_candidates[] = { "spine_02", "spine_03", "Spine2", "Spine1", "spine_01", "Spine" };
	for (const char *cname : spine_candidates) {
		int idx = p_skeleton->find_bone(cname);
		if (idx >= 0) {
			spine_bone = idx;
			break;
		}
	}

	bones_dirty = false;
}

void XPBDClothSimulator3D::_rebuild_proxy_topology_cache() {
	tri_sign.clear();
	tri_layer.clear();
	inner_layer_tris.clear();
	tri_aabbs.clear();
	tri_e1.clear();
	tri_fn_unit.clear();
	vertex_area.clear();
	tether_below_anchor.clear();
	tether_rest_drop.clear();
	effective_layer_sep.clear();
	max_layer = 0;

	if (cloth_data.is_null()) {
		return;
	}

	const PackedVector3Array &rest_pos = cloth_data->rest_positions_ref();
	const PackedVector3Array &rest_nrm = cloth_data->rest_normals_ref();
	const PackedInt32Array &tris = cloth_data->proxy_triangles_ref();
	const PackedInt32Array &layers = cloth_data->particle_layers_ref();
	const PackedFloat32Array &l_sep = cloth_data->layer_separation_margin_ref();

	int np = rest_pos.size();
	int nt = tris.size() / 3;

	for (int i = 0; i < layers.size(); i++) {
		if (layers[i] > max_layer) {
			max_layer = layers[i];
		}
	}

	tri_sign.resize(nt);
	tri_layer.resize(nt);
	vertex_area.resize(np);
	for (int i = 0; i < np; i++) {
		vertex_area[i] = 0.0f;
	}

	// Compute per-layer rest AABBs so exclude non-overlapping inner layers from collision queries.
	AABB layer_aabb[8];
	bool layer_has_box[8] = {};
	bool has_layers_tok = (layers.size() == np);
	if (has_layers_tok) {
		for (int i = 0; i < np; i++) {
			int L = layers[i];
			if (L >= 0 && L < 8) {
				if (!layer_has_box[L]) {
					layer_aabb[L] = AABB(rest_pos[i], Vector3());
					layer_has_box[L] = true;
				} else {
					layer_aabb[L].expand_to(rest_pos[i]);
				}
			}
		}
	}

	for (int t = 0; t < nt; t++) {
		int i0 = tris[t * 3 + 0];
		int i1 = tris[t * 3 + 1];
		int i2 = tris[t * 3 + 2];
		float sign = 1.0f;
		int layer = max_layer;
		if (i0 >= 0 && i0 < np && i1 >= 0 && i1 < np && i2 >= 0 && i2 < np) {
			Vector3 c = (rest_pos[i1] - rest_pos[i0]).cross(rest_pos[i2] - rest_pos[i0]);
			float rest_area = 0.5f * c.length();
			float area_share = rest_area * (1.0f / 3.0f);
			vertex_area[i0] += area_share;
			vertex_area[i1] += area_share;
			vertex_area[i2] += area_share;

			if (rest_nrm.size() == np) {
				Vector3 n_avg = rest_nrm[i0] + rest_nrm[i1] + rest_nrm[i2];
				if (c.dot(n_avg) < 0.0f) {
					sign = -1.0f;
				}
			}
			layer = 0;
			if (has_layers_tok) {
				layer = MIN(layers[i0], MIN(layers[i1], layers[i2]));
				if (layer >= 0 && layer < 8) {
					if (!layer_has_box[layer]) {
						layer_aabb[layer] = AABB(rest_pos[i0], Vector3());
						layer_has_box[layer] = true;
					} else {
						layer_aabb[layer].expand_to(rest_pos[i0]);
					}
					layer_aabb[layer].expand_to(rest_pos[i1]);
					layer_aabb[layer].expand_to(rest_pos[i2]);
				}
			}
		}
		tri_sign[t] = sign;
		tri_layer[t] = layer;
	}

	bool layer_can_overlap[8] = {};
	for (int L = 0; L < 8; L++) {
		if (!layer_has_box[L] || L >= max_layer) {
			continue;
		}
		AABB expanded = layer_aabb[L].grow(0.06f);
		for (int L2 = L + 1; L2 < 8; L2++) {
			if (layer_has_box[L2] && expanded.intersects(layer_aabb[L2])) {
				layer_can_overlap[L] = true;
				break;
			}
		}
		if (max_layer >= 8) {
			layer_can_overlap[L] = true;
		}
	}

	for (int t = 0; t < nt; t++) {
		int layer = tri_layer[t];
		if (layer < max_layer && (layer < 0 || layer >= 8 || layer_can_overlap[layer])) {
			inner_layer_tris.push_back(t);
		}
	}

	tri_aabbs.resize(inner_layer_tris.size());
	tri_e1.resize(nt);
	tri_fn_unit.resize(nt);

	// Record which tether constraints hang below their anchor in rest pose (before cached_layer_sep early return).
	{
		const PackedInt32Array &teth_p = cloth_data->tether_particle_indices_ref();
		const PackedInt32Array &teth_a = cloth_data->tether_anchor_indices_ref();
		int n_teth = MIN((int)teth_p.size(), (int)teth_a.size());
		tether_below_anchor.resize(n_teth);
		tether_rest_drop.resize(n_teth);
		uint8_t *teth_below_ptr = tether_below_anchor.ptr();
		float *teth_drop_ptr = tether_rest_drop.ptr();
		for (int c = 0; c < n_teth; c++) {
			int pi = teth_p[c];
			int ai = teth_a[c];
			float drop = (pi >= 0 && pi < np && ai >= 0 && ai < np) ? MAX(0.0f, rest_pos[ai].y - rest_pos[pi].y) : 0.0f;
			teth_drop_ptr[c] = drop;
			teth_below_ptr[c] = (drop > 0.01f) ? 1 : 0;
		}
	}

	// Precompute rest-clearance-clamped per-particle layer separation margins.
	if (Thread::is_main_thread() && cloth_data->cached_layer_sep.size() == np) {
		effective_layer_sep = cloth_data->cached_layer_sep;
		return;
	}
	effective_layer_sep.resize(np);
	float *separation = effective_layer_sep.ptrw();
	bool has_layers = (layers.size() == np);
	int n_inner = inner_layer_tris.size();
	const float rest_edge_tol_sq = 0.004f * 0.004f;
	for (int i = 0; i < np; i++) {
		int p_layer = has_layers ? layers[i] : 0;
		if (p_layer <= 0) {
			separation[i] = 0.0f;
			continue;
		}
		float base_sep = _xpbd_layer_param(l_sep, p_layer, 0.006f);
		if (n_inner == 0) {
			separation[i] = base_sep;
			continue;
		}
		const Vector3 &p = rest_pos[i];
		bool found_rest = false;
		float min_d_rest = 1e9f;
		for (int k = 0; k < n_inner; k++) {
			int t = inner_layer_tris[k];
			if (tri_layer[t] >= p_layer) {
				continue;
			}
			int i0 = tris[t * 3 + 0];
			int i1 = tris[t * 3 + 1];
			int i2 = tris[t * 3 + 2];
			if (i0 < 0 || i0 >= np || i1 < 0 || i1 >= np || i2 < 0 || i2 >= np) {
				continue;
			}
			const Vector3 &a = rest_pos[i0];
			const Vector3 &b = rest_pos[i1];
			const Vector3 &c = rest_pos[i2];
			Vector3 fn = (b - a).cross(c - a) * tri_sign[t];
			float fn_len = fn.length();
			if (fn_len < 1e-8f) {
				continue;
			}
			Vector3 n_tri = fn / fn_len;
			Vector3 bary;
			Vector3 q = _xpbd_closest_point_on_triangle(p, a, b, c, bary);
			Vector3 diff = p - q;
			float d_plane = diff.dot(n_tri);
			if (d_plane <= 0.0f || (found_rest && d_plane >= min_d_rest)) {
				continue;
			}
			float edge_dist_sq = (diff - n_tri * d_plane).length_squared();
			if (edge_dist_sq <= rest_edge_tol_sq) {
				found_rest = true;
				min_d_rest = d_plane;
			}
		}
		separation[i] = found_rest ? MIN(base_sep, MAX(min_d_rest, 0.0052f)) : base_sep;
	}
	if (Thread::is_main_thread()) {
		cloth_data->cached_layer_sep = effective_layer_sep;
	}
}

void XPBDClothSimulator3D::_sample_skin_transforms(Skeleton3D *p_skeleton) {
	step->rest_positions = cloth_data->get_rest_positions();
	step->rest_normals = cloth_data->get_rest_normals();
	step->pin_indices = p_skeleton ? cloth_data->get_pin_bone_indices() : PackedInt32Array();
	step->pin_weights = p_skeleton ? cloth_data->get_pin_bone_weights() : PackedFloat32Array();
	if (!p_skeleton) {
		return;
	}
	int nb = data_bone_to_skel.size();
	for (int b = 0; b < nb; b++) {
		int sk_idx = data_bone_to_skel[b];
		if (sk_idx >= 0 && sk_idx < p_skeleton->get_bone_count()) {
			data_skin_xforms[b] = p_skeleton->get_bone_global_pose(sk_idx) * data_bone_rest_inv[b];
		} else {
			data_skin_xforms[b] = Transform3D();
		}
	}
}

void XPBDClothSimulator3D::_compute_reference_pose() {
	const Vector3 *rest_pos = step->rest_positions.ptr();
	const int np = step->rest_positions.size();
	const Vector3 *rest_nrm = step->rest_normals.size() == np ? step->rest_normals.ptr() : nullptr;
	const int32_t *pin_idx = step->pin_indices.ptr();
	const float *pin_w = step->pin_weights.ptr();
	const int nb = data_skin_xforms.size();
	curr_ref_pos.resize(np);
	curr_ref_nrm.resize(np);
	Vector3 *r_pos = curr_ref_pos.ptr();
	Vector3 *r_nrm = curr_ref_nrm.ptr();
	bool has_pins = (step->pin_indices.size() >= np * 4 && step->pin_weights.size() >= np * 4 && nb > 0);
	for (int i = 0; i < np; i++) {
		Vector3 rp = rest_pos[i];
		Vector3 rn = rest_nrm ? rest_nrm[i] : Vector3(0.0f, 1.0f, 0.0f);
		if (!has_pins) {
			r_pos[i] = rp;
			r_nrm[i] = rn;
			continue;
		}
		Vector3 acc_p(0.0f, 0.0f, 0.0f);
		Vector3 acc_n(0.0f, 0.0f, 0.0f);
		float w_sum = 0.0f;
		int base = i * 4;
		for (int k = 0; k < 4; k++) {
			int bi = pin_idx[base + k];
			float w = pin_w[base + k];
			if (bi >= 0 && bi < nb && w > 0.0f) {
				const Transform3D &xf = data_skin_xforms[bi];
				acc_p += xf.xform(rp) * w;
				acc_n += xf.basis.xform(rn) * w;
				w_sum += w;
			}
		}
		if (w_sum > 1e-6f) {
			float inv_w = 1.0f / w_sum;
			r_pos[i] = acc_p * inv_w;
			float n_len = acc_n.length();
			r_nrm[i] = (n_len > 1e-6f) ? (acc_n / n_len) : rn;
		} else {
			r_pos[i] = rp;
			r_nrm[i] = rn;
		}
	}
}

void XPBDClothSimulator3D::_compute_capsule_endpoints(Skeleton3D *p_skeleton, bool p_curr) {
	if (!p_skeleton) {
		return;
	}
	int bone_count = p_skeleton->get_bone_count();
	for (TaperedCapsule &cap : capsules) {
		Vector3 a = cap.offset_a;
		Vector3 b = cap.offset_b;
		if (cap.bone_a >= 0 && cap.bone_a < bone_count) {
			a = p_skeleton->get_bone_global_pose(cap.bone_a).xform(cap.offset_a);
		}
		if (cap.bone_b >= 0 && cap.bone_b < bone_count) {
			b = p_skeleton->get_bone_global_pose(cap.bone_b).xform(cap.offset_b);
		}
		if (p_curr) {
			cap.curr_a = a;
			cap.curr_b = b;
			if (!cap.initialized) {
				cap.prev_a = a;
				cap.prev_b = b;
				cap.initialized = true;
			}
		} else {
			cap.prev_a = a;
			cap.prev_b = b;
			cap.curr_a = a;
			cap.curr_b = b;
			cap.initialized = true;
		}
	}
}

Ref<ArrayMesh> XPBDClothSimulator3D::setup(MeshInstance3D *p_target, const Ref<Mesh> &p_source_mesh, const Ref<XPBDClothData> &p_data) {
	clear();

	ERR_FAIL_NULL_V_MSG(p_target, Ref<ArrayMesh>(), "XPBDClothSimulator3D::setup: target MeshInstance3D is null.");
	ERR_FAIL_COND_V_MSG(p_source_mesh.is_null(), Ref<ArrayMesh>(), "XPBDClothSimulator3D::setup: source_mesh is null.");
	ERR_FAIL_COND_V_MSG(p_data.is_null(), Ref<ArrayMesh>(), "XPBDClothSimulator3D::setup: cloth_data is null.");
	ERR_FAIL_COND_V_MSG(p_source_mesh->get_surface_count() < 1, Ref<ArrayMesh>(), "XPBDClothSimulator3D::setup: source_mesh has no surfaces.");

	Array src_arrays = p_source_mesh->surface_get_arrays(0);
	ERR_FAIL_COND_V_MSG(src_arrays.size() != Mesh::ARRAY_MAX, Ref<ArrayMesh>(), "XPBDClothSimulator3D::setup: invalid source surface arrays.");
	PackedVector3Array src_verts = src_arrays[Mesh::ARRAY_VERTEX];
	int src_vert_count = src_verts.size();
	ERR_FAIL_COND_V_MSG(p_data->get_source_vertex_count() != src_vert_count, Ref<ArrayMesh>(),
			vformat("XPBDClothSimulator3D::setup: source_vertex_count (%d) != mesh surface 0 vertex count (%d).",
					p_data->get_source_vertex_count(), src_vert_count));

	const PackedInt32Array &cloth_v_idx = p_data->cloth_vertex_indices_ref();
	const PackedInt32Array &cloth_tri_idx = p_data->cloth_triangle_indices_ref();
	const PackedInt32Array &static_v_idx = p_data->static_vertex_indices_ref();
	const PackedInt32Array &static_tri_idx = p_data->static_triangle_indices_ref();

	ERR_FAIL_COND_V_MSG(cloth_v_idx.is_empty(), Ref<ArrayMesh>(), "XPBDClothSimulator3D::setup: cloth_vertex_indices is empty.");
	ERR_FAIL_COND_V_MSG(cloth_tri_idx.is_empty(), Ref<ArrayMesh>(), "XPBDClothSimulator3D::setup: cloth_triangle_indices is empty.");

	Ref<ArrayMesh> out_mesh;
	out_mesh.instantiate();
	Ref<Material> src_mat = p_source_mesh->surface_get_material(0);

	// Surface 0: Dynamic Cloth (NO bones/weights, uncompressed flags = 0).
	Array cloth_arrays;
	cloth_arrays.resize(Mesh::ARRAY_MAX);
	cloth_arrays[Mesh::ARRAY_VERTEX] = _xpbd_gather_array(src_verts, cloth_v_idx);
	if (src_arrays[Mesh::ARRAY_NORMAL].get_type() == Variant::PACKED_VECTOR3_ARRAY) {
		PackedVector3Array src_n = src_arrays[Mesh::ARRAY_NORMAL];
		cloth_arrays[Mesh::ARRAY_NORMAL] = _xpbd_gather_array(src_n, cloth_v_idx);
	}
	if (src_arrays[Mesh::ARRAY_TEX_UV].get_type() == Variant::PACKED_VECTOR2_ARRAY) {
		PackedVector2Array src_uv = src_arrays[Mesh::ARRAY_TEX_UV];
		cloth_arrays[Mesh::ARRAY_TEX_UV] = _xpbd_gather_array(src_uv, cloth_v_idx);
	}
	if (src_arrays[Mesh::ARRAY_TEX_UV2].get_type() == Variant::PACKED_VECTOR2_ARRAY) {
		PackedVector2Array src_uv2 = src_arrays[Mesh::ARRAY_TEX_UV2];
		cloth_arrays[Mesh::ARRAY_TEX_UV2] = _xpbd_gather_array(src_uv2, cloth_v_idx);
	}
	if (src_arrays[Mesh::ARRAY_COLOR].get_type() == Variant::PACKED_COLOR_ARRAY) {
		PackedColorArray src_col = src_arrays[Mesh::ARRAY_COLOR];
		cloth_arrays[Mesh::ARRAY_COLOR] = _xpbd_gather_array(src_col, cloth_v_idx);
	}
	cloth_arrays[Mesh::ARRAY_INDEX] = cloth_tri_idx;

	// Clear ARRAY_FLAG_COMPRESS_ATTRIBUTES by passing 0.
	out_mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, cloth_arrays, TypedArray<Array>(), Dictionary(), 0);
	if (src_mat.is_valid()) {
		out_mesh->surface_set_material(0, src_mat);
	}

	static_aabb = AABB();
	has_static_aabb = false;
	cached_custom_aabb = AABB();
	has_cached_custom_aabb = false;

	// Surface 1: Static GPU-Skinned (if present).
	if (!static_v_idx.is_empty() && !static_tri_idx.is_empty()) {
		Array static_arrays;
		static_arrays.resize(Mesh::ARRAY_MAX);
		PackedVector3Array st_verts = _xpbd_gather_array(src_verts, static_v_idx);
		static_arrays[Mesh::ARRAY_VERTEX] = st_verts;
		for (int i = 0; i < st_verts.size(); i++) {
			if (!has_static_aabb) {
				static_aabb = AABB(st_verts[i], Vector3());
				has_static_aabb = true;
			} else {
				static_aabb.expand_to(st_verts[i]);
			}
		}

		if (src_arrays[Mesh::ARRAY_NORMAL].get_type() == Variant::PACKED_VECTOR3_ARRAY) {
			static_arrays[Mesh::ARRAY_NORMAL] = _xpbd_gather_array(PackedVector3Array(src_arrays[Mesh::ARRAY_NORMAL]), static_v_idx);
		}
		if (src_arrays[Mesh::ARRAY_TANGENT].get_type() == Variant::PACKED_FLOAT32_ARRAY) {
			static_arrays[Mesh::ARRAY_TANGENT] = _xpbd_gather_strided(PackedFloat32Array(src_arrays[Mesh::ARRAY_TANGENT]), static_v_idx, 4);
		} else if (src_arrays[Mesh::ARRAY_TANGENT].get_type() == Variant::PACKED_FLOAT64_ARRAY) {
			static_arrays[Mesh::ARRAY_TANGENT] = _xpbd_gather_strided(PackedFloat64Array(src_arrays[Mesh::ARRAY_TANGENT]), static_v_idx, 4);
		}
		if (src_arrays[Mesh::ARRAY_COLOR].get_type() == Variant::PACKED_COLOR_ARRAY) {
			static_arrays[Mesh::ARRAY_COLOR] = _xpbd_gather_array(PackedColorArray(src_arrays[Mesh::ARRAY_COLOR]), static_v_idx);
		}
		if (src_arrays[Mesh::ARRAY_TEX_UV].get_type() == Variant::PACKED_VECTOR2_ARRAY) {
			static_arrays[Mesh::ARRAY_TEX_UV] = _xpbd_gather_array(PackedVector2Array(src_arrays[Mesh::ARRAY_TEX_UV]), static_v_idx);
		}
		if (src_arrays[Mesh::ARRAY_TEX_UV2].get_type() == Variant::PACKED_VECTOR2_ARRAY) {
			static_arrays[Mesh::ARRAY_TEX_UV2] = _xpbd_gather_array(PackedVector2Array(src_arrays[Mesh::ARRAY_TEX_UV2]), static_v_idx);
		}
		uint64_t static_flags = 0;
		if (src_arrays[Mesh::ARRAY_BONES].get_type() == Variant::PACKED_INT32_ARRAY && src_vert_count > 0) {
			PackedInt32Array bones = src_arrays[Mesh::ARRAY_BONES];
			int b_stride = bones.size() / src_vert_count;
			if (b_stride == 8) {
				static_flags |= Mesh::ARRAY_FLAG_USE_8_BONE_WEIGHTS;
			}
			if (b_stride > 0) {
				static_arrays[Mesh::ARRAY_BONES] = _xpbd_gather_strided(bones, static_v_idx, b_stride);
			}
		}
		if (src_arrays[Mesh::ARRAY_WEIGHTS].get_type() == Variant::PACKED_FLOAT32_ARRAY && src_vert_count > 0) {
			PackedFloat32Array weights = src_arrays[Mesh::ARRAY_WEIGHTS];
			int w_stride = weights.size() / src_vert_count;
			if (w_stride > 0) {
				static_arrays[Mesh::ARRAY_WEIGHTS] = _xpbd_gather_strided(weights, static_v_idx, w_stride);
			}
		}
		static_arrays[Mesh::ARRAY_INDEX] = static_tri_idx;

		int surf_idx = out_mesh->get_surface_count();
		out_mesh->add_surface_from_arrays(Mesh::PRIMITIVE_TRIANGLES, static_arrays, TypedArray<Array>(), Dictionary(), static_flags);
		if (src_mat.is_valid()) {
			out_mesh->surface_set_material(surf_idx, src_mat);
		}
	}

	// Copy any additional surfaces s >= 1 untouched.
	int src_surf_count = p_source_mesh->get_surface_count();
	for (int s = 1; s < src_surf_count; s++) {
		Array extra_arrays = p_source_mesh->surface_get_arrays(s);
		if (extra_arrays.size() == Mesh::ARRAY_MAX && extra_arrays[Mesh::ARRAY_VERTEX].get_type() == Variant::PACKED_VECTOR3_ARRAY) {
			PackedVector3Array ev = extra_arrays[Mesh::ARRAY_VERTEX];
			for (int i = 0; i < ev.size(); i++) {
				if (!has_static_aabb) {
					static_aabb = AABB(ev[i], Vector3());
					has_static_aabb = true;
				} else {
					static_aabb.expand_to(ev[i]);
				}
			}
		}
		int new_idx = out_mesh->get_surface_count();
		uint64_t fmt = p_source_mesh->surface_get_format(s);
		// Keep only flag bits valid for add_surface_from_arrays.
		uint64_t copy_flags = fmt & (Mesh::ARRAY_FLAG_USE_2D_VERTICES | Mesh::ARRAY_FLAG_USE_8_BONE_WEIGHTS | Mesh::ARRAY_FLAG_COMPRESS_ATTRIBUTES);
		out_mesh->add_surface_from_arrays(p_source_mesh->surface_get_primitive_type(s), extra_arrays, TypedArray<Array>(), Dictionary(), copy_flags);
		Ref<Material> extra_mat = p_source_mesh->surface_get_material(s);
		if (extra_mat.is_valid()) {
			out_mesh->surface_set_material(new_idx, extra_mat);
		}
	}

	p_target->set_mesh(out_mesh);

	// Cache RS surface data for Surface 0.
	cloth_data = p_data;
	target_mesh_id = p_target->get_instance_id();
	runtime_mesh = out_mesh;
	mesh_rid = out_mesh->get_rid();

	if (mesh_rid.is_valid()) {
		RenderingServerTypes::SurfaceData sd = RS::get_singleton()->mesh_get_surface(mesh_rid, 0);
		uint32_t surface_offsets[RSE::ARRAY_MAX];
		uint32_t v_stride = 0;
		uint32_t n_stride = 0;
		uint32_t a_stride = 0;
		uint32_t s_stride = 0;
		RS::get_singleton()->mesh_surface_make_offsets_from_format(
				sd.format, sd.vertex_count, sd.index_count,
				surface_offsets, v_stride, n_stride, a_stride, s_stride);

		vertex_buffer = sd.vertex_data;
		vertex_stride = v_stride;
		normal_stride = n_stride;
		offset_vertices = surface_offsets[RSE::ARRAY_VERTEX];
		offset_normal = surface_offsets[RSE::ARRAY_NORMAL];
		offset_tangent = surface_offsets[RSE::ARRAY_TANGENT];
		has_normal = (sd.format & RSE::ARRAY_FORMAT_NORMAL) != 0;
		has_tangent = (sd.format & RSE::ARRAY_FORMAT_TANGENT) != 0 && !(sd.format & RSE::ARRAY_FLAG_COMPRESS_ATTRIBUTES);
	}

	bones_dirty = true;
	if (Skeleton3D *sk = _resolve_skeleton()) {
		_cache_bones(sk);
	}

	reset();
	return runtime_mesh;
}

void XPBDClothSimulator3D::clear() {
	_finish_step();
	scheduler.reset_clock();
	*step = Step();
	cloth_data.unref();
	runtime_mesh.unref();
	target_mesh_id = ObjectID();
	mesh_rid = RID();
	vertex_buffer.resize(0);
	vertex_stride = 0;
	normal_stride = 0;
	offset_vertices = 0;
	offset_normal = 0;
	offset_tangent = 0;
	has_normal = false;
	has_tangent = false;
	static_aabb = AABB();
	has_static_aabb = false;
	cached_custom_aabb = AABB();
	has_cached_custom_aabb = false;

	data_bone_to_skel.clear();
	data_bone_rest_inv.clear();
	data_skin_xforms.clear();
	bones_dirty = true;
	pelvis_bone = -1;
	spine_bone = -1;

	pos.clear();
	pred.clear();
	pre_col_pred.clear();
	col_disp_accum.clear();
	col_v_allow.clear();
	vel.clear();
	prev_ref_pos.clear();
	curr_ref_pos.clear();
	sub_ref_pos.clear();
	prev_ref_nrm.clear();
	curr_ref_nrm.clear();
	sub_ref_nrm.clear();
	proxy_normals.clear();
	aero_forces.clear();
	tri_sign.clear();
	tri_layer.clear();
	inner_layer_tris.clear();
	tri_aabbs.clear();
	tri_e1.clear();
	tri_fn_unit.clear();
	vertex_area.clear();
	tether_below_anchor.clear();
	tether_rest_drop.clear();
	effective_layer_sep.clear();
	max_layer = 0;
	lambda_stretch.clear();
	deformed_vertices.resize(0);

	for (TaperedCapsule &cap : capsules) {
		cap.initialized = false;
	}

	state_initialized = false;
	prev_skel_global = Transform3D();
	filtered_v_skel_world = Vector3();
	filtered_a_skel_world = Vector3();
	filtered_omega_local = Vector3();
	filtered_alpha_local = Vector3();
	prev_pelvis_pos = Vector3();
	prev_pelvis_basis = Basis();
	pelvis_pos_initialized = false;
	prev_spine_pos = Vector3();
	spine_pos_initialized = false;
	idle_frame_counter = 0;
	last_step_time_usec = 0;
}

void XPBDClothSimulator3D::reset() {
	_finish_step();
	scheduler.reset_clock();
	if (cloth_data.is_null()) {
		return;
	}

	Skeleton3D *sk = _resolve_skeleton();
	if (bones_dirty && sk) {
		_cache_bones(sk);
	}

	_rebuild_proxy_topology_cache();

	_sample_skin_transforms(sk);
	_compute_reference_pose();
	int np = curr_ref_pos.size();
	prev_ref_pos.resize(np);
	prev_ref_nrm.resize(np);
	sub_ref_pos.resize(np);
	sub_ref_nrm.resize(np);
	pos.resize(np);
	pred.resize(np);
	pre_col_pred.resize(np);
	col_disp_accum.resize(np);
	col_v_allow.resize(np);
	vel.resize(np);
	aero_forces.resize(np);
	proxy_normals.resize(np);

	for (int i = 0; i < np; i++) {
		prev_ref_pos[i] = curr_ref_pos[i];
		sub_ref_pos[i] = curr_ref_pos[i];
		prev_ref_nrm[i] = curr_ref_nrm[i];
		sub_ref_nrm[i] = curr_ref_nrm[i];
		pos[i] = curr_ref_pos[i];
		pred[i] = curr_ref_pos[i];
		vel[i] = Vector3();
		aero_forces[i] = Vector3();
		proxy_normals[i] = curr_ref_nrm[i];
	}

	_compute_capsule_endpoints(sk, false);

	if (sk && sk->is_inside_tree()) {
		prev_skel_global = sk->get_global_transform();
	} else {
		prev_skel_global = Transform3D();
	}
	filtered_v_skel_world = Vector3();
	filtered_a_skel_world = Vector3();
	filtered_omega_local = Vector3();
	filtered_alpha_local = Vector3();
	if (sk && pelvis_bone >= 0 && pelvis_bone < sk->get_bone_count()) {
		const Transform3D pel_xf = sk->get_bone_global_pose(pelvis_bone);
		prev_pelvis_pos = pel_xf.origin;
		prev_pelvis_basis = pel_xf.basis.orthonormalized();
		pelvis_pos_initialized = true;
	} else {
		prev_pelvis_pos = Vector3();
		prev_pelvis_basis = Basis();
		pelvis_pos_initialized = false;
	}
	if (sk && spine_bone >= 0 && spine_bone < sk->get_bone_count()) {
		prev_spine_pos = sk->get_bone_global_pose(spine_bone).origin;
		spine_pos_initialized = true;
	} else {
		prev_spine_pos = Vector3();
		spine_pos_initialized = false;
	}
	idle_frame_counter = 0;
	cached_custom_aabb = AABB();
	has_cached_custom_aabb = false;
	state_initialized = true;

	step->parallel_deform = Thread::is_main_thread();
	step->has_pelvis = pelvis_pos_initialized;
	step->pelvis_pos = prev_pelvis_pos;
	step->pelvis_basis = prev_pelvis_basis;
	step->has_spine = spine_pos_initialized;
	step->spine_pos = prev_spine_pos;
	step->capture_mesh(*cloth_data.ptr());
	_begin_deform();
	_finish_deform();
}

void XPBDClothSimulator3D::clear_colliders() {
	_finish_step();
	capsules.clear();
}

void XPBDClothSimulator3D::add_tapered_capsule(const String &p_bone_a, const Vector3 &p_offset_a, float p_radius_a, const String &p_bone_b, const Vector3 &p_offset_b, float p_radius_b) {
	_finish_step();
	TaperedCapsule cap;
	cap.bone_a_name = p_bone_a;
	cap.bone_b_name = p_bone_b.is_empty() ? p_bone_a : p_bone_b;
	cap.offset_a = p_offset_a;
	cap.offset_b = p_offset_b;
	cap.radius_a = MAX(0.0f, p_radius_a);
	cap.radius_b = MAX(0.0f, p_radius_b);

	if (Skeleton3D *sk = _resolve_skeleton()) {
		cap.bone_a = sk->find_bone(cap.bone_a_name);
		cap.bone_b = sk->find_bone(cap.bone_b_name);
	}
	capsules.push_back(cap);
}

void XPBDClothSimulator3D::add_tapered_capsule_rest(const String &p_bone_a, const Vector3 &p_rest_point_a, float p_radius_a, const String &p_bone_b, const Vector3 &p_rest_point_b, float p_radius_b) {
	Skeleton3D *sk = _resolve_skeleton();
	String b_name = p_bone_b.is_empty() ? p_bone_a : p_bone_b;
	Vector3 off_a = p_rest_point_a;
	Vector3 off_b = p_rest_point_b;

	if (sk) {
		int ba = sk->find_bone(p_bone_a);
		int bb = sk->find_bone(b_name);
		if (ba >= 0) {
			off_a = sk->get_bone_global_rest(ba).affine_inverse().xform(p_rest_point_a);
		}
		if (bb >= 0) {
			off_b = sk->get_bone_global_rest(bb).affine_inverse().xform(p_rest_point_b);
		}
	}

	add_tapered_capsule(p_bone_a, off_a, p_radius_a, b_name, off_b, p_radius_b);
}

void XPBDClothSimulator3D::_apply_plane_collision(Vector3 &r_pred, const Vector3 &p_prev_pos, const Vector3 &p_normal, float p_pen, float p_friction) {
	r_pred += p_normal * p_pen;
	if (p_friction <= 0.0f || p_pen <= 0.0f) {
		return;
	}
	Vector3 dx = r_pred - p_prev_pos;
	Vector3 dx_t = dx - p_normal * dx.dot(p_normal);
	float t_len = dx_t.length();
	if (t_len > 1e-6f) {
		float scale = MIN(1.0f, p_friction * p_pen / t_len);
		r_pred -= dx_t * scale;
	}
}

void XPBDClothSimulator3D::_process_modification(double p_delta) {
	_finish_step();
	if (cloth_data.is_null()) {
		return;
	}
	Skeleton3D *sk = _resolve_skeleton();
	if (!sk) {
		return;
	}

	if (bones_dirty) {
		_cache_bones(sk);
	}

	int np = cloth_data->rest_positions_ref().size();
	if (np == 0) {
		return;
	}
	const int n_teth_pairs = MIN((int)cloth_data->tether_particle_indices_ref().size(), (int)cloth_data->tether_anchor_indices_ref().size());
	if ((int)pos.size() != np || (int)aero_forces.size() != np || (int)vertex_area.size() != np || (int)effective_layer_sep.size() != np || (int)tri_sign.size() != cloth_data->proxy_triangles_ref().size() / 3 || (int)tether_below_anchor.size() != n_teth_pairs || (int)tether_rest_drop.size() != n_teth_pairs) {
		reset();
	}
	if (cloth_data->inv_masses_ref().size() != np) {
		return;
	}

	if (!state_initialized) {
		reset();
	}

	if (p_delta <= 0.0) {
		_sample_skin_transforms(sk);
		_compute_reference_pose();
		const PackedFloat32Array &inv_m = cloth_data->inv_masses_ref();
		bool pinned_moved = false;
		for (int i = 0; i < np; i++) {
			if (inv_m[i] <= 0.0f && (curr_ref_pos[i] - pos[i]).length_squared() > 1e-8f) {
				pinned_moved = true;
				break;
			}
		}
		if (pinned_moved) {
			reset();
		}
		return;
	}

	p_delta = scheduler.advance(p_delta, simulation_fps, get_instance_id());
	if (p_delta == 0.0) {
		return;
	}
	// Sample modified bones on their owning thread before Skeleton3D restores its pose.
	step->start_usec = Time::get_singleton()->get_ticks_usec();
	_sample_skin_transforms(sk);
	_compute_capsule_endpoints(sk, true);
	step->has_pelvis = pelvis_bone >= 0 && pelvis_bone < sk->get_bone_count();
	if (step->has_pelvis) {
		const Transform3D pel_xf = sk->get_bone_global_pose(pelvis_bone);
		step->pelvis_pos = pel_xf.origin;
		step->pelvis_basis = pel_xf.basis.orthonormalized();
	} else {
		step->pelvis_pos = Vector3(0.0f, 0.85f, 0.0f);
		step->pelvis_basis = Basis();
	}
	step->has_spine = spine_bone >= 0 && spine_bone < sk->get_bone_count();
	step->spine_pos = step->has_spine ? sk->get_bone_global_pose(spine_bone).origin : (step->pelvis_pos + Vector3(0.0f, 0.30f, 0.0f));
	step->skel_global = sk->get_global_transform();
	step->dt = (float)MIN(p_delta, 1.0 / 30.0);
	step->settings = settings;
	step->capture_solver(*cloth_data.ptr());
	step->capture_mesh(*cloth_data.ptr());

	step->parallel_deform = Thread::is_main_thread();
	scheduler.submit<&XPBDClothSimulator3D::_simulate, &XPBDClothSimulator3D::_finish_step>(this, SNAME("XPBDClothSolve"));
}

void XPBDClothSimulator3D::_finish_step() {
	if (!scheduler.join()) {
		return;
	}
	_finish_deform();
	last_step_time_usec = Time::get_singleton()->get_ticks_usec() - step->start_usec;
}

void XPBDClothSimulator3D::_simulate() {
	_compute_reference_pose();
	const Settings &params = step->settings;
	const int np = pos.size();
	const float dt = step->dt;
	const bool has_pelvis = step->has_pelvis;
	const Vector3 pelvis_pos = step->pelvis_pos;
	const Transform3D &curr_skel_global = step->skel_global;
	int actual_substeps = params.substeps;
	if (params.max_substep_dt > 0.0f) {
		int needed = (int)Math::ceil(dt / params.max_substep_dt);
		actual_substeps = CLAMP(needed, 2, params.substeps);
	}
	actual_substeps = MAX(actual_substeps, 1);

	Vector3 prev_skel_origin = prev_skel_global.origin;
	float skel_move_sq = (curr_skel_global.origin - prev_skel_origin).length_squared();
	bool teleported = skel_move_sq > (params.teleport_distance * params.teleport_distance);

	// Automatic idle substep scaling for settled stationary characters (NPCs & idle player).
	if (!teleported) {
		float max_drive_sq = 0.0f;
		const float *im_check_ptr = step->inv_masses.ptr();
		for (int i = 0; i < np; i++) {
			if (im_check_ptr[i] <= 0.0f) {
				float d_sq = (curr_ref_pos[i] - prev_ref_pos[i]).length_squared();
				if (d_sq > max_drive_sq) {
					max_drive_sq = d_sq;
				}
			}
		}
		for (int ci = 0; ci < (int)capsules.size(); ci++) {
			const TaperedCapsule &cap = capsules[ci];
			float da_sq = (cap.curr_a - cap.prev_a).length_squared();
			float db_sq = (cap.curr_b - cap.prev_b).length_squared();
			if (da_sq > max_drive_sq) {
				max_drive_sq = da_sq;
			}
			if (db_sq > max_drive_sq) {
				max_drive_sq = db_sq;
			}
		}
		float max_vel_sq = 0.0f;
		for (int i = 0; i < np; i++) {
			if (im_check_ptr[i] > 0.0f) {
				float v_sq = vel[i].length_squared();
				if (v_sq > max_vel_sq) {
					max_vel_sq = v_sq;
				}
			}
		}
		if (max_drive_sq < (0.003f * 0.003f) && skel_move_sq < (0.004f * 0.004f) && max_vel_sq < (0.50f * 0.50f) && params.wind_velocity.length_squared() < (2.5f * 2.5f)) {
			idle_frame_counter++;
			if (idle_frame_counter >= 10) {
				actual_substeps = MIN(actual_substeps, 2);
			}
		} else {
			idle_frame_counter = 0;
		}
	} else {
		idle_frame_counter = 0;
	}

	float h = dt / (float)actual_substeps;
	float inv_h = 1.0f / h;
	float inv_h2 = 1.0f / (h * h);

	Vector3 inertia_lin_accel;
	Vector3 omega_local;
	Vector3 alpha_local;
	Vector3 frame_prev_pelvis = pelvis_pos;
	Vector3 frame_prev_spine = step->spine_pos;
	Basis curr_basis_inv = curr_skel_global.basis.inverse();

	if (teleported) {
		prev_skel_global = curr_skel_global;
		filtered_v_skel_world = Vector3();
		filtered_a_skel_world = Vector3();
		filtered_omega_local = Vector3();
		filtered_alpha_local = Vector3();
		prev_pelvis_pos = pelvis_pos;
		prev_pelvis_basis = step->pelvis_basis;
		pelvis_pos_initialized = has_pelvis;
		prev_spine_pos = step->spine_pos;
		spine_pos_initialized = step->has_spine;
		frame_prev_pelvis = pelvis_pos;
		frame_prev_spine = step->spine_pos;
		for (int i = 0; i < np; i++) {
			prev_ref_pos[i] = curr_ref_pos[i];
			prev_ref_nrm[i] = curr_ref_nrm[i];
			pos[i] = curr_ref_pos[i];
			pred[i] = curr_ref_pos[i];
			vel[i] = Vector3();
		}
		for (TaperedCapsule &cap : capsules) {
			cap.prev_a = cap.curr_a;
			cap.prev_b = cap.curr_b;
		}
	} else {
		// Pelvis rotational & linear discontinuity guard for abrupt pose cuts & fast combat blends.
		if (has_pelvis) {
			frame_prev_pelvis = pelvis_pos_initialized ? prev_pelvis_pos : pelvis_pos;
			frame_prev_spine = spine_pos_initialized ? prev_spine_pos : step->spine_pos;

			Basis curr_pel_b = step->pelvis_basis;
			if (pelvis_pos_initialized && params.max_pelvis_rot_per_frame > 0.0f) {
				Basis pel_delta_b = curr_pel_b * prev_pelvis_basis.transposed();
				Quaternion q_pel = pel_delta_b.get_rotation_quaternion().normalized();
				if (q_pel.w < 0.0f) {
					q_pel = -q_pel;
				}
				float pel_ang = q_pel.get_angle();
				if (pel_ang > params.max_pelvis_rot_per_frame) {
					Quaternion q_carry(q_pel.get_axis(), pel_ang - params.max_pelvis_rot_per_frame);
					const Vector3 pivot = prev_pelvis_pos;
					for (int i = 0; i < np; i++) {
						pos[i] = pivot + q_carry.xform(pos[i] - pivot);
						prev_ref_pos[i] = pivot + q_carry.xform(prev_ref_pos[i] - pivot);
						prev_ref_nrm[i] = q_carry.xform(prev_ref_nrm[i]);
						vel[i] = q_carry.xform(vel[i]);
					}
					for (TaperedCapsule &cap : capsules) {
						cap.prev_a = pivot + q_carry.xform(cap.prev_a - pivot);
						cap.prev_b = pivot + q_carry.xform(cap.prev_b - pivot);
					}
					frame_prev_spine = pivot + q_carry.xform(frame_prev_spine - pivot);
					if (pel_ang > 0.32f) {
						float vel_damp = (pel_ang > 0.55f) ? 0.25f : 0.45f;
						const PackedFloat32Array &inv_m = step->inv_masses;
						for (int i = 0; i < np; i++) {
							if (inv_m[i] > 0.0f) {
								vel[i] *= vel_damp;
							}
						}
					}
				}
			}
			prev_pelvis_basis = curr_pel_b;

			if (pelvis_pos_initialized && params.max_pelvis_shift_per_frame > 0.0f) {
				Vector3 p_delta = pelvis_pos - prev_pelvis_pos;
				float p_len = p_delta.length();
				if (p_len > params.max_pelvis_shift_per_frame) {
					Vector3 carry = p_delta * (1.0f - params.max_pelvis_shift_per_frame / p_len);
					for (int i = 0; i < np; i++) {
						pos[i] += carry;
						prev_ref_pos[i] += carry;
					}
					for (TaperedCapsule &cap : capsules) {
						cap.prev_a += carry;
						cap.prev_b += carry;
					}
					frame_prev_pelvis += carry;
					frame_prev_spine += carry;
					if (p_len > 0.10f) {
						const PackedFloat32Array &inv_m = step->inv_masses;
						for (int i = 0; i < np; i++) {
							if (inv_m[i] > 0.0f) {
								vel[i] *= 0.25f;
							}
						}
					}
				}
			}
			prev_pelvis_pos = pelvis_pos;
			pelvis_pos_initialized = true;
			if (step->has_spine) {
				prev_spine_pos = step->spine_pos;
				spine_pos_initialized = true;
			}
		}

		// Exponential two-stage low-pass filtering on skeleton linear/angular motion
		// prevents jitter from discrete sim-tick snapshot interpolation.
		float v_alpha = 1.0f - Math::exp(-dt * 12.0f);
		float a_alpha = 1.0f - Math::exp(-dt * 8.0f);

		Vector3 raw_v = (curr_skel_global.origin - prev_skel_global.origin) / dt;
		Vector3 next_v = filtered_v_skel_world.lerp(raw_v, v_alpha);
		Vector3 raw_a = (next_v - filtered_v_skel_world) / dt;
		filtered_v_skel_world = next_v;
		filtered_a_skel_world = filtered_a_skel_world.lerp(raw_a, a_alpha);

		Vector3 a_clamped = filtered_a_skel_world;
		float a_len = a_clamped.length();
		if (a_len > params.max_linear_acceleration && a_len > 1e-6f) {
			a_clamped *= (params.max_linear_acceleration / a_len);
		}
		inertia_lin_accel = curr_basis_inv.xform(a_clamped) * (-params.linear_inertia);

		// Rotational inertia: compute local angular velocity/acceleration (low-pass filtered) and rotate previous velocities.
		if (params.angular_inertia > 0.0f) {
			Basis prev_b = prev_skel_global.basis.orthonormalized();
			Basis curr_b = curr_skel_global.basis.orthonormalized();
			Basis delta_b = prev_b.transposed() * curr_b;
			Quaternion q_delta = delta_b.get_rotation_quaternion().normalized();
			if (q_delta.w < 0.0f) {
				q_delta = -q_delta;
			}
			Vector3 raw_omega;
			float angle = q_delta.get_angle();
			if (angle > 1e-6f) {
				Vector3 axis = q_delta.get_axis();
				float max_angle = params.max_angular_velocity * dt;
				if (angle > max_angle) {
					angle = max_angle;
					q_delta = Quaternion(axis, angle);
				}
				raw_omega = axis * (angle / dt);
				Quaternion q_vel_rot = Quaternion().slerp(q_delta.inverse(), CLAMP(params.angular_inertia, 0.0f, 1.0f));
				const PackedFloat32Array &inv_m = step->inv_masses;
				for (int i = 0; i < np; i++) {
					if (inv_m[i] > 0.0f) {
						vel[i] = q_vel_rot.xform(vel[i]);
					}
				}
			}
			Vector3 next_omega = filtered_omega_local.lerp(raw_omega, v_alpha);
			Vector3 raw_alpha = (next_omega - filtered_omega_local) / dt;
			filtered_omega_local = next_omega;
			filtered_alpha_local = filtered_alpha_local.lerp(raw_alpha, a_alpha);

			omega_local = filtered_omega_local;
			alpha_local = filtered_alpha_local;
			float alpha_len = alpha_local.length();
			if (alpha_len > 40.0f && alpha_len > 1e-6f) {
				alpha_local *= (40.0f / alpha_len);
			}
		}

		prev_skel_global = curr_skel_global;
	}

	// Local-space gravity and ambient air velocity (uses filtered skeleton velocity).
	Vector3 gravity_local = curr_basis_inv.xform(params.gravity);
	Vector3 v_air_local = curr_basis_inv.xform(params.wind_velocity - filtered_v_skel_world);

	Vector2 seat_center_xz(pelvis_pos.x, pelvis_pos.z);

	Vector3 back_nrm = params.backrest_normal.length_squared() > 1e-8f ? params.backrest_normal.normalized() : Vector3(0.0f, 1.0f, 0.0f);

	const PackedFloat32Array &inv_masses = step->inv_masses;
	const PackedFloat32Array &max_dists = step->max_distances;
	const PackedFloat32Array &backstops = step->backstop_distances;
	const PackedInt32Array &layers = step->particle_layers;
	const PackedFloat32Array &radii = step->particle_radii;
	const PackedInt32Array &tris = step->proxy_triangles;

	const PackedInt32Array &stretch_idx = step->stretch_indices;
	const PackedFloat32Array &stretch_len = step->stretch_rest_lengths;
	const PackedFloat32Array &stretch_comp = step->stretch_compliances;

	const PackedInt32Array &bend_idx = step->bend_indices;
	const PackedFloat32Array &bend_ang = step->bend_rest_angles;
	const PackedFloat32Array &bend_comp = step->bend_compliances;

	const PackedInt32Array &teth_p = step->tether_particle_indices;
	const PackedInt32Array &teth_a = step->tether_anchor_indices;
	const PackedFloat32Array &teth_len = step->tether_max_lengths;

	const PackedFloat32Array &l_drag = step->layer_drag;
	const PackedFloat32Array &l_lift = step->layer_lift;
	const PackedFloat32Array &l_damp = step->layer_damping;
	const PackedFloat32Array &l_grav = step->layer_gravity_scale;
	const PackedFloat32Array &l_fric = step->layer_friction;
	const PackedFloat32Array &l_sep = step->layer_separation_margin;

	int nt = tris.size() / 3;
	int ns = MIN((int)stretch_len.size(), (int)stretch_idx.size() / 2);
	int nb = MIN((int)bend_ang.size(), (int)bend_idx.size() / 4);
	int nteth = MIN((int)teth_p.size(), MIN((int)teth_a.size(), (int)teth_len.size()));
	int ncaps = capsules.size();
	int n_inner_tris = inner_layer_tris.size();

	if ((int)lambda_stretch.size() != ns) {
		lambda_stretch.resize(ns);
	}

	const int32_t *layers_ptr = layers.ptr();
	const float *radii_ptr = radii.ptr();
	const float *max_dists_ptr = max_dists.ptr();
	const float *backstops_ptr = backstops.ptr();
	const int32_t *tris_ptr = tris.ptr();
	const int32_t *stretch_idx_ptr = stretch_idx.ptr();
	const float *stretch_len_ptr = stretch_len.ptr();
	const float *stretch_comp_ptr = stretch_comp.ptr();
	int stretch_comp_sz = stretch_comp.size();
	const int32_t *bend_idx_ptr = bend_idx.ptr();
	const float *bend_ang_ptr = bend_ang.ptr();
	const float *bend_comp_ptr = bend_comp.ptr();
	int bend_comp_sz = bend_comp.size();
	const int32_t *teth_p_ptr = teth_p.ptr();
	const int32_t *teth_a_ptr = teth_a.ptr();
	const float *teth_len_ptr = teth_len.ptr();
	const float *inv_masses_ptr = inv_masses.ptr();

	const float *l_drag_ptr = l_drag.ptr();
	const int l_drag_sz = l_drag.size();
	const float *l_lift_ptr = l_lift.ptr();
	const int l_lift_sz = l_lift.size();
	const float *l_damp_ptr = l_damp.ptr();
	const int l_damp_sz = l_damp.size();
	const float *l_grav_ptr = l_grav.ptr();
	const int l_grav_sz = l_grav.size();
	const float *l_fric_ptr = l_fric.ptr();
	const int l_fric_sz = l_fric.size();

	auto layer_val = [](const float *p_ptr, int p_sz, int p_layer, float p_default) -> float {
		if (p_sz <= 0) {
			return p_default;
		}
		int idx = CLAMP(p_layer, 0, p_sz - 1);
		return p_ptr[idx];
	};

	bool has_layers = (layers.size() == np);
	bool has_radii = (radii.size() == np);
	bool has_max_d = (max_dists.size() == np);
	bool has_back = (backstops.size() == np);
	bool do_layer_col = params.layer_collision_enabled && max_layer > 0 && n_inner_tris > 0;

	// Hoist constant collision bounds outside the substep loop.
	float max_r = 0.0f;
	if (has_radii) {
		for (int i = 0; i < np; i++) {
			if (radii_ptr[i] > max_r) {
				max_r = radii_ptr[i];
			}
		}
	}
	float max_sep_margin = params.collision_margin;
	for (int l = 0; l < l_sep.size(); l++) {
		if (l_sep[l] > max_sep_margin) {
			max_sep_margin = l_sep[l];
		}
	}
	const float layer_pad = MAX(params.layer_capture_depth, max_sep_margin) + 0.004f;
	const Vector3 layer_pad_vec(layer_pad, layer_pad, layer_pad);

	// Precompute per-layer aero/damping/gravity tables once per frame (eliminates ~6,000 expf calls/frame).
	float layer_drag_arr[8];
	float layer_lift_arr[8];
	float layer_damp_exp[8];
	float layer_grav_arr[8];
	for (int L = 0; L < 8; L++) {
		layer_drag_arr[L] = layer_val(l_drag_ptr, l_drag_sz, L, 0.4f);
		layer_lift_arr[L] = layer_val(l_lift_ptr, l_lift_sz, L, 0.1f);
		float damp = layer_val(l_damp_ptr, l_damp_sz, L, 1.5f);
		layer_damp_exp[L] = Math::exp(-MAX(0.0f, damp) * h);
		layer_grav_arr[L] = layer_val(l_grav_ptr, l_grav_sz, L, 1.0f);
	}

	Vector3 *pos_ptr = pos.ptr();
	Vector3 *pred_ptr = pred.ptr();
	Vector3 *vel_ptr = vel.ptr();
	Vector3 *prev_ref_pos_ptr = prev_ref_pos.ptr();
	Vector3 *curr_ref_pos_ptr = curr_ref_pos.ptr();
	Vector3 *sub_ref_pos_ptr = sub_ref_pos.ptr();
	Vector3 *prev_ref_nrm_ptr = prev_ref_nrm.ptr();
	Vector3 *curr_ref_nrm_ptr = curr_ref_nrm.ptr();
	Vector3 *sub_ref_nrm_ptr = sub_ref_nrm.ptr();
	Vector3 *aero_ptr = aero_forces.ptr();
	const float *tri_sign_ptr = tri_sign.ptr();
	const int *tri_layer_ptr = tri_layer.ptr();
	const int *inner_tris_ptr = inner_layer_tris.ptr();
	TriAABB *tri_aabbs_ptr = tri_aabbs.ptr();
	const float *vert_area_ptr = vertex_area.ptr();
	const float *eff_sep_ptr = effective_layer_sep.ptr();
	float *lambda_s_ptr = lambda_stretch.ptr();

	const float max_rel_wind_speed = 12.0f;
	const float max_aero_accel = 40.0f;
	const float max_particle_speed = 18.0f;
	bool has_rot_inertia = params.angular_inertia > 0.0f && (omega_local.length_squared() > 1e-8f || alpha_local.length_squared() > 1e-8f);

	const bool do_anti_flip = (params.max_anchor_lift >= 0.0f) && has_pelvis && step->has_spine;
	const int n_teth_below = (int)tether_below_anchor.size();
	const uint8_t *tether_below_ptr = tether_below_anchor.ptr();
	const float *tether_rest_drop_ptr = tether_rest_drop.ptr();

	for (int s = 0; s < actual_substeps; s++) {
		float alpha = (float)(s + 1) / (float)actual_substeps;
		Vector3 sub_pel = frame_prev_pelvis.lerp(pelvis_pos, alpha);
		Vector3 sub_sp = frame_prev_spine.lerp(step->spine_pos, alpha);
		Vector3 torso_vec = sub_sp - sub_pel;
		float torso_len_sq = torso_vec.length_squared();
		Vector3 sub_torso_up = (torso_len_sq > 1e-8f) ? (torso_vec * (1.0f / Math::sqrt(torso_len_sq))) : Vector3(0.0f, 1.0f, 0.0f);

		// 1. Interpolate pin targets and normals.
		for (int i = 0; i < np; i++) {
			sub_ref_pos_ptr[i] = prev_ref_pos_ptr[i].lerp(curr_ref_pos_ptr[i], alpha);
			Vector3 rn = prev_ref_nrm_ptr[i].lerp(curr_ref_nrm_ptr[i], alpha);
			float rn_len = rn.length();
			sub_ref_nrm_ptr[i] = (rn_len > 1e-6f) ? (rn / rn_len) : curr_ref_nrm_ptr[i];
			aero_ptr[i] = Vector3();
		}

		// 2. Per-triangle aerodynamics (drag + lift).
		if (params.air_density > 0.0f && nt > 0) {
			for (int t = 0; t < nt; t++) {
				int i0 = tris_ptr[t * 3 + 0];
				int i1 = tris_ptr[t * 3 + 1];
				int i2 = tris_ptr[t * 3 + 2];
				if (i0 < 0 || i0 >= np || i1 < 0 || i1 >= np || i2 < 0 || i2 >= np) {
					continue;
				}
				int L = tri_layer_ptr[t];
				float drag_c = (L >= 0 && L < 8) ? layer_drag_arr[L] : layer_val(l_drag_ptr, l_drag_sz, L, 0.4f);
				float lift_c = (L >= 0 && L < 8) ? layer_lift_arr[L] : layer_val(l_lift_ptr, l_lift_sz, L, 0.1f);
				if (drag_c <= 0.0f && lift_c <= 0.0f) {
					continue;
				}
				Vector3 v_tri = (vel_ptr[i0] + vel_ptr[i1] + vel_ptr[i2]) * (1.0f / 3.0f);
				Vector3 v_rel = v_air_local - v_tri;
				float speed_sq = v_rel.length_squared();
				if (speed_sq < 1e-8f) {
					continue;
				}
				if (speed_sq > max_rel_wind_speed * max_rel_wind_speed) {
					v_rel *= (max_rel_wind_speed / Math::sqrt(speed_sq));
				}
				Vector3 cross_vec = (pos_ptr[i1] - pos_ptr[i0]).cross(pos_ptr[i2] - pos_ptr[i0]) * tri_sign_ptr[t];
				float cross_len = cross_vec.length();
				if (cross_len < 1e-8f) {
					continue;
				}
				float area = 0.5f * cross_len;
				Vector3 n = cross_vec / cross_len;
				float vn_scalar = v_rel.dot(n);
				Vector3 v_n = n * vn_scalar;
				Vector3 v_t = v_rel - v_n;

				float q_area = 0.5f * params.air_density * area;
				Vector3 f_drag = v_n * (q_area * drag_c * (Math::abs(vn_scalar) + 0.35f));
				Vector3 f_lift = v_t * (q_area * lift_c * vn_scalar);
				Vector3 f_share = (f_drag + f_lift) * (1.0f / 3.0f);
				aero_ptr[i0] += f_share;
				aero_ptr[i1] += f_share;
				aero_ptr[i2] += f_share;
			}
		}

		// 3. Predict positions.
		Vector3 g_cloth = gravity_local;
		if (do_anti_flip) {
			float g_up = gravity_local.dot(sub_torso_up);
			if (g_up > -6.0f) {
				// Horizontal or upside-down acrobatics (e.g. DODGE roll):
				// Never let gravity pull the skirt upward along the torso onto the chest/head;
				// preserve a gentle downward drape bias along -sub_torso_up.
				g_cloth += sub_torso_up * (-6.0f - g_up);
			}
		}
		for (int i = 0; i < np; i++) {
			float w = inv_masses_ptr[i];
			if (w <= 0.0f) {
				pred_ptr[i] = sub_ref_pos_ptr[i];
				continue;
			}
			int L = has_layers ? layers_ptr[i] : 0;
			float damp_exp = (L >= 0 && L < 8) ? layer_damp_exp[L] : Math::exp(-MAX(0.0f, layer_val(l_damp_ptr, l_damp_sz, L, 1.5f)) * h);
			float g_scale = (L >= 0 && L < 8) ? layer_grav_arr[L] : layer_val(l_grav_ptr, l_grav_sz, L, 1.0f);

			float phys_mass = MAX(vert_area_ptr[i] * params.fabric_areal_density, 1e-5f);
			Vector3 a_aero = aero_ptr[i] / phys_mass;
			float a_aero_len_sq = a_aero.length_squared();
			if (a_aero_len_sq > max_aero_accel * max_aero_accel) {
				a_aero *= (max_aero_accel / Math::sqrt(a_aero_len_sq));
			}

			Vector3 a_rot;
			if (has_rot_inertia) {
				Vector3 r = pos_ptr[i] - pelvis_pos;
				a_rot = (-omega_local.cross(omega_local.cross(r)) - alpha_local.cross(r)) * params.angular_inertia;
				float a_rot_len_sq = a_rot.length_squared();
				if (a_rot_len_sq > params.max_linear_acceleration * params.max_linear_acceleration) {
					a_rot *= (params.max_linear_acceleration / Math::sqrt(a_rot_len_sq));
				}
			}

			Vector3 accel = g_cloth * g_scale + inertia_lin_accel + a_rot + a_aero;
			Vector3 v = (vel_ptr[i] + accel * h) * damp_exp;
			pred_ptr[i] = pos_ptr[i] + v * h;
		}

		// Zero stretch Lagrange multipliers for this substep.
		if (ns > 0) {
			memset(lambda_s_ptr, 0, sizeof(float) * (size_t)ns);
		}

		int iters = MAX(1, params.constraint_iterations);
		bool has_caps_or_planes = (ncaps > 0) || params.floor_enabled || params.seat_enabled || params.backrest_enabled;
		bool any_col_substep = has_caps_or_planes || do_layer_col;
		if (any_col_substep) {
			if ((int)pre_col_pred.size() != np) {
				pre_col_pred.resize(np);
			}
			if ((int)col_disp_accum.size() != np) {
				col_disp_accum.resize(np);
			}
			if ((int)col_v_allow.size() != np) {
				col_v_allow.resize(np);
			}
			memset(col_disp_accum.ptr(), 0, sizeof(Vector3) * (size_t)np);
			memset(col_v_allow.ptr(), 0, sizeof(float) * (size_t)np);
		}
		Vector3 *pre_col_ptr = pre_col_pred.ptr();
		Vector3 *col_disp_accum_ptr = col_disp_accum.ptr();
		float *col_v_allow_ptr = col_v_allow.ptr();

		for (int it = 0; it < iters; it++) {
			// 4a. Stretch XPBD constraints.
			for (int c = 0; c < ns; c++) {
				int i = stretch_idx_ptr[c * 2 + 0];
				int j = stretch_idx_ptr[c * 2 + 1];
				if (i < 0 || i >= np || j < 0 || j >= np) {
					continue;
				}
				float wi = inv_masses_ptr[i];
				float wj = inv_masses_ptr[j];
				float w_sum = wi + wj;
				if (w_sum <= 0.0f) {
					continue;
				}
				Vector3 d = pred_ptr[j] - pred_ptr[i];
				float len_sq = d.length_squared();
				if (len_sq < 1e-12f) {
					continue;
				}
				float inv_len = 1.0f / Math::sqrt(len_sq);
				float len = len_sq * inv_len;
				float C = len - stretch_len_ptr[c];
				float comp = (c < stretch_comp_sz) ? MAX(0.0f, stretch_comp_ptr[c]) : 0.0f;
				float alpha_tilde = comp * inv_h2;
				float denom = w_sum + alpha_tilde;
				if (denom < 1e-12f) {
					continue;
				}
				float dlambda = (-C - alpha_tilde * lambda_s_ptr[c]) / denom;
				lambda_s_ptr[c] += dlambda;
				Vector3 grad = d * inv_len;
				if (wi > 0.0f) {
					pred_ptr[i] -= grad * (wi * dlambda);
				}
				if (wj > 0.0f) {
					pred_ptr[j] += grad * (wj * dlambda);
				}
			}

			// 4b. Isometric Dihedral Bending XPBD (signed angle phi vs phi_0), once per substep.
			if (it == 0) {
				const float gamma = CLAMP(params.bend_damping, 0.0f, 1.0f);
				for (int c = 0; c < nb; c++) {
					int i0 = bend_idx_ptr[c * 4 + 0];
					int i1 = bend_idx_ptr[c * 4 + 1];
					int i2 = bend_idx_ptr[c * 4 + 2];
					int i3 = bend_idx_ptr[c * 4 + 3];
					if (i0 < 0 || i0 >= np || i1 < 0 || i1 >= np || i2 < 0 || i2 >= np || i3 < 0 || i3 >= np) {
						continue;
					}
					float w0 = inv_masses_ptr[i0];
					float w1 = inv_masses_ptr[i1];
					float w2 = inv_masses_ptr[i2];
					float w3 = inv_masses_ptr[i3];
					if (w0 + w1 + w2 + w3 <= 0.0f) {
						continue;
					}

					const Vector3 &p0 = pred_ptr[i0];
					const Vector3 &p1 = pred_ptr[i1];
					const Vector3 &p2 = pred_ptr[i2];
					const Vector3 &p3 = pred_ptr[i3];

					Vector3 e = p1 - p0;
					float e_len_sq = e.length_squared();
					if (e_len_sq < 1e-12f) {
						continue;
					}
					float inv_e = 1.0f / Math::sqrt(e_len_sq);
					float e_len = e_len_sq * inv_e;
					Vector3 e_hat = e * inv_e;

					Vector3 c1 = e.cross(p2 - p0);
					Vector3 c2 = (p3 - p0).cross(e);
					float c1_len_sq = c1.length_squared();
					float c2_len_sq = c2.length_squared();
					if (c1_len_sq < 1e-12f || c2_len_sq < 1e-12f) {
						continue;
					}
					float inv_c1 = 1.0f / Math::sqrt(c1_len_sq);
					float inv_c2 = 1.0f / Math::sqrt(c2_len_sq);

					Vector3 n1 = c1 * inv_c1;
					Vector3 n2 = c2 * inv_c2;
					float cos_phi = CLAMP(n1.dot(n2), -1.0f, 1.0f);
					float sin_phi = n1.cross(n2).dot(e_hat);
					float phi = _xpbd_fast_atan2(sin_phi, cos_phi);
					float C = _xpbd_wrap_angle(phi - bend_ang_ptr[c]);

					// Exact Bridson / Macklin signed dihedral gradients.
					Vector3 g2 = n1 * (-e_len * inv_c1);
					Vector3 g3 = n2 * (-e_len * inv_c2);
					Vector3 g0 = n1 * ((p1 - p2).dot(e_hat) * inv_c1) + n2 * ((p1 - p3).dot(e_hat) * inv_c2);
					Vector3 g1 = n1 * ((p2 - p0).dot(e_hat) * inv_c1) + n2 * ((p3 - p0).dot(e_hat) * inv_c2);

					float comp = (c < bend_comp_sz) ? MAX(0.0f, bend_comp_ptr[c]) : 0.0f;
					float alpha_tilde = comp * inv_h2;
					float w_grad_sum = w0 * g0.length_squared() + w1 * g1.length_squared() + w2 * g2.length_squared() + w3 * g3.length_squared();
					float c_dot_h = 0.0f;
					if (gamma > 0.0f) {
						c_dot_h = g0.dot(p0 - pos_ptr[i0]) + g1.dot(p1 - pos_ptr[i1]) + g2.dot(p2 - pos_ptr[i2]) + g3.dot(p3 - pos_ptr[i3]);
					}
					float denom = (1.0f + gamma) * w_grad_sum + alpha_tilde;
					if (denom < 1e-12f) {
						continue;
					}

					float dlambda = (-C - gamma * c_dot_h) / denom;

					if (w0 > 0.0f) {
						pred_ptr[i0] += g0 * (w0 * dlambda);
					}
					if (w1 > 0.0f) {
						pred_ptr[i1] += g1 * (w1 * dlambda);
					}
					if (w2 > 0.0f) {
						pred_ptr[i2] += g2 * (w2 * dlambda);
					}
					if (w3 > 0.0f) {
						pred_ptr[i3] += g3 * (w3 * dlambda);
					}
				}
			}

			// 4c. Tether (LRA) constraints.
			for (int c = 0; c < nteth; c++) {
				int pi = teth_p_ptr[c];
				int ai = teth_a_ptr[c];
				if (pi < 0 || pi >= np || ai < 0 || ai >= np || inv_masses_ptr[pi] <= 0.0f) {
					continue;
				}
				Vector3 d = pred_ptr[pi] - pred_ptr[ai];
				if (do_anti_flip && c < n_teth_below && tether_below_ptr[c]) {
					float allowed_lift = MAX(-0.10f, params.max_anchor_lift - 0.45f * MAX(0.0f, tether_rest_drop_ptr[c] - 0.08f));
					float up_proj = d.dot(sub_torso_up);
					if (up_proj > allowed_lift) {
						pred_ptr[pi] -= sub_torso_up * (up_proj - allowed_lift);
						d = pred_ptr[pi] - pred_ptr[ai];
					}
				}
				float d_len = d.length();
				float max_l = teth_len_ptr[c];
				if (d_len > max_l && d_len > 1e-6f) {
					pred_ptr[pi] = pred_ptr[ai] + d * (max_l / d_len);
				}
			}

			// 4d. Max-distance and backstop constraints.
			if (has_max_d || has_back) {
				for (int i = 0; i < np; i++) {
					if (inv_masses_ptr[i] <= 0.0f) {
						continue;
					}
					if (has_max_d && max_dists_ptr[i] >= 0.0f) {
						Vector3 d = pred_ptr[i] - sub_ref_pos_ptr[i];
						float d_len = d.length();
						if (d_len > max_dists_ptr[i] && d_len > 1e-6f) {
							pred_ptr[i] = sub_ref_pos_ptr[i] + d * (max_dists_ptr[i] / d_len);
						}
					}
					if (has_back && backstops_ptr[i] >= 0.0f) {
						float d_back = (pred_ptr[i] - sub_ref_pos_ptr[i]).dot(sub_ref_nrm_ptr[i]);
						if (d_back < -backstops_ptr[i]) {
							pred_ptr[i] += sub_ref_nrm_ptr[i] * (-backstops_ptr[i] - d_back);
						}
					}
				}
			}

			// Snapshot pre-collision predicted positions (pos_ptr is NOT mutated inside the iteration loop).
			// Run 4g multi-layer separation twice per frame when active (actual_substeps >= 4), once when idle.
			bool run_layer_now = do_layer_col && (it == iters - 1) &&
					(s == actual_substeps - 1 || (actual_substeps >= 4 && s == (actual_substeps / 2) - 1));
			bool has_any_col = has_caps_or_planes || run_layer_now;
			if (has_any_col) {
				memcpy(pre_col_ptr, pred_ptr, sizeof(Vector3) * (size_t)np);
			}

			// 4e. Tapered capsule collisions + Coulomb friction (continuous substep interpolation + AABB reject).
			if (ncaps > 0) {
				float alpha_prev = (float)s / (float)actual_substeps;
				for (int ci = 0; ci < ncaps; ci++) {
					const TaperedCapsule &cap = capsules[ci];
					Vector3 a_sub = cap.prev_a.lerp(cap.curr_a, alpha);
					Vector3 b_sub = cap.prev_b.lerp(cap.curr_b, alpha);
					Vector3 a_prev = cap.prev_a.lerp(cap.curr_a, alpha_prev);
					Vector3 b_prev = cap.prev_b.lerp(cap.curr_b, alpha_prev);
					Vector3 va_sub = a_sub - a_prev;
					Vector3 vb_sub = b_sub - b_prev;

					float cap_pad = MAX(cap.radius_a, cap.radius_b) + max_r + params.collision_margin;
					Vector3 cap_min(MIN(a_sub.x, b_sub.x) - cap_pad, MIN(a_sub.y, b_sub.y) - cap_pad, MIN(a_sub.z, b_sub.z) - cap_pad);
					Vector3 cap_max(MAX(a_sub.x, b_sub.x) + cap_pad, MAX(a_sub.y, b_sub.y) + cap_pad, MAX(a_sub.z, b_sub.z) + cap_pad);

					for (int i = 0; i < np; i++) {
						if (inv_masses_ptr[i] <= 0.0f) {
							continue;
						}
						const Vector3 &pi = pred_ptr[i];
						if (pi.x < cap_min.x || pi.x > cap_max.x ||
								pi.y < cap_min.y || pi.y > cap_max.y ||
								pi.z < cap_min.z || pi.z > cap_max.z) {
							continue;
						}
						float r_p = has_radii ? radii_ptr[i] : 0.0f;
						float sdf = 0.0f;
						Vector3 nrm;
						float t_seg = 0.0f;
						_xpbd_tapered_capsule_query(pi, a_sub, cap.radius_a, b_sub, cap.radius_b, sdf, nrm, t_seg);
						float threshold = r_p + params.collision_margin;
						if (sdf < threshold) {
							float pen = 0.0f;
							bool flipped_side = false;
							if (sdf < 0.0f) {
								float sdf_prev = 0.0f;
								Vector3 nrm_prev;
								float t_prev = 0.0f;
								_xpbd_tapered_capsule_query(pos_ptr[i], a_prev, cap.radius_a, b_prev, cap.radius_b, sdf_prev, nrm_prev, t_prev);
								if (sdf_prev >= -0.012f && nrm.dot(nrm_prev) < 0.0f) {
									// Particle crossed the capsule centerline from outside; keep it on its entry side.
									Vector3 q_axis = a_sub.lerp(b_sub, t_seg);
									float r_axis = Math::lerp(cap.radius_a, cap.radius_b, t_seg);
									Vector3 target_p = q_axis + nrm_prev * (r_axis + threshold);
									nrm = nrm_prev;
									pen = (target_p - pred_ptr[i]).dot(nrm);
									pred_ptr[i] = target_p;
									flipped_side = true;
								}
							}
							if (!flipped_side) {
								pen = threshold - sdf;
								pred_ptr[i] += nrm * pen;
							}

							// Damped & capped normal velocity transfer from moving limbs.
							Vector3 dx_col = va_sub.lerp(vb_sub, t_seg);
							float v_col_out = CLAMP(dx_col.dot(nrm) * inv_h * params.collision_velocity_transfer, 0.0f, params.max_collision_velocity);
							if (v_col_out > col_v_allow_ptr[i]) {
								col_v_allow_ptr[i] = v_col_out;
							}

							// Slick lining tangential friction to prevent stick-slip tearing on fast legs.
							int L = has_layers ? layers_ptr[i] : 0;
							float fric = layer_val(l_fric_ptr, l_fric_sz, L, 0.3f);
							if (fric > 0.0f && pen > 0.0f) {
								Vector3 dx = (pred_ptr[i] - pos_ptr[i]) - dx_col * 0.25f;
								Vector3 dx_t = dx - nrm * dx.dot(nrm);
								float t_len = dx_t.length();
								if (t_len > 1e-6f) {
									float f_scale = MIN(0.45f, fric * pen / t_len);
									pred_ptr[i] -= dx_t * f_scale;
								}
							}
						}
					}
				}
			}

			// 4f. Floor, seat, and backrest plane collisions.
			if (params.floor_enabled || params.seat_enabled || params.backrest_enabled) {
				for (int i = 0; i < np; i++) {
					if (inv_masses_ptr[i] <= 0.0f) {
						continue;
					}
					float r_p = has_radii ? radii_ptr[i] : 0.0f;
					int L = has_layers ? layers_ptr[i] : 0;
					float fric = layer_val(l_fric_ptr, l_fric_sz, L, 0.3f);

					if (params.floor_enabled) {
						float min_y = params.floor_height + r_p;
						if (pred_ptr[i].y < min_y) {
							_apply_plane_collision(pred_ptr[i], pos_ptr[i], Vector3(0.0f, 1.0f, 0.0f), min_y - pred_ptr[i].y, fric);
						}
					}

					if (params.seat_enabled) {
						float min_y = params.seat_height + r_p;
						if (pred_ptr[i].y < min_y && pred_ptr[i].y > params.seat_height - 0.12f) {
							Vector2 xz(pred_ptr[i].x, pred_ptr[i].z);
							if ((xz - seat_center_xz).length() < params.seat_edge_radius) {
								_apply_plane_collision(pred_ptr[i], pos_ptr[i], Vector3(0.0f, 1.0f, 0.0f), min_y - pred_ptr[i].y, fric);
							}
						}
					}

					if (params.backrest_enabled) {
						float d_back = (pred_ptr[i] - params.backrest_point).dot(back_nrm);
						if (d_back < r_p) {
							_apply_plane_collision(pred_ptr[i], pos_ptr[i], back_nrm, r_p - d_back, fric);
						}
					}
				}
			}

			// Post-4f depth-proportional anti-flip barrier (prevents floor/capsule collisions
			// during upside-down rolls from pushing skirt hem particles onto the chest).
			if (do_anti_flip && nteth > 0) {
				for (int c = 0; c < nteth; c++) {
					if (c >= n_teth_below || !tether_below_ptr[c]) {
						continue;
					}
					int pi = teth_p_ptr[c];
					int ai = teth_a_ptr[c];
					if (pi < 0 || pi >= np || ai < 0 || ai >= np || inv_masses_ptr[pi] <= 0.0f) {
						continue;
					}
					float allowed_lift = MAX(-0.10f, params.max_anchor_lift - 0.45f * MAX(0.0f, tether_rest_drop_ptr[c] - 0.08f));
					Vector3 d = pred_ptr[pi] - pred_ptr[ai];
					float up_proj = d.dot(sub_torso_up);
					if (up_proj > allowed_lift) {
						pred_ptr[pi] -= sub_torso_up * (up_proj - allowed_lift);
						if (params.floor_enabled) {
							float min_y = params.floor_height + (has_radii ? radii_ptr[pi] : 0.0f);
							if (pred_ptr[pi].y < min_y) {
								pred_ptr[pi].y = min_y;
								Vector3 rad = pred_ptr[pi] - sub_pel;
								rad.y = 0.0f;
								float r_sq = rad.length_squared();
								if (r_sq > 1e-8f && r_sq < 0.16f * 0.16f) {
									pred_ptr[pi] = Vector3(sub_pel.x, min_y, sub_pel.z) + rad * (0.16f / Math::sqrt(r_sq));
								}
							}
						}
						Vector3 d2 = pred_ptr[pi] - pred_ptr[ai];
						float d2_len = d2.length();
						float max_l = teth_len_ptr[c];
						if (d2_len > max_l && d2_len > 1e-6f) {
							pred_ptr[pi] = pred_ptr[ai] + d2 * (max_l / d2_len);
						}
					}
				}
			}

			// 4g. Multi-layer one-way separation (final iteration only, with smooth normals).
			if (run_layer_now) {
				if ((int)proxy_normals.size() != np) {
					proxy_normals.resize(np);
				}
				Vector3 *inner_pn_ptr = proxy_normals.ptr();
				memset(inner_pn_ptr, 0, sizeof(Vector3) * (size_t)np);

				XPBDLayerGrid &grid = step->layer_grid;
				grid.begin(pred_ptr, np, n_inner_tris);

				for (int k = 0; k < n_inner_tris; k++) {
					int t = inner_tris_ptr[k];
					int i0 = tris_ptr[t * 3 + 0];
					int i1 = tris_ptr[t * 3 + 1];
					int i2 = tris_ptr[t * 3 + 2];
					const Vector3 &a = pred_ptr[i0];
					const Vector3 &b = pred_ptr[i1];
					const Vector3 &c = pred_ptr[i2];
					Vector3 mn(MIN(a.x, MIN(b.x, c.x)), MIN(a.y, MIN(b.y, c.y)), MIN(a.z, MIN(b.z, c.z)));
					Vector3 mx(MAX(a.x, MAX(b.x, c.x)), MAX(a.y, MAX(b.y, c.y)), MAX(a.z, MAX(b.z, c.z)));
					TriAABB &box = tri_aabbs_ptr[k];
					box.min_v = mn - layer_pad_vec;
					box.max_v = mx + layer_pad_vec;
					box.tri_index = t;
					box.layer = tri_layer_ptr[t];
					Vector3 fn = (b - a).cross(c - a) * tri_sign_ptr[t];
					float fn_len = fn.length();
					if (fn_len <= 1e-8f) {
						box.normal = Vector3();
						continue;
					}
					box.normal = fn / fn_len;
					// Accumulate area-weighted smooth normals for inner-layer vertices.
					inner_pn_ptr[i0] += fn;
					inner_pn_ptr[i1] += fn;
					inner_pn_ptr[i2] += fn;

					grid.insert(k, box.min_v, box.max_v, box.layer);
				}
				grid.finish();

				for (int i = 0; i < np; i++) {
					if ((has_layers ? layers_ptr[i] : 0) >= max_layer) {
						continue;
					}
					float len_sq = inner_pn_ptr[i].length_squared();
					if (len_sq > 1e-16f) {
						inner_pn_ptr[i] *= (1.0f / Math::sqrt(len_sq));
					}
				}

				const float edge_tol_sq = 0.004f * 0.004f;

				for (int i = 0; i < np; i++) {
					if (inv_masses_ptr[i] <= 0.0f) {
						continue;
					}
					int p_layer = has_layers ? layers_ptr[i] : 0;
					if (p_layer <= 0) {
						continue;
					}
					float sep_m = eff_sep_ptr[i];
					const Vector3 &p = pred_ptr[i];

					bool found = false;
					float best_abs_d = 1e9f;
					float best_pen = 0.0f;
					Vector3 best_nrm;
					float best_v_inner_out = 0.0f;

					auto test_inner_tri = [&](int k) {
						const TriAABB &box = tri_aabbs_ptr[k];
						if (box.layer >= p_layer) {
							return;
						}
						if (p.x < box.min_v.x || p.x > box.max_v.x ||
								p.y < box.min_v.y || p.y > box.max_v.y ||
								p.z < box.min_v.z || p.z > box.max_v.z) {
							return;
						}
						int t = box.tri_index;
						int ti0 = tris_ptr[t * 3 + 0];
						const Vector3 &a = pred_ptr[ti0];
						// Exact signed plane distance is identical to (p - q).dot(normal) and rejects ~80% of candidates cheaply.
						float d_plane = (p - a).dot(box.normal);
						if (d_plane <= -params.layer_capture_depth || d_plane >= sep_m || Math::abs(d_plane) >= best_abs_d) {
							return;
						}
						int ti1 = tris_ptr[t * 3 + 1];
						int ti2 = tris_ptr[t * 3 + 2];
						const Vector3 &b = pred_ptr[ti1];
						const Vector3 &c = pred_ptr[ti2];
						Vector3 bary;
						Vector3 q = _xpbd_closest_point_on_triangle(p, a, b, c, bary);

						Vector3 diff = p - q;
						float edge_dist_sq = (diff - box.normal * d_plane).length_squared();
						if (edge_dist_sq > edge_tol_sq) {
							return;
						}
						float abs_d = Math::abs(d_plane);
						if (!found || abs_d < best_abs_d) {
							found = true;
							best_abs_d = abs_d;
							best_pen = sep_m - d_plane;
							Vector3 n_smooth = inner_pn_ptr[ti0] * bary.x + inner_pn_ptr[ti1] * bary.y + inner_pn_ptr[ti2] * bary.z;
							float ns_len_sq = n_smooth.length_squared();
							best_nrm = (ns_len_sq > 1e-10f) ? (n_smooth * (1.0f / Math::sqrt(ns_len_sq))) : box.normal;
							Vector3 v_inner = vel_ptr[ti0] * bary.x + vel_ptr[ti1] * bary.y + vel_ptr[ti2] * bary.z;
							best_v_inner_out = CLAMP(v_inner.dot(best_nrm) * 0.5f, 0.0f, params.max_collision_velocity);
						}
					};

					grid.query(p, p_layer, test_inner_tri);

					if (found && best_pen > 0.0f) {
						pred_ptr[i] += best_nrm * (0.65f * best_pen);
						if (best_v_inner_out > col_v_allow_ptr[i]) {
							col_v_allow_ptr[i] = best_v_inner_out;
						}
					}
				}
			}

			// Accumulate collision displacements without mutating pos_ptr inside the iteration loop.
			if (has_any_col) {
				for (int i = 0; i < np; i++) {
					if (inv_masses_ptr[i] > 0.0f) {
						col_disp_accum_ptr[i] += pred_ptr[i] - pre_col_ptr[i];
					}
				}
			}
		}

		// Cap outward normal velocity imparted by hard collision depenetration ONCE per substep.
		if (any_col_substep) {
			for (int i = 0; i < np; i++) {
				if (inv_masses_ptr[i] <= 0.0f) {
					continue;
				}
				Vector3 d_col = col_disp_accum_ptr[i];
				float d_col_len = d_col.length();
				if (d_col_len > 1e-6f) {
					Vector3 n_col = d_col / d_col_len;
					float v_out = (pred_ptr[i] - pos_ptr[i]).dot(n_col) * inv_h;
					float v_allow = col_v_allow_ptr[i];
					if (v_out > v_allow) {
						pos_ptr[i] += n_col * ((v_out - v_allow) * h);
					}
				}
			}
		}

		// 5. Update velocities & positions.
		for (int i = 0; i < np; i++) {
			if (inv_masses_ptr[i] <= 0.0f) {
				pos_ptr[i] = pred_ptr[i];
				vel_ptr[i] = Vector3();
			} else {
				Vector3 v = (pred_ptr[i] - pos_ptr[i]) * inv_h;
				float v_len = v.length();
				if (v_len > max_particle_speed && v_len > 1e-6f) {
					v *= (max_particle_speed / v_len);
				}
				vel_ptr[i] = v;
				pos_ptr[i] = pred_ptr[i];
			}
		}

		// 5b. Full-3D momentum-conserving Laplacian neighbor viscosity (kills both longitudinal and
		// transverse high-frequency jitter while keeping waist hinges free to swing).
		if ((params.edge_damping > 0.0f || params.neighbor_damping > 0.0f) && ns > 0) {
			float damp_l = params.edge_damping > 0.0f ? MIN(0.35f, 1.0f - Math::exp(-params.edge_damping * h)) : 0.0f;
			float damp_t = params.neighbor_damping > 0.0f ? MIN(0.25f, 1.0f - Math::exp(-params.neighbor_damping * h)) : 0.0f;
			for (int c = 0; c < ns; c++) {
				int i = stretch_idx_ptr[c * 2 + 0];
				int j = stretch_idx_ptr[c * 2 + 1];
				if (i < 0 || i >= np || j < 0 || j >= np) {
					continue;
				}
				float wi = inv_masses_ptr[i];
				float wj = inv_masses_ptr[j];
				float w_sum = wi + wj;
				if (w_sum <= 0.0f) {
					continue;
				}
				Vector3 d = pos_ptr[j] - pos_ptr[i];
				float len_sq = d.length_squared();
				if (len_sq < 1e-12f) {
					continue;
				}
				Vector3 dir = d * (1.0f / Math::sqrt(len_sq));
				Vector3 dv = vel_ptr[j] - vel_ptr[i];
				Vector3 dv_long = dir * dv.dot(dir);
				Vector3 imp_vec;
				if (wi > 0.0f && wj > 0.0f) {
					Vector3 dv_trans = dv - dv_long;
					imp_vec = (dv_long * damp_l + dv_trans * damp_t) / w_sum;
				} else {
					imp_vec = dv_long * (damp_l / w_sum);
				}
				if (wi > 0.0f) {
					vel_ptr[i] += imp_vec * wi;
				}
				if (wj > 0.0f) {
					vel_ptr[j] -= imp_vec * wj;
				}
			}
		}
	}

	// Store reference pose & capsule endpoints for next frame.
	memcpy(prev_ref_pos_ptr, curr_ref_pos_ptr, sizeof(Vector3) * (size_t)np);
	memcpy(prev_ref_nrm_ptr, curr_ref_nrm_ptr, sizeof(Vector3) * (size_t)np);
	for (TaperedCapsule &cap : capsules) {
		cap.prev_a = cap.curr_a;
		cap.prev_b = cap.curr_b;
	}

	_begin_deform();
}

void XPBDClothSimulator3D::_begin_deform() {
	step->batch = XPBDDeformBatch();
	const PackedInt32Array &tris = step->proxy_triangles;
	const PackedInt32Array &bind_tri = step->bind_triangle_indices;
	const PackedVector3Array &bind_bary = step->bind_barycentrics;
	const PackedVector3Array &bind_off = step->bind_local_offsets;
	const PackedVector3Array &bind_nrm_l = step->bind_rest_normal_local;
	const PackedByteArray &bind_rigid = step->bind_is_rigid;

	int np = pos.size();
	int nt = tris.size() / 3;
	int nr = bind_tri.size();
	if (np == 0 || nt == 0 || nr == 0 || (int)tri_sign.size() != nt) {
		return;
	}

	// 1. Reconstruct smooth proxy normals (area-weighted) and cache per-triangle e1 & unit face normal.
	proxy_normals.resize(np);
	tri_e1.resize(nt);
	tri_fn_unit.resize(nt);
	Vector3 *pn_ptr = proxy_normals.ptr();
	Vector3 *tri_e1_ptr = tri_e1.ptr();
	Vector3 *tri_fn_ptr = tri_fn_unit.ptr();
	const Vector3 *pos_ptr = pos.ptr();
	const Vector3 *curr_nrm_ptr = curr_ref_nrm.ptr();
	const int32_t *tris_ptr = tris.ptr();
	const float *tri_sign_ptr = tri_sign.ptr();
	memset(pn_ptr, 0, sizeof(Vector3) * (size_t)np);
	for (int t = 0; t < nt; t++) {
		int i0 = tris_ptr[t * 3 + 0];
		int i1 = tris_ptr[t * 3 + 1];
		int i2 = tris_ptr[t * 3 + 2];
		if (i0 < 0 || i0 >= np || i1 < 0 || i1 >= np || i2 < 0 || i2 >= np) {
			tri_e1_ptr[t] = Vector3();
			tri_fn_ptr[t] = Vector3(0.0f, 1.0f, 0.0f);
			continue;
		}
		Vector3 e1 = pos_ptr[i1] - pos_ptr[i0];
		Vector3 wn = e1.cross(pos_ptr[i2] - pos_ptr[i0]) * tri_sign_ptr[t];
		tri_e1_ptr[t] = e1;
		float wn_len_sq = wn.length_squared();
		tri_fn_ptr[t] = (wn_len_sq > 1e-16f) ? (wn * (1.0f / Math::sqrt(wn_len_sq))) : Vector3(0.0f, 1.0f, 0.0f);
		pn_ptr[i0] += wn;
		pn_ptr[i1] += wn;
		pn_ptr[i2] += wn;
	}

	// Compute cloth AABB over the np proxy particles (expanded by 0.06 m) instead of nr render vertices.
	{
		Vector3 pmin = pos_ptr[0];
		Vector3 pmax = pos_ptr[0];
		for (int i = 1; i < np; i++) {
			const Vector3 &pi = pos_ptr[i];
			pmin.x = MIN(pmin.x, pi.x);
			pmin.y = MIN(pmin.y, pi.y);
			pmin.z = MIN(pmin.z, pi.z);
			pmax.x = MAX(pmax.x, pi.x);
			pmax.y = MAX(pmax.y, pi.y);
			pmax.z = MAX(pmax.z, pi.z);
		}
		const Vector3 pad(0.06f, 0.06f, 0.06f);
		step->cloth_aabb = AABB(pmin - pad, (pmax - pmin) + pad * 2.0f);
	}

	int curr_nrm_sz = curr_ref_nrm.size();
	for (int i = 0; i < np; i++) {
		float len_sq = pn_ptr[i].length_squared();
		if (len_sq > 1e-16f) {
			pn_ptr[i] *= (1.0f / Math::sqrt(len_sq));
		} else {
			pn_ptr[i] = (i < curr_nrm_sz) ? curr_nrm_ptr[i] : Vector3(0.0f, 1.0f, 0.0f);
		}
	}

	// 2. Deform render vertices & write vertex buffer.
	bool can_write_rs = mesh_rid.is_valid() && vertex_buffer.size() > 0 && vertex_stride >= 12;
	Vector3 *def_ptr = nullptr;
	if (!can_write_rs) {
		if ((int)deformed_vertices.size() != nr) {
			deformed_vertices.resize(nr);
		}
		def_ptr = deformed_vertices.ptrw();
	}
	uint8_t *vw = can_write_rs ? vertex_buffer.ptrw() : nullptr;
	uint32_t buf_size = can_write_rs ? (uint32_t)vertex_buffer.size() : 0;

	XPBDDeformBatch &batch = step->batch;
	batch.pos_ptr = pos_ptr;
	batch.pn_ptr = pn_ptr;
	batch.tri_e1_ptr = tri_e1_ptr;
	batch.tri_fn_ptr = tri_fn_ptr;
	batch.tris_ptr = tris_ptr;
	batch.bind_tri_ptr = bind_tri.ptr();
	batch.bind_bary_ptr = bind_bary.ptr();
	batch.bind_off_ptr = bind_off.ptr();
	batch.bind_nl_ptr = bind_nrm_l.ptr();
	batch.bind_rig_ptr = bind_rigid.ptr();
	batch.def_ptr = def_ptr;
	batch.vw = vw;
	batch.buf_size = buf_size;
	batch.vertex_stride = vertex_stride;
	batch.normal_stride = normal_stride;
	batch.offset_vertices = offset_vertices;
	batch.offset_normal = offset_normal;
	batch.offset_tangent = offset_tangent;
	batch.np = np;
	batch.nt = nt;
	batch.nr = nr;
	batch.chunk_size = 1024;
	batch.has_bary = (bind_bary.size() == nr);
	batch.has_off = (bind_off.size() == nr);
	batch.has_nl = (bind_nrm_l.size() == nr);
	batch.has_rig = (bind_rigid.size() == nr);
	batch.has_normal = has_normal;
	batch.has_tangent = has_tangent;

	WorkerThreadPool *pool = WorkerThreadPool::get_singleton();
	if (nr >= 4096 && pool && pool->get_thread_count() > 1 && step->parallel_deform) {
		const int chunks = (nr + batch.chunk_size - 1) / batch.chunk_size;
		const int tasks = MIN(chunks, pool->get_thread_count());
		step->deform_group = pool->add_native_group_task(_xpbd_deform_chunk_cb, &batch, chunks, tasks, true, SNAME("XPBDClothDeform"));
	} else {
		_xpbd_deform_range(batch, 0, nr);
	}
}

void XPBDClothSimulator3D::_finish_deform() {
	if (step->deform_group != WorkerThreadPool::INVALID_TASK_ID) {
		WorkerThreadPool::get_singleton()->wait_for_group_task_completion(step->deform_group);
		step->deform_group = WorkerThreadPool::INVALID_TASK_ID;
	}
	if (step->batch.vw) {
		RS::get_singleton()->mesh_surface_update_vertex_region(mesh_rid, 0, 0, vertex_buffer);
		AABB merged = step->cloth_aabb;
		if (has_static_aabb) {
			merged = merged.merge(static_aabb);
		}
		if (step->has_pelvis) {
			merged = merged.merge(AABB(step->pelvis_pos - Vector3(0.75f, 1.0f, 0.75f), Vector3(1.5f, 2.0f, 1.5f)));
		}
		if (!has_cached_custom_aabb || !cached_custom_aabb.encloses(merged)) {
			cached_custom_aabb = merged.grow(0.18f);
			has_cached_custom_aabb = true;
			RS::get_singleton()->mesh_set_custom_aabb(mesh_rid, cached_custom_aabb);
		}
	}
}

PackedVector3Array XPBDClothSimulator3D::get_proxy_positions() const {
	const_cast<XPBDClothSimulator3D *>(this)->_finish_step();
	PackedVector3Array out;
	int n = pos.size();
	out.resize(n);
	Vector3 *w = out.ptrw();
	for (int i = 0; i < n; i++) {
		w[i] = pos[i];
	}
	return out;
}

PackedVector3Array XPBDClothSimulator3D::get_deformed_vertices() const {
	const_cast<XPBDClothSimulator3D *>(this)->_finish_step();
	if (cloth_data.is_valid() && mesh_rid.is_valid() && vertex_buffer.size() > 0 && vertex_stride >= 12) {
		int nr = cloth_data->bind_triangle_indices_ref().size();
		const uint8_t *vr = vertex_buffer.ptr();
		uint32_t buf_size = (uint32_t)vertex_buffer.size();
		PackedVector3Array out;
		out.resize(nr);
		Vector3 *w = out.ptrw();
		for (int v = 0; v < nr; v++) {
			uint32_t v_off = offset_vertices + (uint32_t)v * vertex_stride;
			if (v_off + 12 <= buf_size) {
				const float *fp = reinterpret_cast<const float *>(vr + v_off);
				w[v] = Vector3(fp[0], fp[1], fp[2]);
			} else {
				w[v] = Vector3();
			}
		}
		return out;
	}
	return deformed_vertices;
}

uint64_t XPBDClothSimulator3D::get_last_step_time_usec() const {
	const_cast<XPBDClothSimulator3D *>(this)->_finish_step();
	return last_step_time_usec;
}

void XPBDClothSimulator3D::set_cloth_data(const Ref<XPBDClothData> &p_data) {
	_finish_step();
	cloth_data = p_data;
	bones_dirty = true;
	_rebuild_proxy_topology_cache();
}

Ref<XPBDClothData> XPBDClothSimulator3D::get_cloth_data() const { return cloth_data; }

void XPBDClothSimulator3D::set_simulation_fps(int p_fps) {
	// The solver clamps a step to 1/30 s. Slower rates would lose time.
	simulation_fps = p_fps <= 0 ? 0 : MAX(30, p_fps);
}

int XPBDClothSimulator3D::get_simulation_fps() const { return simulation_fps; }

void XPBDClothSimulator3D::set_substeps(int p_substeps) { settings.substeps = MAX(1, p_substeps); }
int XPBDClothSimulator3D::get_substeps() const { return settings.substeps; }

void XPBDClothSimulator3D::set_max_substep_dt(float p_dt) { settings.max_substep_dt = p_dt; }
float XPBDClothSimulator3D::get_max_substep_dt() const { return settings.max_substep_dt; }

void XPBDClothSimulator3D::set_constraint_iterations(int p_iterations) { settings.constraint_iterations = MAX(1, p_iterations); }
int XPBDClothSimulator3D::get_constraint_iterations() const { return settings.constraint_iterations; }

void XPBDClothSimulator3D::set_gravity(const Vector3 &p_gravity) { settings.gravity = p_gravity; }
Vector3 XPBDClothSimulator3D::get_gravity() const { return settings.gravity; }

void XPBDClothSimulator3D::set_wind_velocity(const Vector3 &p_wind) { settings.wind_velocity = p_wind; }
Vector3 XPBDClothSimulator3D::get_wind_velocity() const { return settings.wind_velocity; }

void XPBDClothSimulator3D::set_air_density(float p_density) { settings.air_density = MAX(0.0f, p_density); }
float XPBDClothSimulator3D::get_air_density() const { return settings.air_density; }

void XPBDClothSimulator3D::set_fabric_areal_density(float p_density) { settings.fabric_areal_density = MAX(0.01f, p_density); }
float XPBDClothSimulator3D::get_fabric_areal_density() const { return settings.fabric_areal_density; }

void XPBDClothSimulator3D::set_linear_inertia(float p_inertia) { settings.linear_inertia = CLAMP(p_inertia, 0.0f, 1.0f); }
float XPBDClothSimulator3D::get_linear_inertia() const { return settings.linear_inertia; }

void XPBDClothSimulator3D::set_angular_inertia(float p_inertia) { settings.angular_inertia = CLAMP(p_inertia, 0.0f, 1.0f); }
float XPBDClothSimulator3D::get_angular_inertia() const { return settings.angular_inertia; }

void XPBDClothSimulator3D::set_max_linear_acceleration(float p_accel) { settings.max_linear_acceleration = MAX(0.0f, p_accel); }
float XPBDClothSimulator3D::get_max_linear_acceleration() const { return settings.max_linear_acceleration; }

void XPBDClothSimulator3D::set_max_angular_velocity(float p_omega) { settings.max_angular_velocity = MAX(0.0f, p_omega); }
float XPBDClothSimulator3D::get_max_angular_velocity() const { return settings.max_angular_velocity; }

void XPBDClothSimulator3D::set_bend_damping(float p_damping) { settings.bend_damping = CLAMP(p_damping, 0.0f, 1.0f); }
float XPBDClothSimulator3D::get_bend_damping() const { return settings.bend_damping; }

void XPBDClothSimulator3D::set_edge_damping(float p_damping) { settings.edge_damping = MAX(0.0f, p_damping); }
float XPBDClothSimulator3D::get_edge_damping() const { return settings.edge_damping; }

void XPBDClothSimulator3D::set_neighbor_damping(float p_damping) { settings.neighbor_damping = MAX(0.0f, p_damping); }
float XPBDClothSimulator3D::get_neighbor_damping() const { return settings.neighbor_damping; }

void XPBDClothSimulator3D::set_collision_velocity_transfer(float p_transfer) { settings.collision_velocity_transfer = CLAMP(p_transfer, 0.0f, 1.0f); }
float XPBDClothSimulator3D::get_collision_velocity_transfer() const { return settings.collision_velocity_transfer; }

void XPBDClothSimulator3D::set_max_collision_velocity(float p_max_vel) { settings.max_collision_velocity = MAX(0.0f, p_max_vel); }
float XPBDClothSimulator3D::get_max_collision_velocity() const { return settings.max_collision_velocity; }

void XPBDClothSimulator3D::set_max_pelvis_shift_per_frame(float p_shift) { settings.max_pelvis_shift_per_frame = MAX(0.0f, p_shift); }
float XPBDClothSimulator3D::get_max_pelvis_shift_per_frame() const { return settings.max_pelvis_shift_per_frame; }

void XPBDClothSimulator3D::set_max_pelvis_rot_per_frame(float p_rot) { settings.max_pelvis_rot_per_frame = MAX(0.0f, p_rot); }
float XPBDClothSimulator3D::get_max_pelvis_rot_per_frame() const { return settings.max_pelvis_rot_per_frame; }

void XPBDClothSimulator3D::set_max_anchor_lift(float p_lift) { settings.max_anchor_lift = p_lift; }
float XPBDClothSimulator3D::get_max_anchor_lift() const { return settings.max_anchor_lift; }

void XPBDClothSimulator3D::set_teleport_distance(float p_dist) { settings.teleport_distance = MAX(0.0f, p_dist); }
float XPBDClothSimulator3D::get_teleport_distance() const { return settings.teleport_distance; }

void XPBDClothSimulator3D::set_collision_margin(float p_margin) { settings.collision_margin = MAX(0.0f, p_margin); }
float XPBDClothSimulator3D::get_collision_margin() const { return settings.collision_margin; }

void XPBDClothSimulator3D::set_layer_collision_enabled(bool p_enabled) { settings.layer_collision_enabled = p_enabled; }
bool XPBDClothSimulator3D::is_layer_collision_enabled() const { return settings.layer_collision_enabled; }

void XPBDClothSimulator3D::set_layer_capture_depth(float p_depth) { settings.layer_capture_depth = MAX(0.0f, p_depth); }
float XPBDClothSimulator3D::get_layer_capture_depth() const { return settings.layer_capture_depth; }

void XPBDClothSimulator3D::set_floor_enabled(bool p_enabled) { settings.floor_enabled = p_enabled; }
bool XPBDClothSimulator3D::is_floor_enabled() const { return settings.floor_enabled; }

void XPBDClothSimulator3D::set_floor_height(float p_height) { settings.floor_height = p_height; }
float XPBDClothSimulator3D::get_floor_height() const { return settings.floor_height; }

void XPBDClothSimulator3D::set_seat_enabled(bool p_enabled) { settings.seat_enabled = p_enabled; }
bool XPBDClothSimulator3D::is_seat_enabled() const { return settings.seat_enabled; }

void XPBDClothSimulator3D::set_seat_height(float p_height) { settings.seat_height = p_height; }
float XPBDClothSimulator3D::get_seat_height() const { return settings.seat_height; }

void XPBDClothSimulator3D::set_seat_edge_radius(float p_radius) { settings.seat_edge_radius = MAX(0.0f, p_radius); }
float XPBDClothSimulator3D::get_seat_edge_radius() const { return settings.seat_edge_radius; }

void XPBDClothSimulator3D::set_backrest_enabled(bool p_enabled) { settings.backrest_enabled = p_enabled; }
bool XPBDClothSimulator3D::is_backrest_enabled() const { return settings.backrest_enabled; }

void XPBDClothSimulator3D::set_backrest_point(const Vector3 &p_point) { settings.backrest_point = p_point; }
Vector3 XPBDClothSimulator3D::get_backrest_point() const { return settings.backrest_point; }

void XPBDClothSimulator3D::set_backrest_normal(const Vector3 &p_normal) { settings.backrest_normal = p_normal; }
Vector3 XPBDClothSimulator3D::get_backrest_normal() const { return settings.backrest_normal; }
