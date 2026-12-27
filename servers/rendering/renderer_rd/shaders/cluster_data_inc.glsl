#define CLUSTER_COUNTER_SHIFT 20
#define CLUSTER_POINTER_MASK ((1 << CLUSTER_COUNTER_SHIFT) - 1)
#define CLUSTER_COUNTER_MASK 0xfff

// With a distant far plane, a linear first slice can span the entire playable
// area. Give nearby lights finer slices while keeping the same 32-bit mask.
// Both the rasterized bounds and every consumer must use this mapping.
uint cluster_depth_slice(float unit_depth) {
	return min(uint(log2(1.0 + 1023.0 * max(unit_depth, 0.0)) * (32.0 / 10.0)), 31u);
}

// cluster_store writes a half-open range per depth slice. Empty lanes must
// not pull the first word of a subgroup down to zero.
void cluster_get_item_range(uint item_min_max, out uint item_min, out uint item_max, out uint item_from, out uint item_to) {
	item_min = item_min_max & 0xFFFFu;
	item_max = item_min_max >> 16;
	item_from = item_max == 0u ? 0xFFFFFFFFu : item_min >> 5;
	item_to = (item_max + 31u) >> 5;
}

uint cluster_get_range_clip_mask(uint i, uint z_min, uint z_max) {
	// Subgroup traversal can visit words entirely outside this lane's range.
	int word_base = int(i) * 32;
	int local_min = clamp(int(z_min) - word_base, 0, 32);
	int local_max = clamp(int(z_max) - word_base, 0, 32);
	return bitfieldInsert(0u, 0xFFFFFFFFu, local_min, local_max - local_min);
}
