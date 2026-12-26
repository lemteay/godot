#define CLUSTER_COUNTER_SHIFT 20
#define CLUSTER_POINTER_MASK ((1 << CLUSTER_COUNTER_SHIFT) - 1)
#define CLUSTER_COUNTER_MASK 0xfff

// With a distant far plane, a linear first slice can span the entire playable
// area. Give nearby lights finer slices while keeping the same 32-bit mask.
// Both the rasterized bounds and every consumer must use this mapping.
uint cluster_depth_slice(float unit_depth) {
	return min(uint(log2(1.0 + 1023.0 * max(unit_depth, 0.0)) * (32.0 / 10.0)), 31u);
}
