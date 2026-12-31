#pragma once

// Engine-free standard-normalisation policy unit (change
// fix-orient-turn-selection, design D1, KI_0054).
//
// A baked feature dimension whose library-wide standard deviation is at or
// below the normalisation epsilon is a constant channel: it carries no
// discriminative information, yet the historical standard-mode denominator
// (`std_dev + KINDA_SMALL_NUMBER`) turns any non-zero query value on that
// dimension into a ~1e4 multiple and lets it dominate the weighted squared
// distance. KI_0054 measured exactly that on the baked trajectory facing
// channels (every facing dim has std_dev 0 across the whole library; orient
// queries exploded the trajectory cost while aim_lock's identically-zero
// facings stayed neutral). The guard neutralises such a dimension to 0 for any
// input instead. Dimensions above the epsilon keep the exact historical affine
// standardisation, operation for operation.
//
// Arithmetic contract (unchanged for a non-constant dimension): float
// subtraction of the mean, then double division by `std_dev + epsilon` (the
// shared KINDA_SMALL_NUMBER is a double literal), rounded back to float32 on
// store. The epsilon is a parameter so the production call site passes the
// existing shared constant from `src/common.h` and this unit introduces no
// second constant. `MMFeature::_normalize_standard` delegates to the vector
// form (single implementation, the `raw_pose_normalization.h` pattern).
// `MMFeature::_denormalize_standard` is unchanged (its formula is not touched).

#include <cstdint>

namespace mm_normalize {

// One standard-mode dimension. A dimension whose std_dev is at/below the
// epsilon normalises to 0 for any input; otherwise the historical formula.
inline float normalize_standard_dim(
    float p_value,
    float p_mean,
    float p_std_dev,
    double p_epsilon) {
    if (static_cast<double>(p_std_dev) <= p_epsilon) {
        return 0.0f;
    }
    return static_cast<float>(
        static_cast<double>(p_value - p_mean) /
        (static_cast<double>(p_std_dev) + p_epsilon));
}

// Vector form of the standard-mode normalisation over `p_count` dimensions, in
// place: one compare per dimension inside the existing single pass, no
// allocation. `p_means` / `p_std_devs` are read-only.
inline void normalize_standard(
    float* p_data,
    const float* p_means,
    const float* p_std_devs,
    int64_t p_count,
    double p_epsilon) {
    for (int64_t i = 0; i < p_count; ++i) {
        p_data[i] = normalize_standard_dim(p_data[i], p_means[i], p_std_devs[i], p_epsilon);
    }
}

} // namespace mm_normalize
