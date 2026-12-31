// Engine-free doctest for the standard-normalisation zero-variance guard
// (change fix-orient-turn-selection, design D1, KI_0054).
//
// `MMFeature::_normalize_standard` divided by `std_devs[i] + KINDA_SMALL_NUMBER`
// with no guard: a baked dimension whose standard deviation is at/below the
// epsilon is a constant channel (the trajectory facing dims are identically 0
// across the whole library) and any non-zero query value on it was amplified by
// ~1e4, dominating the weighted squared distance. The guard neutralises such a
// dimension to 0; every dimension above the epsilon keeps the exact historical
// affine standardisation, operation for operation (float subtraction then double
// division by the double epsilon, rounded back to float32).
#include "vendor/doctest.h"

#include "features/standard_normalization.h"

#include <cstring>

namespace {

// Mirrors KINDA_SMALL_NUMBER (src/common.h). The production call site passes
// that shared constant as the epsilon argument; the engine-free unit carries no
// constant of its own.
const double EPS = 1.e-4;

// The historical standard-mode formula (the pre-change `_normalize_standard`
// body): float subtraction, then double division by `std_dev + epsilon`,
// rounded back to float32.
float reference_standard_dim(float p_value, float p_mean, float p_std_dev) {
    return static_cast<float>(
        static_cast<double>(p_value - p_mean) /
        (static_cast<double>(p_std_dev) + EPS));
}

// The unchanged denormalise formula (`MMFeature::_denormalize_standard`):
// `(normalized * (std_dev + epsilon)) + mean`.
float reference_denormalize_dim(float p_normalized, float p_mean, float p_std_dev) {
    return static_cast<float>(
        static_cast<double>(p_normalized) * (static_cast<double>(p_std_dev) + EPS) +
        static_cast<double>(p_mean));
}

bool same_bits(float p_first, float p_second) {
    return std::memcmp(&p_first, &p_second, sizeof(float)) == 0;
}

} // namespace

TEST_CASE("zero-variance standard dim normalises to 0 for arbitrary input") {
    // std_dev exactly 0 (the baked trajectory facing channel), arbitrary query
    // values: every one normalises to +0.0, never the epsilon blow-up.
    const float values[] = {-5.0f, -1.0f, -1.e-6f, 0.0f, 1.e-6f, 1.0f, 1.e4f, 10602.9f, -15707.9f};
    for (float value : values) {
        CAPTURE(value);
        CHECK(mm_normalize::normalize_standard_dim(value, 0.0f, 0.0f, EPS) == 0.0f);
    }
    // The old denominator path would have multiplied every non-zero value by ~1e4.
    const float non_zero_values[] = {-5.0f, -1.0f, -1.e-6f, 1.e-6f, 1.0f, 10602.9f, -15707.9f};
    for (float value : non_zero_values) {
        CAPTURE(value);
        CHECK(reference_standard_dim(value, 0.0f, 0.0f) != 0.0f);
    }
    // A sub-epsilon std_dev (not exactly zero) is also constant to float
    // precision and neutralises the same way.
    const float sub_epsilon_stds[] = {1.e-9f, 1.e-6f, 1.e-5f};
    for (float std_dev : sub_epsilon_stds) {
        CAPTURE(std_dev);
        CHECK(mm_normalize::normalize_standard_dim(1234.5f, 0.0f, std_dev, EPS) == 0.0f);
        CHECK(mm_normalize::normalize_standard_dim(-1234.5f, 0.0f, std_dev, EPS) == 0.0f);
    }
}

TEST_CASE("a non-zero-variance dim keeps the historical formula byte for byte") {
    const float means[] = {-0.5f, 0.0f, 2.25f, 0.125f, 7.0f};
    const float std_devs[] = {0.25f, 1.0f, 1.e-3f, 0.5f, 2.0f};
    const float values[] = {-3.0f, 0.0f, 0.5f, 1.0f, 4.0f, 100.0f, -0.0001f};
    for (int dim = 0; dim < 5; ++dim) {
        for (float value : values) {
            CAPTURE(dim);
            CAPTURE(value);
            const float actual = mm_normalize::normalize_standard_dim(
                value, means[dim], std_devs[dim], EPS);
            const float expected = reference_standard_dim(value, means[dim], std_devs[dim]);
            CHECK(same_bits(actual, expected));
        }
    }
    // The vector form applies the same guard and formula dimension by
    // dimension, in place, without touching the read-only inputs.
    const float vector_means[] = {0.0f, 1.0f, 0.0f, -2.0f};
    const float vector_stds[] = {0.0f, 0.5f, 0.0f, 4.0f};
    const float original_vector[] = {123456.0f, 2.0f, -9.0f, 6.0f};
    float data[] = {123456.0f, 2.0f, -9.0f, 6.0f};
    mm_normalize::normalize_standard(data, vector_means, vector_stds, 4, EPS);
    CHECK(same_bits(data[0], 0.0f));
    CHECK(same_bits(data[1], reference_standard_dim(2.0f, 1.0f, 0.5f)));
    CHECK(same_bits(data[2], 0.0f));
    CHECK(same_bits(data[3], reference_standard_dim(6.0f, -2.0f, 4.0f)));
    CHECK(same_bits(vector_means[1], 1.0f));
    CHECK(same_bits(vector_stds[3], 4.0f));
    CHECK(same_bits(original_vector[0], 123456.0f));
}

TEST_CASE("the denormalise standard formula is untouched") {
    // `MMFeature::_denormalize_standard` keeps `(v * (std_dev + epsilon)) + mean`
    // unchanged (only the normalise direction gained the zero-variance guard).
    // A non-zero-variance dim round-trips to the raw value within float
    // precision; a zero-variance dim round-trips through 0 to the mean (0).
    const float mean = 1.5f;
    const float std_dev = 0.75f;
    const float raw_values[] = {-4.0f, 0.0f, 0.25f, 3.5f};
    for (float raw : raw_values) {
        CAPTURE(raw);
        const float normalized = mm_normalize::normalize_standard_dim(
            raw, mean, std_dev, EPS);
        const float restored = reference_denormalize_dim(normalized, mean, std_dev);
        CHECK(restored == doctest::Approx(raw).epsilon(1e-5));
        // The formula is still the plain affine inverse, not the pre-change
        // noise-amplifying path for zero-variance dims.
        CHECK(same_bits(restored, reference_denormalize_dim(normalized, mean, std_dev)));
    }
    CHECK(reference_denormalize_dim(0.0f, 0.0f, 0.0f) == 0.0f);
    CHECK(reference_denormalize_dim(0.0f, 0.0f, 0.0f) == reference_denormalize_dim(
              mm_normalize::normalize_standard_dim(1234.5f, 0.0f, 0.0f, EPS), 0.0f, 0.0f));
}
