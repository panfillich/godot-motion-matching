#include "blend_policy.h"

#include <algorithm>
#include <cmath>

namespace mm_blend {

double wrapped_shortest_delta(bool loops, double from, double to, double length) {
    const double raw = to - from;
    if (!loops || length <= 0.0) {
        return raw;
    }
    // fposmod(raw + len/2, len) - len/2, without an out-of-range intermediate.
    double wrapped = std::fmod(raw + length * 0.5, length);
    if (wrapped < 0.0) {
        wrapped += length;
    }
    return wrapped - length * 0.5;
}

double consolidated_entry_time(
    bool loops,
    double length,
    double queued_time,
    double matcher_time,
    bool rest_or_transitional,
    double max_frac) {
    double entry_time = matcher_time;
    if (rest_or_transitional && length > 0.0) {
        const double delta = wrapped_shortest_delta(loops, queued_time, matcher_time, length);
        if (std::abs(delta) <= max_frac * length) {
            entry_time = queued_time;
        }
    }
    if (length > 0.0) {
        if (loops) {
            entry_time = std::fmod(entry_time, length);
            if (entry_time < 0.0) {
                entry_time += length;
            }
        } else {
            entry_time = std::clamp(entry_time, 0.0, length);
        }
    }
    return entry_time;
}

PruneStep next_prune(int count, float back_weight, int cap, float prune_weight) {
    PruneStep step;
    if (count <= 0) {
        return step;
    }
    if (count > cap) {
        step.drop = true;
        step.cap_drop = true;
        return step;
    }
    if (back_weight < prune_weight) {
        step.drop = true;
    }
    return step;
}

} // namespace mm_blend
