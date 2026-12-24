#include "transition_carry_policy.h"

#include <algorithm>
#include <cmath>

namespace mm_carry {

void reset(State& state) {
    state.entries.clear();
    if (state.entries.capacity() < static_cast<size_t>(MAX_PREVIOUS_ANIMATIONS)) {
        state.entries.reserve(static_cast<size_t>(MAX_PREVIOUS_ANIMATIONS));
    }
    state.initialized = true;
}

void record_outgoing(State& state, const Entry& outgoing) {
    if (!state.initialized) {
        reset(state);
    }
    if (state.entries.capacity() < static_cast<size_t>(MAX_PREVIOUS_ANIMATIONS)) {
        state.entries.reserve(static_cast<size_t>(MAX_PREVIOUS_ANIMATIONS));
    }
    if (outgoing.animation.empty()) {
        return;
    }
    for (auto entry = state.entries.begin(); entry != state.entries.end(); ++entry) {
        if (entry->animation == outgoing.animation) {
            state.entries.erase(entry);
            break;
        }
    }
    if (static_cast<int>(state.entries.size()) >= MAX_PREVIOUS_ANIMATIONS) {
        state.entries.pop_back();
    }
    state.entries.insert(state.entries.begin(), outgoing);
}

double wrapped_phase_distance(bool loops, double from, double to, double length) {
    const double raw = std::abs(to - from);
    if (!loops || length <= 0.0) {
        return raw;
    }
    // The raw difference can span more than one length; fold it into [0, len]
    // and take the short way round.
    double folded = std::fmod(raw, length);
    if (folded < 0.0) {
        folded += length;
    }
    return std::min(folded, length - folded);
}

const Entry* find_entry(const State& state, const std::string& animation) {
    for (const Entry& entry : state.entries) {
        if (entry.animation == animation) {
            return &entry;
        }
    }
    return nullptr;
}

bool resolve_entry(
    const State& state, const Entry& incoming_query, double& r_time, const Entry** r_source) {
    r_time = incoming_query.time;
    if (r_source != nullptr) {
        *r_source = nullptr;
    }
    if (incoming_query.animation.empty() || incoming_query.role == ROLE_STEADY) {
        return false;
    }
    const Entry* carried = find_entry(state, incoming_query.animation);
    if (carried == nullptr || carried->length <= 0.0) {
        return false;
    }
    const double distance =
        wrapped_phase_distance(carried->loops, carried->time, incoming_query.time, carried->length);
    const double max_fraction = static_cast<double>(PHASE_CONSOLIDATE_MAX_FRAC);
    if (distance <= max_fraction * carried->length) {
        r_time = carried->time;
        if (r_source != nullptr) {
            *r_source = carried;
        }
        return true;
    }
    return false;
}

double resolve_entry_time(const State& state, const Entry& incoming_query) {
    double entry_time = incoming_query.time;
    const Entry* source = nullptr;
    resolve_entry(state, incoming_query, entry_time, &source);
    return entry_time;
}

bool has_entry(const State& state, const std::string& animation) {
    return find_entry(state, animation) != nullptr;
}

double feature_gap(const float* p_query, const float* p_matched, int p_size, int p_start, int p_count) {
    if (!p_query || !p_matched || p_start < 0 || p_count <= 0 || p_start + p_count > p_size) {
        return 0.0;
    }
    double sum = 0.0;
    for (int index = p_start; index < p_start + p_count; ++index) {
        const double delta = static_cast<double>(p_query[index]) - static_cast<double>(p_matched[index]);
        sum += delta * delta;
    }
    return std::sqrt(sum);
}

} // namespace mm_carry
