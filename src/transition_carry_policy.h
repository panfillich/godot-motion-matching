#pragma once

// Engine-free weightless phase-carry policy for MMAnimationNode
// (transition-authority, D1/D2/D3). Pure POD state and math: no Godot headers,
// no wall-clock reads, and no weight fields. The bounded history is advanced
// once per accepted clip switch on the fixed physics tick.
#include <cstdint>
#include <string>
#include <vector>

namespace mm_carry {

// Relocated unchanged from the retired blend queue: the maximum history depth
// (one entry per clip name). A guard against pathological switch storms, not a
// working mechanism.
constexpr int MAX_PREVIOUS_ANIMATIONS = 6;

// Existing consolidation guard, unchanged (fraction of clip length). Beyond
// this wrapped shortest-phase distance the matcher's query phase wins.
constexpr float PHASE_CONSOLIDATE_MAX_FRAC = 0.35f;

// Mirrors mm_selection::ClassRole numerically (selection_decision.h) so this
// policy stays engine- and selection-free POD code.
constexpr int32_t ROLE_NONE = 0;
constexpr int32_t ROLE_REST = 1;
constexpr int32_t ROLE_TRANSITION = 2;
constexpr int32_t ROLE_ONESHOT = 3;
constexpr int32_t ROLE_STEADY = 4;

struct Entry {
    std::string animation;
    double time = 0.0;
    double length = 0.0;
    bool loops = false;
    int32_t role = ROLE_NONE;
};

struct State {
    bool initialized = false;
    std::vector<Entry> entries;
};

// Clears the history and marks the lifecycle initialized. Called on first
// match, respawn and teleport; a fresh node starts uninitialized and empty.
void reset(State& state);

// Records an outgoing clip. Deduplicated by clip name, newest first, bounded
// by MAX_PREVIOUS_ANIMATIONS; empty names are ignored. Preallocates the cap
// once so later records do not allocate per tick.
void record_outgoing(State& state, const Entry& outgoing);

// Resolves the incoming entry phase. Steady locomotion (and an empty query
// name or missing history entry) always takes the query phase. Rest,
// transitional and one-shot clips consolidate onto the carried entry phase
// while the wrapped shortest distance is within PHASE_CONSOLIDATE_MAX_FRAC of
// the entry length.
double resolve_entry_time(const State& state, const Entry& incoming_query);

// Finds the carried entry for an animation (nullptr when absent).
const Entry* find_entry(const State& state, const std::string& animation);

// Resolves the incoming phase and reports whether a carried entry supplied it
// (r_source points at the history entry and r_time is the carried phase).
bool resolve_entry(const State& state, const Entry& incoming_query, double& r_time, const Entry** r_source);

bool has_entry(const State& state, const std::string& animation);

// Shortest phase distance between two clip times; wraps for looping clips of
// known positive length, raw absolute difference otherwise.
double wrapped_phase_distance(bool loops, double from, double to, double length);

// Retained pure gap helper from the retired blend policy: L2 distance between
// the normalized query vector and matched frame over a feature span.
double feature_gap(const float* p_query, const float* p_matched, int p_size, int p_start, int p_count);

} // namespace mm_carry
