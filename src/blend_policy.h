#pragma once

// Godot-free blend policy math for MMAnimationNode (fix-moving-idle-crossfade-pose,
// design D6/D7, task 2.5). Kept out of the node so the consolidation phase and the
// queue prune can be pinned by the engine-free doctest suite.
namespace mm_blend {

// Newest queued blend sources kept when a new transition starts. A guard against a
// pathological transition storm, not a working mechanism.
constexpr int MAX_PREVIOUS_ANIMATIONS = 6;

// A queued entry below this weight is invisible to the pose; it is dropped and its
// weight is handed to the current clip so the weights keep summing to 1.
constexpr float BLEND_PRUNE_WEIGHT = 0.02f;

// Same-clip consolidation keeps the queued phase while it still describes the new
// movement. Beyond this fraction of the clip length the phases are too far apart
// (a mid-phase blend of a locomotion cycle reads as "four legs"), so the matcher's
// entry phase wins instead.
constexpr float PHASE_CONSOLIDATE_MAX_FRAC = 0.35f;

// Shortest signed difference `to - from` on a looping clip (raw difference for a
// non-looping clip or an unknown length).
double wrapped_shortest_delta(bool loops, double from, double to, double length);

// Entry phase for a clip that was already queued when it is re-selected. The
// merged entry carries the old weight (`carried = w_old / (w_old + w_cur)` with
// `w_cur = 0`), so a rest/transitional class keeps the queued phase while it is
// inside `max_frac` of the length; beyond that, and for steady locomotion, the
// matcher phase wins. The result is wrapped (looping) / clamped (one-shot).
double consolidated_entry_time(
    bool loops,
    double length,
    double queued_time,
    double matcher_time,
    bool rest_or_transitional,
    double max_frac = PHASE_CONSOLIDATE_MAX_FRAC);

// One step of the post-normalisation prune, read from the back (oldest entry).
struct PruneStep {
    bool drop = false;
    bool cap_drop = false;
};

// Decide whether the back of the queue is dropped: over the hard cap or below the
// visible weight. `cap_drop` marks the entries removed by the cap guard.
PruneStep next_prune(int count, float back_weight, int cap, float prune_weight);

// Fork change (a): L2 distance between the normalized query vector and the
// matched frame over a contiguous feature span (the bone-data dimensions). The
// caller supplies the span from the library's feature layout.
double feature_gap(const float* p_query, const float* p_matched, int p_size, int p_start, int p_count);

// Gap-adaptive transition halflife: the configured base for gaps at/below
// `gap_base`, a linear ramp to `halflife_max` at `gap_max`, capped above it.
double transition_halflife_for_gap(double base, double gap, double gap_base, double gap_max, double halflife_max);

} // namespace mm_blend
