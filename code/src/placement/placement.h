// Placement of compact patterns into the holders (bin packing) + local search.
#ifndef HPP_PLACEMENT_H
#define HPP_PLACEMENT_H

#include <functional>
#include <random>

#include "pattern/pattern.h"
#include "schedule/schedule.h"

// A punch of the layout together with the pattern ("group") it came from.
// The local search moves whole groups (this keeps the relative geometry that
// makes simultaneous strokes possible) or single punches.
struct Item {
    int x, y, d;   // holder-local position and diameter
    int holder;    // which holder this punch is installed on
    int group;     // which pattern (group) this punch belongs to
};
typedef std::vector<Item> Items;

// Number of repair / placement attempts used by the heuristics below.
constexpr int ATTEMPTS = 500;
constexpr int ITER_PLACEMENTS = 300;

// Build a Layout from a list of items.
Layout toLayout(const Instance& I, const Items& items);

// Are the items a valid layout (clearance + holder bounds)?
bool itemsValid(const Instance& I, const Items& items);

// Pack the patterns into the holders. Patterns that do not fit are split.
//   mode 0: alternate between holders
//   mode 1: clone every pattern onto both holders (when it fits)
//   mode 2: always fill the currently emptier holder first
Items placePatterns(const Instance& I, std::vector<Pattern> patterns, int mode, std::mt19937& rng);

// Make sure every hole of every beam can be punched by at least one punch.
void repairCoverage(const Instance& I, Items& items, std::mt19937& rng);

// Simulated annealing over insert / remove / swap / shift / move-group / clone
// moves. The objective is the sum of the heuristic cycle times plus a large
// penalty per unreachable hole. Runs a fixed number of layout evaluations
// (deterministic given the RNG seed) with a linear cooling schedule.
// `onImprove` (optional) is invoked with the improved cycle time whenever a new
// best is found.
Items anneal(const Instance& I, Items start, long maxEvals, std::mt19937& rng, Eval& bestEval,
             const std::function<void(ll)>& onImprove = {});

// Deterministic hill climbing: best-improvement aligned punch additions, then
// removal of punches that are not needed. Runs until no further improvement is
// possible or maxEvals layout evaluations were done (deterministic).
// `onImprove` (optional) is invoked with the improved cycle time on each strict
// improvement.
Items polish(const Instance& I, Items start, long maxEvals, Eval& e,
             const std::function<void(ll)>& onImprove = {});

#endif
