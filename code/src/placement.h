// Placement of compact patterns into the holders (bin packing) + local search.
#ifndef HPP_PLACEMENT_H
#define HPP_PLACEMENT_H

#include <chrono>
#include <random>

#include "pattern.h"
#include "schedule.h"

// A punch of the layout together with the pattern ("group") it came from.
// Local search moves whole groups (keeps the relative geometry that makes
// simultaneous strokes possible) or single punches.
struct Item {
    int x, y, d;
    int holder;
    int group;
};
typedef std::vector<Item> Items;
constexpr int ATTEMPTS = 500;
constexpr int ITER_PLACEMENTS = 300;

Layout toLayout(const Instance& I, const Items& items);
bool itemsValid(const Instance& I, const Items& items);

// Pack the clusters into the holders. Clusters that do not fit are split.
//  mode 0: alternate holders
//  mode 1: clone every cluster on both holders (if it fits)
//  mode 2: always fill the emptier holder first.
Items placeClusters(const Instance& I, std::vector<Cluster> clusters, int mode, std::mt19937& rng);

// Make sure every hole of every beam can be punched by at least one punch.
void repairCoverage(const Instance& I, Items& items, std::mt19937& rng);

// Simulated annealing over insert / remove / swap / shift / move-group / clone moves.
// The objective is the sum of the heuristic cycle times (+ big penalty per unreachable hole).
Items anneal(const Instance& I, Items start, TimePoint deadline, std::mt19937& rng, Eval& bestEval);

// Deterministic hill climbing: best-improvement aligned punch additions, then removal of useless punches.
Items polish(const Instance& I, Items start, TimePoint deadline, Eval& e);

// Hill climbing on the diameter of single punches (see placement.cpp).
Items refineDiameters(const Instance& I, Items start, TimePoint deadline, Eval& e);

#endif