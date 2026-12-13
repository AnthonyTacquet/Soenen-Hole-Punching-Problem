// Pattern extraction and merging (the "imaginary holder" idea from the drawings).
//
// 1. Overlay an imaginary holder on a beam; every position ("stop") covers at
//    least one new hole. The holes inside the holder, in holder coordinates,
//    form a pattern. Holes closer than g inside one window cannot share a
//    holder, so the pattern is split.
// 2. Patterns are merged: overlay pattern B on pattern A (any translation),
//    holes that coincide are served by the same punch (complementary holes are
//    simply added). The merged ("compact") pattern may be larger than the
//    holder; the placement step splits it again.
#ifndef HPP_PATTERN_H
#define HPP_PATTERN_H

#include <chrono>
#include <random>

#include "model/layout.h"

typedef std::chrono::steady_clock::time_point TimePoint;

// A pattern: a set of punch positions (relative; only their offsets from each
// other matter) together with how often it is used.
struct Pattern {
    std::vector<Pt> pts;   // punch positions (arbitrary translation)
    int weight = 1;        // how many beam stops use this pattern
};

// Extract patterns from one beam.
//   variant 0: windows anchored at the right-most uncovered hole,
//   variant 1: anchored at the left-most hole,
//   variant 2: random anchoring (used to diversify the multi-start runs).
std::vector<Pattern> extractPatterns(const Instance& I, const Beam& B, int variant, std::mt19937& rng);

// Merge patterns that are identical up to translation, adding their weights.
std::vector<Pattern> dedupePatterns(const std::vector<Pattern>& v);

// Greedy agglomerative merging: repeatedly merge the pair with the largest
// number of coinciding holes while that number is > 0 and the result keeps the
// clearance g. Stops early (keeping the merges done so far) when the deadline
// passes.
std::vector<Pattern> mergePatterns(const Instance& I, std::vector<Pattern> v, std::mt19937& rng, TimePoint deadline);

#endif
