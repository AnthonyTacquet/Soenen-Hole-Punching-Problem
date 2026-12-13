// Pattern extraction and merging (the "imaginary holder" idea from the drawings).
//
// 1. Overlay an imaginary holder on a beam; every position ("stop") covers at least one
//    new hole. The holes inside the holder, in holder coordinates, form a pattern.
//    Holes closer than g inside one window cannot share a holder -> the pattern is split.
// 2. Patterns are merged: overlay pattern B on pattern A (any translation), holes that
//    coincide are served by the same punch (complementary holes are simply added).
//    The merged ("compact") pattern may be larger than the holder; the placement step
//    splits it again.
#ifndef HPP_PATTERN_H
#define HPP_PATTERN_H

#include <chrono>
#include <random>

#include "layout.h"

typedef std::chrono::steady_clock::time_point TimePoint;

struct Cluster {
    std::vector<Pt> pts;   // punches, arbitrary translation (only relative positions matter)
    int weight = 1;        // how many beam stops use this pattern
};

// variant 0: windows anchored at the right-most uncovered hole (beam order),
// 1: anchored at the left-most one, 2: random anchoring (diversification).
std::vector<Cluster> extractPatterns(const Instance& I, const Beam& B, int variant, std::mt19937& rng);

// merge identical patterns (up to translation) and add their weights
std::vector<Cluster> dedupePatterns(const std::vector<Cluster>& v);

// greedy agglomerative merging; keeps merging the pair with the largest number of
// coinciding holes while that number is > 0 and the result keeps the clearance g.
// Stops early (keeping the merges done so far) when the deadline passes.
std::vector<Cluster> mergePatterns(const Instance& I, std::vector<Cluster> v, std::mt19937& rng, TimePoint deadline);

#endif