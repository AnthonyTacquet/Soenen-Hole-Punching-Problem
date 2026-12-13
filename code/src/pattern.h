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
    int holder = -1;       // >= 0: place this pattern only on that holder (-1: any holder)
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

// Boundary seeding: the beam only moves forward and the cycle time starts at the
// first stroke, so a compressed schedule punches the holes near the beam's right
// edge with PWX (they have passed PW once the first stop is late enough for PWX
// to join) and the holes near the left edge with PW. Returns one rigid pattern
// per beam end (the densest y-band of the outermost holder-width window),
// tagged for the holder it must be placed on.
std::vector<Cluster> seedBoundaryPatterns(const Instance& I);

#endif