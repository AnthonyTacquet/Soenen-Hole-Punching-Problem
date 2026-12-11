// Graph-colouring layout design + network-flow stroke scheduling.
//
// The two "tweaked" paradigms:
//   * Graph colouring: holes of a beam are coloured so that no two holes of the same
//     colour are in conflict (too close / do not fit one holder). Each colour class is a
//     "pattern" = a rigid set of punches. Patterns are canonicalised and shared across
//     beams to build the punch layout (the palette of colours).
//   * Network flow: for a fixed layout, every feasible stroke (press, shift) becomes a
//     node; a min-cost max-flow from a source, through strokes and holes, to a sink picks
//     the minimum number of strokes that cover every hole exactly once.
#ifndef HPP_GC_SOLVER_H
#define HPP_GC_SOLVER_H

#include <string>

// Run the whole solver. `minutes` is a soft budget (reserved for the ILP refinement),
// `seed` seeds the tie-breaks. Returns 0 on success.
int solveGC(const std::string& inPath, const std::string& outPath, double minutes, unsigned seed);

#endif  // HPP_GC_SOLVER_H
