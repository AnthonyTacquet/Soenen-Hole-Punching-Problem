// ----------------------------------------------------------------------------
// Column generation for punch patterns (Gurobi).
//
// A *pattern* is a set of punches with fixed relative positions: the punches
// are the mirrored positions of some holes under one shared translation
//     s = hole - punch.
// Punching the pattern is a single stroke of the press: every hole it covers
// is created simultaneously at one beam position. This is exactly the rigid
// pattern concept used by the rest of the solver (see pattern.h).
//
// Patterns are generated with a column generation loop:
//
//   Master problem (one LP over both holders, set cover):
//     min   sum_punches(pattern) * lambda  +  1e6 * sum artificial
//     s.t.  sum_{patterns p} cover(p, r) * lambda_p + artificial_r >= 1
//                                                     (every hole covered)
//           lambda >= 0
//
//   Pricing problem (one small MIP per holder) - maximize the reduced cost:
//     max   sum_u (dual_u - 1) * z_u
//     s.t.  z_u in {0, 1}                     include hole position u or not
//           sum_u z_u <= max_punches          one pattern fits one holder
//           punch_u = (x_u - sx, y_u - sy)    punch positions inside the holder
//           |sy| <= dy_holder / 2             shared stroke offset in y
//           sx <= base_holder + dx_holder / 2 shared stroke position in x
//           z_u + z_v <= 1                    hole positions closer than g
//
//   dual_u is the sum of the (scaled) dual prices of all holes at position u
//   (holes of different beams share one punch).
//
// The loop ends when no pattern with negative reduced cost exists, then the
// master is rounded to integers (binary lambda). The selected patterns are
// returned as clusters; placeClusters() packs them into the two holders.
// ----------------------------------------------------------------------------
#ifndef HPP_COLUMN_GENERATION_H
#define HPP_COLUMN_GENERATION_H

#include "pattern.h"

struct CGOptions {
    double timeLimitSeconds = 30.0;   // hard budget for the whole generation loop
    int maxIterations = 80;           // additional safety limit on the number of columns
};

// Generates dual-priced punch patterns. Returns an empty vector on failure
// (the caller then falls back to repairing the coverage with random punches).
std::vector<Cluster> generatePatternsCG(const Instance& I, const CGOptions& opt);

#endif
