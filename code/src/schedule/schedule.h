// Stroke scheduling for one beam under a fixed punch layout.
//
// Model (see report): a "stop" is a beam position a at which one or more
// presses stroke simultaneously. Within one press the strokes of a stop share
// one holder offset (ox, oy). A punch p of press i at (px, py) punches hole
// (hx, hy) iff
//     hx + a == base_i + ox + px   and   hy == oy + py.
// Beam positions are non-decreasing over the stops, the beam only moves while
// no press strokes, holders may move at any time they are not stroking.
#ifndef HPP_SCHEDULE_H
#define HPP_SCHEDULE_H

#include "model/layout.h"

// Everything one press does during a single stop.
struct PressStroke {
    int press = 0;
    ll ox = 0, oy = 0;                       // holder offset from its centred position
    std::vector<std::pair<int, int>> hp;     // (hole index, punch index) pairs punched together
};

// One beam position at which strokes happen simultaneously.
struct Stop {
    ll a = 0;                                // beam feed position
    ll start = 0;                            // start time of the stroke(s)
    std::vector<PressStroke> strokes;        // one entry per participating press
};

// A complete schedule for one beam.
struct BeamSchedule {
    bool feasible = false;
    ll cycle = 0;                            // total cycle time
    int unreachable = 0;                     // holes that cannot be punched at all
    std::vector<Stop> stops;
};

// Fill Stop::start with the earliest feasible start times and return the cycle time.
ll computeTimes(const Instance& I, std::vector<Stop>& stops);

// Fast constructive scheduler (deadline-driven greedy). Used inside the local
// search. keepStops=false skips building the Stop list and only fills
// cycle/unreachable (the local search throws the stops away, so this avoids
// their allocations).
BeamSchedule scheduleHeuristic(const Instance& I, const Beam& B, const Layout& L, bool keepStops = true);

// Independent feasibility checker; recomputes the cycle time of s (stored in s.cycle).
bool validateSchedule(const Instance& I, const Beam& B, const Layout& L, BeamSchedule& s, std::string* why);

// Cost of a layout, used to drive the local search.
struct Eval {
    ll cycle = 0;                            // sum of beam cycle times (schedulable beams only)
    int unreachable = 0;                     // holes that cannot be punched with this layout
    double cost() const { return (double)cycle + 1e7 * unreachable; }
};
Eval evaluateLayout(const Instance& I, const Layout& L);

#ifdef USE_GUROBI
// Exact sequencing with a MILP (Gurobi). `warm` is used as MIP start and slot
// bound. `seed` fixes Gurobi's random seed so the solve is deterministic.
// `timeLimit` is the TOTAL per-task wall budget: the (estimated) model building
// time is subtracted and only the remainder is given to Gurobi.
BeamSchedule scheduleIP(const Instance& I, const Beam& B, const Layout& L,
                        const BeamSchedule& warm, double timeLimit, int extraSlots, int threads, unsigned seed);
#endif

#endif
