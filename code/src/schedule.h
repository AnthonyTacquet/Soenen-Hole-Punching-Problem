// Stroke scheduling for one beam under a fixed punch layout.
//
// Model (see report): a "stop" is a beam position a at which one or more presses
// stroke simultaneously. Within one press the strokes of a stop share one holder
// offset (ox, oy). A punch p of press i at (px,py) punches hole (hx,hy) iff
//     hx + a == base_i + ox + px   and   hy == oy + py.
// Beam positions are non-decreasing over the stops, the beam only moves while no
// press strokes, holders may move at any time they are not stroking.
#ifndef HPP_SCHEDULE_H
#define HPP_SCHEDULE_H

#include "layout.h"

struct PressStroke {
    int press = 0;
    ll ox = 0, oy = 0;                         // holder offset from centred position
    std::vector<std::pair<int, int>> hp;       // (hole index, punch index in layout.p[press])
};

struct Stop {
    ll a = 0;                                  // beam feed position
    ll start = 0;                              // start time of the stroke(s)
    std::vector<PressStroke> strokes;
};

struct BeamSchedule {
    bool feasible = false;
    ll cycle = 0;                              // C - A (see problem statement)
    int unreachable = 0;                       // holes that cannot be punched at all
    std::vector<Stop> stops;
};

// Fills Stop::start with the earliest feasible start times and returns the cycle time.
ll computeTimes(const Instance& I, std::vector<Stop>& stops);

// Fast constructive scheduler (deadline-driven greedy). Used inside the local search.
// keepStops=false skips building the Stop list and only fills cycle/unreachable
// (the local search throws the stops away, so this avoids their allocations).
BeamSchedule scheduleHeuristic(const Instance& I, const Beam& B, const Layout& L, bool keepStops = true);

// Independent feasibility checker; recomputes the cycle time of s (stored in s.cycle).
bool validateSchedule(const Instance& I, const Beam& B, const Layout& L, BeamSchedule& s, std::string* why);

struct Eval {
    ll cycle = 0;          // sum of beam cycle times over the beams that are schedulable
    int unreachable = 0;   // number of holes that cannot be punched with this layout
    double cost() const { return (double)cycle + 1e7 * unreachable; }
};
Eval evaluateLayout(const Instance& I, const Layout& L);

#ifdef USE_GUROBI
// Exact sequencing with a MILP (Gurobi). `warm` is used as MIP start and slot bound.
BeamSchedule scheduleIP(const Instance& I, const Beam& B, const Layout& L,
                        const BeamSchedule& warm, double timeLimit, int extraSlots, int threads);
#endif

#endif
