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

#include <chrono>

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
BeamSchedule scheduleHeuristic(const Instance& I, const Beam& B, const Layout& L);

// Final-phase scheduler: grid over the balance ratio and the start/end limits of the
// balanced scheduler (those keep both presses busy at the two ends of the beam).
// Stops early when the deadline passes, so the budget can be tuned per beam.
BeamSchedule scheduleThorough(const Instance& I, const Beam& B, const Layout& L,
                              std::chrono::steady_clock::time_point deadline);

// Independent feasibility checker; recomputes the cycle time of s (stored in s.cycle).
bool validateSchedule(const Instance& I, const Beam& B, const Layout& L, BeamSchedule& s, std::string* why);

struct Eval {
    ll cycle = 0;          // sum of beam cycle times over the beams that are schedulable
    int unreachable = 0;   // number of holes that cannot be punched with this layout
    double cost() const { return (double)cycle + 1e7 * unreachable; }
};
Eval evaluateLayout(const Instance& I, const Layout& L);

// ---- preprocessing shared by the heuristic and the MILP: hole -> (press, punch, shift) mapping, candidate strokes.
// One candidate = all (hole, punch) pairs of one press with the same shift (hole - punch): one rigid holder placement.
struct StrokeCand {
    int press;
    ll sx, sy;                                  // shift; holder offset = (a - base + sx, sy)
    ll lo, hi;                                  // beam positions at which the stroke is possible
    std::vector<std::pair<int, int>> hp;        // (hole, punch)
};
struct StrokeCatalog {
    std::vector<StrokeCand> cands;
    std::vector<ll> force;                      // force per hole
    bool covered = true;                        // every hole has at least one candidate
};
StrokeCatalog buildCatalog(const Instance& I, const Beam& B, const Layout& L);

#ifdef USE_GUROBI
struct IPOptions {
    int windowStops = 6;        // minimum number of stops between two cut points (bigger = better, slower)
    int maxFreeStops = 14;      // never build a window MILP with more free stops than this
    int maxEdgeStops = 30;      // same limit for the first / last window of a beam (no full stop at one side => often long)
    int edgeInner = 2;          // no cut point within this many stops of the beam start/end => the first and last
                                // window reach further inward and may move holes between PW and PWX across the
                                // one-press-idle part of the beam (both ends of the beam should use both presses)
    double edgeTime = 10.0;     // seconds for such an edge window (they hold the one-press-idle start / end of the beam)
    int passes = 4;             // passes with shifted cut points (stops early when a pass gives nothing)
    double windowTime = 5.0;    // seconds per window MILP
    double totalTime = 60.0;    // seconds for the whole beam
    int threads = 1;
};
// Exact window re-optimisation of `warm` (never returns something worse). `catalog` may be nullptr.
BeamSchedule scheduleIP(const Instance& I, const Beam& B, const Layout& L, const BeamSchedule& warm,
                        const IPOptions& opt, const StrokeCatalog* catalog = nullptr);
// backwards compatible wrapper
BeamSchedule scheduleIP(const Instance& I, const Beam& B, const Layout& L,
                        const BeamSchedule& warm, double timeLimit, int extraSlots, int threads);
#endif

#endif