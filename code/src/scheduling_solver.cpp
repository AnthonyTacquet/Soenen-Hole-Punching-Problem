#include "scheduling_solver.h"
#include <stdexcept>

SchedulingSolver::SchedulingSolver(GRBEnv& env, const ProblemData& data)
    : env_(env), data_(data) {}

BeamSchedule SchedulingSolver::solve(
    int beamIndex, const Configuration& pw, const Configuration& pwx) {
    (void)env_;
    (void)data_;
    (void)pw;
    (void)pwx;

    if (beamIndex < 0 ||
        beamIndex >= static_cast<int>(data_.beams.size()))
        throw std::out_of_range("Invalid beam index.");

    // TODO: Implement the complete Idea 5 scheduling MILP here:
    // - one assignment per hole;
    // - diameter matching and installed-punch restrictions;
    // - per-stroke press force limit;
    // - max punching duration within a stroke;
    // - forward-only beam feed;
    // - holder travel and simultaneous beam/holder movement;
    // - non-overlap of strokes on the same press;
    // - simultaneous strokes on different presses;
    // - minimize completion time minus earliest stroke start.
    //
    // This file deliberately does not return a fabricated schedule.
    throw std::logic_error(
        "SchedulingSolver is an interface scaffold; scheduling MILP "
        "has not yet been implemented.");
}
