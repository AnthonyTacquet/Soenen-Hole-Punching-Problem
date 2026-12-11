#pragma once

#include "problem_data.h"
#include <gurobi_c++.h>
#include <vector>

struct ScheduledStroke {
    int holder{};
    double startTime{};
    double duration{};
    double beamFeedPosition{};
    double holderOffsetX{};
    double holderOffsetY{};
    std::vector<int> holeIndices;
};

struct BeamSchedule {
    double cycleTime{};
    std::vector<ScheduledStroke> strokes;
};

class SchedulingSolver {
public:
    SchedulingSolver(GRBEnv& env, const ProblemData& data);

    // Intended to build the Idea 5 scheduling MILP for one beam and
    // a fixed pair of holder configurations.
    BeamSchedule solve(int beamIndex,
                       const Configuration& pw,
                       const Configuration& pwx);

private:
    GRBEnv& env_;
    const ProblemData& data_;
};
