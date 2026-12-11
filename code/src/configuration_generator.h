#pragma once

#include "problem_data.h"
#include <gurobi_c++.h>
#include <vector>

class ConfigurationGenerator {
public:
    ConfigurationGenerator(GRBEnv& env, const ProblemData& data);

    std::vector<Configuration> generate(int holder,
                                        const std::vector<CandidatePosition>& candidates,
                                        int maxIterations = 100);

private:
    GRBEnv& env_;
    const ProblemData& data_;

    std::vector<Configuration> initialConfigurations(int holder) const;
};
