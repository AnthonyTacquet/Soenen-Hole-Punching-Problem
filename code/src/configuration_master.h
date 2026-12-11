#pragma once

#include "problem_data.h"
#include <gurobi_c++.h>
#include <vector>

struct HoleRef {
    int beamIndex{};
    int holeIndex{};
};

class ConfigurationMaster {
public:
    ConfigurationMaster(GRBEnv& env, const ProblemData& data, int holder);

    void addInitialConfiguration(const Configuration& config);
    void build();
    void optimize();

    bool isInfeasible() const;
    std::vector<double> getDualValues() const;
    double getObjectiveValue() const;
    void addConfiguration(const Configuration& config);
    bool contains(const Configuration& config) const;
    const std::vector<Configuration>& configurations() const;

private:
    GRBEnv& env_;
    const ProblemData& data_;
    int holder_;
    GRBModel model_;
    std::vector<Configuration> configurations_;
    std::vector<GRBVar> lambda_;
    std::vector<GRBVar> artificial_;
    std::vector<GRBConstr> coverageConstraints_;
    GRBConstr chooseOneConstraint_;
    bool built_{false};

    bool canReachAnyHole(const Configuration& config,
                         int beamIndex, int holeIndex) const;
    void addColumn(const Configuration& config);
};
