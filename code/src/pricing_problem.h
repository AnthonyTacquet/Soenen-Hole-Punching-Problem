#pragma once

#include "problem_data.h"
#include <gurobi_c++.h>
#include <vector>

class PricingProblem {
public:
    PricingProblem(GRBEnv& env, const ProblemData& data, int holder,
                   const std::vector<CandidatePosition>& candidates,
                   const std::vector<double>& duals);

    Configuration solve();
    double reducedCost() const;

private:
    GRBEnv& env_;
    const ProblemData& data_;
    int holder_;
    std::vector<CandidatePosition> candidates_;
    std::vector<double> duals_;
    double reducedCost_{GRB_INFINITY};

    bool positionInsideHolder(const CandidatePosition& p, double radius) const;
};
