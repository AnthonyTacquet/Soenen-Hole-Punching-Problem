#include "configuration_generator.h"
#include "configuration_master.h"
#include "pricing_problem.h"
#include <stdexcept>

ConfigurationGenerator::ConfigurationGenerator(
    GRBEnv& env, const ProblemData& data)
    : env_(env), data_(data) {}

std::vector<Configuration> ConfigurationGenerator::initialConfigurations(
    int holder) const {
    // Empty configuration is useful only as an artificial-start column.
    // The master uses artificial coverage variables until real columns
    // are generated. Replace/extend this with problem-specific seed layouts.
    Configuration empty;
    empty.holder = holder;
    return {empty};
}

std::vector<Configuration> ConfigurationGenerator::generate(
    int holder, const std::vector<CandidatePosition>& candidates,
    int maxIterations) {

    auto initial = initialConfigurations(holder);
    ConfigurationMaster master(env_, data_, holder);

    for (const auto& config : initial)
        master.addInitialConfiguration(config);

    master.build();

    constexpr double EPS = 1e-6;
    for (int iteration = 0; iteration < maxIterations; ++iteration) {
        master.optimize();

        if (master.isInfeasible())
            throw std::runtime_error("Restricted master is infeasible.");

        const auto duals = master.getDualValues();
        PricingProblem pricing(env_, data_, holder, candidates, duals);
        Configuration candidate = pricing.solve();

        if (pricing.reducedCost() >= -EPS)
            break;

        if (candidate.punches.empty() || master.contains(candidate))
            break;

        master.addConfiguration(candidate);
    }

    return master.configurations();
}
