#include "configuration_master.h"
#include <stdexcept>
#include <cmath>

ConfigurationMaster::ConfigurationMaster(
    GRBEnv& env, const ProblemData& data, int holder)
    : env_(env), data_(data), holder_(holder), model_(env) {}

void ConfigurationMaster::addInitialConfiguration(const Configuration& config) {
    if (built_) throw std::logic_error("Cannot add initial columns after build().");
    if (config.holder != holder_) throw std::invalid_argument("Wrong holder.");
    configurations_.push_back(config);
}

bool ConfigurationMaster::canReachAnyHole(
    const Configuration& config, int b, int h) const {
    const Hole& hole = data_.beams.at(b).holes.at(h);
    const double cx = holder_ == 0 ? data_.W / 2.0
                                   : data_.W / 2.0 + data_.L;

    for (const Punch& punch : config.punches) {
        const PunchType& type = data_.punchTypes.at(punch.typeIndex);
        if (std::abs(type.diameter - hole.diameter) > 1e-8) continue;

        // Necessary reachability test. A complete scheduling model must
        // additionally account for simultaneous offsets and stroke ordering.
        const double dx = hole.x - (cx + punch.x);
        const double dy = hole.y - punch.y;

        const bool xReachable =
            holder_ == 0
                ? std::abs(dx) < 1e-8
                : std::abs(dx) <= data_.deltaX[1] / 2.0 + 1e-8;
        const bool yReachable =
            std::abs(dy) <= data_.deltaY[holder_] / 2.0 + 1e-8;

        if (xReachable && yReachable) return true;
    }
    return false;
}

void ConfigurationMaster::build() {
    if (built_) return;

    const int totalHoles = [&]() {
        int n = 0;
        for (const Beam& beam : data_.beams)
            n += static_cast<int>(beam.holes.size());
        return n;
    }();

    GRBLinExpr chooseOne = 0.0;
    for (const Configuration& config : configurations_) {
        (void)config;
    }

    // Add configuration variables first.
    for (const Configuration& config : configurations_) {
        (void)config;
    }

    // Artificial variables guarantee a feasible initial restricted master.
    // They have a high penalty and should be zero in a valid final solution.
    for (int i = 0; i < totalHoles; ++i) {
        artificial_.push_back(model_.addVar(
            0.0, GRB_INFINITY, 1e6, GRB_CONTINUOUS));
    }

    // Coverage constraints are created using temporary expressions.
    int row = 0;
    for (int b = 0; b < static_cast<int>(data_.beams.size()); ++b) {
        for (int h = 0; h < static_cast<int>(data_.beams[b].holes.size()); ++h) {
            GRBLinExpr cover = artificial_[row];
            for (int c = 0; c < static_cast<int>(configurations_.size()); ++c) {
                if (canReachAnyHole(configurations_[c], b, h))
                    cover += lambda_[c];
            }
            coverageConstraints_.push_back(model_.addConstr(cover >= 1.0));
            ++row;
        }
    }

    for (int c = 0; c < static_cast<int>(configurations_.size()); ++c)
        chooseOne += lambda_[c];

    chooseOneConstraint_ = model_.addConstr(chooseOne == 1.0);
    model_.set(GRB_IntAttr_ModelSense, GRB_MINIMIZE);
    model_.update();
    built_ = true;
}

void ConfigurationMaster::addColumn(const Configuration& config) {
    if (!built_) throw std::logic_error("Call build() before adding columns.");
    if (config.holder != holder_) throw std::invalid_argument("Wrong holder.");

    double cost = 0.0;
    for (const Punch& punch : config.punches)
        cost += data_.punchTypes.at(punch.typeIndex).installationCost;

    GRBVar var = model_.addVar(0.0, GRB_INFINITY, cost, GRB_CONTINUOUS);
    lambda_.push_back(var);
    model_.update();

    // Add the new variable's coefficient to existing constraints.
    int row = 0;
    for (int b = 0; b < static_cast<int>(data_.beams.size()); ++b) {
        for (int h = 0; h < static_cast<int>(data_.beams[b].holes.size()); ++h) {
            if (canReachAnyHole(config, b, h))
                model_.chgCoeff(coverageConstraints_[row], var, 1.0);
            ++row;
        }
    }
    model_.chgCoeff(chooseOneConstraint_, var, 1.0);
    configurations_.push_back(config);
    model_.update();
}

void ConfigurationMaster::addConfiguration(const Configuration& config) {
    addColumn(config);
}

void ConfigurationMaster::optimize() {
    if (!built_) build();
    model_.optimize();
}

bool ConfigurationMaster::isInfeasible() const {
    return model_.get(GRB_IntAttr_Status) == GRB_INFEASIBLE;
}

std::vector<double> ConfigurationMaster::getDualValues() const {
    std::vector<double> duals;
    duals.reserve(coverageConstraints_.size());
    for (const GRBConstr& c : coverageConstraints_)
        duals.push_back(c.get(GRB_DoubleAttr_Pi));
    return duals;
}

double ConfigurationMaster::getObjectiveValue() const {
    return model_.get(GRB_DoubleAttr_ObjVal);
}

bool ConfigurationMaster::contains(const Configuration& config) const {
    if (config.holder != holder_) return false;
    for (const Configuration& existing : configurations_) {
        if (existing.punches.size() != config.punches.size()) continue;
        bool same = true;
        for (std::size_t i = 0; i < config.punches.size(); ++i) {
            const Punch& a = existing.punches[i];
            const Punch& b = config.punches[i];
            if (a.typeIndex != b.typeIndex ||
                std::abs(a.x - b.x) > 1e-8 ||
                std::abs(a.y - b.y) > 1e-8) {
                same = false;
                break;
            }
        }
        if (same) return true;
    }
    return false;
}

const std::vector<Configuration>& ConfigurationMaster::configurations() const {
    return configurations_;
}
