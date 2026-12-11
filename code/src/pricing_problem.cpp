#include "pricing_problem.h"
#include <cmath>
#include <stdexcept>

PricingProblem::PricingProblem(
    GRBEnv& env, const ProblemData& data, int holder,
    const std::vector<CandidatePosition>& candidates,
    const std::vector<double>& duals)
    : env_(env), data_(data), holder_(holder),
      candidates_(candidates), duals_(duals) {}

bool PricingProblem::positionInsideHolder(
    const CandidatePosition& p, double radius) const {
    return p.x - radius >= data_.margin - 1e-8 &&
           p.x + radius <= data_.W - data_.margin + 1e-8 &&
           p.y - radius >= -data_.H / 2.0 + data_.margin - 1e-8 &&
           p.y + radius <= data_.H / 2.0 - data_.margin + 1e-8;
}

Configuration PricingProblem::solve() {
    GRBModel model(env_);
    const int P = static_cast<int>(candidates_.size());
    const int D = static_cast<int>(data_.punchTypes.size());

    std::vector<std::vector<GRBVar>> x(P);
    for (int p = 0; p < P; ++p) {
        x[p].resize(D);
        GRBLinExpr atPosition = 0.0;
        for (int d = 0; d < D; ++d) {
            x[p][d] = model.addVar(0.0, 1.0, 0.0, GRB_BINARY);
            atPosition += x[p][d];
        }
        model.addConstr(atPosition <= 1.0);
    }

    // Reachability variables correspond to flattened (beam,hole) rows.
    std::vector<GRBVar> q;
    std::vector<std::pair<int,int>> holeRefs;
    for (int b = 0; b < static_cast<int>(data_.beams.size()); ++b)
        for (int h = 0; h < static_cast<int>(data_.beams[b].holes.size()); ++h)
            holeRefs.emplace_back(b, h);

    if (duals_.size() != holeRefs.size())
        throw std::invalid_argument("Dual vector does not match the hole rows.");

    q.reserve(holeRefs.size());
    GRBLinExpr objective = 0.0;

    for (std::size_t r = 0; r < holeRefs.size(); ++r) {
        q.push_back(model.addVar(0.0, 1.0, 0.0, GRB_BINARY));
        GRBLinExpr possible = 0.0;

        const Hole& hole = data_.beams[holeRefs[r].first].holes[holeRefs[r].second];
        const double centerX = holder_ == 0 ? data_.W / 2.0
                                            : data_.W / 2.0 + data_.L;

        for (int p = 0; p < P; ++p) {
            for (int d = 0; d < D; ++d) {
                const PunchType& type = data_.punchTypes[d];
                if (std::abs(type.diameter - hole.diameter) > 1e-8)
                    continue;

                const double dx = hole.x - (centerX + candidates_[p].x);
                const double dy = hole.y - candidates_[p].y;
                const bool xOK = holder_ == 0
                    ? std::abs(dx) <= 1e-8
                    : std::abs(dx) <= data_.deltaX[1] / 2.0 + 1e-8;
                const bool yOK =
                    std::abs(dy) <= data_.deltaY[holder_] / 2.0 + 1e-8;

                if (xOK && yOK)
                    possible += x[p][d];
            }
        }

        model.addConstr(q.back() <= possible);
        objective += duals_[r] * q.back();
    }

    // Holder-selection dual is one because each pricing model generates
    // one column for its holder. Punch installation cost is a heuristic
    // regularizer, not the original cycle-time objective.
    for (int p = 0; p < P; ++p) {
        for (int d = 0; d < D; ++d) {
            objective -= data_.punchTypes[d].installationCost * x[p][d];
        }
    }

    // Geometric separation: for every pair of candidate positions and
    // selected diameters, one of four axis-aligned separation directions
    // must hold. The four binaries are activated only when both punches
    // are selected. This is a linear non-overlap approximation consistent
    // with the Idea 5 formulation.
    for (int p = 0; p < P; ++p) {
        for (int pp = p + 1; pp < P; ++pp) {
            for (int d = 0; d < D; ++d) {
                for (int dd = 0; dd < D; ++dd) {
                    const double required =
                        data_.punchTypes[d].diameter / 2.0 +
                        data_.punchTypes[dd].diameter / 2.0 +
                        data_.minimumDistance;

                    GRBVar left  = model.addVar(0, 1, 0, GRB_BINARY);
                    GRBVar right = model.addVar(0, 1, 0, GRB_BINARY);
                    GRBVar below = model.addVar(0, 1, 0, GRB_BINARY);
                    GRBVar above = model.addVar(0, 1, 0, GRB_BINARY);

                    const double M = std::max(data_.W, data_.H) * 2.0 +
                                     required + 1.0;
                    GRBLinExpr selected = x[p][d] + x[pp][dd];

                    model.addConstr(
                        candidates_[p].x - candidates_[pp].x >=
                        required - M * (2.0 - selected) - M * (1.0 - left));
                    model.addConstr(
                        candidates_[pp].x - candidates_[p].x >=
                        required - M * (2.0 - selected) - M * (1.0 - right));
                    model.addConstr(
                        candidates_[p].y - candidates_[pp].y >=
                        required - M * (2.0 - selected) - M * (1.0 - below));
                    model.addConstr(
                        candidates_[pp].y - candidates_[p].y >=
                        required - M * (2.0 - selected) - M * (1.0 - above));

                    model.addConstr(left + right + below + above >=
                                    selected - 1.0);
                }
            }
        }
    }

    // Holder boundary constraints.
    for (int p = 0; p < P; ++p) {
        for (int d = 0; d < D; ++d) {
            const double radius = data_.punchTypes[d].diameter / 2.0;
            if (!positionInsideHolder(candidates_[p], radius))
                model.addConstr(x[p][d] == 0.0);
        }
    }

    model.setObjective(objective, GRB_MAXIMIZE);
    model.set(GRB_DoubleParam_TimeLimit, 60.0);
    model.optimize();

    Configuration result;
    result.holder = holder_;
    reducedCost_ = GRB_INFINITY;

    const int status = model.get(GRB_IntAttr_Status);
    if (status == GRB_OPTIMAL || status == GRB_TIME_LIMIT) {
        if (model.get(GRB_IntAttr_SolCount) > 0) {
            reducedCost_ = -model.get(GRB_DoubleAttr_ObjVal);
            for (int p = 0; p < P; ++p) {
                for (int d = 0; d < D; ++d) {
                    if (x[p][d].get(GRB_DoubleAttr_X) > 0.5) {
                        result.punches.push_back(
                            Punch{d, candidates_[p].x, candidates_[p].y});
                    }
                }
            }
        }
    }
    return result;
}

double PricingProblem::reducedCost() const {
    return reducedCost_;
}
