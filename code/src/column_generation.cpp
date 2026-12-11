// ----------------------------------------------------------------------------
// Column generation for punch patterns - see column_generation.h for the model.
// ----------------------------------------------------------------------------
#include "column_generation.h"

#include <algorithm>
#include <array>
#include <climits>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <tuple>
#include <vector>

#include <gurobi_c++.h>

using namespace std;

namespace {

// One unique hole position (x, y, diameter). Holes of different beams that
// share a position are punched by the SAME punch, so one pattern variable
// stands for the punch, and it covers every hole row listed in `rows`.
struct Position {
    int x, y, d;
    vector<int> rows;   // master coverage rows (beam x hole) served by this position
};

// A generated pattern: punches with fixed relative positions plus the master
// rows it covers.
struct Pattern {
    int holder = 0;
    vector<Pt> punches;
    vector<int> rows;
};

// ----------------------------------------------------------------------------
// Restricted master problem (set cover over the generated patterns).
// ----------------------------------------------------------------------------
class CoverMaster {
public:
    CoverMaster(GRBEnv& env, int rows)
        : model_(env) {
        model_.set(GRB_IntAttr_ModelSense, GRB_MINIMIZE);
        model_.set(GRB_IntParam_Method, 1);           // dual simplex: cheap warm starts
        for (int r = 0; r < rows; ++r) {
            // Artificials guarantee a feasible restricted master; their high
            // cost drives the dual prices that the pricing problem uses.
            GRBVar a = model_.addVar(0.0, GRB_INFINITY, 1e6, GRB_CONTINUOUS);
            artificials_.push_back(a);
            coverage_.push_back(model_.addConstr(a >= 1.0));
        }
        model_.update();
    }

    void addColumn(const Pattern& p) {
        GRBColumn col;
        for (int r : p.rows) col.addTerm(1.0, coverage_[r]);
        GRBVar v = model_.addVar(0.0, GRB_INFINITY, (double)p.punches.size(),
                                 GRB_CONTINUOUS, col);
        lambda_.push_back(v);
        model_.update();
    }

    void optimizeLP(double timeLimit) {
        model_.set(GRB_DoubleParam_TimeLimit, timeLimit);
        model_.optimize();
    }

    // Dual price of each coverage row (>= 0), scaled to [0, 1].
    vector<double> coverageDuals() const {
        vector<double> duals(coverage_.size());
        for (size_t r = 0; r < coverage_.size(); ++r)
            duals[r] = coverage_[r].get(GRB_DoubleAttr_Pi) / 1e6;
        return duals;
    }

    // Final rounding: lambda binary. Returns false when no feasible integer
    // solution was found within the time limit.
    bool fixBinary(double timeLimit) {
        for (GRBVar v : lambda_) v.set(GRB_CharAttr_VType, GRB_BINARY);
        model_.set(GRB_DoubleParam_TimeLimit, timeLimit);
        model_.optimize();
        return model_.get(GRB_IntAttr_SolCount) > 0;
    }

    // Indices of the columns selected by the integer solution.
    vector<int> selectedColumns() const {
        vector<int> sel;
        for (size_t c = 0; c < lambda_.size(); ++c)
            if (lambda_[c].get(GRB_DoubleAttr_X) > 0.5) sel.push_back((int)c);
        return sel;
    }

private:
    GRBModel model_;
    vector<GRBConstr> coverage_;
    vector<GRBVar> artificials_;
    vector<GRBVar> lambda_;
};

// ----------------------------------------------------------------------------
// Pricing problem for one holder. Returns true and fills `out` with a pattern
// of negative reduced cost (if one was found within the time limit).
// ----------------------------------------------------------------------------
bool pricePattern(GRBEnv& env, const Instance& I, int holder, int maxPunches,
                  const vector<Position>& positions,
                  const vector<double>& coverageDual, double timeLimit, Pattern& out) {
    const char* stage = "setup";
    try {
    const PressSpec& ps = I.presses[holder];
    const int U = (int)positions.size();
    const ll g2 = (ll)I.g * I.g;

    // Reduced-cost coefficient of each position: the sum of the (scaled) dual
    // prices of its holes minus the punch cost (1). Only positions with a
    // positive coefficient can be part of a pattern.
    vector<double> coeff(U, 0.0);
    vector<int> active;
    for (int u = 0; u < U; ++u) {
        if (positions[u].d > ps.W || positions[u].d > ps.H) continue;   // punch can never fit
        double piSum = 0.0;
        for (int r : positions[u].rows) piSum += coverageDual[r];
        coeff[u] = piSum - 1.0;
        if (coeff[u] > 1e-6) active.push_back(u);
    }
    if (active.empty()) return false;
    const int A = (int)active.size();

    // Translation bounds: sx <= base + dx/2 keeps the beam position a >= 0
    // (for PW, base = 0 and dx = 0, so sx <= 0; for PWX the holder may travel).
    // The lower bound is generous; the per-position big-M constraints keep the
    // punches inside the holder.
    const double sxMax = (double)ps.base + ps.dx / 2.0;
    double sxMin = -(double)(ps.W + ps.base + ps.dx + ps.dy + ps.H);
    for (const Position& p : positions) sxMin = min(sxMin, (double)p.x - ps.W);
    const double M = (double)ps.W + (double)ps.H + (double)ps.base + (double)ps.dx
                     - sxMin + 1000.0;   // large enough for every big-M

    GRBModel m(env);
    stage = "model settings";
    m.set(GRB_IntParam_OutputFlag, 0);
    m.set(GRB_DoubleParam_TimeLimit, timeLimit);
    m.set(GRB_IntParam_MIPFocus, 1);                  // find good solutions fast
    m.set(GRB_IntAttr_ModelSense, GRB_MAXIMIZE);

    stage = "add z vars";
    vector<GRBVar> z(A);
    GRBLinExpr punchCount = 0.0;
    for (int a = 0; a < A; ++a) {
        z[a] = m.addVar(0.0, 1.0, coeff[active[a]], GRB_BINARY);
        punchCount += z[a];
    }
    m.addConstr(punchCount <= (double)maxPunches);    // one pattern fits one holder
    stage = "add sx/sy vars";
    GRBVar sx = m.addVar(sxMin, sxMax, 0.0, GRB_CONTINUOUS);
    GRBVar sy = m.addVar(-(double)ps.dy / 2.0, (double)ps.dy / 2.0, 0.0, GRB_CONTINUOUS);

    // Punch u must lie inside the holder:  x_u - sx in [r_u, W - r_u] and
    // y_u - sy in [-floor((H - d_u)/2), +floor((H - d_u)/2)].
    stage = "holder bounds";
    for (int a = 0; a < A; ++a) {
        const Position& p = positions[active[a]];
        const int r = (p.d + 1) / 2;              // ceil(d / 2)
        const int ylim = (ps.H - p.d) / 2;        // floor((H - d) / 2)
        const double xlo = (double)(p.x - (ps.W - r));
        const double xhi = (double)(p.x - r);
        const double ylo = (double)(p.y - ylim);
        const double yhi = (double)(p.y + ylim);
        m.addConstr(sx >= xlo - M * (1.0 - z[a]));
        m.addConstr(sx <= xhi + M * (1.0 - z[a]));
        m.addConstr(sy >= ylo - M * (1.0 - z[a]));
        m.addConstr(sy <= yhi + M * (1.0 - z[a]));
    }

    // Two hole positions closer than g map to two punches closer than g, so
    // they cannot be part of the same pattern.
    stage = "conflicts";
    vector<int> order(A);
    for (int a = 0; a < A; ++a) order[a] = a;
    sort(order.begin(), order.end(), [&](int a, int b) {
        if (positions[active[a]].x != positions[active[b]].x)
            return positions[active[a]].x < positions[active[b]].x;
        return positions[active[a]].y < positions[active[b]].y;
    });
    for (size_t i = 0; i < order.size(); ++i) {
        const int a = order[i];
        for (size_t j = i + 1; j < order.size(); ++j) {
            const int b = order[j];
            const ll dx = positions[active[b]].x - positions[active[a]].x;
            if (dx >= I.g) break;                 // farther neighbours are fine
            const ll dy = positions[active[b]].y - positions[active[a]].y;
            if (dx * dx + dy * dy < g2)
                m.addConstr(z[a] + z[b] <= 1.0);
        }
    }

    // Greedy MIP start: add positions in decreasing coefficient order while a
    // shared translation exists and the punch clearance holds.
    stage = "mip start";
    {
        vector<int> byCoeff(A);
        for (int a = 0; a < A; ++a) byCoeff[a] = a;
        sort(byCoeff.begin(), byCoeff.end(), [&](int a, int b) { return coeff[active[a]] > coeff[active[b]]; });
        double ixlo = sxMin, ixhi = sxMax;
        double iylo = -(double)ps.dy / 2.0, iyhi = (double)ps.dy / 2.0;
        vector<int> chosen;
        vector<array<int, 3>> chosenPos;
        for (int a : byCoeff) {
            const Position& p = positions[active[a]];
            const int r = (p.d + 1) / 2;
            const int ylim = (ps.H - p.d) / 2;
            const double xlo = (double)(p.x - (ps.W - r));
            const double xhi = (double)(p.x - r);
            const double ylo = (double)(p.y - ylim);
            const double yhi = (double)(p.y + ylim);
            if (xlo > ixhi || xhi < ixlo || ylo > iyhi || yhi < iylo) continue;
            bool ok = true;
            for (const auto& q : chosenPos) {
                ll dx = p.x - q[0], dy = p.y - q[1];
                if (dx * dx + dy * dy < g2) { ok = false; break; }
            }
            if (!ok) continue;
            if ((int)chosen.size() >= maxPunches) break;
            ixlo = max(ixlo, xlo); ixhi = min(ixhi, xhi);
            iylo = max(iylo, ylo); iyhi = min(iyhi, yhi);
            chosen.push_back(a);
            chosenPos.push_back({p.x, p.y, p.d});
        }
        for (int a : chosen) z[a].set(GRB_DoubleAttr_Start, 1.0);
    }

    stage = "optimize";
    m.optimize();
    stage = "status";
    if (m.get(GRB_IntAttr_SolCount) == 0) {
        if (getenv("HPP_VERBOSE"))
            fprintf(stderr, "cg pricing holder %d: no incumbent (status %d)\n", holder, m.get(GRB_IntAttr_Status));
        return false;
    }
    if (m.get(GRB_DoubleAttr_ObjVal) <= 1e-6) return false;
    // Rebuild the pattern with integer punch coordinates and re-validate every
    // punch (rounding may break a boundary or clearance by a fraction).
    stage = "extract";
    const ll sxv = (ll)llround(sx.get(GRB_DoubleAttr_X));
    const ll syv = (ll)llround(sy.get(GRB_DoubleAttr_X));
    out.holder = holder;
    out.punches.clear();
    out.rows.clear();
    for (int a = 0; a < A; ++a) {
        if (z[a].get(GRB_DoubleAttr_X) <= 0.5) continue;
        const Position& p = positions[active[a]];
        const Pt punch{(int)(p.x - sxv), (int)(p.y - syv), p.d};
        if (!punchInsideHolder(ps, punch.x, punch.y, punch.d)) continue;
        bool ok = true;
        for (const Pt& q : out.punches) {
            ll dx = punch.x - q.x, dy = punch.y - q.y;
            if (dx * dx + dy * dy < g2) { ok = false; break; }
        }
        if (!ok) continue;
        out.punches.push_back(punch);
        out.rows.insert(out.rows.end(), p.rows.begin(), p.rows.end());
    }
    if (out.punches.empty()) return false;
    sort(out.rows.begin(), out.rows.end());
    out.rows.erase(unique(out.rows.begin(), out.rows.end()), out.rows.end());
    return true;
    } catch (GRBException& ex) {
        fprintf(stderr, "cg pricing stage '%s': Gurobi error %d: %s\n",
                stage, ex.getErrorCode(), ex.getMessage().c_str());
        throw;
    }
}

// Canonical key of a pattern's punch set (up to translation), for deduplication.
vector<array<int, 3>> normalizedKey(const vector<Pt>& pts) {
    int mx = INT_MAX, my = INT_MAX;
    for (const Pt& p : pts) { mx = min(mx, p.x); my = min(my, p.y); }
    vector<array<int, 3>> key;
    for (const Pt& p : pts) key.push_back({p.x - mx, p.y - my, p.d});
    sort(key.begin(), key.end());
    return key;
}

}  // namespace

// ----------------------------------------------------------------------------
// Column generation driver.
// ----------------------------------------------------------------------------
std::vector<Cluster> generatePatternsCG(const Instance& I, const CGOptions& opt) {
    vector<Cluster> out;
    const int P = (int)I.presses.size();
    if (P == 0 || I.beams.empty()) return out;

    // Index the unique hole positions; each position serves one master row per
    // (beam, hole) that lies there.
    map<tuple<int, int, int>, int> positionId;
    vector<Position> positions;
    int rows = 0;
    for (const Beam& beam : I.beams) {
        for (const HoleSpec& h : beam.holes) {
            tuple<int, int, int> key{h.x, h.y, h.d};
            auto it = positionId.find(key);
            int id;
            if (it == positionId.end()) {
                id = (int)positions.size();
                positionId[key] = id;
                positions.push_back({h.x, h.y, h.d, {}});
            } else {
                id = it->second;
            }
            positions[id].rows.push_back(rows);
            ++rows;
        }
    }
    if (rows == 0) return out;

    const auto deadline = chrono::steady_clock::now()
                          + chrono::milliseconds((long)(opt.timeLimitSeconds * 1000.0));
    auto secondsLeft = [&]() {
        return chrono::duration<double>(deadline - chrono::steady_clock::now()).count();
    };

    try {
        GRBEnv env(true);
        env.set(GRB_IntParam_OutputFlag, 0);
        env.start();

        // A safe upper bound on the number of punches one pattern (and one
        // holder) can carry.
        vector<int> maxPunches(P);
        for (int i = 0; i < P; ++i) {
            const int g = max(1, I.g);
            maxPunches[i] = max(8, (I.presses[i].W / g) * (I.presses[i].H / g));
        }

        CoverMaster master(env, rows);
        set<pair<int, vector<array<int, 3>>>> seen;   // (holder, punch set) keys
        vector<Pattern> patterns;

        // ---- pricing loop
        int iter = 0;
        for (; iter < opt.maxIterations; ++iter) {
            const double left = secondsLeft();
            if (left <= 0.1) break;
            try { master.optimizeLP(min(10.0, left)); }
            catch (GRBException& ex) { fprintf(stderr, "cg master lp: Gurobi error %d\n", ex.getErrorCode()); return {}; }
            const vector<double> pi = master.coverageDuals();

            bool added = false;
            for (int i = 0; i < P; ++i) {
                Pattern p;
                bool okPricing;
                try {
                    okPricing = pricePattern(env, I, i, maxPunches[i], positions, pi,
                                             min(5.0, max(0.1, secondsLeft())), p);
                } catch (GRBException& ex) {
                    fprintf(stderr, "cg pricing (holder %d, iter %d): Gurobi error %d\n", i, iter, ex.getErrorCode());
                    return {};
                }
                if (!okPricing) continue;
                auto key = make_pair(i, normalizedKey(p.punches));
                if (!seen.insert(key).second) continue;    // duplicate column
                master.addColumn(p);
                patterns.push_back(p);
                added = true;
            }
            if (!added) break;                             // no negative reduced cost left
        }

        if (patterns.empty()) return out;

        // ---- final integer selection of the patterns
        vector<int> chosen;
        try {
            const double left = secondsLeft();
            if (left > 0.1 && master.fixBinary(min(20.0, left)))
                chosen = master.selectedColumns();
        } catch (GRBException& ex) {
            fprintf(stderr, "cg fixBinary: Gurobi error %d\n", ex.getErrorCode());
            chosen.clear();
        }
        if (chosen.empty()) {                              // fallback: keep every column
            chosen.resize(patterns.size());
            for (size_t c = 0; c < patterns.size(); ++c) chosen[c] = (int)c;
        }

        for (int c : chosen) {
            Cluster cluster;
            cluster.pts = patterns[c].punches;
            cluster.weight = 1;
            out.push_back(cluster);
        }

        if (getenv("HPP_VERBOSE"))
            fprintf(stdout, "\t\tcg: %d iterations, %d columns, %d selected\n",
                    iter, (int)patterns.size(), (int)chosen.size());
    } catch (GRBException& ex) {
        fprintf(stderr, "column generation: Gurobi error %d: %s\n", ex.getErrorCode(), ex.getMessage().c_str());
        return {};
    }
    return out;
}
