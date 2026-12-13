// Exact stroke sequencing for one beam with a MILP (Gurobi C++ API).
// Only compiled when USE_GUROBI is defined.
//
// Slots s = 0..S-1 are the stops in beam order. Binary x[e][s] assigns the compatible
// (hole, punch) pair e to slot s. Continuous q[s] is the beam position, ox/oy[i][s] the
// holder offsets of press i, T[s] the start time of slot s.
//   - each hole exactly once, each punch at most once per slot, force limit per press
//   - x[e][s] = 1  =>  oy[i][s] = hy - py   and   q[s] - ox[i][s] = base_i + px - hx   (big-M)
//   - q non-decreasing (the beam only moves forward)
//   - T[s+1] >= T[s] + tau*z[s] + feed_pace*(q[s+1]-q[s])
//   - T[s+1] >= T[s] + tau*w[i][s] + holder_pace*|o[i][s+1]-o[i][s]|  (per axis -> max of both axes)
//     (an idle holder has free offsets, so it can move "in advance" over several slots)
//   - minimise C >= T[s] + tau*z[s]
#ifdef USE_GUROBI

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <map>

#include "gurobi_c++.h"
#include "schedule.h"

using namespace std;

namespace {
struct PairE {
    int h, i, p;
    ll sx, sy, lo, hi;
};
}

BeamSchedule scheduleIP(const Instance& I, const Beam& B, const Layout& Ly, const BeamSchedule& warm,
                        double timeLimit, int extraSlots, int threads) {
    BeamSchedule R;
    const int P = (int)I.presses.size();
    const int N = (int)B.holes.size();
    const ll tau = I.punchTime;

    vector<PairE> pairs;
    vector<vector<int>> holePairs(N);
    ll QMAX = 0;
    for (int h = 0; h < N; ++h)
        for (int i = 0; i < P; ++i)
            for (int p = 0; p < (int)Ly.p[i].size(); ++p) {
                const Pt& pt = Ly.p[i][p];
                const PressSpec& ps = I.presses[i];
                if (pt.d != B.holes[h].d) continue;
                ll sx = B.holes[h].x - pt.x, sy = B.holes[h].y - pt.y;
                if (2 * llabs(sy) > ps.dy) continue;
                ll lo = max<ll>(0, ps.base - sx - ps.dx / 2), hi = ps.base - sx + ps.dx / 2;
                if (hi < lo) continue;
                holePairs[h].push_back((int)pairs.size());
                pairs.push_back({h, i, p, sx, sy, lo, hi});
                QMAX = max(QMAX, hi);
            }
    for (int h = 0; h < N; ++h) if (holePairs[h].empty()) return R;

    int S = N;
    if (warm.feasible) S = min<int>(N, (int)warm.stops.size() + extraSlots);
    const int E = (int)pairs.size();
    //if ((ll)E * S > 150000) {
    //    cerr << "Model too large for the time limit, continue using the heuristic" << endl;
    //    return R;      // model too large for the time limit: keep the heuristic
    //}

    try {
        GRBEnv env(true);
        env.set(GRB_IntParam_OutputFlag, 0);
        env.start();
        GRBModel m(env);
        m.set(GRB_DoubleParam_TimeLimit, timeLimit);
        m.set(GRB_IntParam_Threads, threads);
        m.set(GRB_DoubleParam_IntFeasTol, 1e-9);      // big-M constraints need tight integrality
        m.set(GRB_DoubleParam_FeasibilityTol, 1e-9);

        vector<vector<GRBVar>> x(E, vector<GRBVar>(S));
        for (int e = 0; e < E; ++e)
            for (int s = 0; s < S; ++s) x[e][s] = m.addVar(0, 1, 0, GRB_BINARY);
        vector<GRBVar> z(S), q(S), T(S);
        vector<vector<GRBVar>> w(P, vector<GRBVar>(S)), ox(P, vector<GRBVar>(S)), oy(P, vector<GRBVar>(S));
        for (int s = 0; s < S; ++s) {
            z[s] = m.addVar(0, 1, 0, GRB_BINARY);
            q[s] = m.addVar(0, (double)QMAX, 0, GRB_CONTINUOUS);
            T[s] = m.addVar(0, s == 0 ? 0.0 : GRB_INFINITY, 0, GRB_CONTINUOUS);
            for (int i = 0; i < P; ++i) {
                const PressSpec& ps = I.presses[i];
                w[i][s] = m.addVar(0, 1, 0, GRB_BINARY);
                ox[i][s] = m.addVar(-(ps.dx / 2), ps.dx / 2, 0, GRB_CONTINUOUS);
                oy[i][s] = m.addVar(-(ps.dy / 2), ps.dy / 2, 0, GRB_CONTINUOUS);
            }
        }
        GRBVar C = m.addVar(0, GRB_INFINITY, 1.0, GRB_CONTINUOUS);
        m.set(GRB_IntAttr_ModelSense, GRB_MINIMIZE);

        // every hole exactly once
        for (int h = 0; h < N; ++h) {
            GRBLinExpr ex = 0;
            for (int e : holePairs[h]) for (int s = 0; s < S; ++s) ex += x[e][s];
            m.addConstr(ex == 1);
        }
        // every punch at most once per slot; force limit per press and slot
        map<pair<int, int>, vector<int>> byPunch;
        for (int e = 0; e < E; ++e) byPunch[{pairs[e].i, pairs[e].p}].push_back(e);
        for (auto& kv : byPunch)
            for (int s = 0; s < S; ++s) {
                GRBLinExpr ex = 0;
                for (int e : kv.second) ex += x[e][s];
                m.addConstr(ex <= 1);
            }
        for (int i = 0; i < P; ++i)
            for (int s = 0; s < S; ++s) {
                GRBLinExpr ex = 0;
                for (int e = 0; e < E; ++e)
                    if (pairs[e].i == i) ex += (double)I.holeForce(B, B.holes[pairs[e].h].d) * x[e][s];
                m.addConstr(ex <= (double)I.presses[i].maxForce);
            }
        // activity
        for (int s = 0; s < S; ++s) {
            for (int e = 0; e < E; ++e) m.addConstr(w[pairs[e].i][s] >= x[e][s]);
            for (int i = 0; i < P; ++i) m.addConstr(z[s] >= w[i][s]);
            if (s + 1 < S) m.addConstr(z[s] >= z[s + 1]);
        }
        // geometry (big-M)
        for (int e = 0; e < E; ++e) {
            const PairE& pe = pairs[e];
            const PressSpec& ps = I.presses[pe.i];
            double My = (double)ps.dy + 1;
            double k = (double)(ps.base - pe.sx);
            double Mx = (double)QMAX + ps.dx / 2 + fabs(k) + 1;
            for (int s = 0; s < S; ++s) {
                m.addConstr(oy[pe.i][s] - (double)pe.sy <= My * (1 - x[e][s]));
                m.addConstr(oy[pe.i][s] - (double)pe.sy >= -My * (1 - x[e][s]));
                m.addConstr(q[s] - ox[pe.i][s] - k <= Mx * (1 - x[e][s]));
                m.addConstr(q[s] - ox[pe.i][s] - k >= -Mx * (1 - x[e][s]));
            }
        }
        // time
        for (int s = 0; s + 1 < S; ++s) {
            m.addConstr(q[s + 1] >= q[s]);
            m.addConstr(T[s + 1] >= T[s] + (double)tau * z[s] + (double)I.feedPace * (q[s + 1] - q[s]));
            for (int i = 0; i < P; ++i) {
                double vd = I.holderPace;
                m.addConstr(T[s + 1] >= T[s] + (double)tau * w[i][s] + vd * (ox[i][s + 1] - ox[i][s]));
                m.addConstr(T[s + 1] >= T[s] + (double)tau * w[i][s] + vd * (ox[i][s] - ox[i][s + 1]));
                m.addConstr(T[s + 1] >= T[s] + (double)tau * w[i][s] + vd * (oy[i][s + 1] - oy[i][s]));
                m.addConstr(T[s + 1] >= T[s] + (double)tau * w[i][s] + vd * (oy[i][s] - oy[i][s + 1]));
            }
        }
        for (int s = 0; s < S; ++s) m.addConstr(C >= T[s] + (double)tau * z[s]);

        // MIP start from the heuristic schedule
        if (warm.feasible) {
            for (int e = 0; e < E; ++e)
                for (int s = 0; s < S; ++s) x[e][s].set(GRB_DoubleAttr_Start, 0.0);
            for (int s = 0; s < (int)warm.stops.size() && s < S; ++s) {
                q[s].set(GRB_DoubleAttr_Start, (double)warm.stops[s].a);
                for (const PressStroke& ps : warm.stops[s].strokes)
                    for (auto& hp : ps.hp)
                        for (int e : holePairs[hp.first])
                            if (pairs[e].i == ps.press && pairs[e].p == hp.second)
                                x[e][s].set(GRB_DoubleAttr_Start, 1.0);
            }
        }

        m.optimize();

        int status = m.get(GRB_IntAttr_Status);

        switch (status) {
            case GRB_OPTIMAL:
                std::cout << "Optimal solution found\n";
                break;
            case GRB_INFEASIBLE:
                std::cout << "Model is infeasible\n";
                break;
            case GRB_INF_OR_UNBD:
                std::cout << "Model is infeasible or unbounded\n";
                break;
            case GRB_UNBOUNDED:
                std::cout << "Model is unbounded\n";
                break;
            case GRB_TIME_LIMIT:
                std::cout << "Time limit reached\n";
                break;
            case GRB_INTERRUPTED:
                std::cout << "Optimization interrupted\n";
                break;
            default:
                std::cout << "Optimization status: " << status << '\n';
                break;
        }

        if (m.get(GRB_IntAttr_SolCount) == 0) return R;

        // rebuild an exact integer schedule from the assignment
        vector<Stop> stops;
        for (int s = 0; s < S; ++s) {
            map<int, vector<int>> perPress;
            for (int e = 0; e < E; ++e)
                if (x[e][s].get(GRB_DoubleAttr_X) > 0.5) perPress[pairs[e].i].push_back(e);
            if (perPress.empty()) continue;
            ll lo = 0, hi = LLONG_MAX;
            for (auto& kv : perPress) {
                for (int e : kv.second) {
                    lo = max(lo, pairs[e].lo);
                    hi = min(hi, pairs[e].hi);
                }
            }

            if (lo > hi)
                return R;
            ll a = (ll)llround(q[s].get(GRB_DoubleAttr_X));
            a = max(lo, min(hi, a));
            Stop st;
            st.a = a;

            for (auto& kv : perPress) {
                PressStroke ps;
                ps.press = kv.first;
                ps.oy = pairs[kv.second[0]].sy;
                ps.ox = a - I.presses[kv.first].base + pairs[kv.second[0]].sx;

                for (int e : kv.second) {
                    if (pairs[e].sy != ps.oy || a - I.presses[kv.first].base + pairs[e].sx != ps.ox)
                        return R;
                    ps.hp.push_back({pairs[e].h, pairs[e].p});
                }
                st.strokes.push_back(ps);
            }
            stops.push_back(st);
        }
        R.stops = stops;
        string why;
        if (!validateSchedule(I, B, Ly, R, &why)) {
            R.feasible = false;
            return R;
        }

        return R;
    } catch (GRBException& ex) {
        std::cerr << "  [scheduleIP] Gurobi error: " << ex.getMessage() << "\n";
        return BeamSchedule();
    }
}

#endif  // USE_GUROBI