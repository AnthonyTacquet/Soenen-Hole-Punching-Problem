// Exact stroke sequencing for one beam with a MILP (Gurobi C++ API).
// Only compiled when USE_GUROBI is defined.
//
// Slots s = 0..S-1 are the stops in beam order. Binary x[e][s] assigns the
// compatible (hole, punch) pair e to slot s. Continuous q[s] is the beam
// position, ox/oy[i][s] the holder offsets of press i, T[s] the start time of
// slot s.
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
#include "schedule/schedule.h"

using namespace std;

namespace {

// One compatible (hole, press, punch) assignment.
struct PairE {
    int hole, press, punch;
    ll sx, sy;   // required holder shift to align the punch with the hole
    ll lo, hi;   // beam position range where this assignment is possible
};

}  // namespace

BeamSchedule scheduleIP(const Instance& I, const Beam& B, const Layout& L, const BeamSchedule& warm,
                        double timeLimit, int extraSlots, int threads, unsigned seed) {
    BeamSchedule R;
    const int pressCount = (int)I.presses.size();
    const int holeCount = (int)B.holes.size();
    const ll strokeTime = I.punchTime;

    // ---- 1. Enumerate all compatible (hole, press, punch) pairs.
    vector<PairE> pairs;
    vector<vector<int>> holePairs(holeCount);
    ll maxBeamPos = 0;
    // Create triples
    for (int h = 0; h < holeCount; ++h) {
        for (int i = 0; i < pressCount; ++i) {
            for (int p = 0; p < (int)L.punches[i].size(); ++p) {
                const Pt& pt = L.punches[i][p];
                const PressSpec& press = I.presses[i];
                if (pt.d != B.holes[h].d) continue;

                ll sx = B.holes[h].x - pt.x, sy = B.holes[h].y - pt.y;
                if (2 * llabs(sy) > press.dy) continue;

                ll lo = max<ll>(0, press.base - sx - press.dx / 2);
                ll hi = press.base - sx + press.dx / 2;
                if (hi < lo) continue;

                holePairs[h].push_back((int)pairs.size());
                pairs.push_back({h, i, p, sx, sy, lo, hi});
                maxBeamPos = max(maxBeamPos, hi);
            }
        }
    }
    // A hole with no compatible pair can never be punched.
    for (int h = 0; h < holeCount; ++h)
        if (holePairs[h].empty())
            return R;

    // Number of slots. Without a warm start we need at most one stop per hole.
    // A feasible warm start lets us bound the slots more tightly.
    int slotCount = holeCount;
    if (warm.feasible)
        slotCount = min<int>(holeCount, (int)warm.stops.size() + extraSlots);

    const int pairCount = (int)pairs.size();

    // Building the model (adding ~pairCount*slotCount variables and ~4x as many
    // constraints) is not bounded by Gurobi's time limit. Estimate it from the
    // model size (deterministic) and leave only the remaining time for the
    // optimisation itself, so a task never exceeds its time budget.
    const double buildEstimate = (double)((ll)pairCount * slotCount) * 3.5e-5;   // ~35 us per binary variable
    const double solveLimit = timeLimit - buildEstimate;
    if (solveLimit < 0.5) {
        cerr << "  [scheduleIP] model too large for the time budget (" << pairCount
             << " pairs x " << slotCount << " slots), keeping heuristic schedule" << endl;
        return R;
    }

    try {
        GRBEnv env(true);
        env.set(GRB_IntParam_OutputFlag, 0);
        env.start();
        GRBModel m(env);
        m.set(GRB_DoubleParam_TimeLimit, solveLimit);
        m.set(GRB_IntParam_Threads, threads);
        m.set(GRB_IntParam_Seed, (int)seed);          // deterministic solve
        m.set(GRB_DoubleParam_IntFeasTol, 1e-9);      // big-M constraints need tight integrality
        m.set(GRB_DoubleParam_FeasibilityTol, 1e-9);

        // Decision variables.
        vector<vector<GRBVar>> x(pairCount, vector<GRBVar>(slotCount));
        for (int e = 0; e < pairCount; ++e)
            for (int s = 0; s < slotCount; ++s)
                x[e][s] = m.addVar(0, 1, 0, GRB_BINARY);

        vector<GRBVar> z(slotCount), q(slotCount), T(slotCount);   // active, beam pos, start time
        vector<vector<GRBVar>> w(pressCount, vector<GRBVar>(slotCount));          // press active
        vector<vector<GRBVar>> ox(pressCount, vector<GRBVar>(slotCount));         // holder x offset
        vector<vector<GRBVar>> oy(pressCount, vector<GRBVar>(slotCount));         // holder y offset
        for (int s = 0; s < slotCount; ++s) {
            z[s] = m.addVar(0, 1, 0, GRB_BINARY);
            q[s] = m.addVar(0, (double)maxBeamPos, 0, GRB_CONTINUOUS);
            T[s] = m.addVar(0, s == 0 ? 0.0 : GRB_INFINITY, 0, GRB_CONTINUOUS);
            for (int i = 0; i < pressCount; ++i) {
                const PressSpec& press = I.presses[i];
                w[i][s] = m.addVar(0, 1, 0, GRB_BINARY);
                ox[i][s] = m.addVar(-(press.dx / 2), press.dx / 2, 0, GRB_CONTINUOUS);
                oy[i][s] = m.addVar(-(press.dy / 2), press.dy / 2, 0, GRB_CONTINUOUS);
            }
        }
        GRBVar C = m.addVar(0, GRB_INFINITY, 1.0, GRB_CONTINUOUS);
        m.set(GRB_IntAttr_ModelSense, GRB_MINIMIZE);

        // ---- every hole exactly once.
        for (int h = 0; h < holeCount; ++h) {
            GRBLinExpr ex = 0;
            for (int e : holePairs[h])
                for (int s = 0; s < slotCount; ++s)
                    ex += x[e][s];
            m.addConstr(ex == 1);
        }

        // ---- every punch at most once per slot.
        map<pair<int, int>, vector<int>> byPunch;   // (press, punch) -> pair indices
        for (int e = 0; e < pairCount; ++e)
            byPunch[{pairs[e].press, pairs[e].punch}].push_back(e);
        for (auto& kv : byPunch)
            for (int s = 0; s < slotCount; ++s) {
                GRBLinExpr ex = 0;
                for (int e : kv.second)
                    ex += x[e][s];
                m.addConstr(ex <= 1);
            }

        // ---- force limit per press and slot.
        for (int i = 0; i < pressCount; ++i)
            for (int s = 0; s < slotCount; ++s) {
                GRBLinExpr ex = 0;
                for (int e = 0; e < pairCount; ++e)
                    if (pairs[e].press == i)
                        ex += (double)I.holeForce(B, B.holes[pairs[e].hole].d) * x[e][s];
                m.addConstr(ex <= (double)I.presses[i].maxForce);
            }

        // ---- activity flags: a slot is active if any press is, and once the
        //      beam stops (z = 0) it stays stopped.
        for (int s = 0; s < slotCount; ++s) {
            for (int e = 0; e < pairCount; ++e)
                m.addConstr(w[pairs[e].press][s] >= x[e][s]);
            for (int i = 0; i < pressCount; ++i)
                m.addConstr(z[s] >= w[i][s]);
            if (s + 1 < slotCount)
                m.addConstr(z[s] >= z[s + 1]);
        }

        // ---- geometry (big-M): when pair e is used in slot s, the holder
        //      offsets must place the punch exactly on the hole.
        for (int e = 0; e < pairCount; ++e) {
            const PairE& pe = pairs[e];
            const PressSpec& press = I.presses[pe.press];
            double My = (double)press.dy + 1;
            double k = (double)(press.base - pe.sx);
            double Mx = (double)maxBeamPos + press.dx / 2 + fabs(k) + 1;
            for (int s = 0; s < slotCount; ++s) {
                m.addConstr(oy[pe.press][s] - (double)pe.sy <= My * (1 - x[e][s]));
                m.addConstr(oy[pe.press][s] - (double)pe.sy >= -My * (1 - x[e][s]));
                m.addConstr(q[s] - ox[pe.press][s] - k <= Mx * (1 - x[e][s]));
                m.addConstr(q[s] - ox[pe.press][s] - k >= -Mx * (1 - x[e][s]));
            }
        }

        // ---- timing constraints between consecutive slots.
        for (int s = 0; s + 1 < slotCount; ++s) {
            m.addConstr(q[s + 1] >= q[s]);   // beam only moves forward
            m.addConstr(T[s + 1] >= T[s] + (double)strokeTime * z[s] + (double)I.feedPace * (q[s + 1] - q[s]));
            for (int i = 0; i < pressCount; ++i) {
                double vd = I.holderPace;
                // |offset[s+1] - offset[s]| via two inequalities per axis.
                m.addConstr(T[s + 1] >= T[s] + (double)strokeTime * w[i][s] + vd * (ox[i][s + 1] - ox[i][s]));
                m.addConstr(T[s + 1] >= T[s] + (double)strokeTime * w[i][s] + vd * (ox[i][s] - ox[i][s + 1]));
                m.addConstr(T[s + 1] >= T[s] + (double)strokeTime * w[i][s] + vd * (oy[i][s + 1] - oy[i][s]));
                m.addConstr(T[s + 1] >= T[s] + (double)strokeTime * w[i][s] + vd * (oy[i][s] - oy[i][s + 1]));
            }
        }
        for (int s = 0; s < slotCount; ++s)
            m.addConstr(C >= T[s] + (double)strokeTime * z[s]);

        // ---- MIP start from the heuristic schedule.
        if (warm.feasible) {
            for (int e = 0; e < pairCount; ++e)
                for (int s = 0; s < slotCount; ++s)
                    x[e][s].set(GRB_DoubleAttr_Start, 0.0);
            for (int s = 0; s < (int)warm.stops.size() && s < slotCount; ++s) {
                q[s].set(GRB_DoubleAttr_Start, (double)warm.stops[s].a);
                for (const PressStroke& ps : warm.stops[s].strokes)
                    for (auto& hp : ps.hp)
                        for (int e : holePairs[hp.first])
                            if (pairs[e].press == ps.press && pairs[e].punch == hp.second)
                                x[e][s].set(GRB_DoubleAttr_Start, 1.0);
            }
        }

        m.optimize();

        int status = m.get(GRB_IntAttr_Status);
        switch (status) {
            case GRB_OPTIMAL:        cout << "Optimal solution found\n"; break;
            case GRB_INFEASIBLE:     cout << "Model is infeasible\n"; break;
            case GRB_INF_OR_UNBD:    cout << "Model is infeasible or unbounded\n"; break;
            case GRB_UNBOUNDED:      cout << "Model is unbounded\n"; break;
            case GRB_TIME_LIMIT:     cout << "Time limit reached\n"; break;
            case GRB_INTERRUPTED:    cout << "Optimization interrupted\n"; break;
            default:                 cout << "Optimization status: " << status << '\n'; break;
        }

        if (m.get(GRB_IntAttr_SolCount) == 0)
            return R;

        // ---- Rebuild an exact integer schedule from the assignment.
        vector<Stop> stops;
        for (int s = 0; s < slotCount; ++s) {
            map<int, vector<int>> perPress;   // press -> pair indices used in this slot
            for (int e = 0; e < pairCount; ++e)
                if (x[e][s].get(GRB_DoubleAttr_X) > 0.5)
                    perPress[pairs[e].press].push_back(e);
            if (perPress.empty()) continue;

            // Intersect the feasible beam positions of every pair in this slot.
            ll lo = 0, hi = LLONG_MAX;
            for (auto& kv : perPress)
                for (int e : kv.second) {
                    lo = max(lo, pairs[e].lo);
                    hi = min(hi, pairs[e].hi);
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
                    // All pairs of one press in one slot must share the offset.
                    if (pairs[e].sy != ps.oy || a - I.presses[kv.first].base + pairs[e].sx != ps.ox)
                        return R;
                    ps.hp.push_back({pairs[e].hole, pairs[e].punch});
                }
                st.strokes.push_back(ps);
            }
            stops.push_back(st);
        }

        R.stops = stops;
        string why;
        if (!validateSchedule(I, B, L, R, &why)) {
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
