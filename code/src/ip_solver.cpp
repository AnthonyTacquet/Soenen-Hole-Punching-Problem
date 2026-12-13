// Stroke sequencing for one beam: preprocessing + windowed exact MILP re-optimisation (Gurobi C++ API).
//
// WHY THE OLD MODEL WAS SLOW
//   y[candidate][slot] with ~2400 candidates x ~120 slots = ~290k binaries (+ u), q ranging over the whole beam
//   (huge big-M), and interchangeable slots / copies => a very weak LP relaxation. Gurobi never gets past the MIP start.
//
// WHAT THIS FILE DOES INSTEAD
//   1. buildCatalog(): the hole -> (press, punch, shift) mapping and the candidate strokes are computed ONCE per
//      (layout, beam) and can be passed in (also usable by the heuristic / local search).
//   2. A schedule is cut at FULL stops (every press strokes). A full stop resets the whole machine state
//      (all holder offsets, beam position, time), so what lies between two full stops can be re-optimised
//      EXACTLY and independently:   minimise  T[next full stop] - T[previous full stop].
//   3. Each window only gets the holes that the warm schedule punches in it, the candidates restricted to those holes
//      and to the beam range [a_prev, a_next]  =>  ~100-300 binaries instead of ~290k, big-M is window-local.
//   4. Several passes with shifted cut points let holes migrate between neighbouring windows.
//   The result is never worse than `warm` (it is re-validated and only accepted if the cycle improves).
#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <map>
#include <tuple>

#include "schedule.h"

using namespace std;

// ------------------------------------------------------------------------------------------------
// preprocessing (no Gurobi needed)
// ------------------------------------------------------------------------------------------------
StrokeCatalog buildCatalog(const Instance& I, const Beam& B, const Layout& Ly) {
    StrokeCatalog cat;
    const int P = (int)I.presses.size();
    const int N = (int)B.holes.size();
    cat.force.resize(N);
    for (int h = 0; h < N; ++h) cat.force[h] = I.holeForce(B, B.holes[h].d);

    map<tuple<int, ll, ll>, vector<pair<int, int>>> groups;   // (press, shift) -> compatible (hole, punch) pairs
    vector<char> covered(N, 0);
    for (int h = 0; h < N; ++h)
        for (int i = 0; i < P; ++i) {
            const PressSpec& ps = I.presses[i];
            for (int p = 0; p < (int)Ly.p[i].size(); ++p) {
                const Pt& pt = Ly.p[i][p];
                if (pt.d != B.holes[h].d) continue;
                ll sx = B.holes[h].x - pt.x, sy = B.holes[h].y - pt.y;
                if (2 * llabs(sy) > ps.dy) continue;
                if (ps.base - sx + ps.dx / 2 < 0) continue;
                if (cat.force[h] > ps.maxForce) continue;
                groups[make_tuple(i, sx, sy)].push_back({h, p});
                covered[h] = 1;
            }
        }
    for (int h = 0; h < N; ++h) if (!covered[h]) cat.covered = false;
    for (auto& kv : groups) {
        const PressSpec& ps = I.presses[get<0>(kv.first)];
        ll sx = get<1>(kv.first), sy = get<2>(kv.first);
        ll lo = max<ll>(0, ps.base - sx - ps.dx / 2), hi = ps.base - sx + ps.dx / 2;
        if (hi < lo) continue;
        cat.cands.push_back({get<0>(kv.first), sx, sy, lo, hi, kv.second});
    }
    return cat;
}

#ifdef USE_GUROBI

#include "gurobi_c++.h"

namespace {

struct WinCand {
    int press;
    ll sx, sy, lo, hi;
    vector<pair<int, int>> hp;     // only pairs whose hole belongs to the window
};

struct Node {                      // state at one slot of the chain (constants for the fixed neighbours)
    GRBLinExpr T, q, z;
    vector<GRBLinExpr> w, ox, oy;
};

typedef chrono::steady_clock Clock;

// resident memory of this process in MB (Linux), for HPP_VERBOSE diagnostics
long rssMB() {
    FILE* f = fopen("/proc/self/status", "r");
    if (!f) return -1;
    char line[256];
    long kb = -1;
    while (fgets(line, sizeof line, f))
        if (sscanf(line, "VmRSS: %ld kB", &kb) == 1) break;
    fclose(f);
    return kb < 0 ? -1 : kb / 1024;
}

double secondsLeft(Clock::time_point deadline) {
    return chrono::duration<double>(deadline - Clock::now()).count();
}

// Re-optimise the free stops p+1 .. f-1 (p / f = indices of FULL stops, -1 = beam start / beam end).
// Returns true and fills `out` when the MILP found a solution (out may be better or equal; the caller checks).
bool solveWindow(GRBEnv& env, const Instance& I, const Beam& B, const StrokeCatalog& cat,
                 const vector<Stop>& stops, int p, int f, const IPOptions& opt, int maxFree, double timeLimit,
                 vector<Stop>& out, bool* optimal) {
    const int P = (int)I.presses.size();
    const int N = (int)B.holes.size();
    const ll tau = I.punchTime;
    const int first = p + 1;
    const int last = (f < 0) ? (int)stops.size() : f;       // exclusive
    const int S = last - first;
    if (S <= 0 || S > maxFree) return false;

    vector<char> inWin(N, 0);
    int nHoles = 0;
    for (int k = first; k < last; ++k)
        for (const PressStroke& ps : stops[k].strokes)
            for (auto& hp : ps.hp)
                if (!inWin[hp.first]) { inWin[hp.first] = 1; ++nHoles; }

    const ll aP = (p >= 0) ? stops[p].a : 0;
    ll aF = (f >= 0) ? stops[f].a : 0;
    if (f < 0) {
        for (auto& c : cat.cands) aF = max(aF, c.hi);
        aF = max(aF, stops.back().a);
    }

    // ---- window candidates (copies for force limited / coincident-hole candidates)
    vector<WinCand> wc;
    for (const StrokeCand& c : cat.cands) {
        ll lo = max(c.lo, aP), hi = min(c.hi, aF);
        if (lo > hi) continue;
        WinCand w{c.press, c.sx, c.sy, lo, hi, {}};
        ll fsum = 0;
        map<int, int> perPunch;
        int mult = 1;
        for (auto& hp : c.hp) {
            if (!inWin[hp.first]) continue;
            w.hp.push_back(hp);
            fsum += cat.force[hp.first];
            mult = max(mult, ++perPunch[hp.second]);
        }
        if (w.hp.empty()) continue;
        const ll mf = I.presses[c.press].maxForce;
        int copies = (int)max<ll>(mult, max<ll>(1, (fsum + mf - 1) / mf));
        for (int k = 0; k < copies; ++k) wc.push_back(w);
    }
    const int C = (int)wc.size();
    if (C == 0) return false;

    GRBModel m(env);
    m.set(GRB_DoubleParam_TimeLimit, timeLimit);
    m.set(GRB_IntParam_Threads, opt.threads);
    m.set(GRB_DoubleParam_IntFeasTol, 1e-9);
    m.set(GRB_DoubleParam_FeasibilityTol, 1e-9);
    try { m.set("NodeFileStart", "0.1"); } catch (GRBException&) {}      // spill the B&B tree to disk beyond 0.1 GB
    try { m.set("MemLimit", "1.5"); } catch (GRBException&) {}           // GB; aborts this window instead of the whole OS

    // ---- variables
    vector<vector<GRBVar>> y(C, vector<GRBVar>(S)), u(C);
    for (int c = 0; c < C; ++c) {
        for (int s = 0; s < S; ++s) y[c][s] = m.addVar(0, 1, 0, GRB_BINARY);
        for (size_t k = 0; k < wc[c].hp.size(); ++k) u[c].push_back(m.addVar(0, 1, 0, GRB_BINARY));
    }
    vector<GRBVar> z(S), q(S), T(S);
    vector<vector<GRBVar>> w(P, vector<GRBVar>(S)), ox(P, vector<GRBVar>(S)), oy(P, vector<GRBVar>(S));
    for (int s = 0; s < S; ++s) {
        z[s] = m.addVar(0, 1, 0, GRB_BINARY);
        q[s] = m.addVar((double)aP, (double)aF, 0, GRB_INTEGER);      // integer => rebuilt schedule == MILP
        T[s] = m.addVar(0, GRB_INFINITY, 0, GRB_CONTINUOUS);
        for (int i = 0; i < P; ++i) {
            const PressSpec& ps = I.presses[i];
            w[i][s] = m.addVar(0, 1, 0, GRB_BINARY);
            ox[i][s] = m.addVar(-(ps.dx / 2), ps.dx / 2, 0, GRB_CONTINUOUS);
            oy[i][s] = m.addVar(-(ps.dy / 2), ps.dy / 2, 0, GRB_CONTINUOUS);
        }
    }
    GRBVar Tend = m.addVar(0, GRB_INFINITY, 1.0, GRB_CONTINUOUS);   // objective: start of next full stop / makespan
    m.set(GRB_IntAttr_ModelSense, GRB_MINIMIZE);

    // ---- every window hole exactly once
    vector<GRBLinExpr> holeSum(N);
    for (int c = 0; c < C; ++c)
        for (size_t k = 0; k < wc[c].hp.size(); ++k) holeSum[wc[c].hp[k].first] += u[c][k];
    for (int h = 0; h < N; ++h) if (inWin[h]) m.addConstr(holeSum[h] == 1);

    // ---- per candidate
    for (int c = 0; c < C; ++c) {
        const WinCand& cd = wc[c];
        GRBLinExpr use = 0;
        for (int s = 0; s < S; ++s) use += y[c][s];
        m.addConstr(use <= 1);
        GRBLinExpr force = 0;
        map<int, GRBLinExpr> perPunch;
        map<int, int> cnt;
        for (size_t k = 0; k < cd.hp.size(); ++k) {
            m.addConstr(u[c][k] <= use);
            force += (double)cat.force[cd.hp[k].first] * u[c][k];
            perPunch[cd.hp[k].second] += u[c][k];
            ++cnt[cd.hp[k].second];
        }
        m.addConstr(force <= (double)I.presses[cd.press].maxForce);
        for (auto& kv : perPunch) if (cnt[kv.first] > 1) m.addConstr(kv.second <= 1);
        for (int s = 0; s < S; ++s) {                       // beam position inside the interval of the stroke
            m.addConstr(q[s] >= (double)cd.lo * y[c][s] + (double)aP * (1 - y[c][s]));
            m.addConstr(q[s] <= (double)cd.hi * y[c][s] + (double)aF * (1 - y[c][s]));
        }
    }

    // ---- per press and slot: activity and holder offsets
    for (int i = 0; i < P; ++i) {
        const PressSpec& ps = I.presses[i];
        const double My = (double)ps.dy + 1;
        const double Mx = (double)(ps.dx / 2) + (double)aF + (double)llabs(ps.base) + 1;   // window-local big-M
        for (int s = 0; s < S; ++s) {
            GRBLinExpr sumY = 0, sySum = 0, sxSum = 0;
            for (int c = 0; c < C; ++c)
                if (wc[c].press == i) {
                    sumY += y[c][s];
                    sySum += (double)wc[c].sy * y[c][s];
                    sxSum += (double)wc[c].sx * y[c][s];
                }
            m.addConstr(sumY == w[i][s]);
            m.addConstr(oy[i][s] - sySum <= My * (1 - w[i][s]));
            m.addConstr(oy[i][s] - sySum >= -My * (1 - w[i][s]));
            m.addConstr(ox[i][s] - q[s] + (double)ps.base - sxSum <= Mx * (1 - w[i][s]));
            m.addConstr(ox[i][s] - q[s] + (double)ps.base - sxSum >= -Mx * (1 - w[i][s]));
            m.addConstr(z[s] >= w[i][s]);
        }
    }
    for (int s = 0; s + 1 < S; ++s) {
        m.addConstr(z[s] >= z[s + 1]);
        m.addConstr(q[s + 1] >= q[s]);
    }

    // ---- timing chain  [fixed full stop p] -> slots -> [fixed full stop f]
    vector<Node> seq;
    auto fixedNode = [&](const Stop& st, GRBLinExpr Texpr) {
        Node n;
        n.T = Texpr; n.q = (double)st.a; n.z = 1.0;
        n.w.assign(P, GRBLinExpr(1.0)); n.ox.assign(P, GRBLinExpr(0.0)); n.oy.assign(P, GRBLinExpr(0.0));
        for (const PressStroke& ps : st.strokes) { n.ox[ps.press] = (double)ps.ox; n.oy[ps.press] = (double)ps.oy; }
        return n;
    };
    if (p >= 0) seq.push_back(fixedNode(stops[p], GRBLinExpr(0.0)));
    else m.addConstr(GRBLinExpr(T[0]) == 0.0);
    for (int s = 0; s < S; ++s) {
        Node n;
        n.T = T[s]; n.q = q[s]; n.z = z[s];
        for (int i = 0; i < P; ++i) { n.w.push_back(GRBLinExpr(w[i][s])); n.ox.push_back(GRBLinExpr(ox[i][s])); n.oy.push_back(GRBLinExpr(oy[i][s])); }
        seq.push_back(n);
    }
    if (f >= 0) seq.push_back(fixedNode(stops[f], GRBLinExpr(Tend)));
    else for (int s = 0; s < S; ++s) m.addConstr(Tend >= T[s] + (double)tau * z[s]);
    for (size_t k = 0; k + 1 < seq.size(); ++k) {
        const Node& a = seq[k];
        const Node& b = seq[k + 1];
        m.addConstr(b.T >= a.T + (double)tau * a.z + (double)I.feedPace * (b.q - a.q));
        for (int i = 0; i < P; ++i) {
            const double vd = I.holderPace;
            m.addConstr(b.T >= a.T + (double)tau * a.w[i] + vd * (b.ox[i] - a.ox[i]));
            m.addConstr(b.T >= a.T + (double)tau * a.w[i] + vd * (a.ox[i] - b.ox[i]));
            m.addConstr(b.T >= a.T + (double)tau * a.w[i] + vd * (b.oy[i] - a.oy[i]));
            m.addConstr(b.T >= a.T + (double)tau * a.w[i] + vd * (a.oy[i] - b.oy[i]));
        }
    }

    // ---- MIP start = current schedule of the window
    for (int c = 0; c < C; ++c) {
        for (int s = 0; s < S; ++s) y[c][s].set(GRB_DoubleAttr_Start, 0.0);
        for (auto& v : u[c]) v.set(GRB_DoubleAttr_Start, 0.0);
    }
    vector<char> used(C, 0);
    const ll Tbase = (p >= 0) ? stops[p].start : stops[first].start;
    for (int s = 0; s < S; ++s) {
        const Stop& st = stops[first + s];
        z[s].set(GRB_DoubleAttr_Start, 1.0);
        q[s].set(GRB_DoubleAttr_Start, (double)st.a);
        T[s].set(GRB_DoubleAttr_Start, (double)(st.start - Tbase));
        for (int i = 0; i < P; ++i) w[i][s].set(GRB_DoubleAttr_Start, 0.0);
        for (const PressStroke& ps : st.strokes) {
            w[ps.press][s].set(GRB_DoubleAttr_Start, 1.0);
            ox[ps.press][s].set(GRB_DoubleAttr_Start, (double)ps.ox);
            oy[ps.press][s].set(GRB_DoubleAttr_Start, (double)ps.oy);
            const ll sxn = ps.ox - st.a + I.presses[ps.press].base;
            for (int c = 0; c < C; ++c) {
                if (used[c] || wc[c].press != ps.press || wc[c].sx != sxn || wc[c].sy != ps.oy) continue;
                used[c] = 1;
                y[c][s].set(GRB_DoubleAttr_Start, 1.0);
                for (auto& hp : ps.hp)
                    for (size_t k = 0; k < wc[c].hp.size(); ++k)
                        if (wc[c].hp[k] == hp) u[c][k].set(GRB_DoubleAttr_Start, 1.0);
                break;
            }
        }
    }

    m.optimize();
    if (optimal) *optimal = (m.get(GRB_IntAttr_Status) == GRB_OPTIMAL);
    if (m.get(GRB_IntAttr_SolCount) == 0) return false;

    // ---- rebuild integer stops from the chosen candidates
    out.clear();
    for (int s = 0; s < S; ++s) {
        map<int, int> perPress;
        for (int c = 0; c < C; ++c)
            if (y[c][s].get(GRB_DoubleAttr_X) > 0.5) perPress[wc[c].press] = c;
        if (perPress.empty()) continue;
        ll lo = 0, hi = LLONG_MAX;
        for (auto& kv : perPress) { lo = max(lo, wc[kv.second].lo); hi = min(hi, wc[kv.second].hi); }
        if (lo > hi) return false;
        ll a = (ll)llround(q[s].get(GRB_DoubleAttr_X));
        a = max(lo, min(hi, a));
        Stop st;
        st.a = a;
        for (auto& kv : perPress) {
            const WinCand& cd = wc[kv.second];
            PressStroke ps;
            ps.press = kv.first;
            ps.oy = cd.sy;
            ps.ox = a - I.presses[kv.first].base + cd.sx;
            for (size_t k = 0; k < cd.hp.size(); ++k)
                if (u[kv.second][k].get(GRB_DoubleAttr_X) > 0.5) ps.hp.push_back(cd.hp[k]);
            if (!ps.hp.empty()) st.strokes.push_back(ps);
        }
        if (!st.strokes.empty()) out.push_back(st);
    }
    return true;
}

}  // namespace

BeamSchedule scheduleIP(const Instance& I, const Beam& B, const Layout& Ly, const BeamSchedule& warm,
                        const IPOptions& opt, const StrokeCatalog* catalog) {
    BeamSchedule best = warm;
    if (!warm.feasible || warm.stops.empty()) return best;
    StrokeCatalog local;
    if (!catalog) { local = buildCatalog(I, B, Ly); catalog = &local; }
    if (!catalog->covered) return best;

    const int P = (int)I.presses.size();
    const auto deadline = Clock::now() + chrono::milliseconds((long)(opt.totalTime * 1000));
    vector<Stop> stops = warm.stops;
    ll cycle = computeTimes(I, stops);
    int noGain = 0, windows = 0, optimalWindows = 0;

    try {
        GRBEnv env(true);
        env.set(GRB_IntParam_OutputFlag, 0);
        env.start();
        for (int pass = 0; pass < opt.passes && noGain < 2 && secondsLeft(deadline) > 0.05; ++pass) {
            computeTimes(I, stops);
            const int n = (int)stops.size();
            vector<int> full;                                      // full stops: both presses stroke
            for (int k = 0; k < n; ++k)
                if ((int)stops[k].strokes.size() == P) full.push_back(k);

            // Beam-position aware boundary cuts. The cycle time starts at the first
            // stroke, so the first stop wants to sit as late as possible (PWX joins)
            // and the last stop as early as possible (PW joins). For that the first
            // window must reach far enough for the holes near the beam's right edge to
            // have PWX candidates (a >= L - dx2/2 + W + dmin) and the last window must
            // start early enough for the holes near the left edge to have PW candidates
            // (a <= W + dmax). dmin / dmax = distance of the rightmost / leftmost hole
            // from the beam's right edge.
            bool longBeam = false;
            ll aFirst = 0, aLast = 0;
            int firstCut = -1, lastCut = -1;
            if (P == 2 && I.presses[1].dx > 0) {
                int xmin = INT_MAX, xmax = INT_MIN;
                for (const HoleSpec& h : B.holes) { xmin = min(xmin, h.x); xmax = max(xmax, h.x); }
                const ll dmin = -(ll)xmax, dmax = -(ll)xmin;
                aFirst = (ll)I.L - I.presses[1].dx / 2 + I.presses[1].W + dmin;
                aLast = dmax + I.presses[0].W;
                longBeam = aFirst <= aLast;
                if (longBeam) {
                    for (int k : full) if (stops[k].a >= aFirst) { firstCut = k; break; }
                    if (firstCut < 0 || firstCut > opt.maxEdgeStops)   // too far out: use the first full stop
                        firstCut = full.empty() ? -1 : full[0];
                    for (size_t j = full.size(); j-- > 0;)
                        if (stops[full[j]].a <= aLast) { lastCut = full[j]; break; }
                    if (firstCut > lastCut) longBeam = false;
                }
            }

            vector<int> cuts{-1};                                   // -1 = beam start; full stops every >= windowStops
            int prev = (pass % 2 == 0) ? -1 : -1 + opt.windowStops / 2;
            for (int k = 0; k < n; ++k) {
                if ((int)stops[k].strokes.size() != P) continue;
                if (longBeam) {
                    if ((int)cuts.size() == 1 && k < firstCut) continue;    // wait for the first cut
                    if ((int)cuts.size() > 1 && k > lastCut) break;         // the last window runs to the beam end
                } else {
                    if (k < opt.edgeInner || k >= n - opt.edgeInner) continue;
                }
                if (k - prev < opt.windowStops) continue;
                cuts.push_back(k); prev = k;
            }

            vector<Stop> res;
            for (size_t j = 0; j < cuts.size(); ++j) {
                const int a = cuts[j];
                const int b = (j + 1 < cuts.size()) ? cuts[j + 1] : -1;   // -1 = beam end
                const int lo = a + 1, hi = (b < 0) ? n : b;
                vector<Stop> sol;
                bool ok = false, isOpt = false;
                double left = secondsLeft(deadline);
                if (hi > lo && left > 0.05) {
                    const bool edge = (a < 0 || b < 0);       // first / last window: one press is often idle there
                    ok = solveWindow(env, I, B, *catalog, stops, a, b, opt, edge ? opt.maxEdgeStops : opt.maxFreeStops,
                                     min(edge ? opt.edgeTime : opt.windowTime, left), sol, &isOpt);
                    ++windows;
                    if (isOpt) ++optimalWindows;
                    if (getenv("HPP_VERBOSE")) cout << "    window [" << a << "," << b << ") free " << (hi - lo) << " ok " << ok << " opt " << isOpt << " rss " << rssMB() << " MB\n";
                }
                if (ok) res.insert(res.end(), sol.begin(), sol.end());
                else    res.insert(res.end(), stops.begin() + lo, stops.begin() + hi);
                if (b >= 0) res.push_back(stops[b]);
            }
            BeamSchedule cand;
            cand.stops = res;
            string why;
            if (!validateSchedule(I, B, Ly, cand, &why)) {          // never accept something the validator rejects
                cout << "IP window schedule rejected: " << why << "\n";
                ++noGain;
                continue;
            }
            if (cand.cycle < cycle) { cout << "  IP pass " << pass << ": " << cycle << " -> " << cand.cycle << "\n"; cycle = cand.cycle; stops = res; noGain = 0; }
            else ++noGain;
        }
    } catch (GRBException& ex) {
        cout << "Gurobi error: " << ex.getMessage() << "\n";
    }
    cout << "IP windows solved " << windows << " (optimal " << optimalWindows << "), heuristic " << warm.cycle << " -> " << cycle << "\n";
    best.stops = stops;
    validateSchedule(I, B, Ly, best, nullptr);
    return best;
}

// old signature kept so existing callers still compile
BeamSchedule scheduleIP(const Instance& I, const Beam& B, const Layout& Ly, const BeamSchedule& warm,
                        double timeLimit, int /*extraSlots*/, int threads) {
    IPOptions o;
    o.totalTime = timeLimit;
    o.threads = threads;
    return scheduleIP(I, B, Ly, warm, o, nullptr);
}

#endif  // USE_GUROBI