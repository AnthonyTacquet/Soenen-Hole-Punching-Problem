// Graph-colouring layout design + network-flow stroke scheduling (see gc_solver.h).
#include "gc_solver.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <climits>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <map>
#include <mutex>
#include <random>
#include <set>
#include <sstream>
#include <thread>
#include <vector>

#include <nlohmann/json.hpp>

#include "instance.h"
#include "layout.h"
#include "placement.h"
#include "schedule.h"

#ifdef USE_GUROBI
#include "gurobi_c++.h"
#endif

using namespace std;
using json = nlohmann::json;

namespace {

static inline ll labs_(ll v) { return v < 0 ? -v : v; }

struct Pt3 { int x, y, d; };

// ------------------------------------------------------------------------------------------------
// graph colouring: greedy clique partition of a beam's holes into co-punchable "patterns"
// ------------------------------------------------------------------------------------------------
bool conflict(const Instance& I, const Pt3& a, const Pt3& b) {
    ll dx = a.x - b.x, dy = a.y - b.y;
    if (dx * dx + dy * dy < (ll)I.g * I.g) return true;
    const PressSpec& ps = I.presses[0];
    int dmax = max(a.d, b.d);
    if (labs_(dx) + dmax > ps.W) return true;
    if (labs_(dy) + dmax > ps.H) return true;
    return false;
}

vector<vector<int>> extractPatterns(const Instance& I, const Beam& B) {
    const int N = (int)B.holes.size();
    vector<int> order(N);
    for (int i = 0; i < N; ++i) order[i] = i;
    sort(order.begin(), order.end(), [&](int a, int b) {
        if (B.holes[a].x != B.holes[b].x) return B.holes[a].x < B.holes[b].x;
        if (B.holes[a].y != B.holes[b].y) return B.holes[a].y < B.holes[b].y;
        return B.holes[a].d < B.holes[b].d;
    });
    vector<char> used(N, 0);
    vector<vector<int>> patterns;
    for (int oi = 0; oi < N; ++oi) {
        int anchor = order[oi];
        if (used[anchor]) continue;
        vector<int> pat{anchor};
        vector<Pt3> pts{{B.holes[anchor].x, B.holes[anchor].y, B.holes[anchor].d}};
        used[anchor] = 1;
        for (int oj = oi + 1; oj < N; ++oj) {
            int h = order[oj];
            if (used[h]) continue;
            Pt3 p{B.holes[h].x, B.holes[h].y, B.holes[h].d};
            bool ok = true;
            for (const Pt3& q : pts) if (conflict(I, p, q)) { ok = false; break; }
            if (!ok) continue;
            pts.push_back(p);
            // re-verify the whole set fits one holder (span + clearance)
            int x0 = INT_MAX, x1 = INT_MIN, y0 = INT_MAX, y1 = INT_MIN, dmax = 0;
            for (const Pt3& q : pts) {
                x0 = min(x0, q.x); x1 = max(x1, q.x);
                y0 = min(y0, q.y); y1 = max(y1, q.y); dmax = max(dmax, q.d);
            }
            const PressSpec& ps = I.presses[0];
            if ((ll)(x1 - x0) + dmax > ps.W || (ll)(y1 - y0) + dmax > ps.H) { pts.pop_back(); continue; }
            pat.push_back(h);
            used[h] = 1;
        }
        patterns.push_back(pat);
    }
    return patterns;
}

// ------------------------------------------------------------------------------------------------
// canonical pattern types, shared across beams
// ------------------------------------------------------------------------------------------------
struct PatternType {
    vector<Pt> punches;
    long long count = 0;
};

vector<Pt> normalized(vector<Pt> pts) {
    int mx = INT_MAX, my = INT_MAX;
    for (auto& p : pts) { mx = min(mx, p.x); my = min(my, p.y); }
    for (auto& p : pts) { p.x -= mx; p.y -= my; }
    sort(pts.begin(), pts.end(), [](const Pt& a, const Pt& b) {
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
        return a.d < b.d;
    });
    return pts;
}

string canonicalKey(const Instance&, const Beam& B, const vector<int>& pat) {
    vector<Pt3> pts;
    for (int h : pat) pts.push_back({B.holes[h].x, B.holes[h].y, B.holes[h].d});
    sort(pts.begin(), pts.end(), [](const Pt3& a, const Pt3& b) {
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
        return a.d < b.d;
    });
    ostringstream os;
    for (size_t i = 0; i < pts.size(); ++i)
        os << (i ? "|" : "") << (pts[i].x - pts[0].x) << "," << (pts[i].y - pts[0].y) << "," << pts[i].d;
    return os.str();
}

PatternType toPatternType(const Instance&, const Beam& B, const vector<int>& pat) {
    vector<Pt3> pts;
    for (int h : pat) pts.push_back({B.holes[h].x, B.holes[h].y, B.holes[h].d});
    sort(pts.begin(), pts.end(), [](const Pt3& a, const Pt3& b) {
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
        return a.d < b.d;
    });
    PatternType t;
    for (const Pt3& p : pts) t.punches.push_back({p.x - pts[0].x, p.y - pts[0].y, p.d});
    return t;
}

// ------------------------------------------------------------------------------------------------
// pattern merging: overlay B onto A to share coincident punches (reduces punch count)
// ------------------------------------------------------------------------------------------------
int bestOverlay(const Instance& I, const PatternType& A, const PatternType& B, PatternType& uni) {
    const PressSpec& ps = I.presses[0];
    int best = 0;
    for (const Pt& a : A.punches)
        for (const Pt& b : B.punches) {
            if (a.d != b.d) continue;
            int tx = a.x - b.x, ty = a.y - b.y;
            vector<Pt> u = A.punches;
            int coin = 0;
            bool ok = true;
            for (const Pt& q : B.punches) {
                Pt s{q.x + tx, q.y + ty, q.d};
                bool same = false;
                for (const Pt& e : A.punches)
                    if (e.d == s.d && e.x == s.x && e.y == s.y) { same = true; break; }
                if (same) { ++coin; continue; }
                for (const Pt& e : u) {
                    ll dx = s.x - e.x, dy = s.y - e.y;
                    if (dx * dx + dy * dy < (ll)I.g * I.g) { ok = false; break; }
                }
                if (!ok) break;
                u.push_back(s);
            }
            if (!ok || coin == 0) continue;
            int x0 = INT_MAX, x1 = INT_MIN, y0 = INT_MAX, y1 = INT_MIN, dmax = 0;
            for (const Pt& p : u) {
                x0 = min(x0, p.x); x1 = max(x1, p.x);
                y0 = min(y0, p.y); y1 = max(y1, p.y); dmax = max(dmax, p.d);
            }
            if ((ll)(x1 - x0) + dmax > ps.W || (ll)(y1 - y0) + dmax > ps.H) continue;
            if (coin > best) { best = coin; uni.punches = normalized(u); uni.count = A.count + B.count; }
        }
    return best;
}

vector<PatternType> mergePatterns(const Instance& I, vector<PatternType> pool) {
    sort(pool.begin(), pool.end(), [](const PatternType& a, const PatternType& b) {
        return a.count > b.count;
    });
    // Max punches per merged pattern: a pattern larger than this rarely fits on a holder
    // next to the reachability singles, so we keep merges small and share punches locally.
    const int MAX_MERGED = 6;
    vector<PatternType> result;
    for (const PatternType& p : pool) {
        int bestC = 0, bestIdx = -1;
        PatternType bestU;
        for (size_t i = 0; i < result.size(); ++i) {
            PatternType u;
            int c = bestOverlay(I, p, result[i], u);
            if (c > bestC && (int)u.punches.size() <= MAX_MERGED) { bestC = c; bestIdx = (int)i; bestU = u; }
        }
        if (bestC > 0) result[bestIdx] = bestU;
        else result.push_back(p);
    }
    return result;
}

// ------------------------------------------------------------------------------------------------
// placement of patterns on holders
// ------------------------------------------------------------------------------------------------
struct HolderBox {
    vector<Pt> punches;
    int W, H, g;
    HolderBox(int w, int h, int gg) : W(w), H(h), g(gg) {}
    bool inside(int x, int y, int d) const {
        return 2 * x >= d && 2 * x <= 2 * W - d && 2 * labs_(y) <= H - d;
    }
    int findSame(const vector<Pt>& cur, int x, int y, int d) const {
        for (size_t i = 0; i < cur.size(); ++i)
            if (cur[i].x == x && cur[i].y == y && cur[i].d == d) return (int)i;
        return -1;
    }
    bool collides(const vector<Pt>& cur, int x, int y) const {
        for (const Pt& q : cur) {
            ll dx = x - q.x, dy = y - q.y;
            if (dx * dx + dy * dy < (ll)g * g) return true;
        }
        return false;
    }
    bool tryPlace(const vector<Pt>& cur, const PatternType& t, int ax, int ay, vector<Pt>& out) const {
        out.clear();
        for (const Pt& q : t.punches) {
            int x = ax + q.x, y = ay + q.y;
            if (!inside(x, y, q.d)) return false;
            int same = findSame(cur, x, y, q.d);
            if (same >= 0) { out.push_back(cur[same]); continue; }
            if (collides(cur, x, y)) return false;
            out.push_back({x, y, q.d});
        }
        for (size_t i = 0; i < out.size(); ++i)
            for (size_t j = i + 1; j < out.size(); ++j) {
                ll dx = out[i].x - out[j].x, dy = out[i].y - out[j].y;
                if (dx * dx + dy * dy < (ll)g * g) return false;
            }
        return true;
    }
};

bool placeOnHolder(const Instance& I, int holder, const PatternType& t, Layout& L, int step) {
    const PressSpec& ps = I.presses[holder];
    HolderBox box(ps.W, ps.H, I.g);
    const vector<Pt>& cur = L.p[holder];
    int bestShare = -1;
    vector<Pt> bestOut;
    for (int ax = 0; ax <= ps.W; ax += step)
        for (int ay = -ps.H / 2; ay <= ps.H / 2; ay += step) {
            vector<Pt> out;
            if (!box.tryPlace(cur, t, ax, ay, out)) continue;
            int share = 0;
            for (const Pt& q : out) if (box.findSame(cur, q.x, q.y, q.d) >= 0) ++share;
            if (share > bestShare) { bestShare = share; bestOut = out; }
        }
    if (bestShare < 0) return false;
    for (const Pt& q : bestOut)
        if (box.findSame(L.p[holder], q.x, q.y, q.d) < 0)
            L.p[holder].push_back(q);
    return true;
}

bool addPunch(const Instance& I, Layout& L, int holder, int d, int step) {
    const PressSpec& ps = I.presses[holder];
    for (int x = d / 2; x <= ps.W - d / 2; x += step)
        for (int y = -(ps.H - d) / 2; y <= (ps.H - d) / 2; y += step) {
            bool ok = true;
            for (const Pt& p : L.p[holder]) {
                ll dx = x - p.x, dy = y - p.y;
                if (dx * dx + dy * dy < (ll)I.g * I.g) { ok = false; break; }
            }
            if (ok) { L.p[holder].push_back({x, y, d}); return true; }
        }
    return false;
}

// ------------------------------------------------------------------------------------------------
// candidate strokes
// ------------------------------------------------------------------------------------------------
struct Cand {
    int press;
    ll sx, sy, lo, hi;
    vector<pair<int, int>> hp;
};

vector<Cand> buildStrokeCandidates(const Instance& I, const Beam& B, const Layout& L) {
    vector<Cand> cands;
    const int P = (int)I.presses.size();
    const int N = (int)B.holes.size();
    map<tuple<int, ll, ll>, vector<pair<int, int>>> groups;
    for (int h = 0; h < N; ++h)
        for (int i = 0; i < P; ++i) {
            const PressSpec& ps = I.presses[i];
            for (int p = 0; p < (int)L.p[i].size(); ++p) {
                const Pt& pt = L.p[i][p];
                if (pt.d != B.holes[h].d) continue;
                ll sx = B.holes[h].x - pt.x, sy = B.holes[h].y - pt.y;
                if (2 * labs_(sy) > ps.dy) continue;
                if (ps.base - sx + ps.dx / 2 < 0) continue;
                if (I.holeForce(B, B.holes[h].d) > ps.maxForce) continue;
                groups[make_tuple(i, sx, sy)].push_back({h, p});
            }
        }
    for (auto& kv : groups) {
        const PressSpec& ps = I.presses[get<0>(kv.first)];
        ll sx = get<1>(kv.first), sy = get<2>(kv.first);
        ll lo = max<ll>(0, ps.base - sx - ps.dx / 2), hi = ps.base - sx + ps.dx / 2;
        if (hi < lo) continue;
        Cand c{get<0>(kv.first), sx, sy, lo, hi, kv.second};
        sort(c.hp.begin(), c.hp.end(), [](const pair<int, int>& a, const pair<int, int>& b) {
            if (a.second != b.second) return a.second < b.second;
            return a.first < b.first;
        });
        cands.push_back(c);
    }
    return cands;
}

// ------------------------------------------------------------------------------------------------
// Scheduling: minimum set cover / clique cover (the complement of graph colouring).
//
// A "stroke" is a candidate (press, shift) that punches a set of holes in one go. Picking the minimum
// number of strokes to cover every hole is a *minimum set cover* problem (equivalently a minimum
// clique cover = colouring the complement graph). It has a natural source -> stroke -> hole -> sink
// min-cost-flow shape, but the cost of a stroke is a *fixed charge* (1 per stroke used, regardless of
// how many holes it punches), which a linear flow cannot express. We therefore solve it exactly as a
// small integer program with Gurobi (y_c = stroke used, x_{c,h} = hole assigned to stroke).
// ------------------------------------------------------------------------------------------------
struct Rec { int press; ll sx, sy, lo, hi; vector<pair<int, int>> hp; };

PressStroke makeStroke(const Instance& I, const Rec& r, ll a) {
    PressStroke ps;
    ps.press = r.press;
    ps.ox = a - I.presses[r.press].base + r.sx;
    ps.oy = r.sy;
    ps.hp = r.hp;
    return ps;
}

// Select the minimum number of candidate strokes covering all holes, with a per-press balance bound.
bool selectStrokesMIP(const Instance& I, const Beam& B, const vector<Cand>& cands, int pressCap,
                      double timeLimit, vector<Rec>& recs) {
#ifdef USE_GUROBI
    const int P = (int)I.presses.size();
    const int N = (int)B.holes.size();
    const int M = (int)cands.size();
    try {
        GRBEnv env = GRBEnv(true);
        env.set(GRB_IntParam_OutputFlag, 0);
        env.set(GRB_DoubleParam_TimeLimit, timeLimit);
        env.set(GRB_IntParam_Threads, 1);
        env.start();
        GRBModel model(env);

        vector<GRBVar> y(M);
        for (int c = 0; c < M; ++c) y[c] = model.addVar(0.0, 1.0, 1.0, GRB_BINARY, "y");

        vector<map<int, GRBVar>> x(M);
        vector<GRBLinExpr> cover(N);
        for (int c = 0; c < M; ++c) {
            GRBLinExpr f;
            for (auto& pr : cands[c].hp) {
                int h = pr.first;
                GRBVar xv = model.addVar(0.0, 1.0, 0.0, GRB_BINARY, "x");
                x[c][h] = xv;
                cover[h] += xv;
                model.addConstr(xv <= y[c]);
                f += (double)I.holeForce(B, B.holes[h].d) * xv;
            }
            model.addConstr(f <= (double)I.presses[cands[c].press].maxForce);
        }
        for (int h = 0; h < N; ++h) model.addConstr(cover[h] == 1);
        for (int i = 0; i < P; ++i) {
            GRBLinExpr e;
            for (int c = 0; c < M; ++c) if (cands[c].press == i) e += y[c];
            model.addConstr(e <= pressCap);
        }

        model.optimize();
        int status = model.get(GRB_IntAttr_Status);
        if (status == GRB_INFEASIBLE || status == GRB_UNBOUNDED) return false;
        if (model.get(GRB_IntAttr_SolCount) == 0) return false;

        for (int c = 0; c < M; ++c) {
            if (y[c].get(GRB_DoubleAttr_X) < 0.5) continue;
            Rec r{cands[c].press, cands[c].sx, cands[c].sy, cands[c].lo, cands[c].hi, {}};
            for (auto& pr : cands[c].hp) {
                int h = pr.first;
                auto it = x[c].find(h);
                if (it != x[c].end() && it->second.get(GRB_DoubleAttr_X) > 0.5) r.hp.push_back(pr);
            }
            if (!r.hp.empty()) recs.push_back(r);
        }
        return true;
    } catch (GRBException& e) {
        cerr << "Gurobi error " << e.getErrorCode() << ": " << e.getMessage() << "\n";
        return false;
    }
#else
    (void)I; (void)B; (void)cands; (void)pressCap; (void)timeLimit; (void)recs;
    return false;
#endif
}

BeamSchedule scheduleFlow(const Instance& I, const Beam& B, const Layout& L, double mipTime) {
    BeamSchedule R;
    const int N = (int)B.holes.size();
    vector<Cand> cands = buildStrokeCandidates(I, B, L);

    vector<char> cover(N, 0);
    for (const Cand& c : cands) for (auto& pr : c.hp) cover[pr.first] = 1;
    for (int h = 0; h < N; ++h) if (!cover[h]) { R.unreachable += 1; }
    if (R.unreachable > 0) return R;

    vector<Rec> recs;
    // try balanced first, then fall back to unbounded per-press capacity
    if (!selectStrokesMIP(I, B, cands, N / 2 + 2, mipTime, recs))
        if (!selectStrokesMIP(I, B, cands, N, mipTime, recs)) { R.unreachable = N; return R; }

    // defensive force split (the MIP already enforces the force budget)
    vector<Rec> split;
    for (Rec r : recs) {
        ll budget = I.presses[r.press].maxForce, used = 0;
        Rec cur = r; cur.hp.clear();
        for (auto& pr : r.hp) {
            ll f = I.holeForce(B, B.holes[pr.first].d);
            if (used + f > budget && !cur.hp.empty()) { split.push_back(cur); cur.hp.clear(); used = 0; }
            cur.hp.push_back(pr); used += f;
        }
        if (!cur.hp.empty()) split.push_back(cur);
    }
    recs = split;

    // order PW (fixed position) and PWX (interval) and merge into stops
    vector<Rec> pw, pwx;
    for (const Rec& r : recs) (r.press == 0 ? pw : pwx).push_back(r);
    sort(pw.begin(), pw.end(), [](const Rec& a, const Rec& b) { return a.lo < b.lo; });
    sort(pwx.begin(), pwx.end(), [](const Rec& a, const Rec& b) { return a.lo < b.lo; });

    vector<Stop> stops;
    vector<char> pwUsed(pw.size(), 0);
    for (const Rec& x : pwx) {
        int best = -1; ll bestA = LLONG_MAX;
        for (size_t k = 0; k < pw.size(); ++k) {
            if (pwUsed[k]) continue;
            ll a = max(x.lo, pw[k].lo);
            if (a <= min(x.hi, pw[k].hi) && a < bestA) { bestA = a; best = (int)k; }
        }
        if (best >= 0) {
            pwUsed[best] = 1;
            Stop s; s.a = bestA;
            s.strokes.push_back(makeStroke(I, pw[best], s.a));
            s.strokes.push_back(makeStroke(I, x, s.a));
            stops.push_back(s);
        } else {
            Stop s; s.a = x.lo;
            s.strokes.push_back(makeStroke(I, x, s.a));
            stops.push_back(s);
        }
    }
    for (size_t k = 0; k < pw.size(); ++k)
        if (!pwUsed[k]) {
            Stop s; s.a = pw[k].lo;
            s.strokes.push_back(makeStroke(I, pw[k], s.a));
            stops.push_back(s);
        }
    sort(stops.begin(), stops.end(), [](const Stop& a, const Stop& b) { return a.a < b.a; });

    R.stops = stops;
    R.cycle = computeTimes(I, R.stops);
    R.feasible = true;
    if (getenv("HPP_VERBOSE"))
        cerr << "  [flow] " << recs.size() << " strokes -> " << stops.size() << " stops\n";
    return R;
}

// ------------------------------------------------------------------------------------------------
// layout design: colouring -> canonicalise -> merge -> place -> repair
// ------------------------------------------------------------------------------------------------
Layout designLayout(const Instance& I) {
    Layout L(I.presses.size());

    // collect the diameters used by any hole
    set<int> diams;
    for (const Beam& B : I.beams)
        for (const HoleSpec& h : B.holes) diams.insert(h.d);

    int step = max(1, I.g / 2);

    // 1. guarantee reachability: one punch per diameter per holder (a single punch of a
    //    diameter can reach every hole of that diameter via the holder y-offset and beam feed)
    for (int holder = 0; holder < (int)I.presses.size(); ++holder)
        for (int d : diams) addPunch(I, L, holder, d, step);

    // 2. patterns (graph colouring) for grouping several holes into one stroke
    map<string, PatternType> types;
    for (const Beam& B : I.beams) {
        vector<vector<int>> pats = extractPatterns(I, B);
        for (const vector<int>& pat : pats) {
            string key = canonicalKey(I, B, pat);
            if (!types.count(key)) { types[key] = toPatternType(I, B, pat); types[key].count = 0; }
            types[key].count += 1;
        }
    }
    vector<PatternType> pool;
    for (auto& kv : types) pool.push_back(kv.second);
    pool = mergePatterns(I, pool);
    sort(pool.begin(), pool.end(), [](const PatternType& a, const PatternType& b) {
        if (a.punches.size() != b.punches.size()) return a.punches.size() > b.punches.size();
        return a.count > b.count;
    });
    if (getenv("HPP_VERBOSE")) {
        cout << "  pattern pool after merge: " << pool.size() << "\n";
        for (size_t i = 0; i < min<size_t>(pool.size(), 12); ++i)
            cout << "    pattern " << i << ": " << pool[i].punches.size() << " punches, count " << pool[i].count << "\n";
    }

    for (const PatternType& t : pool) {
        int holder = (L.p[0].size() <= L.p[1].size()) ? 0 : 1;   // balance punches across holders
        if (!placeOnHolder(I, holder, t, L, step))
            placeOnHolder(I, 1 - holder, t, L, step);
    }

    // 3. coverage repair (safety net; step 1 already guarantees every diameter exists)
    for (const Beam& B : I.beams)
        for (size_t h = 0; h < B.holes.size(); ++h) {
            const HoleSpec& ho = B.holes[h];
            if (holeReachable(I, ho, L)) continue;
            bool added = false;
            for (int holder = 1; holder >= 0 && !added; --holder)
                added = addPunch(I, L, holder, ho.d, step);
        }

    return L;
}

// ------------------------------------------------------------------------------------------------
// JSON output (same shape as the existing solver)
// ------------------------------------------------------------------------------------------------
json strokeJson(const Instance& I, const BeamSchedule& s) {
    json arr = json::array();
    for (const Stop& st : s.stops) {
        for (const PressStroke& ps : st.strokes) {
            json stroke;
            stroke["start_time"] = st.start;
            stroke["press"] = I.presses[ps.press].name;
            stroke["beam_x"] = st.a;
            stroke["holder_position"] = {{"x", ps.ox}, {"y", ps.oy}};
            stroke["hits"] = json::array();
            for (const auto& hp : ps.hp)
                stroke["hits"].push_back({{"hole_id", hp.first}, {"punch_id", hp.second}});
            arr.push_back(stroke);
        }
    }
    return arr;
}

}  // namespace

// ------------------------------------------------------------------------------------------------
// top-level solver
// ------------------------------------------------------------------------------------------------
int solveGC(const std::string& inPath, const std::string& outPath, double minutes, unsigned seed) {
    const auto tStart = chrono::steady_clock::now();
    const double budgetSec = minutes * 60.0;
    Instance I;
    try {
        I = loadInstance(inPath);
    } catch (exception& ex) {
        cerr << "error: " << ex.what() << "\n";
        return 1;
    }
    cout << "instance " << I.name << ": " << I.beams.size() << " beams, " << I.presses.size() << " presses\n";

    Layout L = designLayout(I);
    string why;
    if (!layoutValid(I, L, &why)) {
        cerr << "layout invalid: " << why << "\n";
        return 2;
    }
    cout << "layout: " << L.p[0].size() << " punches on PW, " << L.p[1].size() << " on PWX\n";
    if (getenv("HPP_VERBOSE")) {
        for (size_t i = 0; i < I.presses.size(); ++i) {
            set<int> ds;
            for (const Pt& p : L.p[i]) ds.insert(p.d);
            cout << "  holder " << i << " diameters: ";
            for (int d : ds) cout << d << " ";
            cout << "\n";
        }
    }

    // ---- local search on the colouring seed: multi-start simulated annealing (4 independent
    //      seeds in parallel), then deterministic polish + diameter refinement on the best ----
    const vector<vector<Pt>> seedP = L.p;   // remember the colouring seed, used as a punch floor below
    {
        Items seedItems;
        for (size_t i = 0; i < L.p.size(); ++i)
            for (const Pt& p : L.p[i])
                seedItems.push_back({p.x, p.y, p.d, (int)i, (int)seedItems.size()});   // each punch = its own group

        auto at = [&](double frac) {
            return tStart + chrono::milliseconds((long)(budgetSec * frac * 1000.0));
        };

        const int NSTARTS = 8;   // annealing starts, run in waves of PAR to stay within the thread cap
        const int PAR = 4;
        const int WAVES = (NSTARTS + PAR - 1) / PAR;
        vector<Items> cand(NSTARTS);
        vector<Eval> candEval(NSTARTS);
        for (int wave = 0; wave < WAVES; ++wave) {
            auto dl = at(0.45 * (wave + 1) / WAVES);
            vector<thread> ws;
            for (int s = wave * PAR; s < min(NSTARTS, (wave + 1) * PAR); ++s)
                ws.emplace_back([&, s, dl]() {
                    mt19937 rng2(seed * 2654435761u + (unsigned)s * 1013904223u + 1);
                    cand[s] = anneal(I, seedItems, dl, rng2, candEval[s]);
                });
            for (auto& w : ws) w.join();
        }

        int best = 0;
        for (int s = 1; s < NSTARTS; ++s)
            if (candEval[s].cost() < candEval[best].cost()) best = s;

        Items items = cand[best];
        Eval eval = candEval[best];
        items = polish(I, items, at(0.50), eval);
        items = refineDiameters(I, items, at(0.52), eval);
        mt19937 rng(seed * 2654435761u + 1);
        repairCoverage(I, items, rng);
        L = toLayout(I, items);
        if (!layoutValid(I, L, &why)) {
            cerr << "layout invalid after refine: " << why << "\n";
            return 2;
        }

        // ---- punch floor: the anneal/polish can over-prune (the greedy objective does not see
        //      the single-hole-stroke penalty the MILP does), leaving holders too empty. Re-add
        //      the colouring seed's punches at their original (well-aligned) positions first,
        //      then fall back to any free spot, up to a fraction of the seed count.
        const double KEEP_FRAC = 0.9;
        const int step = max(1, I.g / 2);
        for (size_t i = 0; i < L.p.size(); ++i) {
            int target = max(10, (int)(seedP[i].size() * KEEP_FRAC));
            for (const Pt& sp : seedP[i]) {                  // re-add well-aligned seed punches
                if ((int)L.p[i].size() >= target) break;
                bool present = false;
                for (const Pt& q : L.p[i])
                    if (q.x == sp.x && q.y == sp.y && q.d == sp.d) { present = true; break; }
                if (present) continue;
                bool ok = true;
                for (const Pt& q : L.p[i]) {
                    ll dx = sp.x - q.x, dy = sp.y - q.y;
                    if (dx * dx + dy * dy < (ll)I.g * I.g) { ok = false; break; }
                }
                if (ok) L.p[i].push_back(sp);
            }
            while ((int)L.p[i].size() < target) {            // fallback: any free spot
                int bestD = -1, bestGap = 0;
                for (const Pt& sp : seedP[i]) {
                    int sc = 0, cc = 0;
                    for (const Pt& q : seedP[i]) if (q.d == sp.d) ++sc;
                    for (const Pt& q : L.p[i]) if (q.d == sp.d) ++cc;
                    if (sc - cc > bestGap) { bestGap = sc - cc; bestD = sp.d; }
                }
                if (bestD < 0 || !addPunch(I, L, (int)i, bestD, step)) break;
            }
        }
        if (!layoutValid(I, L, &why)) {
            cerr << "layout invalid after punch floor: " << why << "\n";
            return 2;
        }

        cout << "layout after refine: " << L.p[0].size() << " punches on PW, "
             << L.p[1].size() << " on PWX (best of " << NSTARTS << " starts)\n";
    }

    // schedule every beam independently, in parallel across all cores. Each Gurobi call
    // (the set-cover MIP and the scheduleIP refinement) keeps a single thread; the
    // parallelism is across beams, exactly like the original solver's worker pool.
    const int nBeams = (int)I.beams.size();
    vector<BeamSchedule> sched(nBeams);
    vector<ll> beamTime(nBeams, 0);
    vector<string> beamErr(nBeams);
    vector<char> beamOk(nBeams, 1);

    unsigned nThreads = std::thread::hardware_concurrency();
    if (nThreads == 0) nThreads = 4;
    nThreads = min(nThreads, 4u);            // hard cap: at most 4 worker threads active at once
    nThreads = max(1u, min(nThreads, (unsigned)nBeams));
    cout << "scheduling " << nBeams << " beams on " << nThreads << " threads\n";

    // Per-beam time budget from the remaining wall-clock budget, so a longer run actually
    // spends its time refining the IP instead of finishing early. Each beam gets its share
    // of the (CPU-seconds = wall-clock * threads) budget; the set-cover MIP gets a fraction
    // and the scheduleIP windowed MILP gets the rest.
    const double layoutSec = chrono::duration<double>(chrono::steady_clock::now() - tStart).count();
    const double schedSec = max(1.0, budgetSec - layoutSec);
    double perBeam = schedSec * (double)nThreads / max(1, nBeams);
    // perBeam <= schedSec already (nThreads <= nBeams), so no extra cap is needed;
    // the 0.5s floor only guards against absurdly small budgets.
    perBeam = max(0.5, perBeam);
    const double mipTime = min(perBeam * 0.15, 6.0);   // set-cover MIP (may run twice)
    const double ipTime = perBeam * 0.65;               // scheduleIP windowed MILP
    const auto globalDeadline = tStart + chrono::milliseconds((long)(budgetSec * 1000.0));
    cout << "per-beam budget: " << perBeam << "s (set-cover " << mipTime << "s, IP " << ipTime << "s)\n";

    atomic<int> next(0);
    mutex io;
    vector<thread> workers;
    for (unsigned t = 0; t < nThreads; ++t)
        workers.emplace_back([&]() {
            while (true) {
                int b = next++;
                if (b >= nBeams) break;
                BeamSchedule flow = scheduleFlow(I, I.beams[b], L, mipTime);
                BeamSchedule heur = scheduleHeuristic(I, I.beams[b], L);

                BeamSchedule best;
                if (flow.feasible && heur.feasible) best = (flow.cycle <= heur.cycle) ? flow : heur;
                else if (flow.feasible) best = flow;
                else best = heur;

#ifdef USE_GUROBI
                // exact Gurobi MILP refinement of the warm start (never returns something worse)
                if (chrono::steady_clock::now() < globalDeadline) {
                    IPOptions ipo;
                    ipo.totalTime = ipTime;              // seconds for this beam
                    ipo.windowTime = min(ipTime, 5.0);
                    ipo.threads = 1;
                    BeamSchedule ip = scheduleIP(I, I.beams[b], L, best, ipo);
                    if (ip.feasible && ip.cycle < best.cycle) best = ip;
                }
#endif

                if (!best.feasible) {
                    beamOk[b] = 0;
                    beamErr[b] = "infeasible (" + to_string(best.unreachable) + " unreachable)";
                } else {
                    string why2;
                    if (!validateSchedule(I, I.beams[b], L, best, &why2)) {
                        beamOk[b] = 0;
                        beamErr[b] = "invalid schedule: " + why2;
                    } else {
                        sched[b] = best;
                        beamTime[b] = best.cycle;
                    }
                }
                lock_guard<mutex> lk(io);
                cout << "  beam " << I.beams[b].name << ": cycle " << best.cycle
                     << " (flow " << (flow.feasible ? to_string(flow.cycle) : string("-"))
                     << ", heur " << (heur.feasible ? to_string(heur.cycle) : string("-")) << ")\n";
            }
        });
    for (auto& w : workers) w.join();

    ll total = 0;
    for (int b = 0; b < nBeams; ++b) {
        if (!beamOk[b]) {
            cerr << "beam " << I.beams[b].name << " " << beamErr[b] << "\n";
            return 2;
        }
        total += beamTime[b];
    }

    json out;
    out["instance"] = I.name;
    out["total_time"] = total;
    out["press_configs"] = json::array();
    for (size_t i = 0; i < I.presses.size(); ++i) {
        json jp;
        jp["press_name"] = I.presses[i].name;
        jp["punches"] = json::array();
        for (const Pt& p : L.p[i])
            jp["punches"].push_back({{"diameter", p.d}, {"x", p.x - I.presses[i].W / 2}, {"y", p.y}});
        out["press_configs"].push_back(jp);
    }
    out["beams"] = json::array();
    for (size_t b = 0; b < I.beams.size(); ++b) {
        json jb;
        jb["beam_time"] = sched[b].cycle;
        jb["strokes"] = strokeJson(I, sched[b]);
        out["beams"].push_back(jb);
    }

    ofstream f(outPath);
    if (!f) { cerr << "error: could not open output file: " << outPath << "\n"; return 1; }
    f << out.dump(2) << "\n";
    cout << "total time " << total << " -> " << outPath << "\n";
    cout << "DONE" << endl;
    return 0;
}
