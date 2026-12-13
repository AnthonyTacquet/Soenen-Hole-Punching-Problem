#include "schedule.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <climits>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <sstream>

using namespace std;

static inline ll labs_(ll v) {
    return v < 0 ? -v : v;
}

ll computeTimes(const Instance& I, vector<Stop>& st) {
    const int P = (int)I.presses.size();
    vector<ll> lastEnd(P, 0), lox(P, 0), loy(P, 0);
    vector<char> has(P, 0);
    const ll tau = I.punchTime;
    ll end = 0;
    for (size_t k = 0; k < st.size(); ++k) {
        Stop& s = st[k];
        ll S = 0;
        if (k > 0) S = st[k - 1].start + tau + (ll)I.feedPace * (s.a - st[k - 1].a);
        for (const PressStroke& ps : s.strokes) {
            int i = ps.press;
            if (has[i])
                S = max(S, lastEnd[i] + (ll)I.holderPace * max(labs_(ps.ox - lox[i]), labs_(ps.oy - loy[i])));
        }
        s.start = S;
        for (const PressStroke& ps : s.strokes) {
            has[ps.press] = 1;
            lox[ps.press] = ps.ox;
            loy[ps.press] = ps.oy;
            lastEnd[ps.press] = S + tau;
        }
        end = S + tau;
    }
    return st.empty() ? 0 : end - st[0].start;
}

namespace {

// One stop option: the candidate strokes that punch holes together at beam position a.
struct Option {
    ll a = 0;
    vector<pair<int, vector<pair<int, int>>>> parts;   // (cand index, chosen pairs)
    int newCount = 0;
};

// One candidate stroke: everything one press can punch in one stroke with one rigid
// holder position (shift (sx, sy)); hp = the hole/punch pairs in hpPool[hpBegin..hpEnd).
struct Cand {
    int press, sx, sy;
    ll lo, hi;
    int hpBegin = 0, hpEnd = 0;
};

// packed (sx, sy) sort key
struct Quad { uint64_t key; int h, p; };

// segment tree over |hp| for "the biggest candidate in a lo-range" queries
struct SegTree {
    int sz = 0;
    vector<int> t;
    void build(const vector<int>& vals) {
        sz = 1;
        while (sz < (int)vals.size()) sz <<= 1;
        t.assign(2 * sz, 0);
        for (size_t i = 0; i < vals.size(); ++i) t[sz + i] = vals[i];
        for (int i = sz - 1; i > 0; --i) t[i] = max(t[2 * i], t[2 * i + 1]);
    }
    int query(int l, int r) const {
        int res = 0;
        for (l += sz, r += sz; l < r; l >>= 1, r >>= 1) {
            if (l & 1) res = max(res, t[l++]);
            if (r & 1) res = max(res, t[--r]);
        }
        return res;
    }
    int argmax(int node, int nl, int nr, int l, int r, int v) const {
        if (nr <= l || r <= nl || t[node] < v) return -1;
        if (node >= sz) return node - sz;
        int m = (nl + nr) >> 1;
        int res = argmax(2 * node, nl, m, l, r, v);
        return res >= 0 ? res : argmax(2 * node + 1, m, nr, l, r, v);
    }
    void set(int pos, int val) {
        pos += sz;
        t[pos] = val;
        for (pos >>= 1; pos > 0; pos >>= 1) t[pos] = max(t[2 * pos], t[2 * pos + 1]);
    }
};

// All big per-call buffers of scheduleHeuristic, kept per thread and reused across calls
// (each call would otherwise allocate ~700 KB of scratch).
struct Scratch {
    vector<Cand> cands;
    vector<pair<int, int>> hpPool;
    vector<Quad> quads;
    vector<int> hcOff, hcFlat, hcFill, heap;
    vector<ll> dl, f;
    vector<char> cov;
    vector<uint32_t> takenStamp;
    vector<vector<int>> pressCands, byLo;
    vector<SegTree> trees;
    vector<pair<int, int>> sel, s2, bsel;
    vector<int> zeroed;
    vector<Stop> stops;
    vector<ll> lastEnd, lox, loy;
    vector<char> has;
};

thread_local Scratch T;

}  // namespace

BeamSchedule scheduleHeuristic(const Instance& I, const Beam& B, const Layout& Ly, bool keepStops) {
    static bool traceInit = (getenv("HPP_TRACE") != nullptr);
    static int traceCount = 0;
    const auto traceT0 = chrono::steady_clock::now();
    BeamSchedule R;
    const int P = (int)I.presses.size();
    const int N = (int)B.holes.size();
    const ll tau = I.punchTime;

    // ---- 1. build candidates: per press, group (hole, punch) pairs with equal rigid-holder
    //         shift (sx, sy) = everything one press can punch in one stroke.
    auto& cands = T.cands;
    auto& hpPool = T.hpPool;
    cands.clear();
    hpPool.clear();

    // memoised force per diameter (holeForce does a linear scan per call)
    map<int, ll> forceMemo;
    auto forceFor = [&](int d) {
        auto it = forceMemo.find(d);
        if (it != forceMemo.end()) return it->second;
        return forceMemo[d] = I.holeForce(B, d);
    };

    auto& pressCands = T.pressCands;
    pressCands.assign(P, {});
    double traceTQuad = 0, traceTSort = 0, traceTGroup = 0;
    // punches grouped by diameter per press (the layout has few punches; grouping avoids
    // scanning all of them for every hole)
    vector<map<int, vector<int>>> byDiam(P);
    for (int i = 0; i < P; ++i)
        for (int p = 0; p < (int)Ly.p[i].size(); ++p)
            byDiam[i][Ly.p[i][p].d].push_back(p);
    for (int i = 0; i < P; ++i) {
        const PressSpec& ps = I.presses[i];
        const auto tA = chrono::steady_clock::now();
        auto& quads = T.quads;
        quads.clear();
        for (int h = 0; h < N; ++h) {
            const HoleSpec& ho = B.holes[h];
            auto it = byDiam[i].find(ho.d);
            if (it == byDiam[i].end())
                continue;
            for (int p : it->second) {
                const Pt& pt = Ly.p[i][p]; // Punch p in press i
                int sx = ho.x - pt.x;
                int sy = ho.y - pt.y;
                if (2 * abs(sy) > ps.dy)
                    continue;
                quads.push_back({((uint64_t)(uint32_t)(sx + (1 << 20)) << 32) | (uint32_t)(sy + (1 << 20)), h, p});
            }
        }
        const auto tB = chrono::steady_clock::now();
        sort(quads.begin(), quads.end(), [](const Quad& a, const Quad& b) { return a.key < b.key; });
        const auto tC = chrono::steady_clock::now();
        traceTQuad += chrono::duration<double, std::milli>(tB - tA).count();
        traceTSort += chrono::duration<double, std::milli>(tC - tB).count();
        for (size_t k = 0; k < quads.size();) {
            size_t j = k;
            while (j < quads.size() && quads[j].key == quads[k].key)
                ++j;
            int sx = (int)(int32_t)(quads[k].key >> 32) - (1 << 20);
            int sy = (int)(int32_t)(quads[k].key & 0xffffffffu) - (1 << 20);
            ll lo = (ll)ps.base - sx - ps.dx / 2;   // Minimum position of the beam
            ll hi = (ll)ps.base - sx + ps.dx / 2;   // Maximum position of the beam
            if (lo < 0)
                lo = 0;
            if (hi >= lo) {
                int hpBegin = (int)hpPool.size();
                for (size_t t = k; t < j; ++t) hpPool.push_back({quads[t].h, quads[t].p});
                pressCands[i].push_back((int)cands.size());
                cands.push_back({i, sx, sy, lo, hi, hpBegin, (int)hpPool.size()});
            }
            k = j;
        }
        traceTGroup += chrono::duration<double, std::milli>(chrono::steady_clock::now() - tC).count();
    }

    auto& dl = T.dl;
    auto& f = T.f;
    dl.assign(N, -1);
    f.resize(N);
    // hole -> cands as flat CSR (one allocation instead of N separate vectors)
    auto& hcOff = T.hcOff;
    auto& hcFlat = T.hcFlat;
    auto& hcFill = T.hcFill;
    hcOff.assign(N + 1, 0);

    for (int h = 0; h < N; ++h)
        f[h] = forceFor(B.holes[h].d);

    for (int c = 0; c < (int)cands.size(); ++c) {
        const Cand& cand = cands[c];
        const ll maxForce = I.presses[cand.press].maxForce;
        for (int t = cand.hpBegin; t < cand.hpEnd; ++t) {
            const int h = hpPool[t].first;
            if (f[h] > maxForce) continue;
            if (cand.hi > dl[h]) dl[h] = cand.hi;
            ++hcOff[h + 1];
        }
    }
    for (int h = 0; h < N; ++h) {
        hcOff[h + 1] += hcOff[h];
        if (dl[h] < 0)
            ++R.unreachable;
    }
    if (R.unreachable > 0)
        return R;
    hcFlat.resize(hcOff[N]);
    hcFill.resize(N);
    hcFill = hcOff;
    for (int c = 0; c < (int)cands.size(); ++c) {
        const Cand& cand = cands[c];
        const ll maxForce = I.presses[cand.press].maxForce;
        for (int t = cand.hpBegin; t < cand.hpEnd; ++t) {
            const int h = hpPool[t].first;
            if (f[h] > maxForce) continue;
            hcFlat[hcFill[h]++] = c;
        }
    }

    // ---- per-press interval structure for the variant-1 window search: cands sorted by
    //      lo plus a segment tree over |hp|, so "the biggest candidate in a lo-window"
    //      is an O(log n) query instead of a full scan.
    auto& byLo = T.byLo;
    auto& tree = T.trees;
    byLo.assign(P, {});
    if ((int)tree.size() < P) tree.resize(P);
    thread_local vector<int> vals;
    for (int q = 0; q < P; ++q) {
        // quads are grouped in increasing (sx, sy) order and rawLo = base - sx - dx/2 is
        // decreasing in sx -> the press-cand order reversed is exactly the rawLo order.
        byLo[q].assign(pressCands[q].rbegin(), pressCands[q].rend());
        vals.resize(byLo[q].size());
        for (size_t i = 0; i < byLo[q].size(); ++i) vals[i] = cands[byLo[q][i]].hpEnd - cands[byLo[q][i]].hpBegin;
        tree[q].build(vals);
    }
    auto candSize = [&](int c) { return cands[c].hpEnd - cands[c].hpBegin; };

    auto& cov = T.cov;
    cov.assign(N, 0);
    int remaining = N;
    ll aCur = 0;
    auto& stops = T.stops;
    stops.clear();

    const auto traceT1 = chrono::steady_clock::now();
    long traceIter = 0;
    long traceCandChecks = 0, tracePicks = 0, tracePickHp = 0, traceTreeVisits = 0;
    int traceNCands = (int)cands.size(), traceMaxHoleCands = 0, traceMaxPressCands = 0;
    for (int i = 0; i < P; ++i) traceMaxPressCands = max(traceMaxPressCands, (int)byLo[i].size());
    for (int h = 0; h < N; ++h) traceMaxHoleCands = max(traceMaxHoleCands, hcOff[h + 1] - hcOff[h]);

    // timing state of the partial schedule
    bool first = true;
    ll prevStart = 0, prevA = 0;
    auto& lastEnd = T.lastEnd;
    auto& lox = T.lox;
    auto& loy = T.loy;
    auto& has = T.has;
    lastEnd.assign(P, 0);
    lox.assign(P, 0);
    loy.assign(P, 0);
    has.assign(P, 0);
    bool haveFirst = false;
    ll firstS = 0, lastS = 0;

    // "taken" holes of the option being tried, via timestamps (O(1) clear)
    auto& takenStamp = T.takenStamp;
    takenStamp.assign(N, 0);
    uint32_t stampToken = 0;

    // scratch buffers reused across the whole function (no allocations in the inner loops)
    auto& selScratch = T.sel;
    auto& s2Scratch = T.s2;
    auto& bselScratch = T.bsel;
    auto& zeroed = T.zeroed;
    zeroed.clear();
    zeroed.reserve(64);

    auto startTime = [&](ll a, const Option& opt) {
        ll S = 0;
        if (!first)
            S = prevStart + tau + (ll)I.feedPace * (a - prevA);
        for (const auto& part : opt.parts) {
            const Cand& C = cands[part.first];
            int i = C.press;
            ll ox = a - I.presses[i].base + C.sx, oy = C.sy;
            // S is either time it takes for beam to move, or time it takes to move a holder for a stroke
            if (has[i])
                S = max(S, lastEnd[i] + (ll)I.holderPace * max(labs_(ox - lox[i]), labs_(oy - loy[i])));
        }
        return S;
    };

    // Collect the holes a candidate stroke would punch (respecting coverage, force and
    // "one punch per stroke"). firstHole >= 0 forces that hole to be included.
    auto pick = [&](const Cand& c, int firstHole, vector<pair<int, int>>& out) {
        out.clear();
        ll budget = I.presses[c.press].maxForce, used = 0;
        if (firstHole >= 0) {
            for (int t = c.hpBegin; t < c.hpEnd; ++t)
                if (hpPool[t].first == firstHole) {
                    if (f[firstHole] <= budget) {
                        out.push_back(hpPool[t]);
                        used += f[firstHole];
                    }
                    break;
                }
            if (out.empty())
                return;
        }
        for (int t = c.hpBegin; t < c.hpEnd; ++t) {
            const auto& pr = hpPool[t];
            int h = pr.first;
            if (h == firstHole || cov[h] || takenStamp[h] == stampToken)
                continue;
            bool dup = false;
            for (const auto& o : out)
                if (o.second == pr.second) { dup = true; break; }
            if (dup)
                continue;
            if (used + f[h] <= budget) {
                out.push_back(pr);
                used += f[h];
            }
        }
    };

    while (remaining > 0) {
        ++traceIter;
        // hstar = uncovered hole with the smallest deadline, and (m1, id1, m2) = the two
        // smallest deadlines among uncovered holes -> the dmin checks below become O(1).
        int hstar = -1, id1 = -1;
        ll m1 = LLONG_MAX, m2 = LLONG_MAX;
        for (int h = 0; h < N; ++h) {
            if (cov[h]) continue;
            ll d = dl[h];
            if (d < m1) { m2 = m1; m1 = d; id1 = h; }
            else if (d < m2) m2 = d;
        }
        hstar = id1;

        bool haveBest = false;
        double bestScore = -1;
        ll bestFinish = LLONG_MAX;
        Option bestOpt;
        Option opt;
        opt.parts.reserve(2);

        for (int k = hcOff[hstar]; k < hcOff[hstar + 1]; ++k) {
            int ci = hcFlat[k];
            for (int variant = 0; variant < 2; ++variant) {
                const Cand& A = cands[ci];
                ll lo = max(A.lo, aCur), hi = A.hi;
                if (lo > hi)
                    continue;

                if (++stampToken == 0) {
                    fill(takenStamp.begin(), takenStamp.end(), 0);
                    stampToken = 1;
                }
                pick(A, hstar, selScratch);
                if (selScratch.empty())
                    continue;

                for (const auto& pr : selScratch)
                    takenStamp[pr.first] = stampToken;

                opt.parts.resize(1);
                opt.parts[0].first = ci;
                opt.parts[0].second = selScratch;
                opt.newCount = (int)selScratch.size();
                if (variant == 1) {
                    for (int q = 0; q < P; ++q) {
                        if (q == A.press)
                            continue;
                        // cands of press q with C.lo <= hi and C.hi = rawLo + dx >= lo
                        //  <=>  rawLo in [lo - dx_q, hi]; byLo is sorted by rawLo.
                        ll rLo = lo - I.presses[q].dx;
                        auto keyLo = [&](int c) { return cands[c].hi - I.presses[q].dx; };
                        int L = (int)(lower_bound(byLo[q].begin(), byLo[q].end(), rLo,
                                                  [&](int c, ll key) { return keyLo(c) < key; }) - byLo[q].begin());
                        int R = (int)(upper_bound(byLo[q].begin(), byLo[q].end(), hi,
                                                  [&](ll key, int c) { return key < keyLo(c); }) - byLo[q].begin());
                        int bc = -1;
                        int bselSize = 0;
                        if (L < R) {
                            // visit the window's candidates biggest-first; stop when the
                            // remaining ones cannot beat bsel
                            zeroed.clear();
                            while (true) {
                                int mx = tree[q].query(L, R);
                                ++traceCandChecks;
                                if (mx <= bselSize)
                                    break;
                                int pos = tree[q].argmax(1, 0, tree[q].sz, L, R, mx);
                                tree[q].set(pos, 0);
                                zeroed.push_back(pos);
                                ++traceTreeVisits;
                                const Cand& C = cands[byLo[q][pos]];
                                pick(C, -1, s2Scratch);
                                ++tracePicks;
                                tracePickHp += C.hpEnd - C.hpBegin;
                                if ((int)s2Scratch.size() > bselSize) {
                                    bselSize = (int)s2Scratch.size();
                                    bc = byLo[q][pos];
                                    bselScratch = s2Scratch;
                                }
                            }
                            for (int pos : zeroed)
                                tree[q].set(pos, cands[byLo[q][pos]].hpEnd - cands[byLo[q][pos]].hpBegin);
                        }
                        if (bc >= 0) {
                            lo = max(lo, cands[bc].lo);
                            hi = min(hi, cands[bc].hi);
                            for (const auto& pr : bselScratch)
                                takenStamp[pr.first] = stampToken;

                            opt.newCount += (int)bselScratch.size();
                            opt.parts.push_back({bc, bselScratch});
                        }
                    }
                    if (opt.parts.size() == 1)
                        continue;   // identical to variant 0
                }
                // no remaining hole may become unreachable by moving the beam to a = lo
                ll dmin = (takenStamp[id1] == stampToken) ? m2 : m1;
                if (lo > dmin) continue;
                opt.a = lo;

                ll S = startTime(lo, opt);
                ll finish = S + tau;
                ll prevFinish = first ? 0 : prevStart + tau;
                double score = (double)opt.newCount / (double)(finish - prevFinish);
                if (!haveBest || score > bestScore + 1e-15 || (score > bestScore - 1e-15 && finish < bestFinish)) {
                    haveBest = true;
                    bestScore = score;
                    bestFinish = finish;
                    bestOpt.a = opt.a;
                    bestOpt.newCount = opt.newCount;
                    bestOpt.parts = opt.parts;      // assign reuses bestOpt's capacity
                }
            }
        }
        if (!haveBest) {                 // e.g. a hole too heavy to punch
            R.unreachable = remaining;
            return R;
        }

        if (keepStops) {
            Stop s;
            s.a = bestOpt.a;
            for (auto& part : bestOpt.parts) {
                const Cand& C = cands[part.first];
                PressStroke ps;
                ps.press = C.press;
                ps.ox = bestOpt.a - I.presses[C.press].base + C.sx;
                ps.oy = C.sy;
                ps.hp = part.second;
                for (auto& pr : ps.hp) { cov[pr.first] = 1; --remaining; }
                s.strokes.push_back(ps);
            }
            // update timing state
            ll S = startTime(bestOpt.a, bestOpt);
            for (auto& ps : s.strokes) {
                has[ps.press] = 1;
                lox[ps.press] = ps.ox;
                loy[ps.press] = ps.oy;
                lastEnd[ps.press] = S + tau;
            }
            prevStart = S;
            prevA = bestOpt.a;
            aCur = bestOpt.a;
            first = false;
            stops.push_back(s);
        } else {
            // lite mode: only the cycle time is needed, no Stop list
            for (auto& part : bestOpt.parts)
                for (auto& pr : part.second) { cov[pr.first] = 1; --remaining; }
            ll S = startTime(bestOpt.a, bestOpt);
            for (auto& part : bestOpt.parts) {
                const Cand& C = cands[part.first];
                int i = C.press;
                has[i] = 1;
                ll ox = bestOpt.a - I.presses[i].base + C.sx, oy = C.sy;
                lox[i] = ox;
                loy[i] = oy;
                lastEnd[i] = S + tau;
            }
            if (!haveFirst) { firstS = S; haveFirst = true; }
            lastS = S;
            prevStart = S;
            prevA = bestOpt.a;
            aCur = bestOpt.a;
            first = false;
        }
    }

    if (keepStops) {
        R.cycle = computeTimes(I, stops);
        R.stops = stops;
    } else {
        R.cycle = haveFirst ? lastS + tau - firstS : 0;
    }
    R.feasible = true;
    if (traceInit) {
        static double aggBuild = 0, aggGreedy = 0, aggQuad = 0, aggSort = 0, aggGroup = 0;
        static long aggChecks = 0, aggVisits = 0, aggIters = 0, aggCands = 0;
        const auto tEnd = chrono::steady_clock::now();
        double buildMs = chrono::duration<double, std::milli>(traceT1 - traceT0).count();
        double greedyMs = chrono::duration<double, std::milli>(tEnd - traceT1).count();
        aggBuild += buildMs; aggGreedy += greedyMs;
        aggQuad += traceTQuad; aggSort += traceTSort; aggGroup += traceTGroup;
        aggChecks += traceCandChecks; aggVisits += traceTreeVisits; aggIters += traceIter; aggCands += traceNCands;
        if (++traceCount % 1024 == 0)
            fprintf(stderr, "[trace#%d] avg: cands=%ld iters=%ld checks=%ld visits=%ld quad=%.2fms sort=%.2fms group=%.2fms build=%.2fms greedy=%.2fms (N=%d now)\n",
                    traceCount, aggCands / (traceCount), aggIters / (traceCount),
                    aggChecks / (traceCount), aggVisits / (traceCount),
                    aggQuad / (traceCount), aggSort / (traceCount), aggGroup / (traceCount),
                    aggBuild / (traceCount), aggGreedy / (traceCount), N);
    }
    return R;
}

bool validateSchedule(const Instance& I, const Beam& B, const Layout& Ly, BeamSchedule& s, string* why) {
    auto fail = [&](const string& m) { if (why) *why = m; return false; };
    const int N = (int)B.holes.size();
    vector<int> seen(N, 0);
    ll prevA = 0;
    for (size_t k = 0; k < s.stops.size(); ++k) {
        const Stop& st = s.stops[k];
        if (st.a < 0) return fail("negative beam position");
        if (k > 0 && st.a < prevA) return fail("beam moves backwards");
        prevA = st.a;
        vector<char> pressUsed(I.presses.size(), 0);
        for (const PressStroke& ps : st.strokes) {
            const PressSpec& pr = I.presses[ps.press];
            if (pressUsed[ps.press]) return fail("press used twice in one stop");
            pressUsed[ps.press] = 1;
            if (2 * labs_(ps.ox) > pr.dx) return fail("holder x travel exceeded");
            if (2 * labs_(ps.oy) > pr.dy) return fail("holder y travel exceeded");
            ll force = 0;
            vector<int> punchUsed(Ly.p[ps.press].size(), 0);
            if (ps.hp.empty()) return fail("empty stroke");
            for (auto& pr2 : ps.hp) {
                int h = pr2.first, p = pr2.second;
                if (h < 0 || h >= N) return fail("bad hole index");
                if (p < 0 || p >= (int)Ly.p[ps.press].size()) return fail("bad punch index");
                const HoleSpec& ho = B.holes[h];
                const Pt& pt = Ly.p[ps.press][p];
                if (pt.d != ho.d) return fail("diameter mismatch");
                if ((ll)ho.x + st.a != (ll)pr.base + ps.ox + pt.x) return fail("x mismatch between hole and punch");
                if ((ll)ho.y != ps.oy + pt.y) return fail("y mismatch between hole and punch");
                if (punchUsed[p]++) return fail("punch used twice in one stroke");
                force += I.holeForce(B, ho.d);
                ++seen[h];
            }
            if (force > pr.maxForce) return fail("press force exceeded");
        }
    }
    for (int h = 0; h < N; ++h) {
        if (seen[h] == 0) return fail("hole " + to_string(h) + " never punched");
        if (seen[h] > 1) return fail("hole " + to_string(h) + " punched more than once");
    }
    s.cycle = computeTimes(I, s.stops);
    s.feasible = true;
    return true;
}

Eval evaluateLayout(const Instance& I, const Layout& L) {
    Eval E;
    for (const Beam& b : I.beams) {
        BeamSchedule s = scheduleHeuristic(I, b, L, false);   // lite: cycle only
        if (s.feasible) E.cycle += s.cycle;
        else E.unreachable += max(1, s.unreachable);
    }
    return E;
}