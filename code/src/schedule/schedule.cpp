#include "schedule/schedule.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <climits>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <sstream>

using namespace std;

// Absolute value for 64-bit integers (the obvious name `llabs` exists in some
// standard libraries but is not portable, so we use our own).
static inline ll absll(ll v) {
    return v < 0 ? -v : v;
}

ll computeTimes(const Instance& I, vector<Stop>& stops) {
    const int pressCount = (int)I.presses.size();
    const ll strokeTime = I.punchTime;

    // Per press: when it finished its last stroke, and its last holder offset.
    vector<ll> lastEnd(pressCount, 0), lastOx(pressCount, 0), lastOy(pressCount, 0);
    vector<char> hasStroked(pressCount, 0);

    ll end = 0;
    for (size_t k = 0; k < stops.size(); ++k) {
        Stop& stop = stops[k];

        // Earliest start = max over:
        //   - the time the beam needs to feed to position stop.a (and the
        //     previous stroke finishing), and
        //   - for each participating press, the time its holder needs to travel
        //     from its previous offset to the required one.
        ll earliestStart = 0;
        if (k > 0)
            earliestStart = stops[k - 1].start + strokeTime
                + (ll)I.feedPace * (stop.a - stops[k - 1].a);
        for (const PressStroke& ps : stop.strokes) {
            int i = ps.press;
            if (hasStroked[i])
                earliestStart = max(earliestStart,
                    lastEnd[i] + (ll)I.holderPace * max(absll(ps.ox - lastOx[i]), absll(ps.oy - lastOy[i])));
        }
        stop.start = earliestStart;

        // Remember each participating press' new state.
        for (const PressStroke& ps : stop.strokes) {
            hasStroked[ps.press] = 1;
            lastOx[ps.press] = ps.ox;
            lastOy[ps.press] = ps.oy;
            lastEnd[ps.press] = earliestStart + strokeTime;
        }
        end = earliestStart + strokeTime;
    }
    return stops.empty() ? 0 : end - stops[0].start;
}

namespace {

// One stop option considered by the greedy scheduler.
struct StopOption {
    ll a = 0;                                        // beam position
    vector<pair<int, vector<pair<int, int>>>> strokes;   // (candidate index, chosen hole/punch pairs)
    int newCount = 0;                                // holes newly covered by this option
};

// One candidate stroke: everything one press can punch in one stroke with one
// rigid holder position (shift (sx, sy)). hp = the hole/punch pairs stored in
// hpPool[hpBegin..hpEnd).
struct Candidate {
    int press, sx, sy;         // press index and rigid-holder shift
    ll lo, hi;                 // beam position range where this stroke is possible
    int hpBegin = 0, hpEnd = 0;
};

// Packed (sx, sy) sort key used to group equal shifts.
struct ShiftKey { uint64_t key; int h, p; };

// Segment tree over |hp| (a max-tree) for "the biggest candidate in a lo-range"
// queries.
struct SegTree {
    int sz = 0;
    vector<int> t;
    void build(const vector<int>& vals) {
        sz = 1;
        while (sz < (int)vals.size())
            sz <<= 1; // Equals multiply by 2
        t.assign(2 * sz, 0);
        for (size_t i = 0; i < vals.size(); ++i)
            t[sz + i] = vals[i];
        for (int i = sz - 1; i > 0; --i)
            t[i] = max(t[2 * i], t[2 * i + 1]);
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
        if (nr <= l || r <= nl || t[node] < v)
            return -1;
        if (node >= sz)
            return node - sz;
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

// All big per-call buffers of scheduleHeuristic, kept per thread and reused
// across calls (each call would otherwise allocate ~700 KB of scratch).
struct Scratch {
    vector<Candidate> cands;
    vector<pair<int, int>> hpPool;   // packed (hole, punch) pairs of all candidates
    vector<ShiftKey> quads;

    // hole -> candidates as flat CSR (one allocation instead of N separate vectors)
    vector<int> holeCandStart, holeCandidates, holeCandFill;
    vector<ll> deadline;             // latest beam position at which a hole can still be punched
    vector<ll> forceOfHole;          // force needed to punch each hole

    vector<char> covered;
    vector<uint32_t> takenStamp;     // timestamp-based "taken" marker (O(1) clear)
    vector<vector<int>> pressCands, byLo;
    vector<SegTree> trees;

    vector<pair<int, int>> firstPicks, candidatePicks, bestPicks;
    vector<int> zeroedPositions;
    vector<Stop> stops;
    vector<ll> lastEnd, lastOx, lastOy;
    vector<char> hasStroked;
};

thread_local Scratch T;

}  // namespace

BeamSchedule scheduleHeuristic(const Instance& I, const Beam& B, const Layout& Ly, bool keepStops) {
    static bool traceInit = (getenv("HPP_TRACE") != nullptr);
    static int traceCount = 0;
    const auto traceT0 = chrono::steady_clock::now();

    BeamSchedule R;
    const int pressCount = (int)I.presses.size();
    const int holeCount = (int)B.holes.size();
    const ll strokeTime = I.punchTime;

    // ---- 1. Build candidates: per press, group (hole, punch) pairs with equal
    //         rigid-holder shift (sx, sy) = everything one press can punch in
    //         one stroke.
    auto& cands = T.cands;
    auto& hpPool = T.hpPool;
    cands.clear();
    hpPool.clear();

    // Memoised force per diameter (holeForce does a linear scan per call).
    map<int, ll> forceMemo;
    auto forceFor = [&](int d) {
        auto it = forceMemo.find(d);
        if (it != forceMemo.end()) return it->second;
        return forceMemo[d] = I.holeForce(B, d);
    };

    auto& pressCands = T.pressCands;
    pressCands.assign(pressCount, {});
    double traceTQuad = 0, traceTSort = 0, traceTGroup = 0;

    // Punches grouped by diameter per press (the layout has few punches;
    // grouping avoids scanning all of them for every hole).
    vector<map<int, vector<int>>> byDiam(pressCount);
    for (int i = 0; i < pressCount; ++i)
        for (int p = 0; p < (int)Ly.punches[i].size(); ++p)
            byDiam[i][Ly.punches[i][p].d].push_back(p);

    for (int i = 0; i < pressCount; ++i) {
        const PressSpec& press = I.presses[i];
        const auto tA = chrono::steady_clock::now();

        // Build the (shift, hole, punch) triples for this press.
        auto& quads = T.quads;
        quads.clear();
        for (int h = 0; h < holeCount; ++h) {
            const HoleSpec& hole = B.holes[h];
            auto it = byDiam[i].find(hole.d);
            if (it == byDiam[i].end())
                continue;
            for (int p : it->second) {
                const Pt& pt = Ly.punches[i][p];   // punch p in press i
                int sx = hole.x - pt.x;
                int sy = hole.y - pt.y;
                if (2 * abs(sy) > press.dy)
                    continue;
                // Pack (sx, sy) into one sortable 64-bit key (offsets are small). (1 << 20) is used for converting to unsigned
                quads.push_back({((uint64_t)(uint32_t)(sx + (1 << 20)) << 32) | (uint32_t)(sy + (1 << 20)), h, p});
            }
        }
        const auto tB = chrono::steady_clock::now();
        sort(quads.begin(), quads.end(), [](const ShiftKey& a, const ShiftKey& b) { return a.key < b.key; });
        const auto tC = chrono::steady_clock::now();
        traceTQuad += chrono::duration<double, std::milli>(tB - tA).count();
        traceTSort += chrono::duration<double, std::milli>(tC - tB).count();

        // Group equal shifts into one candidate stroke.
        for (size_t k = 0; k < quads.size();) {
            size_t j = k;
            // Find next group
            while (j < quads.size() && quads[j].key == quads[k].key)
                ++j;
            int sx = (int)(int32_t)(quads[k].key >> 32) - (1 << 20);
            int sy = (int)(int32_t)(quads[k].key & 0xffffffffu) - (1 << 20);
            ll lo = (ll)press.base - sx - press.dx / 2;   // minimum beam position
            ll hi = (ll)press.base - sx + press.dx / 2;   // maximum beam position
            if (lo < 0)
                lo = 0;
            if (hi >= lo) {
                int hpBegin = (int)hpPool.size();
                for (size_t t = k; t < j; ++t)
                    hpPool.push_back({quads[t].h, quads[t].p});
                pressCands[i].push_back((int)cands.size());
                cands.push_back({i, sx, sy, lo, hi, hpBegin, (int)hpPool.size()});
            }
            k = j;
        }
        traceTGroup += chrono::duration<double, std::milli>(chrono::steady_clock::now() - tC).count();
    }

    // ---- 2. Per-hole deadline (latest beam position) and the hole -> candidate
    //         index in a flat CSR layout.
    auto& deadline = T.deadline;
    auto& forceOfHole = T.forceOfHole;
    deadline.assign(holeCount, -1);
    forceOfHole.resize(holeCount);

    auto& holeCandStart = T.holeCandStart;
    auto& holeCandidates = T.holeCandidates;
    auto& holeCandFill = T.holeCandFill;
    holeCandStart.assign(holeCount + 1, 0);

    for (int h = 0; h < holeCount; ++h)
        forceOfHole[h] = forceFor(B.holes[h].d);

    for (int c = 0; c < (int)cands.size(); ++c) {
        const Candidate& cand = cands[c];
        const ll maxForce = I.presses[cand.press].maxForce;
        for (int t = cand.hpBegin; t < cand.hpEnd; ++t) {
            const int h = hpPool[t].first;
            if (forceOfHole[h] > maxForce) continue;
            if (cand.hi > deadline[h]) deadline[h] = cand.hi;
            ++holeCandStart[h + 1];
        }
    }
    for (int h = 0; h < holeCount; ++h) {
        holeCandStart[h + 1] += holeCandStart[h];
        if (deadline[h] < 0)
            ++R.unreachable;
    }
    if (R.unreachable > 0)
        return R;

    holeCandidates.resize(holeCandStart[holeCount]);
    holeCandFill.resize(holeCount);
    holeCandFill = holeCandStart;
    for (int c = 0; c < (int)cands.size(); ++c) {
        const Candidate& cand = cands[c];
        const ll maxForce = I.presses[cand.press].maxForce;
        for (int t = cand.hpBegin; t < cand.hpEnd; ++t) {
            const int h = hpPool[t].first;
            if (forceOfHole[h] > maxForce) continue;
            holeCandidates[holeCandFill[h]++] = c;
        }
    }

    // ---- 3. Per-press interval structure for the variant-1 window search:
    //         candidates sorted by lo, plus a segment tree over |hp| so "the
    //         biggest candidate in a lo-window" is an O(log n) query.
    auto& byLo = T.byLo;
    auto& tree = T.trees;
    byLo.assign(pressCount, {});
    if ((int)tree.size() < pressCount)
        tree.resize(pressCount);
    thread_local vector<int> vals;
    for (int q = 0; q < pressCount; ++q) {
        // The quads are grouped in increasing (sx, sy) order and
        // rawLo = base - sx - dx/2 is decreasing in sx -> the reversed
        // press-candidate order is exactly the rawLo order.
        byLo[q].assign(pressCands[q].rbegin(), pressCands[q].rend());
        vals.resize(byLo[q].size());
        for (size_t i = 0; i < byLo[q].size(); ++i)
            vals[i] = cands[byLo[q][i]].hpEnd - cands[byLo[q][i]].hpBegin;
        tree[q].build(vals);
    }

    auto& covered = T.covered;
    covered.assign(holeCount, 0);
    int remaining = holeCount;
    ll currentBeamPos = 0;

    auto& stops = T.stops;
    stops.clear();

    const auto traceT1 = chrono::steady_clock::now();
    long traceIter = 0;
    long traceCandChecks = 0, tracePicks = 0, tracePickHp = 0, traceTreeVisits = 0;
    int traceNCands = (int)cands.size();

    // ---- timing state of the partial schedule
    bool first = true;
    ll prevStart = 0, prevA = 0;
    auto& lastEnd = T.lastEnd;
    auto& lastOx = T.lastOx;
    auto& lastOy = T.lastOy;
    auto& hasStroked = T.hasStroked;
    lastEnd.assign(pressCount, 0);
    lastOx.assign(pressCount, 0);
    lastOy.assign(pressCount, 0);
    hasStroked.assign(pressCount, 0);
    bool haveFirst = false;
    ll firstS = 0, lastS = 0;

    // "taken" holes of the option being tried, via timestamps (O(1) clear).
    auto& takenStamp = T.takenStamp;
    takenStamp.assign(holeCount, 0);
    uint32_t stampToken = 0;

    // Scratch buffers reused across the whole function (no allocations in the
    // inner loops).
    auto& firstPicks = T.firstPicks;
    auto& candidatePicks = T.candidatePicks;
    auto& bestPicks = T.bestPicks;
    auto& zeroedPositions = T.zeroedPositions;
    zeroedPositions.clear();
    zeroedPositions.reserve(64);

    // Earliest start time of a stop option at beam position a.
    auto startTime = [&](ll a, const StopOption& opt) {
        ll S = 0;
        if (!first)
            S = prevStart + strokeTime + (ll)I.feedPace * (a - prevA);
        for (const auto& stroke : opt.strokes) {
            const Candidate& C = cands[stroke.first];
            int i = C.press;
            ll ox = a - I.presses[i].base + C.sx, oy = C.sy;
            // S is the max of the beam-feed time and the holder-travel time of
            // this press to reach its required offset.
            if (hasStroked[i])
                S = max(S, lastEnd[i] + (ll)I.holderPace * max(absll(ox - lastOx[i]), absll(oy - lastOy[i])));
        }
        return S;
    };

    // Collect the holes a candidate stroke would punch (respecting coverage,
    // force and "one punch per stroke"). firstHole >= 0 forces that hole to be
    // included.
    auto pick = [&](const Candidate& c, int firstHole, vector<pair<int, int>>& out) {
        out.clear();
        ll budget = I.presses[c.press].maxForce, used = 0;
        if (firstHole >= 0) {
            for (int t = c.hpBegin; t < c.hpEnd; ++t)
                if (hpPool[t].first == firstHole) {
                    if (forceOfHole[firstHole] <= budget) {
                        out.push_back(hpPool[t]);
                        used += forceOfHole[firstHole];
                    }
                    break;
                }
            if (out.empty())
                return;
        }
        for (int t = c.hpBegin; t < c.hpEnd; ++t) {
            const auto& pr = hpPool[t];
            int h = pr.first;
            if (h == firstHole || covered[h] || takenStamp[h] == stampToken)
                continue;
            bool dup = false;
            for (const auto& o : out)
                if (o.second == pr.second) { dup = true; break; }
            if (dup)
                continue;
            if (used + forceOfHole[h] <= budget) {
                out.push_back(pr);
                used += forceOfHole[h];
            }
        }
    };

    // ---- 4. Greedy construction: repeatedly schedule the stop that covers the
    //         most holes per unit of time, without making any hole unreachable.
    while (remaining > 0) {
        ++traceIter;

        // nextHole = uncovered hole with the smallest deadline; also keep the
        // two smallest deadlines so the dmin checks below are O(1).
        int nextHole = -1, minDeadlineHole = -1;
        ll minDeadline = LLONG_MAX, secondMinDeadline = LLONG_MAX;
        for (int h = 0; h < holeCount; ++h) {
            if (covered[h]) continue;
            ll d = deadline[h];
            if (d < minDeadline) {
                secondMinDeadline = minDeadline;
                minDeadline = d;
                minDeadlineHole = h;
            } else if (d < secondMinDeadline) {
                secondMinDeadline = d;
            }
        }
        nextHole = minDeadlineHole;

        bool haveBest = false;
        double bestScore = -1;
        ll bestFinish = LLONG_MAX;
        StopOption bestOpt;
        StopOption opt;
        opt.strokes.reserve(2);

        for (int k = holeCandStart[nextHole]; k < holeCandStart[nextHole + 1]; ++k) {
            int ci = holeCandidates[k];
            // variant 0: only this candidate. variant 1: also try to add a
            // second press' candidate stroke at the same beam position.
            for (int variant = 0; variant < 2; ++variant) {
                const Candidate& A = cands[ci];
                ll lo = max(A.lo, currentBeamPos), hi = A.hi;
                if (lo > hi)
                    continue;

                if (++stampToken == 0) {
                    fill(takenStamp.begin(), takenStamp.end(), 0);
                    stampToken = 1;
                }
                pick(A, nextHole, firstPicks);
                if (firstPicks.empty())
                    continue;

                for (const auto& pr : firstPicks)
                    takenStamp[pr.first] = stampToken;

                opt.strokes.resize(1);
                opt.strokes[0].first = ci;
                opt.strokes[0].second = firstPicks;
                opt.newCount = (int)firstPicks.size();

                if (variant == 1) {
                    // Look for the best candidate of every other press that can
                    // stroke at the same beam position.
                    for (int q = 0; q < pressCount; ++q) {
                        if (q == A.press)
                            continue;
                        // candidates of press q with C.lo <= hi and
                        // C.hi = rawLo + dx >= lo  <=>  rawLo in [lo - dx_q, hi];
                        // byLo is sorted by rawLo.
                        ll rLo = lo - I.presses[q].dx;
                        auto keyLo = [&](int c) { return cands[c].hi - I.presses[q].dx; };
                        int L = (int)(lower_bound(byLo[q].begin(), byLo[q].end(), rLo,
                                                  [&](int c, ll key) { return keyLo(c) < key; }) - byLo[q].begin());
                        int R = (int)(upper_bound(byLo[q].begin(), byLo[q].end(), hi,
                                                  [&](ll key, int c) { return key < keyLo(c); }) - byLo[q].begin());
                        int bestCand = -1;
                        int bestSize = 0;
                        if (L < R) {
                            // Visit the window's candidates biggest-first; stop
                            // when the remaining ones cannot beat bestSize.
                            zeroedPositions.clear();
                            while (true) {
                                int mx = tree[q].query(L, R);
                                ++traceCandChecks;
                                if (mx <= bestSize)
                                    break;
                                int pos = tree[q].argmax(1, 0, tree[q].sz, L, R, mx);
                                tree[q].set(pos, 0);
                                zeroedPositions.push_back(pos);
                                ++traceTreeVisits;
                                const Candidate& C = cands[byLo[q][pos]];
                                pick(C, -1, candidatePicks);
                                ++tracePicks;
                                tracePickHp += C.hpEnd - C.hpBegin;
                                if ((int)candidatePicks.size() > bestSize) {
                                    bestSize = (int)candidatePicks.size();
                                    bestCand = byLo[q][pos];
                                    bestPicks = candidatePicks;
                                }
                            }
                            for (int pos : zeroedPositions)
                                tree[q].set(pos, cands[byLo[q][pos]].hpEnd - cands[byLo[q][pos]].hpBegin);
                        }
                        if (bestCand >= 0) {
                            lo = max(lo, cands[bestCand].lo);
                            hi = min(hi, cands[bestCand].hi);
                            for (const auto& pr : bestPicks)
                                takenStamp[pr.first] = stampToken;

                            opt.newCount += (int)bestPicks.size();
                            opt.strokes.push_back({bestCand, bestPicks});
                        }
                    }
                    if (opt.strokes.size() == 1)
                        continue;   // identical to variant 0
                }

                // No remaining hole may become unreachable by moving the beam to a = lo.
                ll dmin = (takenStamp[minDeadlineHole] == stampToken) ? secondMinDeadline : minDeadline;
                if (lo > dmin) continue;
                opt.a = lo;

                ll S = startTime(lo, opt);
                ll finish = S + strokeTime;
                ll prevFinish = first ? 0 : prevStart + strokeTime;
                double score = (double)opt.newCount / (double)(finish - prevFinish);
                if (!haveBest || score > bestScore + 1e-15 || (score > bestScore - 1e-15 && finish < bestFinish)) {
                    haveBest = true;
                    bestScore = score;
                    bestFinish = finish;
                    bestOpt.a = opt.a;
                    bestOpt.newCount = opt.newCount;
                    bestOpt.strokes = opt.strokes;      // assign reuses bestOpt's capacity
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
            for (auto& stroke : bestOpt.strokes) {
                const Candidate& C = cands[stroke.first];
                PressStroke ps;
                ps.press = C.press;
                ps.ox = bestOpt.a - I.presses[C.press].base + C.sx;
                ps.oy = C.sy;
                ps.hp = stroke.second;
                for (auto& pr : ps.hp) { covered[pr.first] = 1; --remaining; }
                s.strokes.push_back(ps);
            }
            // Update the timing state.
            ll S = startTime(bestOpt.a, bestOpt);
            for (auto& ps : s.strokes) {
                hasStroked[ps.press] = 1;
                lastOx[ps.press] = ps.ox;
                lastOy[ps.press] = ps.oy;
                lastEnd[ps.press] = S + strokeTime;
            }
            prevStart = S;
            prevA = bestOpt.a;
            currentBeamPos = bestOpt.a;
            first = false;
            stops.push_back(s);
        } else {
            // Lite mode: only the cycle time is needed, no Stop list.
            for (auto& stroke : bestOpt.strokes)
                for (auto& pr : stroke.second) { covered[pr.first] = 1; --remaining; }
            ll S = startTime(bestOpt.a, bestOpt);
            for (auto& stroke : bestOpt.strokes) {
                const Candidate& C = cands[stroke.first];
                int i = C.press;
                hasStroked[i] = 1;
                ll ox = bestOpt.a - I.presses[i].base + C.sx, oy = C.sy;
                lastOx[i] = ox;
                lastOy[i] = oy;
                lastEnd[i] = S + strokeTime;
            }
            if (!haveFirst) { firstS = S; haveFirst = true; }
            lastS = S;
            prevStart = S;
            prevA = bestOpt.a;
            currentBeamPos = bestOpt.a;
            first = false;
        }
    }

    if (keepStops) {
        R.cycle = computeTimes(I, stops);
        R.stops = stops;
    } else {
        R.cycle = haveFirst ? lastS + strokeTime - firstS : 0;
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
                    aggBuild / (traceCount), aggGreedy / (traceCount), holeCount);
    }
    return R;
}

bool validateSchedule(const Instance& I, const Beam& B, const Layout& Ly, BeamSchedule& s, string* why) {
    auto fail = [&](const string& m) { if (why) *why = m; return false; };
    const int holeCount = (int)B.holes.size();
    vector<int> seen(holeCount, 0);

    ll prevA = 0;
    for (size_t k = 0; k < s.stops.size(); ++k) {
        const Stop& st = s.stops[k];
        if (st.a < 0) return fail("negative beam position");
        if (k > 0 && st.a < prevA) return fail("beam moves backwards");
        prevA = st.a;

        vector<char> pressUsed(I.presses.size(), 0);
        for (const PressStroke& ps : st.strokes) {
            const PressSpec& press = I.presses[ps.press];
            if (pressUsed[ps.press]) return fail("press used twice in one stop");
            pressUsed[ps.press] = 1;
            if (2 * absll(ps.ox) > press.dx) return fail("holder x travel exceeded");
            if (2 * absll(ps.oy) > press.dy) return fail("holder y travel exceeded");

            ll force = 0;
            vector<int> punchUsed(Ly.punches[ps.press].size(), 0);
            if (ps.hp.empty()) return fail("empty stroke");
            for (auto& pr : ps.hp) {
                int h = pr.first, p = pr.second;
                if (h < 0 || h >= holeCount) return fail("bad hole index");
                if (p < 0 || p >= (int)Ly.punches[ps.press].size()) return fail("bad punch index");
                const HoleSpec& hole = B.holes[h];
                const Pt& pt = Ly.punches[ps.press][p];
                if (pt.d != hole.d) return fail("diameter mismatch");
                if ((ll)hole.x + st.a != (ll)press.base + ps.ox + pt.x) return fail("x mismatch between hole and punch");
                if ((ll)hole.y != ps.oy + pt.y) return fail("y mismatch between hole and punch");
                if (punchUsed[p]++) return fail("punch used twice in one stroke");
                force += I.holeForce(B, hole.d);
                ++seen[h];
            }
            if (force > press.maxForce) return fail("press force exceeded");
        }
    }

    for (int h = 0; h < holeCount; ++h) {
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
