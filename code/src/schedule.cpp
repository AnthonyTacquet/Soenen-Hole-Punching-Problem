#include "schedule.h"

#include <algorithm>
#include <array>
#include <climits>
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

struct Cand {                    // all holes a press can punch with one rigid holder placement
    int press;
    int sx, sy;                  // shift = hole - punch (same for every pair of the stroke)
    ll lo, hi;                   // feasible beam positions
    vector<pair<int, int>> hp;
};

struct Option {
    ll a = 0;
    vector<pair<int, vector<pair<int, int>>>> parts;   // (cand index, chosen pairs)
    int newCount = 0;
};

}  // namespace

// ------------------------------------------------------------------------------------------------
// Balanced scheduler: choose the strokes for the whole beam first (alternating between the presses so that both
// get an equal share of dense strokes), then pair PW and PWX strokes into stops by interval matching.
// The plain greedy always lets PW take the hole that is about to leave its window first, so PWX only gets what PW
// cannot punch; this one shares the work, so both presses can be busy from the first to the last stroke.
// ------------------------------------------------------------------------------------------------
BeamSchedule scheduleBalanced(const Instance& I, const Beam& B, const Layout& Ly, double ratio, ll startLimit, ll endLimit) {
    BeamSchedule R;
    const int P = (int)I.presses.size();
    const int N = (int)B.holes.size();
    if (P != 2) { R.unreachable = N; return R; }

    vector<Cand> cands;
    vector<vector<int>> pressCands(P);
    for (int i = 0; i < P; ++i) {
        const PressSpec& ps = I.presses[i];
        map<pair<int, int>, vector<pair<int, int>>> grp;
        for (int h = 0; h < N; ++h)
            for (int p = 0; p < (int)Ly.p[i].size(); ++p) {
                const Pt& pt = Ly.p[i][p];
                if (pt.d != B.holes[h].d) continue;
                int sx = B.holes[h].x - pt.x, sy = B.holes[h].y - pt.y;
                if (2 * abs(sy) > ps.dy) continue;
                grp[{sx, sy}].push_back({h, p});
            }
        for (auto& kv : grp) {
            ll lo = (ll)ps.base - kv.first.first - ps.dx / 2, hi = (ll)ps.base - kv.first.first + ps.dx / 2;
            if (lo < 0) lo = 0;
            if (hi < lo) continue;
            pressCands[i].push_back((int)cands.size());
            cands.push_back({i, kv.first.first, kv.first.second, lo, hi, kv.second});
        }
    }
    vector<ll> f(N);
    vector<char> coverable(N, 0);
    for (int h = 0; h < N; ++h) f[h] = I.holeForce(B, B.holes[h].d);
    for (const Cand& c : cands)
        for (auto& pr : c.hp)
            if (f[pr.first] <= I.presses[c.press].maxForce) coverable[pr.first] = 1;
    for (int h = 0; h < N; ++h) if (!coverable[h]) ++R.unreachable;
    if (R.unreachable > 0) return R;

    // ---- 0. keep both presses busy at the two ends of the beam:
    //   PW strokes that must happen before PWX can reach the beam (beam position < startLimit) are left to PWX,
    //   PWX strokes that can only happen after PW is past the beam (position > endLimit) are left to PW,
    //   as long as every hole keeps at least one stroke that can punch it.
    if (startLimit > 0 || endLimit < LLONG_MAX) {
        vector<char> drop(cands.size(), 0);
        for (size_t ci = 0; ci < cands.size(); ++ci) {
            const Cand& c = cands[ci];
            if ((c.press == 0 && c.hi < startLimit) || (c.press == 1 && c.lo > endLimit)) drop[ci] = 1;
        }
        vector<int> alive(N, 0);
        for (size_t ci = 0; ci < cands.size(); ++ci)
            if (!drop[ci])
                for (auto& pr : cands[ci].hp)
                    if (f[pr.first] <= I.presses[cands[ci].press].maxForce) alive[pr.first] = 1;
        for (size_t ci = 0; ci < cands.size(); ++ci)           // give back dropped strokes that are the only way to punch some hole
            if (drop[ci])
                for (auto& pr : cands[ci].hp)
                    if (!alive[pr.first] && f[pr.first] <= I.presses[cands[ci].press].maxForce) { drop[ci] = 0; break; }
        for (int i = 0; i < P; ++i) {
            vector<int> kept;
            for (int ci : pressCands[i]) if (!drop[ci]) kept.push_back(ci);
            pressCands[i] = kept;
        }
    }

    // ---- 1. choose strokes, alternating between the presses
    struct Chosen { int cand; vector<pair<int, int>> pairs; };
    vector<Chosen> chosen;
    vector<char> cov(N, 0);
    int remaining = N;
    int cnt[2] = {0, 0};
    // lazy greedy: the size of a stroke only shrinks while holes get covered, so keep stale sizes in a heap and refresh on demand
    struct HeapItem { int size; ll lo; int ci; };
    auto heapLess = [](const HeapItem& x, const HeapItem& y) { return x.size != y.size ? x.size < y.size : x.lo > y.lo; };
    vector<HeapItem> heap[2];
    auto select = [&](int ci, vector<pair<int, int>>& sel) {
        const Cand& c = cands[ci];
        sel.clear();
        ll used = 0, budget = I.presses[c.press].maxForce;
        static thread_local vector<int> usedPunch;
        usedPunch.clear();
        for (auto& pr : c.hp) {
            const int h = pr.first;
            if (cov[h] || used + f[h] > budget) continue;
            bool dup = false;
            for (int q : usedPunch) if (q == pr.second) { dup = true; break; }
            if (dup) continue;
            sel.push_back(pr); used += f[h]; usedPunch.push_back(pr.second);
        }
    };
    for (int i = 0; i < 2; ++i) {
        for (int ci : pressCands[i]) heap[i].push_back({(int)cands[ci].hp.size(), cands[ci].lo, ci});
        make_heap(heap[i].begin(), heap[i].end(), heapLess);
    }
    auto bestStroke = [&](int press, Chosen& out) -> int {
        auto& hp = heap[press];
        vector<pair<int, int>> sel;
        while (!hp.empty()) {
            HeapItem top = hp.front();
            select(top.ci, sel);
            const int sz = (int)sel.size();
            pop_heap(hp.begin(), hp.end(), heapLess);
            hp.pop_back();
            if (sz == 0) continue;
            top.size = sz;
            if (hp.empty() || !heapLess(top, hp.front())) {       // still at least as good as every stale entry
                hp.push_back(top);
                push_heap(hp.begin(), hp.end(), heapLess);
                out.cand = top.ci; out.pairs = sel;
                return sz;
            }
            hp.push_back(top);
            push_heap(hp.begin(), hp.end(), heapLess);
        }
        return 0;
    };
    while (remaining > 0) {
        const int pref = ((double)cnt[0] <= ratio * (double)cnt[1]) ? 0 : 1;
        Chosen ch, other;
        int sz = bestStroke(pref, ch);
        int press = pref;
        if (sz == 0) { sz = bestStroke(1 - pref, ch); press = 1 - pref; }
        if (sz == 0) { R.unreachable = remaining; return R; }
        // a clearly worse stroke of the preferred press (single hole) vs a dense one of the other press: take the denser one
        if (sz == 1 && press == pref && bestStroke(1 - pref, other) >= 2) { ch = other; press = 1 - pref; }
        for (auto& pr : ch.pairs) { cov[pr.first] = 1; --remaining; }
        ++cnt[press];
        chosen.push_back(ch);
    }

    // ---- 2. pair PWX strokes with PW stops (interval <-> point matching, optimal greedy)
    vector<int> W, X;
    for (int k = 0; k < (int)chosen.size(); ++k) (cands[chosen[k].cand].press == 0 ? W : X).push_back(k);
    sort(W.begin(), W.end(), [&](int a, int b) { return cands[chosen[a].cand].lo < cands[chosen[b].cand].lo; });
    sort(X.begin(), X.end(), [&](int a, int b) { return cands[chosen[a].cand].hi < cands[chosen[b].cand].hi; });
    vector<char> wUsed(W.size(), 0);
    vector<int> partner(chosen.size(), -1);                       // PWX stroke -> PW stroke
    for (int x : X) {
        const Cand& cx = cands[chosen[x].cand];
        for (size_t j = 0; j < W.size(); ++j) {
            if (wUsed[j]) continue;
            const Cand& cw = cands[chosen[W[j]].cand];
            const ll a = max(cw.lo, cx.lo);                        // common beam position
            if (a > min(cw.hi, cx.hi)) { if (cw.lo > cx.hi) break; continue; }
            wUsed[j] = 1; partner[x] = W[j]; break;
        }
    }
    struct StopDraft { ll a; int w, x; };
    vector<StopDraft> drafts;
    vector<int> wToX(chosen.size(), -1);
    for (int x : X) if (partner[x] >= 0) wToX[partner[x]] = x;
    for (int w : W) {
        const Cand& cw = cands[chosen[w].cand];
        if (wToX[w] >= 0) drafts.push_back({max(cw.lo, cands[chosen[wToX[w]].cand].lo), w, wToX[w]});
        else drafts.push_back({cw.lo, w, -1});
    }
    for (int x : X) if (partner[x] < 0) drafts.push_back({cands[chosen[x].cand].lo, -1, x});
    stable_sort(drafts.begin(), drafts.end(), [](const StopDraft& p, const StopDraft& q) { return p.a < q.a; });

    // ---- 3. build the stops
    for (const StopDraft& d : drafts) {
        Stop s;
        s.a = d.a;
        for (int k : {d.w, d.x}) {
            if (k < 0) continue;
            const Cand& c = cands[chosen[k].cand];
            PressStroke ps;
            ps.press = c.press;
            ps.ox = d.a - I.presses[c.press].base + c.sx;
            ps.oy = c.sy;
            ps.hp = chosen[k].pairs;
            s.strokes.push_back(ps);
        }
        R.stops.push_back(s);
    }
    R.cycle = computeTimes(I, R.stops);
    R.feasible = true;
    return R;
}

static BeamSchedule scheduleGreedy(const Instance& I, const Beam& B, const Layout& Ly) {
    BeamSchedule R;
    const int P = (int)I.presses.size();
    const int N = (int)B.holes.size();
    const ll tau = I.punchTime;

    vector<Cand> cands;
    vector<vector<int>> pressCands(P);
    for (int i = 0; i < P; ++i) {
        const PressSpec& ps = I.presses[i];
        // offset x and y of punch with regard to hole, mapped to a vector of hole and punch ids
        map<pair<int, int>, vector<pair<int, int>>> grp;
        for (int h = 0; h < N; ++h) {
            const HoleSpec& ho = B.holes[h];
            for (int p = 0; p < (int)Ly.p[i].size(); ++p) {
                const Pt& pt = Ly.p[i][p]; // Punch p in press i
                if (pt.d != ho.d)
                    continue;

                int sx = ho.x - pt.x;
                int sy = ho.y - pt.y;
                if (2 * abs(sy) > ps.dy)
                    continue;
                grp[{sx, sy}].push_back({h, p});
            }
        }
        for (auto& kv : grp) {
            ll lo = (ll)ps.base - kv.first.first - ps.dx / 2; // Minimum position of the beam?
            ll hi = (ll)ps.base - kv.first.first + ps.dx / 2; // Maximum position of the beam?

            if (lo < 0)
                lo = 0;
            if (hi < lo)
                continue;

            pressCands[i].push_back((int)cands.size());
            cands.push_back({i, kv.first.first, kv.first.second, lo, hi, kv.second});
        }
    }

    vector<ll> dl(N, -1), f(N);
    vector<vector<int>> holeCands(N);
    for (int c = 0; c < (int)cands.size(); ++c)
        for (auto& pr : cands[c].hp) {
            dl[pr.first] = max(dl[pr.first], cands[c].hi);
            holeCands[pr.first].push_back(c);
        }
    for (int h = 0; h < N; ++h) {
        f[h] = I.holeForce(B, B.holes[h].d);
        bool fits = false;
        for (int c : holeCands[h]) {
            if (f[h] <= I.presses[cands[c].press].maxForce)
                fits = true;
        }
        if (!fits)
            dl[h] = -1;
        if (dl[h] < 0)
            ++R.unreachable;
    }
    if (R.unreachable > 0)
        return R;

    vector<char> cov(N, 0);
    int remaining = N;
    ll aCur = 0;
    vector<Stop> stops;

    // timing state of the partial schedule
    bool first = true;
    ll prevStart = 0, prevA = 0;
    vector<ll> lastEnd(P, 0), lox(P, 0), loy(P, 0);
    vector<char> has(P, 0);

    // Start time of a stroke, a is beam position at stroke,
    auto startTime = [&](ll a, const vector<array<ll, 3>>& st) {
        ll S = 0;
        if (!first)
            S = prevStart + tau + (ll)I.feedPace * (a - prevA);

        for (auto& s : st) {
            int i = (int)s[0];
            // S is either time it takes for beam to move, or time it takes to move a holder for a stroke
            if (has[i]) // labs_ for absolute value of ll
                S = max(S, lastEnd[i] + (ll)I.holderPace * max(labs_(s[1] - lox[i]), labs_(s[2] - loy[i])));
        }
        return S;
    };

    auto pick = [&](const Cand& c, const vector<char>& taken, int firstHole, vector<pair<int, int>>& out) {
        out.clear();
        ll budget = I.presses[c.press].maxForce, used = 0;
        // Check if punch is already used in this stroke or not
        auto punchFree = [&](int p) {
            for (auto& o : out) {
                if (o.second == p)
                    return false;
            }
            return true;
        };

        // Pick punches to add to the stroke
        if (firstHole >= 0) {
            for (auto& pr : c.hp)
                if (pr.first == firstHole) {
                    if (f[firstHole] <= budget) {
                        out.push_back(pr);
                        used += f[firstHole];
                    }
                    break;
                }

            if (out.empty())
                return;
        }
        for (auto& pr : c.hp) {
            int h = pr.first;
            if (h == firstHole || cov[h] || taken[h] || !punchFree(pr.second))
                continue;
            if (used + f[h] <= budget) {
                out.push_back(pr);
                used += f[h];
            }
        }
    };

    while (remaining > 0) {
        int hstar = -1;
        for (int h = 0; h < N; ++h)
            if (!cov[h] && (hstar < 0 || dl[h] < dl[hstar]))
                hstar = h;

        bool haveBest = false;
        double bestScore = -1;
        ll bestFinish = LLONG_MAX;
        Option best;

        for (int ci : holeCands[hstar]) {
            for (int variant = 0; variant < 2; ++variant) {
                const Cand& A = cands[ci];
                ll lo = max(A.lo, aCur), hi = A.hi;
                if (lo > hi)
                    continue;

                vector<char> taken(N, 0);
                Option opt;
                vector<pair<int, int>> sel;
                pick(A, taken, hstar, sel);

                if (sel.empty())
                    continue;

                for (auto& pr : sel)
                    taken[pr.first] = 1;

                opt.parts.push_back({ci, sel});
                opt.newCount = (int)sel.size();
                if (variant == 1) {
                    for (int q = 0; q < P; ++q) {
                        if (q == A.press)
                            continue;
                        int bc = -1;
                        vector<pair<int, int>> bsel, s2;
                        for (int cj : pressCands[q]) {
                            const Cand& C = cands[cj];
                            if (max(lo, C.lo) > min(hi, C.hi))
                                continue;
                            pick(C, taken, -1, s2);
                            if (s2.size() > bsel.size()) {
                                bsel = s2;
                                bc = cj;
                            }
                        }
                        if (bc >= 0) {
                            lo = max(lo, cands[bc].lo);
                            hi = min(hi, cands[bc].hi);
                            for (auto& pr : bsel)
                                taken[pr.first] = 1;

                            opt.newCount += (int)bsel.size();
                            opt.parts.push_back({bc, bsel});
                        }
                    }
                    if (opt.parts.size() == 1)
                        continue;   // identical to variant 0
                }
                // no remaining hole may become unreachable by moving the beam to a = lo
                ll dmin = LLONG_MAX;
                for (int h = 0; h < N; ++h)
                    if (!cov[h] && !taken[h]) dmin = min(dmin, dl[h]);
                if (lo > dmin) continue;
                opt.a = lo;

                vector<array<ll, 3>> st;
                for (auto& part : opt.parts) {
                    const Cand& C = cands[part.first];
                    st.push_back({(ll)C.press, lo - I.presses[C.press].base + C.sx, (ll)C.sy});
                }
                ll S = startTime(lo, st);
                ll finish = S + tau;
                ll prevFinish = first ? 0 : prevStart + tau;
                double score = (double)opt.newCount / (double)(finish - prevFinish);
                if (!haveBest || score > bestScore + 1e-15 || (score > bestScore - 1e-15 && finish < bestFinish)) {
                    haveBest = true;
                    bestScore = score;
                    bestFinish = finish;
                    best = opt;
                }
            }
        }
        if (!haveBest) {                 // e.g. a hole too heavy to punch
            R.unreachable = remaining;
            return R;
        }

        Stop s;
        s.a = best.a;
        for (auto& part : best.parts) {
            const Cand& C = cands[part.first];
            PressStroke ps;
            ps.press = C.press;
            ps.ox = best.a - I.presses[C.press].base + C.sx;
            ps.oy = C.sy;
            ps.hp = part.second;
            for (auto& pr : ps.hp) { cov[pr.first] = 1; --remaining; }
            s.strokes.push_back(ps);
        }
        // update timing state
        vector<array<ll, 3>> st;
        for (auto& ps : s.strokes) st.push_back({(ll)ps.press, ps.ox, ps.oy});
        ll S = startTime(best.a, st);
        for (auto& ps : s.strokes) {
            has[ps.press] = 1;
            lox[ps.press] = ps.ox;
            loy[ps.press] = ps.oy;
            lastEnd[ps.press] = S + tau;
        }
        prevStart = S;
        prevA = best.a;
        aCur = best.a;
        first = false;
        stops.push_back(s);
    }

    R.cycle = computeTimes(I, stops);
    R.stops = stops;
    R.feasible = true;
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

// Best of the plain greedy (PW leads, PWX takes what is left) and the balanced scheduler (strokes shared between the
// presses, paired into stops, with the beam ends kept busy). Layouts with two similar holders profit from the second,
// specialist layouts from the first. This cheap version is what the layout search calls.
// HPP_NO_BALANCE=1 switches the balanced scheduler off (to compare).
static ll pwLastPosition(const Instance& I, const Beam& B) {      // last beam position at which PW can still reach a hole
    int xmin = INT_MAX;
    for (const HoleSpec& h : B.holes) xmin = min(xmin, h.x);
    return (ll)(-xmin) + I.presses[0].W;
}

BeamSchedule scheduleHeuristic(const Instance& I, const Beam& B, const Layout& Ly) {
    static const bool useBalanced = getenv("HPP_NO_BALANCE") == nullptr;
    BeamSchedule best = scheduleGreedy(I, B, Ly);
    if (!useBalanced) return best;
    const ll te = pwLastPosition(I, B);
    for (double r : {1.0, 1.25}) {
        BeamSchedule s = scheduleBalanced(I, B, Ly, r, 12000, te);
        if (s.feasible && (!best.feasible || s.cycle < best.cycle)) best = s;
    }
    return best;
}

// Final-phase scheduler: grid over the balance ratio and the start/end limits of the
// balanced scheduler (those keep both presses busy at the two ends of the beam), with
// a hard deadline. The boundary-forcing combinations come first: startLimit ts forces
// PWX to take the holes near the beam's right edge (so the first stop uses both
// presses), endLimit e forces PW to take the holes near the beam's left edge (so the
// last stop uses both presses). A few hundred ms per beam.
BeamSchedule scheduleThorough(const Instance& I, const Beam& B, const Layout& Ly,
                              std::chrono::steady_clock::time_point deadline) {
    BeamSchedule best = scheduleHeuristic(I, B, Ly);
    if (getenv("HPP_NO_BALANCE")) return best;
    const ll te = pwLastPosition(I, B);
    for (ll ts : {12000LL, 14000LL, 16000LL, 9000LL, 6000LL, 0LL})
        for (ll e : {te, te - 3000, te - 7000, te - 11000, (ll)LLONG_MAX})
            for (double r : {1.0, 1.25, 0.8, 1.6}) {
                if (std::chrono::steady_clock::now() >= deadline) return best;
                BeamSchedule s = scheduleBalanced(I, B, Ly, r, ts, e);
                if (s.feasible && (!best.feasible || s.cycle < best.cycle)) best = s;
            }
    return best;
}

Eval evaluateLayout(const Instance& I, const Layout& L) {
    Eval E;
    for (const Beam& b : I.beams) {
        BeamSchedule s = scheduleHeuristic(I, b, L);
        if (s.feasible) E.cycle += s.cycle;
        else E.unreachable += max(1, s.unreachable);
    }
    return E;
}