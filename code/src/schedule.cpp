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

BeamSchedule scheduleHeuristic(const Instance& I, const Beam& B, const Layout& Ly) {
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

    for (int h = 0; h < N; ++h)
    {
        f[h] = I.holeForce(B,B.holes[h].d);
    }

    for (int c = 0; c < (int)cands.size(); ++c)
    {
        const Cand& cand = cands[c];
        const ll maxForce = I.presses[cand.press].maxForce;

        for (auto& pr : cand.hp) {
            const int h = pr.first;
            if (f[h] > maxForce) continue;

            dl[h] = max(dl[h], cand.hi);
            holeCands[h].push_back(c);
        }
    }

    for (int h = 0; h < N; ++h)
    {
        if (dl[h] < 0)
        {
            ++R.unreachable;
        }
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

Eval evaluateLayout(const Instance& I, const Layout& L) {
    Eval E;
    for (const Beam& b : I.beams) {
        BeamSchedule s = scheduleHeuristic(I, b, L);
        if (s.feasible) E.cycle += s.cycle;
        else E.unreachable += max(1, s.unreachable);
    }
    return E;
}