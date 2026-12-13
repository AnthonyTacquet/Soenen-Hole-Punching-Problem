#include "placement.h"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <array>
#include <deque>
#include <set>

using namespace std;

int chanceGroupMove = 12;
int chanceShift1Holder = 20;
int chanceShift1Punch = 29;
int chanceMoveGroup = 30;
int chanceCloneGroupToHolder = 42;
int chanceAddAlignedPunch = 67;
int chanceAddRandomPunch = 80;
int chanceRemovePunch = 83;
int chanceRealignPunch = 99;
int chanceSwap2PunchDiameter = 100;

Layout toLayout(const Instance& I, const Items& items) {
    Layout L(I.presses.size());
    for (const Item& it : items) L.p[it.holder].push_back({it.x, it.y, it.d});
    return L;
}

bool itemsValid(const Instance& I, const Items& items) {
    return layoutValid(I, toLayout(I, items));
}

static int rnd(mt19937& rng, int lo, int hi) {            // inclusive
    if (hi <= lo) return lo;
    return lo + (int)(rng() % (unsigned)(hi - lo + 1));
}

static bool fitsAt(const Instance& I, const Items& items, int holder, int x, int y, int d) {
    const PressSpec& ps = I.presses[holder];
    if (!punchInsideHolder(ps, x, y, d))
        return false;
    const ll g2 = (ll)I.g * I.g;
    for (const Item& o : items) {
        if (o.holder != holder)
            continue;

        // Check if interpunchclearence is not violated
        ll dx = o.x - x;
        ll dy = o.y - y;
        if (dx * dx + dy * dy < g2)
            return false;
    }
    return true;
}

static bool findOffset(const Instance& I, const Items& items, int holder, const vector<Pt>& pts,
                       int step, mt19937& rng, int& tx, int& ty) {
    const PressSpec& ps = I.presses[holder];
    int txlo = INT_MIN, txhi = INT_MAX, tylo = INT_MIN, tyhi = INT_MAX;
    for (auto& p : pts) {                               // every punch circle must stay inside the holder
        int r = (p.d + 1) / 2;
        txlo = max(txlo, r - p.x);
        txhi = min(txhi, ps.W - r - p.x);
        tylo = max(tylo, -(ps.H - p.d) / 2 - p.y);
        tyhi = min(tyhi, (ps.H - p.d) / 2 - p.y);
    }
    if (txlo > txhi || tylo > tyhi)
        return false;
    int nx = (txhi - txlo) / step + 1, ny = (tyhi - tylo) / step + 1;
    int phase = (int)(rng() % (unsigned)ny);
    for (int ix = 0; ix < nx; ++ix) {                 // left-most first -> compact packing
        for (int iy = 0; iy < ny; ++iy) {
            int x = txlo + ix * step, y = tylo + ((iy + phase) % ny) * step;
            bool ok = true;
            for (auto& p : pts)
                if (!fitsAt(I, items, holder, p.x + x, p.y + y, p.d)) { ok = false; break; }
            if (ok) {
                // intra-cluster clearance is guaranteed by the merge/extract step
                tx = x; ty = y;
                return true;
            }
        }
    }
    return false;
}

Items placeClusters(const Instance& I, vector<Cluster> clusters, int mode, mt19937& rng) {
    Items items;
    int nextGroup = 0;
    const int P = (int)I.presses.size();
    const int step = max(1, I.g / 4);
    sort(clusters.begin(), clusters.end(), [](const Cluster& a, const Cluster& b) {
        return (long)a.weight * a.pts.size() > (long)b.weight * b.pts.size();
    });
    deque<Cluster> q(clusters.begin(), clusters.end());
    int counter = 0;
    while (!q.empty()) {
        Cluster c = q.front();
        q.pop_front();
        vector<int> order;
        // Tagged clusters (c.holder >= 0) go only to their holder.
        if (c.holder >= 0) {
            order.push_back(c.holder);
        } else if (mode == 2) {
            // Determines which holder is emptier than the other (mode = 2)
            vector<int> cnt(P, 0);
            for (auto& it : items)
                ++cnt[it.holder];
            for (int i = 0; i < P; ++i)
                order.push_back(i);
            sort(order.begin(), order.end(), [&](int a, int b) { return cnt[a] < cnt[b]; });
        } else {
            // Otherwise alternate between holders
            for (int i = 0; i < P; ++i) order.push_back((counter + i) % P);
        }
        ++counter;
        bool placedAny = false;
        for (int h : order) {
            int tx, ty;
            if (findOffset(I, items, h, c.pts, step, rng, tx, ty)) {
                int gid = nextGroup++;
                for (auto& p : c.pts)
                    items.push_back({p.x + tx, p.y + ty, p.d, h, gid});
                placedAny = true;
                if (mode != 1 || c.holder >= 0)
                    break;               // mode 1 clones the cluster on every holder (tagged clusters stay put)
            }
        }
        if (!placedAny && c.pts.size() > 1) {       // split along the longer dimension
            int x0 = INT_MAX, x1 = INT_MIN, y0 = INT_MAX, y1 = INT_MIN;
            for (auto& p : c.pts) {
                x0 = min(x0, p.x);
                x1 = max(x1, p.x);
                y0 = min(y0, p.y);
                y1 = max(y1, p.y);
            }
            bool byX = (x1 - x0) >= (y1 - y0);
            sort(c.pts.begin(), c.pts.end(), [&](const Pt& a, const Pt& b) { return byX ? a.x < b.x : a.y < b.y; });
            size_t half = c.pts.size() / 2;
            Cluster a, b;
            a.pts.assign(c.pts.begin(), c.pts.begin() + half);
            b.pts.assign(c.pts.begin() + half, c.pts.end());
            a.weight = b.weight = c.weight;
            a.holder = b.holder = c.holder;
            q.push_back(a);
            q.push_back(b);
        }
    }
    return items;
}

void repairCoverage(const Instance& I, Items& items, mt19937& rng) {
    const int P = (int)I.presses.size();
    for (int attempt = 0; attempt < ATTEMPTS; ++attempt) {
        Layout L = toLayout(I, items);
        const HoleSpec* missing = nullptr;
        // Check if all holes in beam are reachable by current layout
        for (const Beam& b : I.beams) {
            for (const HoleSpec& h : b.holes) {
                if (!holeReachable(I, h, L)) {
                    missing = &h;
                    break;
                }
            }
            if (missing) break;
        }
        if (!missing) return; // If there are no infeasible holes, no repair needed
        bool placed = false;

        // Try random positions to place the new punch
        for (int t = 0; t < ITER_PLACEMENTS && !placed; ++t) {
            int h = rnd(rng, 0, P - 1);
            const PressSpec& ps = I.presses[h];
            int hy = (ps.H - missing->d) / 2;
            int ylo = max(-hy, missing->y - ps.dy / 2); // Lower bound of y of new punch position
            int yhi = min(hy, missing->y + ps.dy / 2); // Upper bound of y of new punch position

            if (ylo > yhi || ps.W < missing->d)
                continue;

            // Choose random new position for where to place the new punch
            int x = rnd(rng, (missing->d + 1) / 2, ps.W - (missing->d + 1) / 2);
            int y = rnd(rng, ylo, yhi);

            if (fitsAt(I, items, h, x, y, missing->d)) {
                int largest_gid = (items.empty() ? 0 : max_element(items.begin(), items.end(),
                              [](const Item& a, const Item& b) { return a.group < b.group; })->group);
                int gid = 1 + largest_gid;
                items.push_back({x, y, missing->d, h, gid});
                placed = true;
            }
        }
        // free space: drop a punch whose diameter occurs more than once, only if not possible to place a punch before
        if (!placed && !items.empty()) {
            vector<int> cand;
            for (size_t i = 0; i < items.size(); ++i) {
                int same = 0;
                for (auto& o : items)
                    if (o.d == items[i].d)
                        ++same;
                if (same > 1)
                    cand.push_back((int)i);
            }
            // cannot repair
            if (cand.empty())
                return;
            items.erase(items.begin() + cand[rnd(rng, 0, (int)cand.size() - 1)]);
        }
    }
}

namespace {

// Random neighbour of `cur`; returns false if the move was a no-op or produced an invalid layout.
bool propose(const Instance& I, const Items& cur, Items& n, const vector<int>& diams, int& maxGroup, mt19937& rng) {
    const int P = (int)I.presses.size();
    n = cur;
    int r = rnd(rng, 0, 99);
    const PressSpec& any = I.presses[rnd(rng, 0, P - 1)]; // Random press
    const Beam& bm = I.beams[rnd(rng, 0, (int)I.beams.size() - 1)]; // Random beam

    // Random operation: shift group, shift everything one holder, ...
    if (r < chanceGroupMove && !n.empty()) {
        // shift a whole group
        int gid = n[rnd(rng, 0, (int)n.size() - 1)].group; // Group id of random item
        int dx = rnd(rng, -any.W / 4, any.W / 4);
        int dy = rnd(rng, -any.H / 4, any.H / 4);

        // Shifting all items in this group
        for (auto& it : n) {
            if (it.group == gid) {
                it.x += dx;
                it.y += dy;
            }
        }
    } else if (r < chanceShift1Holder && !n.empty()) {
        // shift everything on one holder
        int h = rnd(rng, 0, P - 1);
        int dx = rnd(rng, -any.W / 4, any.W / 4);
        int dy = rnd(rng, -any.H / 4, any.H / 4);

        // Shift all items on holder h
        for (auto& it : n) {
            if (it.holder == h) {
                it.x += dx;
                it.y += dy;
            }
        }
    } else if (r < chanceShift1Punch && !n.empty()) {
        // shift a single punch
        Item& it = n[rnd(rng, 0, (int)n.size() - 1)];
        it.x += rnd(rng, -any.W / 8, any.W / 8);
        it.y += rnd(rng, -any.H / 4, any.H / 4);
    } else if (r < 44 && !n.empty()) {
        // move group to another holder
        int gid = n[rnd(rng, 0, (int)n.size() - 1)].group;
        int to = rnd(rng, 0, P - 1);

        for (auto& it : n) {
            if (it.group == gid)
                it.holder = to;
        }
    } else if (r < chanceCloneGroupToHolder && !n.empty()) {
        // clone group on another holder
        int gid = n[rnd(rng, 0, (int)n.size() - 1)].group;
        int to = rnd(rng, 0, P - 1);
        ++maxGroup;
        Items add;

        for (auto& it : n) {
            if (it.group == gid && it.holder != to) {
                Item c = it;
                c.holder = to;
                c.group = maxGroup;
                add.push_back(c);
            }
        }
        n.insert(n.end(), add.begin(), add.end());
    } else if (r < chanceAddAlignedPunch && !n.empty()) {
        // add punch aligned to an existing one
        const Item& b = n[rnd(rng, 0, (int)n.size() - 1)];
        vector<int> same; // Holes with similar diameters as b

        for (int h = 0; h < (int)bm.holes.size(); ++h)
            if (bm.holes[h].d == b.d)
                same.push_back(h);

        if (same.empty() || bm.holes.size() < 2)
            return false;

        int h1 = same[rnd(rng, 0, (int)same.size() - 1)];
        int h2 = rnd(rng, 0, (int)bm.holes.size() - 1);

        if (h1 == h2)
            return false;

        int to = rnd(rng, 0, 3) == 0 ? rnd(rng, 0, P - 1) : b.holder;
        n.push_back({
            b.x + bm.holes[h2].x - bm.holes[h1].x,
            b.y + bm.holes[h2].y - bm.holes[h1].y,
            bm.holes[h2].d, to, b.group
        });
    } else if (r < chanceAddRandomPunch) {
        // add random punch
        int h = rnd(rng, 0, P - 1);
        ++maxGroup;
        int d = diams[rnd(rng, 0, (int)diams.size() - 1)];
        n.push_back({
            rnd(rng, (d + 1) / 2, max((d + 1) / 2, I.presses[h].W - (d + 1) / 2)),
            rnd(rng, -(I.presses[h].H - d) / 2, (I.presses[h].H - d) / 2),
            d, h, maxGroup
        });
    } else if (r < chanceRemovePunch && !n.empty()) {
        // remove punch
        n.erase(n.begin() + rnd(rng, 0, (int)n.size() - 1));
    } else if (r < chanceRealignPunch && n.size() >= 2) {
        // re-align one punch to another
        int ia = rnd(rng, 0, (int)n.size() - 1);
        int ib = rnd(rng, 0, (int)n.size() - 1);

        if (ia == ib || bm.holes.size() < 2)
            return false;

        vector<int> s1, s2;
        for (int h = 0; h < (int)bm.holes.size(); ++h) {
            if (bm.holes[h].d == n[ib].d) s1.push_back(h);
            if (bm.holes[h].d == n[ia].d) s2.push_back(h);
        }
        if (s1.empty() || s2.empty())
            return false;

        int h1 = s1[rnd(rng, 0, (int)s1.size() - 1)];
        int h2 = s2[rnd(rng, 0, (int)s2.size() - 1)];

        if (h1 == h2)
            return false;

        n[ia].holder = n[ib].holder;
        n[ia].x = n[ib].x + bm.holes[h2].x - bm.holes[h1].x;
        n[ia].y = n[ib].y + bm.holes[h2].y - bm.holes[h1].y;
    } else if (r < chanceSwap2PunchDiameter && n.size() >= 2) {
        // swap two punches' diameters
        int ia = rnd(rng, 0, (int)n.size() - 1);
        int ib = rnd(rng, 0, (int)n.size() - 1);

        if (n[ia].d == n[ib].d)
            return false;
        swap(n[ia].d, n[ib].d);
    } else if (!n.empty()) {
        // split a group
        ++maxGroup;
        n[rnd(rng, 0, (int)n.size() - 1)].group = maxGroup;
        // layout unchanged, only bookkeeping
        return false;
    } else {
        return false;
    }

    // Validate that the move is possible
    return itemsValid(I, n);
}

}  // namespace

Items anneal(const Instance& I, Items cur, TimePoint deadline, mt19937& rng, Eval& bestEval) {
    Eval curE = evaluateLayout(I, toLayout(I, cur));
    Items best = cur;
    bestEval = curE;
    const ll initCycle = curE.cycle;
    if (I.beams.empty())
        return best;

    vector<int> diams;
    for (auto& b : I.beams) {
        for (auto& h : b.holes) {
            // If diameter of a hole not in the diams list, add it
            if (find(diams.begin(), diams.end(), h.d) == diams.end())
                diams.push_back(h.d);
        }
    }

    auto t0 = chrono::steady_clock::now();
    double total = chrono::duration<double>(deadline - t0).count();
    double T0 = max(100.0, 0.02 * curE.cost());

    int maxGroup = 0;
    for (auto& it : cur)
        maxGroup = max(maxGroup, it.group);

    long iters = 0, accepted = 0;
    Items n;
    while (chrono::steady_clock::now() < deadline) {
        double prog = total > 0 ? chrono::duration<double>(chrono::steady_clock::now() - t0).count() / total : 1.0;
        double T = T0 * (1.0 - prog) + 1.0;
        if (!propose(I, cur, n, diams, maxGroup, rng))
            continue;

        Eval e = evaluateLayout(I, toLayout(I, n));
        ++iters;
        double delta = e.cost() - curE.cost(); // Gravity of the worsening of a move
        // Acceptance of worse moves is exp(-delta / T)
        if (delta <= 0 || exp(-delta / T) > (double)(rng() % 1000000) / 1000000.0) {
            cur = n;
            ++accepted;
            curE = e;
            // Save instant if best score
            if (curE.cost() < bestEval.cost()) {
                best = cur;
                bestEval = curE;
            }
        }
    }
    if (getenv("HPP_VERBOSE"))
        fprintf(stdout, "\t\tanneal: %ld evals, %ld accepted, init %lld best %lld\n", iters, accepted, (long long)initCycle, (long long)bestEval.cycle);
    return best;
}

// Deterministic descent: (1) try every punch that is aligned (via a pair of holes of one beam)
// with an existing punch and keep the best improving one, (2) drop punches that are not needed.
Items polish(const Instance& I, Items cur, TimePoint deadline, Eval& curE) {
    const int P = (int)I.presses.size();
    curE = evaluateLayout(I, toLayout(I, cur));
    int maxGroup = 0;
    for (auto& it : cur)
        maxGroup = max(maxGroup, it.group);
    bool improved = true;

    while (improved && chrono::steady_clock::now() < deadline) {
        improved = false;
        // (1) best-improvement over aligned additions, adding punches
        Items bestN;
        Eval bestE = curE;
        set<array<int, 4>> tried;
        for (size_t bi = 0; bi < cur.size() && chrono::steady_clock::now() < deadline; ++bi) {
            const Item& b = cur[bi];
            for (const Beam& bm : I.beams) {
                for (int h1 = 0; h1 < (int)bm.holes.size(); ++h1) {
                    if (bm.holes[h1].d != b.d)
                        continue;

                    for (int h2 = 0; h2 < (int)bm.holes.size(); ++h2) {
                        if (h1 == h2)
                            continue;

                        int x = b.x + bm.holes[h2].x - bm.holes[h1].x;
                        int y = b.y + bm.holes[h2].y - bm.holes[h1].y;
                        for (int to = 0; to < P; ++to) {
                            if (!fitsAt(I, cur, to, x, y, bm.holes[h2].d))
                                continue;
                            if (!tried.insert({x, y, bm.holes[h2].d, to}).second) // Check if key already in set
                                continue;
                            if (chrono::steady_clock::now() >= deadline)
                                goto timeUp;

                            Items n = cur;
                            n.push_back({x, y, bm.holes[h2].d, to, b.group});
                            Eval e = evaluateLayout(I, toLayout(I, n));

                            if (e.cost() < bestE.cost()) {
                                bestE = e;
                                bestN = n;
                            }
                        }
                    }
                }
            }
        }
        timeUp:
        if (chrono::steady_clock::now() >= deadline)
            break;
        if (!bestN.empty()) {
            cur = bestN;
            curE = bestE;
            improved = true;
            continue;
        }
        // (2) removals that do not hurt
        for (size_t i = 0; i < cur.size() && chrono::steady_clock::now() < deadline; ) {
            Items n = cur;
            n.erase(n.begin() + i);
            Eval e = evaluateLayout(I, toLayout(I, n));

            if (e.cost() <= curE.cost()) {
                cur = n;
                curE = e;
                improved = true;
                // do not advance ++i now holds another punch
            } else {
                ++i;
            }
        }
    }
    return cur;
}

// Hill climbing on the punch DIAMETERS: change the diameter of one punch (position and pattern group stay), keep the best
// improving move until nothing helps. The annealer / polish never change diameters of existing punches, but the right
// diameter mix decides how many holes each press can take at the start and end of the beam.
Items refineDiameters(const Instance& I, Items cur, TimePoint deadline, Eval& curE) {
    std::vector<int> dias;
    for (const PunchType& pt : I.types) dias.push_back(pt.d);
    curE = evaluateLayout(I, toLayout(I, cur));
    bool improved = true;
    while (improved && chrono::steady_clock::now() < deadline) {
        improved = false;
        size_t bi = 0;
        int bd = 0;
        Eval bestE = curE;
        for (size_t i = 0; i < cur.size() && chrono::steady_clock::now() < deadline; ++i) {
            const int old = cur[i].d;
            for (int d : dias) {
                if (d == old) continue;
                cur[i].d = d;
                if (itemsValid(I, cur)) {
                    Eval e = evaluateLayout(I, toLayout(I, cur));
                    if (e.cost() < bestE.cost()) { bestE = e; bi = i; bd = d; }
                }
            }
            cur[i].d = old;
        }
        if (bd != 0) { cur[bi].d = bd; curE = bestE; improved = true; }
    }
    return cur;
}