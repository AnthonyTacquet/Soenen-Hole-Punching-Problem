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
        // Determines which holder is emptier than the other (mode = 2)
        if (mode == 2) {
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
                if (mode != 1)
                    break;               // mode 1 clones the cluster on every holder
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

enum class Action {
    ShiftGroup,
    ShiftHolder,
    ShiftPunch,
    MoveGroup,
    CloneGroup,
    AddAlignedPunch,
    AddRandomPunch,
    RemovePunch,
    RealignPunch,
    SwapPunchDiameter,
    SplitGroup,
    Count
};

constexpr int ACTION_COUNT = static_cast<int>(Action::Count);

const char* ACTION_NAMES[ACTION_COUNT] = {
    "Shift group",
    "Shift holder",
    "Shift punch",
    "Move group",
    "Clone group",
    "Add aligned punch",
    "Add random punch",
    "Remove punch",
    "Realign punch",
    "Swap punch diameter",
    "Split group"
};

struct ActionStats {
    long selected = 0;
    long executed = 0;
    long improved = 0;
    double totalImprovement = 0.0;
};

using ActionStatistics = array<ActionStats, ACTION_COUNT>;

// Selects one of the actions uniformly. Returns false if the selected action
// cannot produce a valid neighbour (for example, because there are no punches).
bool propose(const Instance& I, const Items& cur, Items& n, const vector<int>& diams,
             int& maxGroup, mt19937& rng, Action& action, ActionStatistics& stats) {
    const int P = static_cast<int>(I.presses.size());
    if (P == 0 || I.beams.empty())
        return false;

    n = cur;
    const int r = uniform_int_distribution<int>(0, ACTION_COUNT - 1)(rng);
    action = static_cast<Action>(r);
    ++stats[r].selected;

    const PressSpec& any = I.presses[rnd(rng, 0, P - 1)];
    const Beam& bm = I.beams[rnd(rng, 0, static_cast<int>(I.beams.size()) - 1)];

    switch (action) {
        case Action::ShiftGroup: {
            if (n.empty()) return false;
            int gid = n[rnd(rng, 0, static_cast<int>(n.size()) - 1)].group;
            int dx = rnd(rng, -any.W / 4, any.W / 4);
            int dy = rnd(rng, -any.H / 4, any.H / 4);
            for (auto& it : n) {
                if (it.group == gid) {
                    it.x += dx;
                    it.y += dy;
                }
            }
            break;
        }

        case Action::ShiftHolder: {
            if (n.empty()) return false;
            int h = rnd(rng, 0, P - 1);
            int dx = rnd(rng, -any.W / 4, any.W / 4);
            int dy = rnd(rng, -any.H / 4, any.H / 4);
            for (auto& it : n) {
                if (it.holder == h) {
                    it.x += dx;
                    it.y += dy;
                }
            }
            break;
        }

        case Action::ShiftPunch: {
            if (n.empty()) return false;
            Item& it = n[rnd(rng, 0, static_cast<int>(n.size()) - 1)];
            it.x += rnd(rng, -any.W / 8, any.W / 8);
            it.y += rnd(rng, -any.H / 4, any.H / 4);
            break;
        }

        case Action::MoveGroup: {
            if (n.empty()) return false;
            int gid = n[rnd(rng, 0, static_cast<int>(n.size()) - 1)].group;
            int to = rnd(rng, 0, P - 1);
            for (auto& it : n) {
                if (it.group == gid)
                    it.holder = to;
            }
            break;
        }

        case Action::CloneGroup: {
            if (n.empty()) return false;
            int gid = n[rnd(rng, 0, static_cast<int>(n.size()) - 1)].group;
            int to = rnd(rng, 0, P - 1);
            Items add;
            for (const auto& it : n) {
                if (it.group == gid && it.holder != to) {
                    Item c = it;
                    c.holder = to;
                    c.group = maxGroup + 1;
                    add.push_back(c);
                }
            }
            if (add.empty()) return false;
            ++maxGroup;
            n.insert(n.end(), add.begin(), add.end());
            break;
        }

        case Action::AddAlignedPunch: {
            if (n.empty() || bm.holes.size() < 2) return false;
            const Item& b = n[rnd(rng, 0, static_cast<int>(n.size()) - 1)];
            vector<int> same;
            for (int h = 0; h < static_cast<int>(bm.holes.size()); ++h) {
                if (bm.holes[h].d == b.d)
                    same.push_back(h);
            }
            if (same.empty()) return false;

            int h1 = same[rnd(rng, 0, static_cast<int>(same.size()) - 1)];
            int h2 = rnd(rng, 0, static_cast<int>(bm.holes.size()) - 1);
            if (h1 == h2) return false;

            int to = rnd(rng, 0, 3) == 0 ? rnd(rng, 0, P - 1) : b.holder;
            n.push_back({
                b.x + bm.holes[h2].x - bm.holes[h1].x,
                b.y + bm.holes[h2].y - bm.holes[h1].y,
                bm.holes[h2].d, to, b.group
            });
            break;
        }

        case Action::AddRandomPunch: {
            if (diams.empty()) return false;
            int h = rnd(rng, 0, P - 1);
            int d = diams[rnd(rng, 0, static_cast<int>(diams.size()) - 1)];
            ++maxGroup;
            n.push_back({
                rnd(rng, (d + 1) / 2, max((d + 1) / 2, I.presses[h].W - (d + 1) / 2)),
                rnd(rng, -(I.presses[h].H - d) / 2, (I.presses[h].H - d) / 2),
                d, h, maxGroup
            });
            break;
        }

        case Action::RemovePunch: {
            if (n.empty()) return false;
            n.erase(n.begin() + rnd(rng, 0, static_cast<int>(n.size()) - 1));
            break;
        }

        case Action::RealignPunch: {
            if (n.size() < 2 || bm.holes.size() < 2) return false;
            int ia = rnd(rng, 0, static_cast<int>(n.size()) - 1);
            int ib = rnd(rng, 0, static_cast<int>(n.size()) - 1);
            if (ia == ib) return false;

            vector<int> s1, s2;
            for (int h = 0; h < static_cast<int>(bm.holes.size()); ++h) {
                if (bm.holes[h].d == n[ib].d) s1.push_back(h);
                if (bm.holes[h].d == n[ia].d) s2.push_back(h);
            }
            if (s1.empty() || s2.empty()) return false;

            int h1 = s1[rnd(rng, 0, static_cast<int>(s1.size()) - 1)];
            int h2 = s2[rnd(rng, 0, static_cast<int>(s2.size()) - 1)];
            if (h1 == h2) return false;

            n[ia].holder = n[ib].holder;
            n[ia].x = n[ib].x + bm.holes[h2].x - bm.holes[h1].x;
            n[ia].y = n[ib].y + bm.holes[h2].y - bm.holes[h1].y;
            break;
        }

        case Action::SwapPunchDiameter: {
            if (n.size() < 2) return false;
            int ia = rnd(rng, 0, static_cast<int>(n.size()) - 1);
            int ib = rnd(rng, 0, static_cast<int>(n.size()) - 1);
            if (n[ia].d == n[ib].d) return false;
            swap(n[ia].d, n[ib].d);
            break;
        }

        case Action::SplitGroup: {
            if (n.empty()) return false;
            ++maxGroup;
            n[rnd(rng, 0, static_cast<int>(n.size()) - 1)].group = maxGroup;
            // Splitting only changes bookkeeping, not the physical layout.
            return false;
        }

        case Action::Count:
            return false;
    }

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
    ActionStatistics actionStats{};
    Items n;

    while (chrono::steady_clock::now() < deadline) {
        double prog = total > 0
            ? chrono::duration<double>(chrono::steady_clock::now() - t0).count() / total
            : 1.0;
        double T = T0 * (1.0 - prog) + 1.0;

        Action action;
        if (!propose(I, cur, n, diams, maxGroup, rng, action, actionStats))
            continue;

        Eval e = evaluateLayout(I, toLayout(I, n));
        ++iters;

        ActionStats& stats = actionStats[static_cast<int>(action)];
        ++stats.executed;

        double delta = e.cost() - curE.cost();
        // Count every generated improvement, even if simulated annealing rejects it.
        if (delta < 0) {
            ++stats.improved;
            stats.totalImprovement += -delta;
        }

        // Acceptance of worse moves is exp(-delta / T).
        if (delta <= 0 || exp(-delta / T) > static_cast<double>(rng() % 1000000) / 1000000.0) {
            cur = n;
            ++accepted;
            curE = e;

            if (curE.cost() < bestEval.cost()) {
                best = cur;
                bestEval = curE;
            }
        }
    }

    if (getenv("HPP_VERBOSE")) {
        fprintf(stdout, "\t\tanneal: %ld evals, %ld accepted, init %lld best %lld\n",
                iters, accepted, (long long)initCycle, (long long)bestEval.cycle);

        fprintf(stdout, "\nAction statistics (equal selection probability: %.2f%% each):\n",
                100.0 / ACTION_COUNT);
        fprintf(stdout, "%-22s %10s %10s %10s %12s %18s\n",
                "Action", "Selected", "Executed", "Improved", "Success %", "Total improvement");

        for (int i = 0; i < ACTION_COUNT; ++i) {
            const ActionStats& stats = actionStats[i];
            double rate = stats.executed > 0
                ? 100.0 * static_cast<double>(stats.improved) / stats.executed
                : 0.0;
            fprintf(stdout, "%-22s %10ld %10ld %10ld %11.2f%% %18.2f\n",
                    ACTION_NAMES[i], stats.selected, stats.executed, stats.improved,
                    rate, stats.totalImprovement);
        }
    }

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