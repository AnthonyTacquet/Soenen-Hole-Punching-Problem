#include "placement/placement.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <set>

using namespace std;

// Cumulative move probabilities (percentages) used by proposeNeighbor().
// The branches below test `r < chance...` in strictly increasing order, so a
// move fires when r falls between its threshold and the previous threshold.
// With r uniform in [0, 99], each move's probability is the difference between
// consecutive thresholds (the remainder falls through to the "split group"
// fallback). The thresholds must stay sorted in the same order as the branches.
static constexpr int chanceSwap2PunchDiameter = 2;    // swap two punches' diameters
static constexpr int chanceShift1Holder       = 5;    // shift everything on one holder
static constexpr int chanceGroupMove          = 33;   // shift a whole group
static constexpr int chanceRemovePunch        = 35;   // remove a punch
static constexpr int chanceShift1Punch        = 36;   // shift a single punch
static constexpr int chanceMoveGroupHolder    = 44;   // move a group to another holder
static constexpr int chanceCloneGroupToHolder = 52;   // clone a group on another holder
static constexpr int chanceRealignPunch       = 56;   // re-align one punch to another
static constexpr int chanceAddAlignedPunch    = 70;   // add a punch aligned to an existing one
static constexpr int chanceAddRandomPunch     = 98;   // add a random punch

Layout toLayout(const Instance& I, const Items& items) {
    Layout L(I.presses.size());
    for (const Item& item : items)
        L.punches[item.holder].push_back({item.x, item.y, item.d});
    return L;
}

bool itemsValid(const Instance& I, const Items& items) {
    return layoutValid(I, toLayout(I, items));
}

// Random integer in [lo, hi] (both ends inclusive).
static int rnd(mt19937& rng, int lo, int hi) {
    if (hi <= lo) return lo;
    return lo + (int)(rng() % (unsigned)(hi - lo + 1));
}

// Can a punch of diameter d be placed at (x, y) on this holder, respecting the
// holder bounds and the clearance to every other punch already there?
static bool fitsAt(const Instance& I, const Items& items, int holder, int x, int y, int d) {
    const PressSpec& press = I.presses[holder];
    if (!punchInsideHolder(press, x, y, d))
        return false;
    const ll clearanceSquared = (ll)I.g * I.g;
    for (const Item& other : items) {
        if (other.holder != holder)
            continue;
        ll dx = other.x - x;
        ll dy = other.y - y;
        if (dx * dx + dy * dy < clearanceSquared)
            return false;
    }
    return true;
}

// Find a translation (tx, ty) that places all of `pts` inside the holder while
// respecting the clearance. Returns false when none exists.
static bool findOffset(const Instance& I, const Items& items, int holder, const vector<Pt>& pts,
                       int step, mt19937& rng, int& tx, int& ty) {
    const PressSpec& press = I.presses[holder];
    // Compute the translation range that keeps every punch circle inside the holder.
    int minTx = INT_MIN, maxTx = INT_MAX, minTy = INT_MIN, maxTy = INT_MAX;
    for (auto& p : pts) {
        int r = (p.d + 1) / 2;
        minTx = max(minTx, r - p.x);
        maxTx = min(maxTx, press.W - r - p.x);
        minTy = max(minTy, -(press.H - p.d) / 2 - p.y);
        maxTy = min(maxTy, (press.H - p.d) / 2 - p.y);
    }
    if (minTx > maxTx || minTy > maxTy)
        return false;

    int xSteps = (maxTx - minTx) / step + 1;
    int ySteps = (maxTy - minTy) / step + 1;
    int phase = (int)(rng() % (unsigned)ySteps);
    for (int ix = 0; ix < xSteps; ++ix) {           // left-most first -> compact packing
        for (int iy = 0; iy < ySteps; ++iy) {
            int x = minTx + ix * step;
            int y = minTy + ((iy + phase) % ySteps) * step;
            bool ok = true;
            for (auto& p : pts)
                if (!fitsAt(I, items, holder, p.x + x, p.y + y, p.d)) {
                    ok = false;
                    break;
                }
            if (ok) {
                // Intra-pattern clearance is guaranteed by the merge/extract step.
                tx = x;
                ty = y;
                return true;
            }
        }
    }
    return false;
}

Items placePatterns(const Instance& I, vector<Pattern> patterns, int mode, mt19937& rng) {
    Items items;
    int nextGroup = 0;
    const int pressCount = (int)I.presses.size();
    const int step = max(1, I.g / 4); // defines the grid resolution

    // Place the biggest (most-used) patterns first.
    sort(patterns.begin(), patterns.end(), [](const Pattern& a, const Pattern& b) {
        return (long)a.weight * a.pts.size() > (long)b.weight * b.pts.size();
    });

    deque<Pattern> queue(patterns.begin(), patterns.end());
    int counter = 0;
    while (!queue.empty()) {
        Pattern pattern = queue.front();
        queue.pop_front();

        // Decide the order in which to try the holders.
        vector<int> order;
        if (mode == 2) {
            // Fill the emptier holder first.
            vector<int> counts(pressCount, 0);
            for (auto& it : items)
                ++counts[it.holder];
            for (int i = 0; i < pressCount; ++i)
                order.push_back(i);
            sort(order.begin(), order.end(), [&](int a, int b) { return counts[a] < counts[b]; });
        } else {
            // Otherwise alternate between holders.
            for (int i = 0; i < pressCount; ++i)
                order.push_back((counter + i) % pressCount);
        }
        ++counter;

        bool placedAny = false;
        for (int holder : order) {
            int tx, ty;
            if (findOffset(I, items, holder, pattern.pts, step, rng, tx, ty)) {
                int groupId = nextGroup++;
                for (auto& p : pattern.pts)
                    items.push_back({p.x + tx, p.y + ty, p.d, holder, groupId});
                placedAny = true;
                if (mode != 1)
                    break;               // mode 1 clones the pattern on every holder
            }
        }

        // Does not fit anywhere: split along the longer dimension and retry.
        if (!placedAny && pattern.pts.size() > 1) {
            int x0 = INT_MAX, x1 = INT_MIN, y0 = INT_MAX, y1 = INT_MIN;
            for (auto& p : pattern.pts) {
                x0 = min(x0, p.x);
                x1 = max(x1, p.x);
                y0 = min(y0, p.y);
                y1 = max(y1, p.y);
            }
            bool byX = (x1 - x0) >= (y1 - y0);
            sort(pattern.pts.begin(), pattern.pts.end(),
                 [&](const Pt& a, const Pt& b) { return byX ? a.x < b.x : a.y < b.y; });

            size_t half = pattern.pts.size() / 2;
            Pattern left, right;
            left.pts.assign(pattern.pts.begin(), pattern.pts.begin() + half);
            right.pts.assign(pattern.pts.begin() + half, pattern.pts.end());
            left.weight = right.weight = pattern.weight;
            queue.push_back(left);
            queue.push_back(right);
        }
    }
    return items;
}

void repairCoverage(const Instance& I, Items& items, mt19937& rng) {
    const int pressCount = (int)I.presses.size();

    for (int attempt = 0; attempt < ATTEMPTS; ++attempt) {
        Layout L = toLayout(I, items);

        // Find the first hole that no punch can reach.
        const HoleSpec* missingHole = nullptr;
        for (const Beam& beam : I.beams) {
            for (const HoleSpec& hole : beam.holes) {
                if (!holeReachable(I, hole, L)) {
                    missingHole = &hole;
                    break;
                }
            }
            if (missingHole) break;
        }
        if (!missingHole)
            return;                       // every hole reachable: nothing to repair

        bool placed = false;
        // Try random positions for a new punch that can reach the missing hole.
        for (int t = 0; t < ITER_PLACEMENTS && !placed; ++t) {
            int holder = rnd(rng, 0, pressCount - 1);
            const PressSpec& press = I.presses[holder];
            int maxY = (press.H - missingHole->d) / 2;
            int ylo = max(-maxY, missingHole->y - press.dy / 2);  // lower bound of the new punch's y
            int yhi = min(maxY, missingHole->y + press.dy / 2);   // upper bound

            if (ylo > yhi || press.W < missingHole->d)
                continue;

            int x = rnd(rng, (missingHole->d + 1) / 2, press.W - (missingHole->d + 1) / 2);
            int y = rnd(rng, ylo, yhi);

            if (fitsAt(I, items, holder, x, y, missingHole->d)) {
                int largestGroup = (items.empty() ? 0 : max_element(items.begin(), items.end(),
                               [](const Item& a, const Item& b) { return a.group < b.group; })->group);
                int groupId = 1 + largestGroup;
                items.push_back({x, y, missingHole->d, holder, groupId});
                placed = true;
            }
        }

        // No free position: drop a punch whose diameter occurs more than once to
        // make room for the next attempt.
        if (!placed && !items.empty()) {
            vector<int> candidates;
            for (size_t i = 0; i < items.size(); ++i) {
                int sameDiameter = 0;
                for (auto& o : items)
                    if (o.d == items[i].d)
                        ++sameDiameter;
                if (sameDiameter > 1)
                    candidates.push_back((int)i);
            }
            if (candidates.empty())      // cannot repair
                return;
            items.erase(items.begin() + candidates[rnd(rng, 0, (int)candidates.size() - 1)]);
        }
    }
}

namespace {

// Random neighbour of `cur`; returns false if the move was a no-op or produced
// an invalid layout.
bool proposeNeighbor(const Instance& I, const Items& cur, Items& n, const vector<int>& diameters,
                     int& maxGroup, mt19937& rng) {
    const int pressCount = (int)I.presses.size();
    n = cur;
    int r = rnd(rng, 0, 99);                                   // which move to make
    const PressSpec& anyPress = I.presses[rnd(rng, 0, pressCount - 1)];
    const Beam& beam = I.beams[rnd(rng, 0, (int)I.beams.size() - 1)];

    if (r < chanceSwap2PunchDiameter && n.size() >= 2) {
        // Swap two punches' diameters.
        int ia = rnd(rng, 0, (int)n.size() - 1);
        int ib = rnd(rng, 0, (int)n.size() - 1);
        if (n[ia].d == n[ib].d)
            return false;
        swap(n[ia].d, n[ib].d);
    } else if (r < chanceShift1Holder && !n.empty()) {
        // Shift everything on one holder.
        int holder = rnd(rng, 0, pressCount - 1);
        int dx = rnd(rng, -anyPress.W / 4, anyPress.W / 4);
        int dy = rnd(rng, -anyPress.H / 4, anyPress.H / 4);
        for (auto& it : n)
            if (it.holder == holder) {
                it.x += dx;
                it.y += dy;
            }
    } else if (r < chanceGroupMove && !n.empty()) {
        // Shift a whole group by a random offset.
        int groupId = n[rnd(rng, 0, (int)n.size() - 1)].group;
        int dx = rnd(rng, -anyPress.W / 4, anyPress.W / 4);
        int dy = rnd(rng, -anyPress.H / 4, anyPress.H / 4);
        for (auto& it : n)
            if (it.group == groupId) {
                it.x += dx;
                it.y += dy;
            }
    } else if (r < chanceRemovePunch && !n.empty()) {
        // Remove a random punch.
        n.erase(n.begin() + rnd(rng, 0, (int)n.size() - 1));
    } else if (r < chanceShift1Punch && !n.empty()) {
        // Shift a single punch.
        Item& it = n[rnd(rng, 0, (int)n.size() - 1)];
        it.x += rnd(rng, -anyPress.W / 8, anyPress.W / 8);
        it.y += rnd(rng, -anyPress.H / 4, anyPress.H / 4);
    } else if (r < chanceMoveGroupHolder && !n.empty()) {
        // Move a whole group to another holder.
        int groupId = n[rnd(rng, 0, (int)n.size() - 1)].group;
        int to = rnd(rng, 0, pressCount - 1);
        for (auto& it : n)
            if (it.group == groupId)
                it.holder = to;
    } else if (r < chanceCloneGroupToHolder && !n.empty()) {
        // Clone a group onto another holder (duplicating its punches there).
        int groupId = n[rnd(rng, 0, (int)n.size() - 1)].group;
        int to = rnd(rng, 0, pressCount - 1);
        ++maxGroup;
        Items addedItems;
        for (auto& it : n)
            if (it.group == groupId && it.holder != to) {
                Item copy = it;
                copy.holder = to;
                copy.group = maxGroup;
                addedItems.push_back(copy);
            }
        n.insert(n.end(), addedItems.begin(), addedItems.end());
    } else if (r < chanceRealignPunch && n.size() >= 2) {
        // Re-align one punch onto another punch's holder, using a pair of holes
        // as the relative-offset template.
        int ia = rnd(rng, 0, (int)n.size() - 1);
        int ib = rnd(rng, 0, (int)n.size() - 1);
        if (ia == ib || beam.holes.size() < 2)
            return false;

        vector<int> holesForB, holesForA;
        for (int h = 0; h < (int)beam.holes.size(); ++h) {
            if (beam.holes[h].d == n[ib].d) holesForB.push_back(h);
            if (beam.holes[h].d == n[ia].d) holesForA.push_back(h);
        }
        if (holesForB.empty() || holesForA.empty())
            return false;

        int h1 = holesForB[rnd(rng, 0, (int)holesForB.size() - 1)];
        int h2 = holesForA[rnd(rng, 0, (int)holesForA.size() - 1)];
        if (h1 == h2)
            return false;

        n[ia].holder = n[ib].holder;
        n[ia].x = n[ib].x + beam.holes[h2].x - beam.holes[h1].x;
        n[ia].y = n[ib].y + beam.holes[h2].y - beam.holes[h1].y;
    } else if (r < chanceAddAlignedPunch && !n.empty()) {
        // Add a punch aligned with an existing one: the new punch's offset from
        // the existing one mirrors a pair of holes of the same beam, so both
        // can be punched in one stroke.
        const Item& base = n[rnd(rng, 0, (int)n.size() - 1)];
        vector<int> sameDiameterHoles;                       // holes matching base's diameter
        for (int h = 0; h < (int)beam.holes.size(); ++h)
            if (beam.holes[h].d == base.d)
                sameDiameterHoles.push_back(h);

        if (sameDiameterHoles.empty() || beam.holes.size() < 2)
            return false;

        int h1 = sameDiameterHoles[rnd(rng, 0, (int)sameDiameterHoles.size() - 1)];
        int h2 = rnd(rng, 0, (int)beam.holes.size() - 1);
        if (h1 == h2)
            return false;

        int to = rnd(rng, 0, 3) == 0 ? rnd(rng, 0, pressCount - 1) : base.holder;
        n.push_back({
            base.x + beam.holes[h2].x - beam.holes[h1].x,
            base.y + beam.holes[h2].y - beam.holes[h1].y,
            beam.holes[h2].d, to, base.group
        });
    } else if (r < chanceAddRandomPunch) {
        // Add a punch at a random position.
        int holder = rnd(rng, 0, pressCount - 1);
        ++maxGroup;
        int d = diameters[rnd(rng, 0, (int)diameters.size() - 1)];
        n.push_back({
            rnd(rng, (d + 1) / 2, max((d + 1) / 2, I.presses[holder].W - (d + 1) / 2)),
            rnd(rng, -(I.presses[holder].H - d) / 2, (I.presses[holder].H - d) / 2),
            d, holder, maxGroup
        });
    } else if (!n.empty()) {
        // Split a group: layout unchanged, only bookkeeping.
        ++maxGroup;
        n[rnd(rng, 0, (int)n.size() - 1)].group = maxGroup;
        return false;
    } else {
        return false;
    }

    // The move is only accepted if the resulting layout is valid.
    return itemsValid(I, n);
}

}  // namespace

Items anneal(const Instance& I, Items current, long maxEvals, mt19937& rng, Eval& bestEval,
             const std::function<void(ll)>& onImprove) {
    Eval currentEval = evaluateLayout(I, toLayout(I, current));
    Items best = current;
    bestEval = currentEval;
    const ll initCycle = currentEval.cycle;
    if (I.beams.empty() || maxEvals <= 0)
        return best;

    // Collect the distinct hole diameters (candidate diameters for new punches).
    vector<int> diameters;
    for (auto& beam : I.beams)
        for (auto& hole : beam.holes)
            if (find(diameters.begin(), diameters.end(), hole.d) == diameters.end())
                diameters.push_back(hole.d);

    double initialTemperature = max(100.0, 0.02 * currentEval.cost());

    int maxGroup = 0;
    for (auto& it : current)
        maxGroup = max(maxGroup, it.group);

    long evals = 0, accepted = 0;
    Items neighbor;
    static bool traceInit = (getenv("HPP_TRACE") != nullptr);
    static long traceAggPropose = 0, traceAggEval = 0;

    // Fixed number of layout evaluations: the whole search (including the
    // cooling schedule) depends only on the RNG seed, never on wall-clock time,
    // so results are reproducible.
    while (evals < maxEvals) {
        // The temperature cools linearly from initialTemperature down to 1 over
        // the fixed number of evaluations.
        double progress = (double)evals / (double)maxEvals;
        double temperature = initialTemperature * (1.0 - progress) + 1.0;

        const auto tP0 = chrono::steady_clock::now();
        if (!proposeNeighbor(I, current, neighbor, diameters, maxGroup, rng))
            continue;
        const auto tP1 = chrono::steady_clock::now();
        if (traceInit) traceAggPropose += chrono::duration_cast<chrono::microseconds>(tP1 - tP0).count();

        Eval e = evaluateLayout(I, toLayout(I, neighbor));
        if (traceInit) traceAggEval += chrono::duration_cast<chrono::microseconds>(chrono::steady_clock::now() - tP1).count();

        ++evals;
        double delta = e.cost() - currentEval.cost();   // how much worse the move is
        // Accept better moves always; accept worse moves with probability exp(-delta / T).
        if (delta <= 0 || exp(-delta / temperature) > (double)(rng() % 1000000) / 1000000.0) {
            current = neighbor;
            ++accepted;
            currentEval = e;
            if (currentEval.cost() < bestEval.cost()) {  // new best found
                best = current;
                bestEval = currentEval;
                if (onImprove) onImprove(bestEval.cycle);
            }
        }
    }

    if (getenv("HPP_VERBOSE"))
        fprintf(stdout, "\t\tanneal: %ld evals, %ld accepted, init %lld best %lld\n",
                evals, accepted, (long long)initCycle, (long long)bestEval.cycle);
    if (traceInit && evals > 0)
        fprintf(stderr, "[anneal-trace] evals=%ld propose=%.3fms/eval evaluateLayout=%.3fms/eval\n",
                evals, traceAggPropose / 1000.0 / evals, traceAggEval / 1000.0 / evals);
    return best;
}

// Deterministic descent: (1) try every punch that is aligned (via a pair of
// holes of one beam) with an existing punch and keep the best improving one,
// (2) drop punches that are not needed. Runs until no further improvement is
// possible, so the result depends only on the input (deterministic).
Items polish(const Instance& I, Items current, long maxEvals, Eval& currentEval,
             const std::function<void(ll)>& onImprove) {
    const int pressCount = (int)I.presses.size();
    currentEval = evaluateLayout(I, toLayout(I, current));

    long evals = 0;
    bool improved = true;
    while (improved && evals < maxEvals) {
        improved = false;

        // (1) Best-improvement over aligned punch additions.
        Items bestNeighbor;
        Eval bestEval = currentEval;
        set<array<int, 4>> tried;   // (x, y, diameter, holder) already considered
        for (size_t i = 0; i < current.size() && evals < maxEvals; ++i) {
            const Item& base = current[i];
            for (const Beam& beam : I.beams) {
                for (int h1 = 0; h1 < (int)beam.holes.size(); ++h1) {
                    if (beam.holes[h1].d != base.d)
                        continue;

                    for (int h2 = 0; h2 < (int)beam.holes.size() && evals < maxEvals; ++h2) {
                        if (h1 == h2)
                            continue;

                        // Punch for hole h2, aligned with the punch for hole h1.
                        int x = base.x + beam.holes[h2].x - beam.holes[h1].x;
                        int y = base.y + beam.holes[h2].y - beam.holes[h1].y;
                        for (int to = 0; to < pressCount; ++to) {
                            if (!fitsAt(I, current, to, x, y, beam.holes[h2].d))
                                continue;
                            if (!tried.insert({x, y, beam.holes[h2].d, to}).second)  // already tried
                                continue;

                            Items neighbor = current;
                            neighbor.push_back({x, y, beam.holes[h2].d, to, base.group});
                            Eval e = evaluateLayout(I, toLayout(I, neighbor));
                            ++evals;

                            if (e.cost() < bestEval.cost()) {
                                bestEval = e;
                                bestNeighbor = neighbor;
                            }
                        }
                    }
                }
            }
        }
        if (!bestNeighbor.empty()) {
            current = bestNeighbor;
            currentEval = bestEval;
            improved = true;
            if (onImprove) onImprove(currentEval.cycle);
            continue;
        }

        // (2) Remove punches that do not hurt the cost.
        for (size_t i = 0; i < current.size() && evals < maxEvals; ) {
            Items neighbor = current;
            neighbor.erase(neighbor.begin() + i);
            Eval e = evaluateLayout(I, toLayout(I, neighbor));
            ++evals;

            if (e.cost() <= currentEval.cost()) {
                bool strictlyBetter = e.cost() < currentEval.cost();
                current = neighbor;
                currentEval = e;
                improved = true;
                if (strictlyBetter && onImprove) onImprove(currentEval.cycle);
                // Do not advance i: the next punch has moved into slot i.
            } else {
                ++i;
            }
        }
    }
    return current;
}
