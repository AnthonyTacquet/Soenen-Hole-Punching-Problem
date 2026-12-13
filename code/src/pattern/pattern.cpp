#include "pattern/pattern.h"

#include <algorithm>
#include <array>
#include <climits>
#include <cstdlib>
#include <map>

using namespace std;

// Squared distance between two points (avoids a square root).
static inline ll squaredDistance(int ax, int ay, int bx, int by) {
    ll dx = ax - bx, dy = ay - by;
    return dx * dx + dy * dy;
}

vector<Pattern> extractPatterns(const Instance& I, const Beam& B, int variant, mt19937& rng) {
    // Use the smallest holder among all presses as the sliding window.
    int W = INT_MAX, H = INT_MAX, dy = INT_MAX;
    for (auto& press : I.presses) {
        W = min(W, press.W);
        H = min(H, press.H);
        dy = min(dy, press.dy);
    }
    const ll clearanceSquared = (ll)I.g * I.g;

    vector<int> uncovered;                       // indices of holes still to cover
    for (int h = 0; h < (int)B.holes.size(); ++h)
        uncovered.push_back(h);

    vector<Pattern> out;

    while (!uncovered.empty()) {
        // ---- choose the anchor hole (the extreme hole of the next window)
        int anchor = uncovered[0];
        bool right = true;                       // anchor the window at the right edge
        if (variant == 1) right = false;
        if (variant == 2) right = (rng() & 1) != 0;

        for (int h : uncovered)
            if (right ? B.holes[h].x > B.holes[anchor].x : B.holes[h].x < B.holes[anchor].x)
                anchor = h;

        const HoleSpec& anchorHole = B.holes[anchor];

        // Window along the beam = [xl, xl + W].
        int xl;
        if (variant == 2)
            xl = anchorHole.x - (int)(rng() % (unsigned)(W + 1));   // random placement
        else
            xl = right ? anchorHole.x - W : anchorHole.x;           // anchor at the extreme edge

        vector<int> inWindow;
        for (int h : uncovered)
            if (B.holes[h].x >= xl && B.holes[h].x <= xl + W)
                inWindow.push_back(h);

        // ---- choose the window's y centre (restricted by the holder travel)
        auto clampY = [&](int y) { return max(-dy / 2, min(dy / 2, y)); };

        // Try the anchor hole plus every hole in the window, each at three
        // offsets (centred, top-aligned, bottom-aligned). Keep the centre that
        // covers the most holes.
        vector<int> centerCandidates;
        centerCandidates.push_back(clampY(anchorHole.y));
        centerCandidates.push_back(clampY(anchorHole.y - H / 2));
        centerCandidates.push_back(clampY(anchorHole.y + H / 2));
        for (int h : inWindow) {
            centerCandidates.push_back(clampY(B.holes[h].y));
            centerCandidates.push_back(clampY(B.holes[h].y - H / 2));
            centerCandidates.push_back(clampY(B.holes[h].y + H / 2));
        }

        int bestCenterY = centerCandidates[0], bestCount = -1;
        for (int yc : centerCandidates) {
            if (2 * abs(anchorHole.y - yc) > H)
                continue;
            int count = 0;
            for (int h : inWindow)
                if (2 * abs(B.holes[h].y - yc) <= H)
                    ++count;
            if (count > bestCount || (count == bestCount && abs(yc) < abs(bestCenterY))) {
                bestCount = count;
                bestCenterY = yc;
            }
        }
        int yc = bestCenterY;

        // ---- keep the holes that respect the punch clearance; the others must
        //      be covered by a later (split) pattern.
        vector<int> keptHoles{anchor};
        vector<int> candidates;
        for (int h : inWindow)
            if (h != anchor && 2 * abs(B.holes[h].y - yc) <= H)
                candidates.push_back(h);

        // Closest holes first (a simple packing heuristic).
        sort(candidates.begin(), candidates.end(), [&](int a, int b) {
            return squaredDistance(B.holes[a].x, B.holes[a].y, anchorHole.x, anchorHole.y)
                 < squaredDistance(B.holes[b].x, B.holes[b].y, anchorHole.x, anchorHole.y);
        });
        for (int h : candidates) {
            bool ok = true;
            for (int k : keptHoles)
                if (squaredDistance(B.holes[h].x, B.holes[h].y, B.holes[k].x, B.holes[k].y) < clearanceSquared) {
                    ok = false;
                    break;
                }
            if (ok)
                keptHoles.push_back(h);
        }

        // Emit the pattern in window-local coordinates.
        Pattern pattern;
        for (int h : keptHoles)
            pattern.pts.push_back({B.holes[h].x - xl, B.holes[h].y - yc, B.holes[h].d});
        out.push_back(pattern);

        // Remove the covered holes from the "still uncovered" list.
        for (int h : keptHoles)
            uncovered.erase(find(uncovered.begin(), uncovered.end(), h));
    }
    return out;
}

// Normalise a pattern: translate it so its smallest x and y are 0, then sort
// the points. Used to compare patterns regardless of their translation.
static vector<Pt> normalize(const vector<Pt>& pts) {
    int minX = INT_MAX, minY = INT_MAX;
    for (auto& p : pts) {
        minX = min(minX, p.x);
        minY = min(minY, p.y);
    }
    vector<Pt> result;
    for (auto& p : pts)
        result.push_back({p.x - minX, p.y - minY, p.d});
    sort(result.begin(), result.end(), [](const Pt& a, const Pt& b) {
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
        return a.d < b.d;
    });
    return result;
}

vector<Pattern> dedupePatterns(const vector<Pattern>& v) {
    // Patterns are keyed by their normalised point list.
    map<vector<array<int, 3>>, int> indexOf;
    vector<Pattern> out;
    for (const Pattern& p : v) {
        vector<Pt> n = normalize(p.pts);
        vector<array<int, 3>> key;
        for (auto& pt : n)
            key.push_back({pt.x, pt.y, pt.d});
        auto it = indexOf.find(key);
        if (it == indexOf.end()) {
            indexOf[key] = (int)out.size();
            Pattern merged;
            merged.pts = n;
            merged.weight = p.weight;
            out.push_back(merged);
        } else {
            out[it->second].weight += p.weight;
        }
    }
    return out;
}

// Best way to overlay pattern B on pattern A; returns the number of coinciding
// holes (0 = no valid merge possible). The merged pattern is written to `out`.
static int bestOverlay(const Instance& I, const Pattern& A, const Pattern& B,
                       int maxW, int maxH, Pattern& out, mt19937& rng) {
    const ll clearanceSquared = (ll)I.g * I.g;
    int best = 0, ties = 0;

    // Try every pair of equal-diameter points as the alignment anchor.
    for (const Pt& a : A.pts) {
        for (const Pt& b : B.pts) {
            if (a.d != b.d)
                continue;

            // Translation that puts b exactly on a.
            int tx = a.x - b.x, ty = a.y - b.y;

            // Build the union: points of A, plus points of B shifted by (tx, ty)
            // that do not coincide with any point of A.
            vector<Pt> unionPts = A.pts;
            vector<Pt> added;
            int coinciding = 0;
            for (const Pt& q : B.pts) {
                Pt shifted{q.x + tx, q.y + ty, q.d};
                bool same = false;
                for (const Pt& e : A.pts)
                    if (e.d == shifted.d && e.x == shifted.x && e.y == shifted.y) {
                        same = true;
                        break;
                    }
                if (same)
                    ++coinciding;
                else
                    added.push_back(shifted);
            }

            if (coinciding == 0 || coinciding < best)
                continue;

            // The added points must keep the clearance to everything.
            bool ok = true;
            for (size_t i = 0; i < added.size() && ok; ++i) {
                for (const Pt& e : A.pts)
                    if (squaredDistance(e.x, e.y, added[i].x, added[i].y) < clearanceSquared) {
                        ok = false;
                        break;
                    }
                for (size_t j = i + 1; j < added.size() && ok; ++j)
                    if (squaredDistance(added[j].x, added[j].y, added[i].x, added[i].y) < clearanceSquared)
                        ok = false;
            }
            if (!ok)
                continue;

            for (auto& s : added)
                unionPts.push_back(s);

            // The merged pattern must fit in the allowed compact bounding box.
            int x0 = INT_MAX, x1 = INT_MIN, y0 = INT_MAX, y1 = INT_MIN;
            for (auto& p : unionPts) {
                x0 = min(x0, p.x);
                x1 = max(x1, p.x);
                y0 = min(y0, p.y);
                y1 = max(y1, p.y);
            }
            if (x1 - x0 > maxW || y1 - y0 > maxH)
                continue;

            if (coinciding > best) {
                best = coinciding;
                ties = 1;
                out.pts = unionPts;
            } else if (coinciding == best && rng() % (++ties) == 0) {
                // Among equal-best merges, pick one at random (diversification).
                out.pts = unionPts;
            }
        }
    }
    out.weight = A.weight + B.weight;
    return best;
}

vector<Pattern> mergePatterns(const Instance& I, vector<Pattern> v, mt19937& rng) {
    int W = INT_MAX, H = INT_MAX;
    for (auto& press : I.presses) {
        W = min(W, press.W);
        H = min(H, press.H);
    }
    // The compact (merged) form may exceed one holder in x, but never in y.
    const int maxW = 2 * W, maxH = H;

    // Cap the pool so the O(n^2) pairwise gain matrix stays fast and the
    // runtime stays bounded: keep the most-used patterns (weight descending,
    // with a deterministic tie-break).
    const int MAX_PATTERNS = 200;
    if ((int)v.size() > MAX_PATTERNS) {
        sort(v.begin(), v.end(), [](const Pattern& a, const Pattern& b) {
            if (a.weight != b.weight) return a.weight > b.weight;
            if (a.pts.size() != b.pts.size()) return a.pts.size() < b.pts.size();
            for (size_t i = 0; i < a.pts.size(); ++i) {
                if (a.pts[i].x != b.pts[i].x) return a.pts[i].x < b.pts[i].x;
                if (a.pts[i].y != b.pts[i].y) return a.pts[i].y < b.pts[i].y;
                if (a.pts[i].d != b.pts[i].d) return a.pts[i].d < b.pts[i].d;
            }
            return false;
        });
        v.resize(MAX_PATTERNS);
    }

    const size_t n = v.size();

    // gain[i][j] = number of coinciding holes when merging i and j (cached).
    vector<vector<int>> gain(n, vector<int>(n, 0));
    vector<char> alive(n, 1);   // alive[i] = pattern i still exists (not merged away)

    auto calcGain = [&](size_t i, size_t j) {
        Pattern merged;
        return bestOverlay(I, v[i], v[j], maxW, maxH, merged, rng);
    };

    // Precompute all pairwise gains.
    for (size_t i = 0; i < n; ++i)
        for (size_t j = i + 1; j < n; ++j)
            gain[i][j] = gain[j][i] = calcGain(i, j);

    // Greedily merge the currently best pair until nothing improves.
    while (true) {
        int bestGain = 0;
        size_t bestI = 0, bestJ = 0;
        for (size_t i = 0; i < n; ++i) {
            if (!alive[i])
                continue;
            for (size_t j = i + 1; j < n; ++j)
                if (alive[j] && gain[i][j] > bestGain) {
                    bestGain = gain[i][j];
                    bestI = i;
                    bestJ = j;
                }
        }
        if (bestGain == 0)
            break;

        Pattern merged;
        if (bestOverlay(I, v[bestI], v[bestJ], maxW, maxH, merged, rng) == 0) {
            // The cached gain is stale; remember that and move on.
            gain[bestI][bestJ] = gain[bestJ][bestI] = 0;
            continue;
        }

        // Merge bestJ into bestI; only bestI's row of gains changes.
        v[bestI] = merged;
        alive[bestJ] = 0;
        for (size_t k = 0; k < n; ++k) {
            if (!alive[k] || k == bestI)
                continue;
            gain[bestI][k] = gain[k][bestI] = calcGain(bestI, k);
        }
    }

    vector<Pattern> out;
    for (size_t i = 0; i < n; ++i) {
        if (alive[i]) {
            v[i].pts = normalize(v[i].pts);
            out.push_back(v[i]);
        }
    }
    return out;
}
