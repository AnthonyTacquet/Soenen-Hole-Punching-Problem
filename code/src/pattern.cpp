#include "pattern.h"

#include <algorithm>
#include <climits>
#include <cstdlib>
#include <array>
#include <map>

using namespace std;

static inline ll d2(int ax, int ay, int bx, int by) {
    ll dx = ax - bx, dy = ay - by;
    return dx * dx + dy * dy;
}

vector<Cluster> extractPatterns(const Instance& I, const Beam& B, int variant, mt19937& rng) {
    int W = INT_MAX, H = INT_MAX, dy = INT_MAX;
    for (auto& p : I.presses) { W = min(W, p.W); H = min(H, p.H); dy = min(dy, p.dy); }
    const ll g2 = (ll)I.g * I.g;

    vector<int> unc;
    for (int h = 0; h < (int)B.holes.size(); ++h) unc.push_back(h);
    vector<Cluster> out;

    while (!unc.empty()) {
        // --- anchor hole
        int anchor = unc[0];
        bool right = true;
        if (variant == 1) right = false;
        if (variant == 2) right = (rng() & 1) != 0;
        for (int h : unc) {
            if (right ? B.holes[h].x > B.holes[anchor].x : B.holes[h].x < B.holes[anchor].x) anchor = h;
        }
        const HoleSpec& A = B.holes[anchor];
        int xl;                                   // window = [xl, xl+W] along the beam
        if (variant == 2) xl = A.x - (int)(rng() % (unsigned)(W + 1));
        else xl = right ? A.x - W : A.x;

        vector<int> inx;
        for (int h : unc)
            if (B.holes[h].x >= xl && B.holes[h].x <= xl + W) inx.push_back(h);

        // --- y position of the window (centre yc, restricted by the holder travel)
        auto clampY = [&](int y) { return max(-dy / 2, min(dy / 2, y)); };
        vector<int> ycs{clampY(A.y), clampY(A.y - H / 2), clampY(A.y + H / 2)};
        for (int h : inx) { ycs.push_back(clampY(B.holes[h].y)); ycs.push_back(clampY(B.holes[h].y - H / 2)); ycs.push_back(clampY(B.holes[h].y + H / 2)); }
        int bestYc = ycs[0], bestCnt = -1;
        for (int yc : ycs) {
            if (2 * abs(A.y - yc) > H) continue;
            int cnt = 0;
            for (int h : inx) if (2 * abs(B.holes[h].y - yc) <= H) ++cnt;
            if (cnt > bestCnt || (cnt == bestCnt && abs(yc) < abs(bestYc))) { bestCnt = cnt; bestYc = yc; }
        }
        int yc = bestYc;

        // --- keep holes that respect the punch clearance (otherwise the pattern is split)
        vector<int> kept{anchor};
        vector<int> others;
        for (int h : inx)
            if (h != anchor && 2 * abs(B.holes[h].y - yc) <= H) others.push_back(h);
        sort(others.begin(), others.end(), [&](int a, int b) {
            return d2(B.holes[a].x, B.holes[a].y, A.x, A.y) < d2(B.holes[b].x, B.holes[b].y, A.x, A.y);
        });
        for (int h : others) {
            bool ok = true;
            for (int k : kept)
                if (d2(B.holes[h].x, B.holes[h].y, B.holes[k].x, B.holes[k].y) < g2) { ok = false; break; }
            if (ok) kept.push_back(h);
        }

        Cluster c;
        for (int h : kept) c.pts.push_back({B.holes[h].x - xl, B.holes[h].y - yc, B.holes[h].d});
        out.push_back(c);
        for (int h : kept) unc.erase(find(unc.begin(), unc.end(), h));
    }
    return out;
}

static vector<Pt> normalized(const vector<Pt>& pts) {
    int mx = INT_MAX, my = INT_MAX;
    for (auto& p : pts) { mx = min(mx, p.x); my = min(my, p.y); }
    vector<Pt> r;
    for (auto& p : pts) r.push_back({p.x - mx, p.y - my, p.d});
    sort(r.begin(), r.end(), [](const Pt& a, const Pt& b) {
        if (a.x != b.x) return a.x < b.x;
        if (a.y != b.y) return a.y < b.y;
        return a.d < b.d;
    });
    return r;
}

vector<Cluster> dedupePatterns(const vector<Cluster>& v) {
    map<vector<array<int, 3>>, int> idx;
    vector<Cluster> out;
    for (const Cluster& c : v) {
        vector<Pt> n = normalized(c.pts);
        vector<array<int, 3>> key;
        for (auto& p : n) key.push_back({p.x, p.y, p.d});
        auto it = idx.find(key);
        if (it == idx.end()) {
            idx[key] = (int)out.size();
            Cluster nc;
            nc.pts = n;
            nc.weight = c.weight;
            out.push_back(nc);
        } else {
            out[it->second].weight += c.weight;
        }
    }
    return out;
}

// best way to overlay B on A; returns the number of coinciding holes (0 = no merge possible)
static int bestOverlay(const Instance& I, const Cluster& A, const Cluster& B, int maxW, int maxH,
                       Cluster& out, mt19937& rng) {
    const ll g2 = (ll)I.g * I.g;
    int best = 0, ties = 0;
    for (const Pt& a : A.pts) {
        for (const Pt& b : B.pts) {
            if (a.d != b.d) continue;
            int tx = a.x - b.x, ty = a.y - b.y;
            vector<Pt> uni = A.pts;
            vector<Pt> added;
            int coin = 0;
            for (const Pt& q : B.pts) {
                Pt s{q.x + tx, q.y + ty, q.d};
                bool same = false;
                for (const Pt& e : A.pts)
                    if (e.d == s.d && e.x == s.x && e.y == s.y) { same = true; break; }
                if (same) ++coin; else added.push_back(s);
            }
            if (coin == 0 || coin < best) continue;
            bool ok = true;
            for (size_t i = 0; i < added.size() && ok; ++i) {
                for (const Pt& e : A.pts) {
                    if (d2(e.x, e.y, added[i].x, added[i].y) < g2) {
                        ok = false;
                        break;
                    }
                }
                for (size_t j = i + 1; j < added.size() && ok; ++j) {
                    if (d2(added[j].x, added[j].y, added[i].x, added[i].y) < g2)
                        ok = false;
                }
            }
            if (!ok) continue;
            for (auto& s : added)
                uni.push_back(s);
            int x0 = INT_MAX, x1 = INT_MIN, y0 = INT_MAX, y1 = INT_MIN;
            for (auto& p : uni) {
                x0 = min(x0, p.x);
                x1 = max(x1, p.x);
                y0 = min(y0, p.y);
                y1 = max(y1, p.y);
            }
            if (x1 - x0 > maxW || y1 - y0 > maxH) // Check if merge creates out of holder bounds punches
                continue;
            if (coin > best) {
                best = coin; ties = 1;
                out.pts = uni;
            }
            else if (coin == best && rng() % (++ties) == 0)
                out.pts = uni;
        }
    }
    out.weight = A.weight + B.weight;
    return best;
}

vector<Cluster> mergePatterns(const Instance& I, vector<Cluster> v, mt19937& rng, TimePoint deadline) {
    int W = INT_MAX, H = INT_MAX;
    for (auto& pr : I.presses) { W = min(W, pr.W); H = min(H, pr.H); }
    const int maxW = 2 * W, maxH = H;     // compact form may exceed one holder in x, not in y
    const size_t n = v.size();
    vector<vector<int>> gain(n, vector<int>(n, 0));    // cached number of coinciding holes
    vector<char> alive(n, 1);
    auto expired = [&]() { return chrono::steady_clock::now() >= deadline; };
    auto calc = [&](size_t i, size_t j) {
        Cluster c;
        return bestOverlay(I, v[i], v[j], maxW, maxH, c, rng);
    };
    bool timeout = false;
    for (size_t i = 0; i < n && !timeout; ++i) {
        for (size_t j = i + 1; j < n; ++j) {
            if (expired()) { timeout = true; break; }
            gain[i][j] = gain[j][i] = calc(i, j);
        }
    }
    while (!timeout && !expired()) {
        int best = 0;
        size_t bi = 0, bj = 0;
        for (size_t i = 0; i < n; ++i) {
            if (!alive[i]) continue;
            for (size_t j = i + 1; j < n; ++j)
                if (alive[j] && gain[i][j] > best) { best = gain[i][j]; bi = i; bj = j; }
        }
        if (best == 0) break;
        Cluster c;
        if (bestOverlay(I, v[bi], v[bj], maxW, maxH, c, rng) == 0) { gain[bi][bj] = gain[bj][bi] = 0; continue; }
        v[bi] = c;
        alive[bj] = 0;
        for (size_t k = 0; k < n; ++k) {                 // only the merged cluster's row changes
            if (!alive[k] || k == bi) continue;
            if (expired()) { timeout = true; break; }
            gain[bi][k] = gain[k][bi] = calc(bi, k);
        }
    }
    vector<Cluster> out;
    for (size_t i = 0; i < n; ++i){
        if (alive[i]) {
            v[i].pts = normalized(v[i].pts);
            out.push_back(v[i]);
        }
    }
    return out;
}