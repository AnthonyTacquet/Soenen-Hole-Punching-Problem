#include "layout.h"

#include <sstream>
#include <cstdlib>

bool punchInsideHolder(const PressSpec& ps, int x, int y, int d) {
    // whole circle (radius d/2) inside the W x H holder; x from the left edge, y from the centre line
    return 2 * x >= d && 2 * x <= 2 * ps.W - d && 2 * std::abs(y) <= ps.H - d;
}

bool layoutValid(const Instance& I, const Layout& L, std::string* why) {
    for (size_t i = 0; i < L.p.size(); ++i) {
        const PressSpec& ps = I.presses[i];
        const auto& v = L.p[i];
        for (size_t a = 0; a < v.size(); ++a) {
            if (!punchInsideHolder(ps, v[a].x, v[a].y, v[a].d)) {
                if (why) { std::ostringstream o; o << "punch " << a << " of holder " << i << " outside holder"; *why = o.str(); }
                return false;
            }
            for (size_t b = a + 1; b < v.size(); ++b) {
                ll dx = v[a].x - v[b].x, dy = v[a].y - v[b].y;
                if (dx * dx + dy * dy < (ll)I.g * I.g) {
                    if (why) { std::ostringstream o; o << "punches " << a << "," << b << " of holder " << i << " too close"; *why = o.str(); }
                    return false;
                }
            }
        }
    }
    return true;
}

bool holeReachable(const Instance& I, const HoleSpec& h, const Layout& L) {
    for (size_t i = 0; i < I.presses.size(); ++i) {
        const PressSpec& ps = I.presses[i];
        for (const Pt& p : L.p[i]) {
            if (p.d != h.d) continue;
            if (2 * std::abs(h.y - p.y) > ps.dy) continue;
            ll hi = (ll)ps.base - (h.x - p.x) + ps.dx / 2;   // largest feasible beam position
            if (hi < 0) continue;
            return true;
        }
    }
    return false;
}