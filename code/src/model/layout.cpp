#include "model/layout.h"

#include <cstdlib>
#include <sstream>

bool punchInsideHolder(const PressSpec& press, int x, int y, int d) {
    // The whole circle (radius d/2) must be inside the W x H holder.
    // x is measured from the left edge, y from the centre line.
    return 2 * x >= d
        && 2 * x <= 2 * press.W - d
        && 2 * std::abs(y) <= press.H - d;
}

bool layoutValid(const Instance& I, const Layout& L, std::string* why) {
    for (size_t i = 0; i < L.punches.size(); ++i) {
        const PressSpec& press = I.presses[i];
        const auto& holderPunches = L.punches[i];

        for (size_t a = 0; a < holderPunches.size(); ++a) {
            if (!punchInsideHolder(press, holderPunches[a].x, holderPunches[a].y, holderPunches[a].d)) {
                if (why) {
                    std::ostringstream o;
                    o << "punch " << a << " of holder " << i << " outside holder";
                    *why = o.str();
                }
                return false;
            }
            // Check the clearance against every later punch of the same holder.
            for (size_t b = a + 1; b < holderPunches.size(); ++b) {
                ll dx = holderPunches[a].x - holderPunches[b].x;
                ll dy = holderPunches[a].y - holderPunches[b].y;
                if (dx * dx + dy * dy < (ll)I.g * I.g) {
                    if (why) {
                        std::ostringstream o;
                        o << "punches " << a << "," << b << " of holder " << i << " too close";
                        *why = o.str();
                    }
                    return false;
                }
            }
        }
    }
    return true;
}

bool holeReachable(const Instance& I, const HoleSpec& hole, const Layout& L) {
    for (size_t i = 0; i < I.presses.size(); ++i) {
        const PressSpec& press = I.presses[i];
        for (const Pt& punch : L.punches[i]) {
            if (punch.d != hole.d)
                continue;
            // The holder travels +-dy/2 in y, so hole and punch must be within
            // that range in y.
            if (2 * std::abs(hole.y - punch.y) > press.dy)
                continue;
            // Largest feasible beam position for this punch (from x alignment);
            // if even that is negative, the punch can never reach the hole.
            ll hi = (ll)press.base - (hole.x - punch.x) + press.dx / 2;
            if (hi < 0)
                continue;
            return true;
        }
    }
    return false;
}
