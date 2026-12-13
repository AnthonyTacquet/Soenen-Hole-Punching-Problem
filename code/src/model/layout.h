// A punch layout: which punches are installed on which holder.
//
// Coordinates are holder-local:
//   - x is measured from the holder's left edge (0 .. W)
//   - y is measured from the holder's centre line (-H/2 .. H/2)
#ifndef HPP_LAYOUT_H
#define HPP_LAYOUT_H

#include "model/instance.h"

// A single installed punch: its holder-local position and its diameter.
// ("Pt" = point.)
struct Pt {
    int x, y;   // holder-local position
    int d;      // punch diameter
};

// The full punch configuration: one list of punches per press.
struct Layout {
    std::vector<std::vector<Pt>> punches;   // punches[press] = punches of that holder

    Layout() {}
    explicit Layout(size_t pressCount) : punches(pressCount) {}
};

// Is a punch of diameter d at (x, y) completely inside the holder?
// (the official validator requires the whole circle to fit)
bool punchInsideHolder(const PressSpec& press, int x, int y, int d);

// Does the layout respect the punch clearance and holder bounds everywhere?
// When `why` is given, the first violation is written there.
bool layoutValid(const Instance& I, const Layout& L, std::string* why = nullptr);

// Can some punch of the layout, with enough holder travel, ever punch this hole?
bool holeReachable(const Instance& I, const HoleSpec& hole, const Layout& L);

#endif
