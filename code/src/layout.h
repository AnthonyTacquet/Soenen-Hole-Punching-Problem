// A punch layout: the punches installed on each holder.
// Coordinates are holder-local: x measured from the holder's left edge (0..W),
// y measured from the holder's centre line (-H/2..H/2).
#ifndef HPP_LAYOUT_H
#define HPP_LAYOUT_H

#include "instance.h"

struct Pt {
    int x, y, d;
};

struct Layout {
    std::vector<std::vector<Pt>> p;   // p[press] = punches of that holder
    Layout() {}
    explicit Layout(size_t presses) : p(presses) {}
};

// punches inside holder, pairwise centre distance >= g
// circle of diameter d at (x,y) completely inside the holder (the official validator requires this)
bool punchInsideHolder(const PressSpec& ps, int x, int y, int d);

bool layoutValid(const Instance& I, const Layout& L, std::string* why = nullptr);

// can some punch of the layout, with enough holder travel, ever punch this hole?
bool holeReachable(const Instance& I, const HoleSpec& h, const Layout& L);

#endif