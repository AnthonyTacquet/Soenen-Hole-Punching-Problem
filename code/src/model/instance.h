// Problem data model.
//
// All lengths are measured in 0.1 mm, all times in 0.1 ms and all paces in s/m.
// With these units the formula  time = pace * distance  holds directly, so no
// conversion factors are needed anywhere in the code.
#ifndef HPP_INSTANCE_H
#define HPP_INSTANCE_H

#include <string>
#include <vector>

// Shorthand for the 64-bit integers used for positions, forces and times.
typedef long long ll;

// One punch press: a holder with a travel range, plus the machine position of
// the press along the beam.
struct PressSpec {
    std::string name;

    // Total holder travel range in x and y. The holder can move by +-dx/2 in x
    // and +-dy/2 in y around its centred position.
    int dx, dy;

    // Holder (working area) size in x and y.
    int W, H;

    // Maximum total force a single stroke of this press may apply.
    ll maxForce;

    // Machine x-coordinate of the holder's left edge when it is centred.
    // Set to i * L for the i-th press (L = inter-press distance).
    int base;
};

// One available punch diameter and the force it needs per unit thickness.
struct PunchType {
    int d;                  // punch (and therefore hole) diameter
    ll forcePerThickness;   // force per unit of beam thickness
};

// One hole to be punched, in beam coordinates.
// The origin is the centre of the beam's right edge.
struct HoleSpec {
    int x, y;   // position along / across the beam
    int d;      // required hole diameter
};

// One beam (the piece of metal that is punched).
struct Beam {
    std::string name;
    int length = 0, height = 0, thickness = 0;
    std::vector<HoleSpec> holes;
};

// Everything read from the input JSON file.
struct Instance {
    std::string name;

    int g = 0;               // minimum centre distance between two punches
    int L = 0;               // distance between two adjacent presses
    int feedPace = 1;        // time per unit distance when the beam moves
    int holderPace = 1;      // time per unit distance when a holder moves
    int punchTime = 0;       // duration of a single stroke

    std::vector<PressSpec> presses;
    std::vector<PunchType> types;
    std::vector<Beam> beams;

    // Force needed to punch a hole of diameter d in beam b.
    // Throws std::runtime_error when no punch type with that diameter exists.
    ll holeForce(const Beam& b, int d) const;
};

// Read and validate an instance from a JSON file.
Instance loadInstance(const std::string& path);

#endif
