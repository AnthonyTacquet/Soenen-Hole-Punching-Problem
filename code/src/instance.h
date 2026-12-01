// Problem data model. All lengths in 0.1 mm, all times in 0.1 ms, paces in s/m
// (time = pace * distance holds directly in these units).
#ifndef HPP_INSTANCE_H
#define HPP_INSTANCE_H

#include <string>
#include <vector>

typedef long long ll;

struct PressSpec {
    std::string name;
    int dx, dy;      // total holder travel range in x / y (holder moves +-dx/2, +-dy/2)
    int W, H;        // holder size
    ll maxForce;     // maximum force per stroke
    int base;        // machine x of the holder's left edge when centered (i * L)
};

struct PunchType {
    int d;
    ll forcePerThickness;
};

struct HoleSpec {
    int x, y, d;     // beam coordinates (origin = centre of the beam's right edge)
};

struct Beam {
    std::string name;
    int length = 0, height = 0, thickness = 0;
    std::vector<HoleSpec> holes;
};

struct Instance {
    std::string name;
    int g = 0;               // min centre distance between punches (InterPunchDistance)
    int L = 0;               // InterPressDistance
    int feedPace = 1, holderPace = 1;
    int punchTime = 0;       // duration of one stroke
    std::vector<PressSpec> presses;
    std::vector<PunchType> types;
    std::vector<Beam> beams;

    // force needed to punch a hole of diameter d in beam b (throws if no such punch type)
    ll holeForce(const Beam& b, int d) const;
};

Instance loadInstance(const std::string& path);

#endif
