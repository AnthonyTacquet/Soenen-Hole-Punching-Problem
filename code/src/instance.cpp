#include "instance.h"

#include <fstream>
#include <stdexcept>
#include <nlohmann/json.hpp>

using json = nlohmann::json;

ll Instance::holeForce(const Beam& b, int d) const {
    for (const PunchType& t : types)
        if (t.d == d) return t.forcePerThickness * (ll)b.thickness;
    throw std::runtime_error("no punch type with diameter " + std::to_string(d));
}

Instance loadInstance(const std::string& path) {
    std::ifstream f(path);
    if (!f.is_open()) throw std::runtime_error("cannot open instance file " + path);
    json j;
    f >> j;

    Instance I;
    I.name = j.value("name", std::string("instance"));
    I.g = j.at("inter_punch_clearance");
    I.L = j.at("inter_press_distance");
    I.feedPace = j.at("feed_pace");
    I.holderPace = j.at("holder_pace");
    I.punchTime = j.at("punch_time");

    int idx = 0;
    for (const auto& p : j.at("presses")) {
        PressSpec s;
        s.name = p.at("press_name");
        s.dx = p.at("delta_x");
        s.dy = p.at("delta_y");
        s.W = p.at("punch_holder_width");
        s.H = p.at("punch_holder_height");
        s.maxForce = p.at("max_force");
        s.base = idx * I.L;
        ++idx;
        I.presses.push_back(s);
    }
    for (const auto& t : j.at("punches")) {
        PunchType pt;
        pt.d = t.at("diameter");
        pt.forcePerThickness = t.at("force_per_thickness");
        I.types.push_back(pt);
    }
    for (const auto& b : j.at("beams")) {
        Beam B;
        B.name = b.at("name");
        B.length = b.at("beam_length");
        B.height = b.at("beam_height");
        B.thickness = b.at("beam_thickness");
        for (const auto& h : b.at("holes")) {
            HoleSpec H;
            H.x = h.at("x");
            H.y = h.at("y");
            H.d = h.at("diameter");
            B.holes.push_back(H);
        }
        I.beams.push_back(B);
    }
    return I;
}
