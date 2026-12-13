#include "model/instance.h"

#include <fstream>
#include <stdexcept>

#include <nlohmann/json.hpp>

using json = nlohmann::json;

ll Instance::holeForce(const Beam& b, int d) const {
    for (const PunchType& t : types)
        if (t.d == d)
            return t.forcePerThickness * (ll)b.thickness;
    throw std::runtime_error("no punch type with diameter " + std::to_string(d));
}

Instance loadInstance(const std::string& path) {
    std::ifstream f(path);
    if (!f.is_open())
        throw std::runtime_error("cannot open instance file " + path);

    json j;
    f >> j;

    Instance I;
    I.name = j.value("name", std::string("instance"));
    I.g = j.at("inter_punch_clearance");
    I.L = j.at("inter_press_distance");
    I.feedPace = j.at("feed_pace");
    I.holderPace = j.at("holder_pace");
    I.punchTime = j.at("punch_time");

    // Presses are placed next to each other along the beam; the i-th press sits
    // at i * L (this is the meaning of PressSpec::base).
    int index = 0;
    for (const auto& p : j.at("presses")) {
        PressSpec press;
        press.name = p.at("press_name");
        press.dx = p.at("delta_x");
        press.dy = p.at("delta_y");
        press.W = p.at("punch_holder_width");
        press.H = p.at("punch_holder_height");
        press.maxForce = p.at("max_force");
        press.base = index * I.L;
        ++index;
        I.presses.push_back(press);
    }

    for (const auto& t : j.at("punches")) {
        PunchType type;
        type.d = t.at("diameter");
        type.forcePerThickness = t.at("force_per_thickness");
        I.types.push_back(type);
    }

    for (const auto& b : j.at("beams")) {
        Beam beam;
        beam.name = b.at("name");
        beam.length = b.at("beam_length");
        beam.height = b.at("beam_height");
        beam.thickness = b.at("beam_thickness");
        for (const auto& h : b.at("holes")) {
            HoleSpec hole;
            hole.x = h.at("x");
            hole.y = h.at("y");
            hole.d = h.at("diameter");
            beam.holes.push_back(hole);
        }
        I.beams.push_back(beam);
    }
    return I;
}
