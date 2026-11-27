#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>

#include "JsonParser.h"
#include "classes/press.h"
#include "classes/beam.h"
#include "classes/instance.h"

nlohmann::json openJsonFile(const std::string& filePath)
{
    std::ifstream f(filePath);
    if (!f.is_open()) {
        throw std::runtime_error("Kan het bestand niet openen: " + filePath);
    }

    // parse() gooit nlohmann::json::parse_error bij ongeldige JSON
    return nlohmann::json::parse(f);
}

std::vector<punch> getAllPunches(nlohmann::json data)
{
    std::vector<punch> punches;

    if (data.contains("punches") && data["punches"].is_array())
    {
        punches.reserve(data["punches"].size());
        for (const auto& item : data["punches"])
        {
            punches.emplace_back(item.value("diameter", 0),
                                 item.value("force_per_thickness", 0));
        }
    }
    else
    {
        std::cerr << "Warning: punches not found in the JSON file" << std::endl;
    }
    return punches;
}

std::vector<press> getAllPresses(const nlohmann::json& data)
{
    std::vector<press> presses;

    if (data.contains("presses") && data["presses"].is_array())
    {
        presses.reserve(data["presses"].size());
        for (const auto& item : data["presses"])
        {
            press p;
            p.name              = item.value("press_name", "");
            p.deltaX            = item.value("delta_x", 0);
            p.deltaY            = item.value("delta_y", 0);
            p.punchHolderWidth  = item.value("punch_holder_width", 0);
            p.punchHolderHeight = item.value("punch_holder_height", 0);
            p.maxForce          = item.value("max_force", int64_t{0});
            presses.push_back(std::move(p));
        }
    }
    else
    {
        std::cerr << "Warning: presses not found in the JSON file" << std::endl;
    }
    return presses;
}

std::vector<beam> getAllBeams(const nlohmann::json& data, const std::vector<punch>& punches)
{
    // diameter -> force_per_thickness
    std::unordered_map<int, int> costByDiameter;
    for (const auto& p : punches)
    {
        costByDiameter[p.d] = p.force_per_thickness;
    }

    std::vector<beam> beams;

    if (data.contains("beams") && data["beams"].is_array())
    {
        beams.reserve(data["beams"].size());
        for (const auto& item : data["beams"])
        {
            beam b;
            b.name      = item.value("name", "");
            b.length    = item.value("beam_length", 0);
            b.height    = item.value("beam_height", 0);
            b.thickness = item.value("beam_thickness", 0);

            if (item.contains("holes") && item["holes"].is_array())
            {
                b.holes.reserve(item["holes"].size());
                for (const auto& h : item["holes"])
                {
                    int d = h.value("diameter", 0);
                    int x = h.value("x", 0);
                    int y = h.value("y", 0);

                    auto it = costByDiameter.find(d);
                    if (it == costByDiameter.end())
                    {
                        std::cerr << "Warning: geen punch gevonden voor diameter "
                                  << d << " (beam " << b.name << ")" << std::endl;
                    }
                    int cost = (it != costByDiameter.end()) ? it->second : 0;

                    b.holes.emplace_back(x, y, d, cost);
                }
            }
            else
            {
                std::cerr << "Warning: holes not found for beam " << b.name << std::endl;
            }
            beams.push_back(std::move(b));
        }
    }
    else
    {
        std::cerr << "Warning: beams not found in the JSON file" << std::endl;
    }
    return beams;
}

instance getInstance(const nlohmann::json& data)
{
    instance inst;
    inst.name                = data.value("name", "");
    inst.interPunchClearance = data.value("inter_punch_clearance", 0);
    inst.interPressDistance  = data.value("inter_press_distance", 0);
    inst.feedPace            = data.value("feed_pace", 0);
    inst.holderPace          = data.value("holder_pace", 0);
    inst.punchTime           = data.value("punch_time", 0);
    inst.presses             = getAllPresses(data);
    inst.punches             = getAllPunches(data);
    inst.beams               = getAllBeams(data, inst.punches);
    return inst;
}