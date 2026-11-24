//
// Created by milo on 11/20/26.
//

#include <fstream>
#include <string>
#include <iostream>

#include "JsonParser.h"

nlohmann::json openJsonFile(const std::string& filePath)
{
    std::ifstream f(filePath);
    if (!f.is_open()) {
        std::cerr << "Fout: Kan het bestand niet openen!" << std::endl;
        return -1;
    }

    // Parse het bestand direct naar een JSON-object
    nlohmann::json data;
    f >> data;
    return data;
}

std::vector<punch> getAllPunches(nlohmann::json data)
{
    std::vector<punch> punches;

    if (data.contains("punches") && data["punches"].is_array())
    {
        for (const auto& item : data["punches"])
        {
            int diameter = item.value("diameter", 0);
            int fpt = item.value("force_per_thickness", 0);

            punches.emplace_back(diameter, fpt);
        }
    }else
    {
        std::cerr << "Warning: punhces not found in the JSON file" << std::endl;
    }
    return punches;
}
