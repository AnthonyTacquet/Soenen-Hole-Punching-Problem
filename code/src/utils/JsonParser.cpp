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

std::vector<punch*> getAllPunches(nlohmann::json data)
{
    std::vector<punch*> punches;

    std::cout << data["punches"] << std::endl;

    // punch p = punch();
    //
    // punches.push_back(&p);

    return punches;
}
