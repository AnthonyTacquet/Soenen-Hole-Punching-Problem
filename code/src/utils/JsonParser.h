//
// Created by milo on 11/20/26.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_JSONPARSER_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_JSONPARSER_H
#include <string>
#include "../classes/punch.h"
#include <nlohmann/json.hpp>
#include <vector>

nlohmann::json openJsonFile(const std::string& filePath);
std::vector<punch> getAllPunches(nlohmann::json data);

#endif //SOENEN_HOLE_PUNCHING_PROBLEM_JSONPARSER_H
