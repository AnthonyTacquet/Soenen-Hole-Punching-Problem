//
// Created by milo on 11/20/26.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_JSONPARSER_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_JSONPARSER_H
#include <string>
#include "punch.h"
#include <vector>
#include <nlohmann/json.hpp>

nlohmann::json openJsonFile(const std::string& filePath);
std::vector<punch*> getAllPunches(nlohmann::json data);

#endif //SOENEN_HOLE_PUNCHING_PROBLEM_JSONPARSER_H
