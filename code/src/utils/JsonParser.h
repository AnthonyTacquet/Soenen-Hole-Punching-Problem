//
// Created by milo on 11/20/26.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_JSONPARSER_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_JSONPARSER_H
#include <string>
#include <nlohmann/json.hpp>
#include <vector>
#include "../classes/punch.h"
#include "../classes/press.h"
#include "../classes/beam.h"
#include "../classes/instance.h"

nlohmann::json openJsonFile(const std::string& filePath);
std::vector<punch> getAllPunches(nlohmann::json data);
std::vector<press> getAllPresses(const nlohmann::json& data);
std::vector<beam> getAllBeams(const nlohmann::json& data, const std::vector<punch>& punches);
instance getInstance(const nlohmann::json& data);

#endif //SOENEN_HOLE_PUNCHING_PROBLEM_JSONPARSER_H
