//
// Created by milo on 11/27/26.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_BEAM_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_BEAM_H
#include <string>
#include <vector>
#include "hole.h"

struct beam
{
    std::string name;
    int length;
    int height;
    int thickness;
    std::vector<hole> holes;
};

#endif //SOENEN_HOLE_PUNCHING_PROBLEM_BEAM_H
