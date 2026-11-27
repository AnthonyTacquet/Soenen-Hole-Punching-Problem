//
// Created by milo on 11/27/26.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_INSTANCE_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_INSTANCE_H

#include "classes/press.h"
#include "classes/punch.h"
#include "classes/beam.h"

struct instance {
    std::string name;
    int interPunchClearance;
    int interPressDistance;
    int feedPace;
    int holderPace;
    int punchTime;
    std::vector<press> presses;
    std::vector<punch> punches;
    std::vector<beam>  beams;
};


#endif //SOENEN_HOLE_PUNCHING_PROBLEM_INSTANCE_H
