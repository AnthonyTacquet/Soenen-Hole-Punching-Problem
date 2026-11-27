//
// Created by milo on 11/27/26.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_PRESS_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_PRESS_H
#include <string>


struct press
{
    std::string name;
    int deltaX;
    int deltaY;
    int punchHolderWidth;
    int punchHolderHeight;
    int64_t maxForce;
};


#endif //SOENEN_HOLE_PUNCHING_PROBLEM_PRESS_H
