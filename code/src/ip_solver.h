//
// Created by antwaan on 13/11/2026.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_IP_SOLVER_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_IP_SOLVER_H
#include "hole.h"
#include "punch.h"


class ip_solver {
private:
    int W, H, L, y_off, x_off;
    std::vector<hole>& holes; // pointer to array of holes
    std::vector<punch*>& punches; // pointer to array of holes

public:
    ip_solver(int W, int H, int L, int x_off, int y_off, std::vector<hole>& holes, std::vector<punch*>& punches);
    float solve(std::vector<punch>& punches); // solve using certain punch layout

private:
    int h(int i);
    int tau(int i);

};

#endif //SOENEN_HOLE_PUNCHING_PROBLEM_IP_SOLVER_H
