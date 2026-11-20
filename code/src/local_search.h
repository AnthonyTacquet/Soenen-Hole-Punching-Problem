//
// Created by antwaan on 20/11/2026.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_LOCAL_SEARCH_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_LOCAL_SEARCH_H
#include <vector>

#include "ip_solver.h"


class local_search {
private:
    std::vector<punch*> holders;
    std::vector<punch*> best_solution;
    std::vector<punch*> punches;
    ip_solver& solver;
public:
    local_search(std::vector<punch*>& punches, ip_solver& solver, int n);
private:
    float solve();
    void swap(int pos1, int pos2);
    void insert(int pos, punch& punch);
    void remove(int pos);
};


#endif //SOENEN_HOLE_PUNCHING_PROBLEM_LOCAL_SEARCH_H
