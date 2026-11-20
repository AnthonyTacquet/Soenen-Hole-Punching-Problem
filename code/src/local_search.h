//
// Created by antwaan on 20/11/2026.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_LOCAL_SEARCH_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_LOCAL_SEARCH_H
#include <vector>

#include "ip_solver.h"


class local_search {
private:
    std::vector<punch> best_solution;
    int best_value;
    std::vector<punch*> punches;
    ip_solver& solver;
public:
    local_search(std::vector<punch*>& punches, ip_solver& solver);
private:
    float solve();
    void swap(std::size_t pos1, std::size_t pos2);
    void insert(std::size_t pos, punch* punch);
    void remove(std::size_t pos);
};


#endif //SOENEN_HOLE_PUNCHING_PROBLEM_LOCAL_SEARCH_H
