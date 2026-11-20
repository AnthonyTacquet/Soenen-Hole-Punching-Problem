//
// Created by antwaan on 20/11/2026.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_LOCAL_SEARCH_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_LOCAL_SEARCH_H
#include <vector>

#include "ip_solver.h"


class local_search {
private:
    int g, m;
    std::vector<punch*> punches;
    ip_solver& solver;
public:
    local_search(std::vector<punch*>& punches, ip_solver& solver, int g, int m);
private:
    float solve();
    void swap(std::vector<punch>& active_layout, std::size_t pos1, std::size_t pos2);
    void insert(std::vector<punch>& active_layout, punch punch);
    void remove(std::vector<punch>& active_layout, std::size_t pos);
    void do_move(std::vector<punch>& active_layout);
    bool layout_checker(std::vector<punch>& active_layout);
};


#endif //SOENEN_HOLE_PUNCHING_PROBLEM_LOCAL_SEARCH_H
