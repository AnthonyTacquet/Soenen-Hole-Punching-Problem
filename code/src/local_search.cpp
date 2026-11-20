//
// Created by antwaan on 20/11/2026.
//

#include "local_search.h"

#include <cstddef>

local_search::local_search(std::vector<punch*>& punches, ip_solver &solver) : solver(solver), punches(punches), best_solution(punches.size(), punch(0, 0, 0, 0))  {
    best_value = 0;
}

float local_search::solve() {
    // Calls randomly either swap, insert or remove
    std::vector<punch> active_layout;

    // Calls the ip solver with the new holder configuration


    // If best solution then make deep copy
    float score = solver.solve(active_layout);

    return score;
}

void local_search::insert(size_t pos, punch* punch) {
    punches[pos] = punch;
}

void local_search::remove(size_t pos) {
    punches[pos] = nullptr;
}

void local_search::swap(size_t pos1, size_t pos2) {
    std::swap(punches[pos1], punches[pos2]);
}
