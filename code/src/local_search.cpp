//
// Created by antwaan on 20/11/2026.
//

#include "local_search.h"

#include <cstddef>

local_search::local_search(std::vector<punch*>& punches, ip_solver &solver, int n) : punches(punches), solver(solver), best_solution(n, nullptr), holders(n, nullptr)  {
}

float local_search::solve() {
    // Calls randomly either swap, insert or remove

    return 0.0;
}

void local_search::insert(int pos, punch &punch) {

}

void local_search::remove(int pos) {

}

void local_search::swap(int pos1, int pos2) {

}
