//
// Created by antwaan on 20/11/2026.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_LOCAL_SEARCH_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_LOCAL_SEARCH_H
#include <vector>

#include "ip_solver.h"


class local_search {
private:
    int g, h_dim_x, h_dim_y;
    int seed, time_limit;
    std::vector<punch*> punches;
    ip_solver& solver;
    std::vector<punch> best_layout;
    int best_score;
public:
    local_search(std::vector<punch*>& punches, ip_solver& solver, int g, int h_dim_x, int h_dim_y, int time_limit);
    void solve();
    int get_best_score();
    std::vector<punch> get_best_layout();
private:
    void swap(std::vector<punch>& active_layout, std::size_t pos1, std::size_t pos2);
    void insert(std::vector<punch>& active_layout, std::vector<punch>& free_layout, std::size_t pos_in_free);
    void remove(std::vector<punch>& active_layout, std::vector<punch>& free_layout, std::size_t pos_in_active);
    void do_move(std::vector<punch>& active_layout, std::vector<punch>& free_layout);
    bool layout_is_ok(std::vector<punch>& active_layout);

    void try_save_as_best(int score, std::vector<punch> layout);
};


#endif //SOENEN_HOLE_PUNCHING_PROBLEM_LOCAL_SEARCH_H
