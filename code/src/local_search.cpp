//
// Created by antwaan on 20/11/2026.
//

#include "local_search.h"

#include <cstddef>
#include <cstdlib>

local_search::local_search(std::vector<punch*>& punches, ip_solver &solver, int g, int m) : solver(solver), punches(punches), g(g), m(m) {}

float local_search::solve() {
    std::vector<punch> active_layout;
    // TODO: create vector free_layout that maintains punches that are not placed in the holder, initially equals punches
    std::vector<punch> best_layout;
    int best_value = 0;

    // Replace with while loop, stop when time limit is reached
    for (int i = 0; i < 100; i++) {
        bool check_ok = false;
        do {
            // Calls randomly either swap, insert or remove
            do_move(active_layout);

            // Check if layout is valid
            check_ok = layout_checker(active_layout);
        } while (!check_ok);

        // Calls the ip solver with the new holder configuration
        float score = solver.solve(active_layout);

        // If best solution then make deep copy
        if (score > best_value) {
            best_value = score;
            best_layout = active_layout; // TODO: check if does it call copy constructor of active_layout?
        }
    }

    return best_value;
}

void local_search::do_move(std::vector<punch>& active_layout, std::vector<punch>& free_layout) {
    int random = rand() % 3;

    switch (random) {
        // Insert
        case 0 :
            int pos = rand() % free_layout.size();
            int holder = rand() % 2;
            // TODO: replace with actual dimension of the holder, based on holder (0 or 1)
            int x = rand() % 100;
            int y = rand() % 100;

            punch p = free_layout[pos];
            p.set_x(x);
            p.set_y(y);
            p.set_holder(holder);

            insert(active_layout, p);
            break;
        // Swap
        case 1 :
            int pos1 = rand() % active_layout.size();
            int pos2 = rand() % active_layout.size();
            swap(active_layout, pos1, pos2);
            break;
        // Remove
        case 2 :
            int r_pos = rand() % active_layout.size();
            remove(active_layout, r_pos);
            break;
    }

}

void local_search::insert(std::vector<punch>& active_layout, punch punch) {
    // TODO: if call insert, x y and holder should be randomly chosen (within boundaries)

    active_layout.push_back(punch);
}

void local_search::remove(std::vector<punch>& active_layout, size_t pos) {
    active_layout.erase(active_layout.begin() + pos);
}

// Could have only swapped the diameter instead of the position, but we might add other parameters to punch later
void local_search::swap(std::vector<punch>& active_layout, size_t pos1, size_t pos2) {
    int x1 = active_layout[pos1].get_x();
    int y1 = active_layout[pos1].get_y();
    int h1 = active_layout[pos1].get_holder();

    active_layout[pos1].set_x(active_layout[pos2].get_x());
    active_layout[pos1].set_y(active_layout[pos2].get_y());
    active_layout[pos1].set_holder(active_layout[pos2].get_holder());

    active_layout[pos2].set_x(x1);
    active_layout[pos2].set_y(y1);
    active_layout[pos2].set_holder(h1);
}

// TODO: check if not too slow
bool local_search::layout_checker(std::vector<punch>& active_layout) {
    // Check if punches not too close to the boundaries

    // Check if punches not too close to each other

    return false;
}