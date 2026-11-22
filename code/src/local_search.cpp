//
// Created by antwaan on 20/11/2026.
//

#include "local_search.h"

#include <algorithm>
#include <cstddef>
#include <cstdlib>
#include <stdexcept>

local_search::local_search(std::vector<punch*>& punches, ip_solver &solver, int g, int h_dim_x, int h_dim_y)
: solver(solver), punches(punches), g(g), h_dim_x(h_dim_x), h_dim_y(h_dim_y) {}

float local_search::solve() {
    std::vector<punch> active_layout;
    std::vector<punch> free_layout;
    std::vector<punch> best_layout;
    float best_value = 0;

    // Initialize free layout
    for (punch* p : punches) {
        free_layout.push_back(*p);
    }

    // Replace with while loop, stop when time limit is reached
    for (int i = 0; i < 100; i++) {
        // TODO: find better stop criteria
        int j = 0;
        do {
            std::vector<punch> previous_layout = active_layout;
            auto previous_free = free_layout;

            do_move(active_layout, free_layout);

            if (layout_is_ok(active_layout))
                break;

            active_layout = std::move(previous_layout);
            free_layout = std::move(previous_free);
            j++;
        } while (j < 100);

        // Calls the ip solver with the new holder configuration
        float score = solver.solve(active_layout);

        // If best solution then make deep copy
        if (score > best_value) {
            best_value = score;
            best_layout = active_layout;
        }
    }

    return best_value;
}

void local_search::do_move(std::vector<punch>& active_layout, std::vector<punch>& free_layout) {
    std::vector<int> possible_moves;

    if (!free_layout.empty())
        possible_moves.push_back(0);

    if (active_layout.size() >= 2)
        possible_moves.push_back(1);

    if (!active_layout.empty())
        possible_moves.push_back(2);

    if (possible_moves.empty())
        return;

    int random = possible_moves[rand() % possible_moves.size()];

    switch (random) {
        // Insert
        case 0 : {
            int pos = rand() % free_layout.size();
            insert(active_layout, free_layout, pos);
            break;
        }
        // Swap
        case 1 : {
            // TODO: pos1 and pos2 could be equal, not super important
            int pos1 = rand() % active_layout.size();
            int pos2 = rand() % active_layout.size();
            swap(active_layout, pos1, pos2);
            break;
        }
        // Remove
        case 2 : {
            int pos = rand() % active_layout.size();
            remove(active_layout, free_layout, pos);
            break;
        }
        default:
            throw std::invalid_argument("invalid choice");
    }

}

void local_search::insert(std::vector<punch>& active_layout, std::vector<punch>& free_layout, size_t pos_in_free) {
    int holder = rand() % 2;
    int x = rand() % this->h_dim_x;
    int y = rand() % this->h_dim_y;

    punch p = free_layout[pos_in_free];
    p.set_x(x);
    p.set_y(y);
    p.set_holder(holder);

    active_layout.push_back(p);
    free_layout.erase(free_layout.begin() + pos_in_free);
}

void local_search::remove(std::vector<punch>& active_layout, std::vector<punch>& free_layout, size_t pos_in_active) {
    punch p = active_layout[pos_in_active];

    free_layout.push_back(p);
    active_layout.erase(active_layout.begin() + pos_in_active);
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
bool local_search::layout_is_ok(std::vector<punch>& active_layout) {
    // Check if punches not too close to each other, use inter_press_distance
    for (int i = 0; i < active_layout.size(); i++) {
        for (int j = i + 1; j < active_layout.size(); j++) {
            float x_distance = active_layout[i].get_x() - active_layout[j].get_x();
            float y_distance = active_layout[i].get_y() - active_layout[j].get_y();

            float dis_pow_2 = x_distance * x_distance + y_distance * y_distance;

            if (dis_pow_2 < this->g * this->g)
                return false;
        }
    }

    return true;
}