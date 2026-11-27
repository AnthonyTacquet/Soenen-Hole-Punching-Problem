//
// Created by antwaan on 13/11/2026.
//

#include "hole.h"

int hole::get_x() const {
    return x;
}


int hole::get_y() const {
    return y;
}

int hole::get_d() const {
    return d;
}

int hole::get_cost() const {
    return cost;
}

hole::hole(int x, int y, int d, int cost)
{
    this->x = x;
    this->y = y;
    this->d = d;
    this->cost = cost;
}
