//
// Created by antwaan on 13/11/2026.
//

#include "punch.h"

punch::punch(int d, int force_per_thickness) : d(d), force_per_thickness(force_per_thickness), x(0), y(0), holder(0){}


punch::punch(punch *p) {
    this->x = p->x;
    this->y = p->y;
    this->d = p->d;
    this->holder = p->holder;
    this->force_per_thickness = p->force_per_thickness;
}

void punch::set_x(int x) {
    this->x = x;
}

void punch::set_y(int y) {
    this->y = y;
}

void punch::set_holder(int holder) {
    this->holder = holder;
}

int punch::get_x() {
    return x;
}


int punch::get_y() {
    return y;
}

int punch::get_d() {
    return d;
}

int punch::get_holder() {
    return holder;
}

std::ostream& operator<<(std::ostream& os, const punch& p) {
    os << "Punch { d: " << p.d
       << ", force_per_thickness: " << p.force_per_thickness << " }"
       << ", x: " << p.x
       << ", y: " << p.y
       << ", holder: " << p.holder;
    return os;
}