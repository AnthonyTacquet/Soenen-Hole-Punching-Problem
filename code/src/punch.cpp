//
// Created by antwaan on 13/11/2026.
//

#include "punch.h"

punch::punch(int d) : d(d) {}

punch::punch(int x, int y, int d, int holder) : x(x), y(y), d(d), holder(holder) {}

punch::punch(punch *p) {
    this->x = p->x;
    this->y = p->y;
    this->d = p->d;
    this->holder = p->holder;
}

void punch::set_x(int x) {
    this->x = x;
}

int punch::get_x() {
    return x;
}

void punch::set_y(int y) {
    this->y = y;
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

void punch::set_holder(int holder) {
    this->holder = holder;
}
