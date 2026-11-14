//
// Created by antwaan on 13/11/2026.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_HOLE_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_HOLE_H


class hole {
private:
    int x, y, d;
public:
    hole(int x, int y, int d);
    int get_x();
    int get_y();
    int get_d();
};


#endif //SOENEN_HOLE_PUNCHING_PROBLEM_HOLE_H
