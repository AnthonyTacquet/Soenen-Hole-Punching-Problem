//
// Created by antwaan on 13/11/2026.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_HOLE_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_HOLE_H


class hole {
private:
    int x = 0;
    int y = 0;
    int d = 0;
    int cost= 0;
public:
    hole(int x, int y, int d, int cost);
    int get_x() const;
    int get_y() const;
    int get_d() const;
    int get_cost() const;
};


#endif //SOENEN_HOLE_PUNCHING_PROBLEM_HOLE_H
