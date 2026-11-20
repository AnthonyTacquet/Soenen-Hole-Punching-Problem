//
// Created by antwaan on 13/11/2026.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_PUNCH_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_PUNCH_H


class punch {
private:
    int x, y, d, holder, force_per_thickness;
public:
    punch(int d, int force_per_thickness);
    punch(int x, int y, int d, int holder);
    punch(punch* punch);
    void set_x(int x);
    void set_y(int y);
    void set_holder(int holder);
    int get_x();
    int get_y();
    int get_d();
    int get_holder();
};


#endif //SOENEN_HOLE_PUNCHING_PROBLEM_PUNCH_H
