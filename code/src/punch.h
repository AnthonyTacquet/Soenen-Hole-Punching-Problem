//
// Created by antwaan on 13/11/2026.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_PUNCH_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_PUNCH_H


class punch {
private:
    int x, y, d, holder;
public:
    punch(int d);
    punch(int x, int y, int d, int holder);
    punch(punch* punch);
    void set_x(int x);
    int get_x();
    void set_y(int y);
    int get_y();
    int get_d();
    int get_holder();
    void set_holder(int holder);
};


#endif //SOENEN_HOLE_PUNCHING_PROBLEM_PUNCH_H
