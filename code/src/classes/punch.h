//
// Created by antwaan on 13/11/2026.
//

#ifndef SOENEN_HOLE_PUNCHING_PROBLEM_PUNCH_H
#define SOENEN_HOLE_PUNCHING_PROBLEM_PUNCH_H
#include <iosfwd>
#include <vector>


class punch {
private:
    int x, y, d, holder, force_per_thickness;
public:
    punch(int d, int force_per_thickness);
    punch(punch* punch);
    void set_x(int x);
    void set_y(int y);
    void set_holder(int holder);
    int get_x();
    int get_y();
    int get_d();
    int get_holder();
    friend std::ostream& operator<< (std::ostream& os, const punch& p);
};

// inline std::ostream& operator<<(std::ostream& os, const std::vector<punch>& vec) {
//     os << "[\n";
//     for (const auto& p : vec) {
//         os << "  " << p << ",\n"; // Maakt gebruik van de punch-operator hierboven
//     }
//     os << "]";
//     return os;
// }

#endif //SOENEN_HOLE_PUNCHING_PROBLEM_PUNCH_H
