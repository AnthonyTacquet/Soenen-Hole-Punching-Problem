#pragma once

#include <vector>
#include <string>

struct Hole {
    double x{};
    double y{};
    double diameter{};
    double punchingTime{};
    double force{};
};

struct Beam {
    std::vector<Hole> holes;
};

struct PunchType {
    int id{};
    double diameter{};
    double installationCost{1.0};
};

struct ProblemData {
    std::vector<Beam> beams;
    std::vector<PunchType> punchTypes;

    double W{};
    double H{};
    double L{};
    double deltaX[2]{};
    double deltaY[2]{};
    double feedSpeed{};
    double holderSpeed{};
    double minimumDistance{};
    double margin{};
    double maximumForce{};
};

struct CandidatePosition {
    double x{};
    double y{};
};

struct Punch {
    int typeIndex{};
    double x{};
    double y{};
};

struct Configuration {
    int holder{}; // 0 = PW, 1 = PWX
    std::vector<Punch> punches;
};
