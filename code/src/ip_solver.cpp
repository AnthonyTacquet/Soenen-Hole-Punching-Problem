//
// Created by antwaan on 13/11/2026.
//

#include "gurobi_c++.h"
#include "ip_solver.h"

ip_solver::ip_solver(int W, int H, int L, std::vector<punch>& punches, std::vector<hole>& holes)
    : W(W), H(H), L(L), punches(punches), holes(holes){}

float ip_solver::solve() {
    const int len_holes = holes.size();
    const int len_punches = punches.size();
    const int len_sets = holes.size();

    std::vector<int> sets(len_sets);


    GRBEnv env = GRBEnv();
    GRBModel model = GRBModel(env);

    // Variables: y[i][j][s]
    std::vector<std::vector<std::vector<GRBVar>>> y(
    len_holes,
    std::vector<std::vector<GRBVar>>(
        len_punches,
        std::vector<GRBVar>(len_sets)));

    for (int i = 0; i < len_holes; ++i)
        for (int j = 0; j < len_punches; ++j)
            for (int s = 0; s < len_sets; ++s)
                y[i][j][s] = model.addVar(0.0, 1.0, 0.0, GRB_BINARY,
                                   "y_" + std::to_string(i) + "_" + std::to_string(j) + "_" + std::to_string(s));

    // Variables: z[s]
    std::vector<GRBVar> z(len_sets, GRBVar());
    for (int s = 0; s < len_sets; ++s)
        z[s] = model.addVar(0.0, 1.0, 0.0, GRB_BINARY,
            "z_" + std::to_string(s));

    // This objective only focuses on the time it takes to perform a stroke
    // TODO

    // One hole is punched
    for (int i = 0; i < len_holes; i++) {
        GRBLinExpr lhs = 0;
        for (int j = 0; j < len_punches; j++)
            for (int s = 0; s < len_sets; s++)
                lhs += y[i][j][s];
        model.addConstr(lhs == 1, "one_hole" + std::to_string(i));
    }

    // Every stroke has at least 1 punch
    for (int i = 0; i < len_holes; i++)
        for (int j = 0; j < len_punches; j++)
            for (int s = 0; s < len_sets; s++)
                model.addConstr(y[i][j][s] <= z[s], "assign_" + std::to_string(i));

    // During a stroke, position of holes and punches should match, diameter as well
    // TODO I think i missed the movement of the beam in the modelling

    // Make sure the offset of the holder is in between specifications
    // TODO

    // Variables > 0
    // TODO

    // Define ts
    // TODO


    // NOTE
    // The validation of punches in the holder (x and y coordinates) also the margins between punches
    // and checks if inside the holder boundaries have to be checked still


    return 0.0;
}

