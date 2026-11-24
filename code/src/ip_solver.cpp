//
// Created by antwaan on 13/11/2026.
//

#include <climits>

#include "gurobi_c++.h"
#include "ip_solver.h"

//TODO: FIX THIS SHIT

ip_solver::ip_solver(const int W,const int H,const int L, int x_off, int y_off, std::vector<hole>& holes, std::vector<punch>& punches)
    : W(W), H(H), L(L), x_off(x_off), y_off(y_off), holes(holes), punches(punches) {}

float ip_solver::solve(std::vector<punch>& p) {
    const size_t len_holes = holes.size();
    const size_t len_punches = p.size();
    const size_t len_sets = holes.size();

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

    // Temp variable: b[i][j][s]
    std::vector<std::vector<std::vector<GRBVar>>> b(
    len_holes,
    std::vector<std::vector<GRBVar>>(
        len_punches,
        std::vector<GRBVar>(len_sets)));

    for (int i = 0; i < len_holes; ++i)
        for (int j = 0; j < len_punches; ++j)
            for (int s = 0; s < len_sets; ++s)
                b[i][j][s] = model.addVar(0.0, 1.0, 0.0, GRB_BINARY,
                                   "b_" + std::to_string(i) + "_" + std::to_string(j) + "_" + std::to_string(s));


    // Variables: z[s]
    std::vector<GRBVar> z(len_sets, GRBVar());
    for (int s = 0; s < len_sets; ++s)
        z[s] = model.addVar(0.0, 1.0, 0.0, GRB_BINARY,
            "z_" + std::to_string(s));

    // Variables: q[s] for the location of the beam at stroke s
    std::vector<GRBVar> q(len_sets, GRBVar());
    for (int s = 0; s < len_sets; ++s)
        q[s] = model.addVar(0.0, GRB_INFINITY, 0.0, GRB_CONTINUOUS,
            "q_" + std::to_string(s));

    // Variables: t[s] for the location of the beam at stroke s
    std::vector<GRBVar> t(len_sets, GRBVar());
    for (int s = 0; s < len_sets; ++s)
        t[s] = model.addVar(0.0, GRB_INFINITY, 0.0, GRB_CONTINUOUS,
            "t_" + std::to_string(s));

    // oy and ox
    std::vector<GRBVar> oy_1(len_sets, GRBVar());
    std::vector<GRBVar> oy_2(len_sets, GRBVar());
    std::vector<GRBVar> ox_2(len_sets, GRBVar());
    for (int s = 0; s < len_sets; ++s) {
        oy_1[s] = model.addVar(-y_off, y_off, 0, GRB_CONTINUOUS, "oy_1_" + std::to_string(s));
        oy_2[s] = model.addVar(-y_off, y_off, 0, GRB_CONTINUOUS, "oy_2_" + std::to_string(s));
        ox_2[s] = model.addVar(-y_off, y_off, 0, GRB_CONTINUOUS, "ox_2_" + std::to_string(s));
    }

    // This objective only focuses on the time it takes to perform a stroke
    GRBQuadExpr obj = 0;
    for (int s = 0; s < len_sets; ++s) {
        obj += t[s] * z[s];
    }
    model.setObjective(obj, GRB_MINIMIZE);

    model.update();

    // One hole is punched
    for (int i = 0; i < len_holes; i++) {
        GRBLinExpr lhs = 0;
        for (int j = 0; j < len_punches; j++)
            for (int s = 0; s < len_sets; s++)
                lhs += y[i][j][s];
        model.addConstr(lhs == 1, "one_hole_" + std::to_string(i));
    }

    // Every stroke has at least 1 punch
    for (int i = 0; i < len_holes; i++)
        for (int j = 0; j < len_punches; j++)
            for (int s = 0; s < len_sets; s++)
                model.addConstr(y[i][j][s] <= z[s], "one_punch_" + std::to_string(i));

    // During a stroke, position of holes and punches should match, diameter as well
    // TODO I think i missed the movement of the beam in the modelling
    for (int i = 0; i < len_holes; i++) {
        for (int j = 0; j < len_punches; j++) {
            for (int s = 0; s < len_sets; s++) {
                // X coords
                model.addConstr((holes[i].get_x() + q[s] - punches[j].get_x()) - (ox_2[s] * h(punches, i)) <= INT_MAX * (1 - y[i][j][s]), "X_MAX");
                model.addConstr((holes[i].get_x() + q[s] - punches[j].get_x()) - (ox_2[s] * h(punches, i)) >= - INT_MAX * (1 - y[i][j][s]), "X_MIN");

                // Y coords
                model.addConstr((holes[i].get_y() - punches[j].get_y()) - (oy_1[s] - (oy_1[s] + oy_2[s]) * h(punches, i)) <= INT_MAX * (1 - y[i][j][s]), "Y_MAX");
                model.addConstr((holes[i].get_y() - punches[j].get_y()) - (oy_1[s] - (oy_1[s] + oy_2[s]) * h(punches, i)) >= - INT_MAX * (1 - y[i][j][s]), "Y_MIN");

                // Diameter
                model.addConstr((holes[i].get_d() - punches[j].get_d()) * y[i][j][s] == 0, "D_EQ");
            }
        }
    }
    // Define ts
    // TODO: can be made faster if we remove big M
    for (int i = 0; i < len_holes; i++) {
        for (int j = 0; j < len_punches; j++) {
            for (int s = 0; s < len_sets; s++) {
                model.addConstr(t[s] >= tau(i) * y[i][j][s]);
                model.addConstr(t[s] <= tau(i) * y[i][j][s] + INT_MAX * (1 - b[i][j][s]));
            }
        }
    }

    for (int s = 0; s < len_sets; ++s) {
        GRBLinExpr lhs = 0;
        for (int j = 0; j < len_punches; j++)
            for (int i = 0; i < len_holes; s++)
                lhs += b[i][j][s];
        model.addConstr(lhs == 1, "sub_tour_el_" + std::to_string(s));
    }

    // NOTE
    // The validation of punches in the holder (x and y coordinates) also the margins between punches
    // and checks if inside the holder boundaries have to be checked still


    return 0.0;
}

int ip_solver::h(std::vector<punch>& punches, int i) {
    return punches[i].get_holder();
}

int ip_solver::tau(int i) {
    return holes[i].get_cost();
}

// TODO check if the maximum punching press tonnage is not exceeded?

