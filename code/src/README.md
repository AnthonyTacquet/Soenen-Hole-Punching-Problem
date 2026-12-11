# Idea 5 C++ / Gurobi scaffold

This folder contains the C++ headers and source files for the proposed
Idea 5 architecture:

- configuration data structures;
- restricted master problem;
- pricing MIP;
- column-generation driver;
- scheduling solver interface.

## Dependency

The code uses the Gurobi C++ API (`gurobi_c++.h`). Add all `.cpp` files to
your Gurobi-enabled project and configure the Gurobi include/library paths.

## Important status

This is an implementation scaffold, not a complete solver.

In particular:
1. `ConfigurationMaster` needs a careful review of the initial-column and
   artificial-variable setup before production use.
2. The pricing formulation uses a simplified reachability test. A full
   pricing model should explicitly enumerate feasible feed/offset alignments.
3. The four-direction separation formulation should be validated against
   your exact geometric convention and candidate-position grid.
4. `SchedulingSolver::solve` is intentionally unimplemented. It throws
   rather than returning an invented schedule.
5. The RMP's objective is a configuration-generation surrogate, not the
   actual sum-of-cycle-times objective. Use the scheduling stage and
   configuration feedback to evaluate actual solutions.

The scheduling formulation must enforce the project specification:
shared configurations across all beams, force limits per stroke, correct
movement times, and cycle time measured from the first to the last stroke.
