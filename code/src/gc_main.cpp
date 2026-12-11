// Entry point for the graph-colouring / network-flow solver.
// usage: gc_solver <instance.json> <out.json> <minutes> <seed>
#include <cstdlib>
#include <iostream>

#include "gc_solver.h"

int main(int argc, char** argv) {
    if (argc < 5) {
        std::cerr << "usage: " << argv[0] << " <instance.json> <out.json> <minutes> <seed>\n";
        return 1;
    }
    double minutes = std::stod(argv[3]);
    unsigned seed = (unsigned)std::stoul(argv[4]);
    return solveGC(argv[1], argv[2], minutes, seed);
}
