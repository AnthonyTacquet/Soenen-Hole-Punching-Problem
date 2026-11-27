//
// Created by Milo on 13/11/2026.
//

#include <iostream>
#include <fstream>
#include <nlohmann/json.hpp>

#include "local_search.h"


// <imput path> <output path> <time limit> <seed>
// time limit in minutes
int main(int argc, char* argv[])
{
   if (argc != 4)
      throw "Incorrect number of arguments";

   char* inputpath = argv[0];
   char* outputpath = argv[1];
   int timelimit = atoi(argv[2]);
   int seed = atoi(argv[3]);

   srand(seed);

   std::ifstream f(inputpath);
   if (!f.is_open()) {
      std::cerr << "Fout: Kan het bestand niet openen!" << std::endl;
      return 1;
   }

   // Parse het bestand direct naar een JSON-object
   nlohmann::json data;
   f >> data;

   // Voorbeeld: Stel dat je toy1.json een veld "name" of "price" heeft:
   std::cout << "Toy name: " << data["presses"][1] << std::endl;

   // TODO: replace with items form json parser
   std::vector<punch*> punches;
   std::vector<hole> holes;
   std::vector<hole>& r_holes = holes;

   ip_solver solver(0, 0, 0, 0, 0, r_holes);
   local_search ls(punches, solver, 0, 0, 0, timelimit);

   int score = ls.solve();

   // Write best solution

   return score;
}
