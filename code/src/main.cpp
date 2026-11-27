//
// Created by Milo on 13/11/2026.
//

#include <iostream>
#include <fstream>
#include <nlohmann/json.hpp>

#include "local_search.h"
#include "utils/JsonParser.h"


// <imput path> <output path> <time limit> <seed>
// time limit in minutes
int main(int argc, char* argv[])
{
   if (argc != 5) throw "Incorrect number of arguments";

   char* inputpath = argv[1];
   char* outputpath = argv[2];
   int timelimit = atoi(argv[3]);
   int seed = atoi(argv[4]);

   instance instance;

   // PARSING
   try
   {
      const nlohmann::json data = openJsonFile(inputpath);
      instance = getInstance(data);
   }
   catch (const std::exception& e)
   {
      std::cerr << "Fout: " << e.what() << std::endl;
      return 1;
   }

   srand(seed);


   // TODO: replace with items form json parser
   std::vector<punch> punches = instance.punches;
   std::vector<hole> holes = instance.beams[0].holes;

   ip_solver solver(0, 0, 0, 0, 0, holes);
   local_search ls(punches, solver, 0, 0, 0, timelimit);

   ls.solve();
   std::cout << ls.get_best_score() << std::endl;

   // Write best solution

   return ls.get_best_score();
}
