//
// Created by Milo on 13/11/2026.
//

#include <iostream>
#include <fstream>
#include <nlohmann/json.hpp>

#include "local_search.h"


int main()
{
   std::ifstream f("../resources/toy1.json");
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
   local_search ls(punches, solver, 0, 0, 0);

   int score = ls.solve();
   return score;
}
