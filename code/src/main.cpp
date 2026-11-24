//
// Created by Milo on 13/11/2026.
//

#include <iostream>
#include <fstream>
#include <nlohmann/json.hpp>

#include "local_search.h"

#include "utils/JsonParser.h"

int main()
{
   nlohmann::json data = openJsonFile("../resources/toy1.json");
   std::vector<punch*> punches = getAllPunches(data);

   // Voorbeeld: Stel dat je toy1.json een veld "name" of "price" heeft:
   //std::cout << data << std::endl;

   // TODO: replace with items form json parser
   std::vector<punch*> punches;
   std::vector<hole> holes;
   std::vector<hole>& r_holes = holes;

   ip_solver solver(0, 0, 0, 0, 0, r_holes);
   local_search ls(punches, solver, 0, 0, 0);

   int score = ls.solve();
   return score;
}
