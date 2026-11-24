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
   std::vector<hole> holes;
   std::vector<hole>& r_holes = holes;


   const nlohmann::json data = openJsonFile("../resources/toy1.json");
   std::vector<punch> punches = getAllPunches(data);

   std::cout << punches << std::endl;

   // Voorbeeld: Stel dat je toy1.json een veld "name" of "price" heeft:
   //std::cout << data << std::endl;

   // TODO: replace with items form json parser

   ip_solver solver(0, 0, 0, 0, 0, r_holes, punches);
   local_search ls(punches, solver, 0, 0, 0);

   float score = ls.solve();
   return static_cast<int>(score);
}
