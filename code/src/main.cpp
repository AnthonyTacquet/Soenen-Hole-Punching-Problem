//
// Created by Milo on 13/11/2026.
//

#include <iostream>
#include <fstream>
#include <nlohmann/json.hpp>

#include "utils/JsonParser.h"

int main()
{
   nlohmann::json data = openJsonFile("../resources/toy1.json");
   std::vector<punch*> punches = getAllPunches(data);

   // Voorbeeld: Stel dat je toy1.json een veld "name" of "price" heeft:
   //std::cout << data << std::endl;

   // Of print gewoon de hele geformatteerde JSON
   // std::cout << data.dump(4) << std::endl; // 4 spaties indentatie
   return 0;
}
