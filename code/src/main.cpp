//
// Created by Milo on 13/11/2026.
//

#include <iostream>
#include <fstream>
#include <nlohmann/json.hpp>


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

   // Of print gewoon de hele geformatteerde JSON
   // std::cout << data.dump(4) << std::endl; // 4 spaties indentatie
   return 0;
}
