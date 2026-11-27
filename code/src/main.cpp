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
   // PARSING
   // try
   //  {
   //      const nlohmann::json data = openJsonFile("../resources/instance0.json");
   //      const instance inst = getInstance(data);
   //
   //      // Algemene parameters
   //      std::cout << "=== Instance: " << inst.name << " ===\n"
   //                << "inter_punch_clearance: " << inst.interPunchClearance << "\n"
   //                << "inter_press_distance:  " << inst.interPressDistance << "\n"
   //                << "feed_pace:             " << inst.feedPace << "\n"
   //                << "holder_pace:           " << inst.holderPace << "\n"
   //                << "punch_time:            " << inst.punchTime << "\n\n";
   //
   //      // Presses
   //      std::cout << "=== Presses (" << inst.presses.size() << ") ===\n";
   //      for (const auto& p : inst.presses)
   //      {
   //          std::cout << p.name
   //                    << "  dx=" << p.deltaX
   //                    << "  dy=" << p.deltaY
   //                    << "  holder=" << p.punchHolderWidth << "x" << p.punchHolderHeight
   //                    << "  maxForce=" << p.maxForce << "\n";
   //      }
   //
   //      // Punches
   //      std::cout << "\n=== Punches (" << inst.punches.size() << ") ===\n";
   //      for (const auto& p : inst.punches)
   //      {
   //          std::cout << "diameter=" << p.d
   //                    << "  force_per_thickness=" << p.force_per_thickness << "\n";
   //      }
   //
   //      // Beams
   //      std::cout << "\n=== Beams (" << inst.beams.size() << ") ===\n";
   //      for (const auto& b : inst.beams)
   //      {
   //          std::cout << b.name
   //                    << "  length=" << b.length
   //                    << "  height=" << b.height
   //                    << "  thickness=" << b.thickness
   //                    << "  holes=" << b.holes.size() << "\n";
   //
   //          if (b.holes.empty()) continue;
   //
   //          // Aantal holes per diameter + x-bereik
   //          std::map<int, int> perDiameter;
   //          int minX = b.holes.front().get_x();
   //          int maxX = minX;
   //          for (const auto& h : b.holes)
   //          {
   //              perDiameter[h.get_d()]++;
   //              minX = std::min(minX, h.get_x());
   //              maxX = std::max(maxX, h.get_x());
   //          }
   //
   //          std::cout << "    x-bereik: [" << minX << ", " << maxX << "]\n    per diameter:";
   //          for (const auto& [d, count] : perDiameter)
   //              std::cout << "  " << d << "mm:" << count;
   //          std::cout << "\n";
   //
   //          // Eerste 3 holes als steekproef
   //          for (size_t i = 0; i < std::min<size_t>(3, b.holes.size()); ++i)
   //          {
   //              const auto& h = b.holes[i];
   //              std::cout << "    hole[" << i << "] x=" << h.get_x()
   //                        << " y=" << h.get_y()
   //                        << " d=" << h.get_d()
   //                        << " cost=" << h.get_cost() << "\n";
   //          }
   //      }
   //  }
   //  catch (const std::exception& e)
   //  {
   //      std::cerr << "Fout: " << e.what() << std::endl;
   //      return 1;
   //  }
   if (argc != 5)
      throw "Incorrect number of arguments";

   char* inputpath = argv[1];
   char* outputpath = argv[2];
   int timelimit = atoi(argv[3]);
   int seed = atoi(argv[4]);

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

   ls.solve();
   std::cout << ls.get_best_score() << std::endl;

   // Write best solution

   return ls.get_best_score();
}
