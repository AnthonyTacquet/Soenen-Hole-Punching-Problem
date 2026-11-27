#include <iostream>
#include <map>
#include <algorithm>

#include "utils/JsonParser.h"

int main()
{
    try
    {
        const nlohmann::json data = openJsonFile("../resources/instance0.json");
        const instance inst = getInstance(data);

        // Algemene parameters
        std::cout << "=== Instance: " << inst.name << " ===\n"
                  << "inter_punch_clearance: " << inst.interPunchClearance << "\n"
                  << "inter_press_distance:  " << inst.interPressDistance << "\n"
                  << "feed_pace:             " << inst.feedPace << "\n"
                  << "holder_pace:           " << inst.holderPace << "\n"
                  << "punch_time:            " << inst.punchTime << "\n\n";

        // Presses
        std::cout << "=== Presses (" << inst.presses.size() << ") ===\n";
        for (const auto& p : inst.presses)
        {
            std::cout << p.name
                      << "  dx=" << p.deltaX
                      << "  dy=" << p.deltaY
                      << "  holder=" << p.punchHolderWidth << "x" << p.punchHolderHeight
                      << "  maxForce=" << p.maxForce << "\n";
        }

        // Punches
        std::cout << "\n=== Punches (" << inst.punches.size() << ") ===\n";
        for (const auto& p : inst.punches)
        {
            std::cout << "diameter=" << p.d
                      << "  force_per_thickness=" << p.force_per_thickness << "\n";
        }

        // Beams
        std::cout << "\n=== Beams (" << inst.beams.size() << ") ===\n";
        for (const auto& b : inst.beams)
        {
            std::cout << b.name
                      << "  length=" << b.length
                      << "  height=" << b.height
                      << "  thickness=" << b.thickness
                      << "  holes=" << b.holes.size() << "\n";

            if (b.holes.empty()) continue;

            // Aantal holes per diameter + x-bereik
            std::map<int, int> perDiameter;
            int minX = b.holes.front().get_x();
            int maxX = minX;
            for (const auto& h : b.holes)
            {
                perDiameter[h.get_d()]++;
                minX = std::min(minX, h.get_x());
                maxX = std::max(maxX, h.get_x());
            }

            std::cout << "    x-bereik: [" << minX << ", " << maxX << "]\n    per diameter:";
            for (const auto& [d, count] : perDiameter)
                std::cout << "  " << d << "mm:" << count;
            std::cout << "\n";

            // Eerste 3 holes als steekproef
            for (size_t i = 0; i < std::min<size_t>(3, b.holes.size()); ++i)
            {
                const auto& h = b.holes[i];
                std::cout << "    hole[" << i << "] x=" << h.get_x()
                          << " y=" << h.get_y()
                          << " d=" << h.get_d()
                          << " cost=" << h.get_cost() << "\n";
            }
        }
    }
    catch (const std::exception& e)
    {
        std::cerr << "Fout: " << e.what() << std::endl;
        return 1;
    }

    return 0;
}