// Press-configuration optimisation: punch layout (patterns + local search) and
// stroke sequencing (heuristic inside the search, MILP for the final answer).
//
// usage: hole_punching <instance.json> [-o out.json] [--time minutes] [--threads n]
//                      [--starts n] [--seed s] [--ip-time sec(total)] [--no-ip]
#include <atomic>
#include <chrono>
#include <climits>
#include <algorithm>
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <mutex>
#include <thread>

#include <nlohmann/json.hpp>

#include "placement.h"

using namespace std;
using json = nlohmann::json;

namespace {

struct Result {
    Items items;
    Eval e;
};

// One start. `minutes` is a HARD budget for the whole start (every phase respects its deadline):
// patterns+merge <= 25%, annealing until 85%, polish until 100%.
Result runStart(const Instance& I, int id, unsigned seed, double minutes) {
    const auto T0 = chrono::steady_clock::now();
    const auto ms = [&](double frac) { return T0 + chrono::milliseconds((long)(minutes * 60000 * frac)); };
    auto lap = [&](const char* what) {
        if (getenv("HPP_VERBOSE"))
            fprintf(stdout, "\t=> [start %d] %-8s t=%.1fs\n", id, what, chrono::duration<double>(chrono::steady_clock::now() - T0).count());
    };
    mt19937 rng(seed + 7919u * (unsigned)id);
    // 1. patterns from the beams (different anchoring per start), 2. merge into compact patterns
    vector<Cluster> pool;
    int variant = id % 3;
    for (const Beam& b : I.beams) {
        vector<Cluster> v = extractPatterns(I, b, variant, rng);
        pool.insert(pool.end(), v.begin(), v.end());
    }
    pool = dedupePatterns(pool);
    lap("extract");
    pool = mergePatterns(I, pool, rng, ms(0.25));
    lap("merge");
    // 3. place the patterns in the holders, 4. local search
    Items items = placeClusters(I, pool, (id / 3) % 3, rng);
    repairCoverage(I, items, rng);
    lap("place");
    Result r;
    r.items = anneal(I, items, ms(0.85), rng, r.e);
    lap("anneal");
    r.items = polish(I, r.items, ms(1.0), r.e);
    lap("polish");
    return r;
}

json strokeJson(const Instance& I, const BeamSchedule& s) {
    json arr = json::array();
    for (const Stop& st : s.stops) {
        for (const PressStroke& ps : st.strokes) {          // presses of one stop stroke simultaneously
            json stroke;
            stroke["start_time"] = st.start;
            stroke["press"] = I.presses[ps.press].name;
            stroke["beam_x"] = st.a;
            stroke["holder_position"] = {{"x", ps.ox}, {"y", ps.oy}};
            stroke["hits"] = json::array();
            for (const auto& hp : ps.hp) stroke["hits"].push_back({{"hole_id", hp.first}, {"punch_id", hp.second}});
            arr.push_back(stroke);
        }
    }
    return arr;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        cerr << "usage: " << argv[0] << " <instance.json> [-o out.json] [--time minutes] [--threads n] "
                "[--starts n] [--seed s] [--ip-time sec(total)] [--no-ip]\n";
        return 1;
    }
    const auto startTime = chrono::steady_clock::now();
    string inPath = argv[1];
    string outPath = argv[2];
    int minutes = stoi(argv[3]);
    unsigned seed = (unsigned) stoul(argv[4]);

    double ipTime = 1; // TODO Change to minutes
    int threads = 4;
    bool useIP = true;
    int starts = threads; // 2 * threads;

    if (minutes - ipTime <= 0) {
        useIP = false;
        cerr << "Disabled IP, too little solving time reserved for IP (time should be > 1)" << endl;
    }

    Instance I;
    try {
        I = loadInstance(inPath);
    } catch (exception& ex) {
        cerr << "error: " << ex.what() << "\n";
        return 1;
    }
    cout << "instance " << I.name << ": " << I.beams.size() << " beams, " << I.presses.size() << " presses\n";

    // ---- multi-start: patterns -> merge -> place -> local search (each start in a worker thread)
    int rounds = (starts + threads - 1) / threads;
    double perStart = minutes / rounds;
    vector<Result> results(starts);
    atomic<int> counter(0);
    mutex io;
    vector<thread> pool;
    for (int t = 0; t < threads; ++t)
        pool.emplace_back([&]() {
            while (true) {
                int id = counter++;
                if (id >= starts) break;
                results[id] = runStart(I, id, seed, perStart);
                lock_guard<mutex> lk(io);
                cout << "=> start " << id << ": cycle " << results[id].e.cycle << " (unreachable "
                     << results[id].e.unreachable << "), " << results[id].items.size() << " punches\n";
            }
        });
    for (auto& th : pool) th.join();

    vector<int> order(starts);
    for (int i = 0; i < starts; ++i)
        order[i] = i;
    sort(order.begin(), order.end(), [&](int a, int b) { return results[a].e.cost() < results[b].e.cost(); });

    // ---- final scheduling of the best layouts (MILP when available)
    Layout bestLayout;
    vector<BeamSchedule> bestSched;
    ll bestTotal = LLONG_MAX;
    int polish = useIP ? min(starts, max(1, threads)) : 1;
#ifdef USE_GUROBI
    const auto ipDeadline = chrono::steady_clock::now() + chrono::milliseconds((long)(ipTime * 60000));
    int ipCallsLeft = polish * (int)I.beams.size();
#endif
    for (int r = 0; r < polish; ++r) {
        const Result& res = results[order[r]];
        Layout Ly = toLayout(I, res.items);
        string why;

        if (!layoutValid(I, Ly, &why)) {
            cerr << "layout invalid: " << why << "\n";
            continue;
        }
        vector<BeamSchedule> sched;
        ll total = 0;
        bool ok = true;

        for (const Beam& b : I.beams) {
            BeamSchedule s = scheduleHeuristic(I, b, Ly);
            if (!s.feasible) {
                ok = false;
                break;
            }
#ifdef USE_GUROBI
            if (useIP) {
                double left = chrono::duration<double>(ipDeadline - chrono::steady_clock::now()).count();
                double tl = left / max(1, ipCallsLeft);            // fair share of what is left
                --ipCallsLeft;
                if (tl >= 0.2) {
                    BeamSchedule ip = scheduleIP(I, b, Ly, s, tl, 1, 1);
                    if (ip.feasible && ip.cycle < s.cycle) {
                        cout << "Found IP schedule that was better than heuristic" << endl;
                        s = ip;
                    }
                }
            }
#endif
            if (!validateSchedule(I, b, Ly, s, &why)) {
                cerr << "invalid schedule: " << why << "\n"; ok = false;
                break;
            }
            total += s.cycle;
            sched.push_back(s);
        }
        if (!ok)
            continue;
        cout << "  candidate " << r << ": total cycle " << total << "\n";
        if (total < bestTotal) {
            bestTotal = total;
            bestLayout = Ly;
            bestSched = sched;
        }
    }
    if (bestTotal == LLONG_MAX) {
        cerr << "no feasible solution found (some hole cannot be punched with any layout found)\n";
        return 2;
    }
#ifndef USE_GUROBI
    if (useIP)
        cerr << "note: built without Gurobi (USE_GUROBI) - sequencing is heuristic\n";
#endif

    // ---- output (format of toy2_example-output.json; punch x/y are holder-CENTRED in the output)
    json out;
    out["instance"] = I.name;
    out["total_time"] = bestTotal;
    out["press_configs"] = json::array();
    for (size_t i = 0; i < I.presses.size(); ++i) {
        json jp;
        jp["press_name"] = I.presses[i].name;
        jp["punches"] = json::array();
        for (const Pt& p : bestLayout.p[i])
            jp["punches"].push_back({{"diameter", p.d}, {"x", p.x - I.presses[i].W / 2}, {"y", p.y}});
        out["press_configs"].push_back(jp);
    }
    out["beams"] = json::array();
    for (size_t b = 0; b < I.beams.size(); ++b) {
        json jb;
        jb["beam_time"] = bestSched[b].cycle;
        jb["strokes"] = strokeJson(I, bestSched[b]);
        out["beams"].push_back(jb);
    }

    ofstream f(outPath);
    const auto stopTime = chrono::steady_clock::now();

    if (!f) { cerr << "error: could not open output file: " << outPath << "\n"; return 1; }
    f << out.dump(2) << "\n";
    cout << "total time " << bestTotal << " -> " << outPath << "\n";
    cout << "total running time " << chrono::duration<double>(stopTime - startTime).count() << endl;
    cout << "DONE" << endl;
    return 0;
}