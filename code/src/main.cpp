// Press-configuration optimisation: punch layout (patterns + local search) and
// stroke sequencing (heuristic inside the search, MILP for the final answer).
//
// usage: hole_punching <instance.json> [-o out.json] [--time sec] [--threads n]
//                      [--starts n] [--seed s] [--ip-time sec] [--no-ip]
#include <atomic>
#include <chrono>
#include <climits>
#include <algorithm>
#include <cstdlib>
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

Result runStart(const Instance& I, int id, unsigned seed, double seconds) {
    mt19937 rng(seed + 7919u * (unsigned)id);
    // 1. patterns from the beams (different anchoring per start), 2. merge into compact patterns
    vector<Cluster> pool;
    int variant = id % 3;
    for (const Beam& b : I.beams) {
        vector<Cluster> v = extractPatterns(I, b, variant, rng);
        pool.insert(pool.end(), v.begin(), v.end());
    }
    pool = dedupePatterns(pool);
    pool = mergePatterns(I, pool, rng);
    // 3. place the patterns in the holders, 4. local search
    Items items = placeClusters(I, pool, (id / 3) % 3, rng);
    repairCoverage(I, items, rng);
    Result r;
    auto deadline = chrono::steady_clock::now() + chrono::milliseconds((long)(seconds * 1000));
    r.items = anneal(I, items, deadline, rng, r.e);
    // deterministic polish (limited to 25% extra of the start's budget)
    auto pdl = chrono::steady_clock::now() + chrono::milliseconds((long)(seconds * 250));
    r.items = polish(I, r.items, pdl, r.e);
    return r;
}

json strokeJson(const Instance& I, const BeamSchedule& s) {
    json arr = json::array();

    for (const Stop& st : s.stops) {
        for (const PressStroke& ps : st.strokes) {
            for (const auto& hp : ps.hp) {
                json stroke;

                stroke["start_time"] = st.start;
                stroke["press"] = I.presses[ps.press].name;
                stroke["beam_x"] = st.a;

                stroke["holder_position"] = {
                    {"x", ps.ox},
                    {"y", ps.oy}
                };

                stroke["hits"] = json::array({
                    {
                        {"hole_id", hp.first},
                        {"punch_id", hp.second}
                    }
                });

                arr.push_back(stroke);
            }
        }
    }

    return arr;
}


}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        cerr << "usage: " << argv[0] << " <instance.json> [-o out.json] [--time sec] [--threads n] "
                "[--starts n] [--seed s] [--ip-time sec] [--no-ip]\n";
        return 1;
    }
    string inPath = argv[1], outPath = "solution.json";
    double seconds = 20, ipTime = 30;
    int threads = max(1u, thread::hardware_concurrency()), starts = 0;
    unsigned seed = 12345;
    bool useIP = true;
    for (int i = 2; i < argc; ++i) {
        string a = argv[i];
        auto next = [&]() { return string(i + 1 < argc ? argv[++i] : "0"); };
        if (a == "-o") outPath = next();
        else if (a == "--time") seconds = stod(next());
        else if (a == "--threads") threads = stoi(next());
        else if (a == "--starts") starts = stoi(next());
        else if (a == "--seed") seed = (unsigned)stoul(next());
        else if (a == "--ip-time") ipTime = stod(next());
        else if (a == "--no-ip") useIP = false;
    }
    if (starts <= 0) starts = max(threads, 6);

    Instance I;
    try {
        I = loadInstance(inPath);
    } catch (exception& ex) {
        cerr << "error: " << ex.what() << "\n";
        return 1;
    }
    cerr << "instance " << I.name << ": " << I.beams.size() << " beams, " << I.presses.size() << " presses\n";

    // ---- multi-start: patterns -> merge -> place -> local search (each start in a worker thread)
    int rounds = (starts + threads - 1) / threads;
    double perStart = seconds / rounds;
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
                cerr << "  start " << id << ": cycle " << results[id].e.cycle << " (unreachable "
                     << results[id].e.unreachable << "), " << results[id].items.size() << " punches\n";
            }
        });
    for (auto& th : pool) th.join();

    vector<int> order(starts);
    for (int i = 0; i < starts; ++i) order[i] = i;
    sort(order.begin(), order.end(), [&](int a, int b) { return results[a].e.cost() < results[b].e.cost(); });

    // ---- final scheduling of the best layouts (MILP when available)
    Layout bestLayout;
    vector<BeamSchedule> bestSched;
    ll bestTotal = LLONG_MAX;
    int polish = useIP ? min(starts, max(1, threads)) : 1;
    for (int r = 0; r < polish; ++r) {
        const Result& res = results[order[r]];
        Layout Ly = toLayout(I, res.items);
        string why;
        if (!layoutValid(I, Ly, &why)) { cerr << "layout invalid: " << why << "\n"; continue; }
        vector<BeamSchedule> sched;
        ll total = 0;
        bool ok = true;
        for (const Beam& b : I.beams) {
            BeamSchedule s = scheduleHeuristic(I, b, Ly);
            if (!s.feasible) { ok = false; break; }
#ifdef USE_GUROBI
            if (useIP) {
                BeamSchedule ip = scheduleIP(I, b, Ly, s, ipTime, 1, 1);
                if (ip.feasible && ip.cycle < s.cycle) s = ip;
            }
#endif
            if (!validateSchedule(I, b, Ly, s, &why)) { cerr << "invalid schedule: " << why << "\n"; ok = false; break; }
            total += s.cycle;
            sched.push_back(s);
        }
        if (!ok) continue;
        cerr << "  candidate " << r << ": total cycle " << total << "\n";
        if (total < bestTotal) { bestTotal = total; bestLayout = Ly; bestSched = sched; }
    }
    if (bestTotal == LLONG_MAX) {
        cerr << "no feasible solution found (some hole cannot be punched with any layout found)\n";
        return 2;
    }
#ifndef USE_GUROBI
    if (useIP) cerr << "note: built without Gurobi (USE_GUROBI) - sequencing is heuristic\n";
#endif

    // ---- output

    // ---- output
    json out;

    out["instance"] = I.name;
    out["total_time"] = bestTotal;

    // Press configurations
    out["press_configs"] = json::array();

    for (size_t i = 0; i < I.presses.size(); ++i) {
        json jp;

        jp["press_name"] = I.presses[i].name;
        jp["punches"] = json::array();

        for (const Pt& p : bestLayout.p[i]) {
            jp["punches"].push_back({
                {"diameter", p.d},
                {"x", p.x},
                {"y", p.y}
            });
        }

        out["press_configs"].push_back(jp);
    }

    // Beam schedules
    out["beams"] = json::array();

    for (size_t b = 0; b < I.beams.size(); ++b) {
        json jb;

        jb["beam_time"] = bestSched[b].cycle;
        jb["strokes"] = strokeJson(I, bestSched[b]);

        out["beams"].push_back(jb);
    }

    // Write output
    ofstream f(outPath);

    if (!f) {
        cerr << "error: could not open output file: " << outPath << "\n";
        return 1;
    }

    f << out.dump(2) << "\n";

    if (!f) {
        cerr << "error: failed writing output file: " << outPath << "\n";
        return 1;
    }

    cerr << "total time " << bestTotal << " -> " << outPath << "\n";
    cout << "DONE" << endl;
    return 0;
}
