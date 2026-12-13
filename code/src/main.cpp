// Press-configuration optimisation: punch layout (patterns + local search) and
// stroke sequencing (heuristic inside the search, MILP for the final answer).
//
// usage: hole_punching <instance.json> <out.json> <minutes> <seed>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <climits>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <mutex>
#include <random>
#include <thread>

#include <nlohmann/json.hpp>

#include "model/instance.h"
#include "model/layout.h"
#include "pattern/pattern.h"
#include "placement/placement.h"
#include "schedule/schedule.h"

using namespace std;
using json = nlohmann::json;

namespace {

// The outcome of one multi-start run: the punch layout plus its evaluation.
struct Result {
    Items items;
    Eval e;
};

// One start. `minutes` is a HARD budget for the whole start (every phase
// respects its deadline): patterns+merge <= 25%, annealing until 85%, polish
// until 100%.
Result runStart(const Instance& I, int id, unsigned seed, double minutes) {
    const auto T0 = chrono::steady_clock::now();
    const auto ms = [&](double frac) { return T0 + chrono::milliseconds((long)(minutes * 60000 * frac)); };
    auto lap = [&](const char* what) {
        if (getenv("HPP_VERBOSE")) {
            auto elapsed = std::chrono::steady_clock::now() - T0;
            double progress = chrono::duration<double>(elapsed).count() * 100.0 / (60.0 * minutes);
            fprintf(stdout, "\t=> [start %d] %-8s progress=%.1f%%\n", id, what, progress);
        }
    };
    mt19937 rng(seed + 7919u * (unsigned)id);

    // 1. Extract patterns from the beams (different anchoring per start), then
    // 2. merge them into compact patterns.
    vector<Pattern> pool;
    int variant = id % 3;
    for (const Beam& b : I.beams) {
        vector<Pattern> v = extractPatterns(I, b, variant, rng);
        pool.insert(pool.end(), v.begin(), v.end());
    }
    pool = dedupePatterns(pool);
    lap("extract");
    pool = mergePatterns(I, pool, rng, ms(0.25));
    lap("merge");

    // 3. Place the patterns in the holders, then 4. run the local search.
    Items items = placePatterns(I, pool, 0, rng);
    repairCoverage(I, items, rng);
    lap("place");

    Result r;
    r.items = anneal(I, items, ms(0.85), rng, r.e);
    lap("anneal");
    r.items = polish(I, r.items, ms(1.0), r.e);
    lap("polish");
    return r;
}

// Turn a beam schedule into the JSON output format.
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
            for (const auto& hp : ps.hp)
                stroke["hits"].push_back({{"hole_id", hp.first}, {"punch_id", hp.second}});
            arr.push_back(stroke);
        }
    }
    return arr;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 5) {
        cerr << "usage: " << argv[0] << " <instance.json> <out.json> <minutes> <seed>\n";
        return 1;
    }
    const auto startTime = chrono::steady_clock::now();
    string inPath = argv[1];
    string outPath = argv[2];
    double minutes = stod(argv[3]);      // TOTAL time budget (layout search + IP phase)
    unsigned seed = (unsigned)stoul(argv[4]);

    double ipTime = 2; // minutes, wall-clock budget of the whole IP phase
    int threads = (int)std::thread::hardware_concurrency();
    if (threads < 1) threads = 1;
    if (const char* t = getenv("HPP_THREADS")) threads = max(1, atoi(t));
    bool useIP = true;
    int starts = threads;

    if (minutes - ipTime <= 0) {
        useIP = false;
        cerr << "Disabled IP, too little solving time reserved for IP (time should be > " << ipTime << " minutes)" << endl;
    }

    Instance I;
    try {
        I = loadInstance(inPath);
    } catch (exception& ex) {
        cerr << "error: " << ex.what() << "\n";
        return 1;
    }
    cout << "instance " << I.name << ": " << I.beams.size() << " beams, " << I.presses.size() << " presses\n";

    // ---- Multi-start: patterns -> merge -> place -> local search, each start
    //      in its own worker thread. The IP phase (only when built with Gurobi)
    //      is reserved out of the total time.
    double reserve = 0;
#ifdef USE_GUROBI
    if (useIP) reserve = ipTime;
#endif
    int rounds = (starts + threads - 1) / threads;
    double perStart = (minutes - reserve) / rounds;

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

    // Rank the starts from best to worst.
    vector<int> order(starts);
    for (int i = 0; i < starts; ++i)
        order[i] = i;
    sort(order.begin(), order.end(), [&](int a, int b) { return results[a].e.cost() < results[b].e.cost(); });

    // ---- Final scheduling of the best layouts (MILP when available).
    const int candidateCount = useIP ? min(starts, max(1, threads)) : 1;
    const int beamCount = (int)I.beams.size();
    vector<Layout> layouts(candidateCount);
    vector<vector<BeamSchedule>> schedules(candidateCount, vector<BeamSchedule>(beamCount));
    vector<char> candidateValid(candidateCount, 1);
    string errorReason;

    // 1. Layout check + heuristic schedule for every beam (cheap, sequential).
    for (int c = 0; c < candidateCount; ++c) {
        layouts[c] = toLayout(I, results[order[c]].items);
        if (!layoutValid(I, layouts[c], &errorReason)) {
            cerr << "layout invalid: " << errorReason << "\n";
            candidateValid[c] = 0;
            continue;
        }
        for (int b = 0; b < beamCount && candidateValid[c]; ++b) {
            schedules[c][b] = scheduleHeuristic(I, I.beams[b], layouts[c]);
            if (!schedules[c][b].feasible) candidateValid[c] = 0;
        }
    }

#ifdef USE_GUROBI
    // 2. MILP per (candidate, beam) in parallel.
    if (useIP) {
        const int taskCount = candidateCount * beamCount;
        const double perTask = ipTime * 60.0 * threads / max(1, taskCount);
        const auto ipDeadline = chrono::steady_clock::now() + chrono::milliseconds((long)(ipTime * 60000));
        atomic<int> nextTask(0);
        vector<thread> workers;
        for (int t = 0; t < threads; ++t)
            workers.emplace_back([&]() {
                while (true) {
                    int task = nextTask++;                      // candidate-major: best layout first
                    if (task >= taskCount) break;
                    int c = task / beamCount, b = task % beamCount;
                    if (!candidateValid[c]) continue;

                    double left = chrono::duration<double>(ipDeadline - chrono::steady_clock::now()).count();
                    double tl = min(perTask, left);
                    if (tl < 0.2) continue;                     // budget used up: keep heuristic

                    BeamSchedule ip = scheduleIP(I, I.beams[b], layouts[c], schedules[c][b], tl, 1, 1);
                    if (ip.feasible && ip.cycle < schedules[c][b].cycle) {
                        lock_guard<mutex> lk(io);
                        cerr << "  MILP improved candidate " << c << " beam " << b << ": "
                             << schedules[c][b].cycle << " -> " << ip.cycle << "\n";
                        schedules[c][b] = ip;                   // each task owns its own slot
                    }
                }
            });
        for (auto& w : workers) w.join();
    }
#endif

    // 3. Validate and pick the best candidate.
    Layout bestLayout;
    vector<BeamSchedule> bestSchedules;
    ll bestTotalTime = LLONG_MAX;
    for (int c = 0; c < candidateCount; ++c) {
        if (!candidateValid[c]) continue;

        ll total = 0;
        for (int b = 0; b < beamCount && candidateValid[c]; ++b) {
            if (!validateSchedule(I, I.beams[b], layouts[c], schedules[c][b], &errorReason)) {
                cerr << "invalid schedule: " << errorReason << "\n";
                candidateValid[c] = 0;
                break;
            }
            total += schedules[c][b].cycle;
        }
        if (!candidateValid[c]) continue;

        cerr << "  candidate " << c << ": total cycle " << total << "\n";
        if (total < bestTotalTime) {
            bestTotalTime = total;
            bestLayout = layouts[c];
            bestSchedules = schedules[c];
        }
    }
    if (bestTotalTime == LLONG_MAX) {
        cerr << "no feasible solution found (some hole cannot be punched with any layout found)\n";
        return 2;
    }

    // ---- Output (format of toy2_example-output.json; punch x/y are
    //      holder-CENTRED in the output).
    json out;
    out["instance"] = I.name;
    out["total_time"] = bestTotalTime;
    out["press_configs"] = json::array();
    for (size_t i = 0; i < I.presses.size(); ++i) {
        json jp;
        jp["press_name"] = I.presses[i].name;
        jp["punches"] = json::array();
        for (const Pt& p : bestLayout.punches[i])
            jp["punches"].push_back({{"diameter", p.d}, {"x", p.x - I.presses[i].W / 2}, {"y", p.y}});
        out["press_configs"].push_back(jp);
    }
    out["beams"] = json::array();
    for (size_t b = 0; b < I.beams.size(); ++b) {
        json jb;
        jb["beam_time"] = bestSchedules[b].cycle;
        jb["strokes"] = strokeJson(I, bestSchedules[b]);
        out["beams"].push_back(jb);
    }

    ofstream f(outPath);
    const auto stopTime = chrono::steady_clock::now();
    if (!f) {
        cerr << "error: could not open output file: " << outPath << "\n";
        return 1;
    }
    f << out.dump(2) << "\n";
    cout << "total time " << bestTotalTime << " -> " << outPath << "\n";
    cout << "total running time " << chrono::duration<double>(stopTime - startTime).count() << endl;
    cout << "DONE" << endl;
    return 0;
}
