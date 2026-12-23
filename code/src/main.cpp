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

// Fixed annealing effort: number of layout evaluations per minute of layout
// budget. A fixed (rather than wall-clock) evaluation count keeps the result
// deterministic — the same seed always yields the same result.
constexpr double ANNEAL_EVALS_PER_MINUTE = 1000.0;
constexpr double ANNEAL_BUDGET_FRACTION = 0.35;   // annealing's share of the layout budget
// Fixed upper bound on polish evaluations (a safety cap; polish usually converges well below it).
constexpr double POLISH_EVALS_PER_MINUTE = 1000.0;

// --- Convergence CSV logging (time_seconds,value) --------------------------
// Records the best cycle time found so far, appended on every strict improvement
// (during anneal/polish, after the MILP phase and during the extra search).
std::ofstream g_csv;
std::mutex g_csvMutex;
chrono::steady_clock::time_point g_csvStart;
ll g_bestCycle = LLONG_MAX;

void csvOpen(const std::string& path, chrono::steady_clock::time_point start) {
    g_csvStart = start;
    g_bestCycle = LLONG_MAX;
    g_csv.open(path);
    if (g_csv.is_open()) g_csv << "time_seconds,value\n";
}

void csvLog(ll cycle) {
    std::lock_guard<std::mutex> lk(g_csvMutex);
    if (cycle >= g_bestCycle) return;   // only strict improvements
    g_bestCycle = cycle;
    double t = chrono::duration<double>(chrono::steady_clock::now() - g_csvStart).count();
    if (g_csv.is_open()) {
        g_csv << t << "," << cycle << "\n";
        g_csv.flush();
    }
}

// One start. The layout search runs a FIXED number of iterations (derived from
// the budget), so the result depends only on the seed and not on wall-clock
// timing. `minutes` is the layout budget for this start; `globalStart` and
// `totalBudgetSeconds` are the whole-run clock and budget, used only to report
// progress as a percentage of the total time limit.
Result runStart(const Instance& I, int id, unsigned seed, double minutes,
                chrono::steady_clock::time_point globalStart, double totalBudgetSeconds) {
    auto lap = [&](const char* what) {
        double elapsed = chrono::duration<double>(chrono::steady_clock::now() - globalStart).count();
        double pct = 100.0 * elapsed / totalBudgetSeconds;
        double remaining = totalBudgetSeconds - elapsed;
        fprintf(stdout, "\t=> [start %d] %-8s  elapsed %6.1fs  (%5.1f%% used, %6.1fs left)\n",
                id, what, elapsed, pct, remaining < 0 ? 0.0 : remaining);
    };
    mt19937 rng(seed + 7919u * (unsigned)id);

    // 1. Extract patterns from the beams (different anchoring per start), then
    // 2. merge them into compact patterns (runs to convergence).
    vector<Pattern> pool;
    int variant = id % 3;
    for (const Beam& b : I.beams) {
        vector<Pattern> v = extractPatterns(I, b, variant, rng);
        pool.insert(pool.end(), v.begin(), v.end());
    }
    pool = dedupePatterns(pool);
    lap("extract");
    pool = mergePatterns(I, pool, rng);
    lap("merge");    // 3. Place the patterns in the holders, then 4. run the local search.
    Items items = placePatterns(I, pool, 0, rng);
    repairCoverage(I, items, rng);
    lap("place");

    // Annealing runs a fixed number of layout evaluations (deterministic), then
    // polish runs until convergence (capped by a fixed evaluation budget).
    long annealEvals = (long)(minutes * ANNEAL_EVALS_PER_MINUTE * ANNEAL_BUDGET_FRACTION);
    long polishEvals = (long)(minutes * POLISH_EVALS_PER_MINUTE);
    auto onImprove = [](ll cycle) { csvLog(cycle); };
    Result r;
    r.items = anneal(I, items, annealEvals, rng, r.e, onImprove);
    lap("anneal");
    r.items = polish(I, r.items, polishEvals, r.e, onImprove);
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
    double minutes = stod(argv[3]);      // total effort budget (layout search + MILP phase)
    unsigned seed = (unsigned)stoul(argv[4]);

    // Convergence CSV (time_seconds,value); path via HPP_CSV, default out.csv.
    string csvPath = getenv("HPP_CSV") ? getenv("HPP_CSV") : "out.csv";
    csvOpen(csvPath, startTime);

    // Print elapsed time / percentage of the total budget at key checkpoints.
    const double totalBudgetSeconds = minutes * 60.0;
    auto progress = [&](const char* what) {
        double elapsed = chrono::duration<double>(chrono::steady_clock::now() - startTime).count();
        double pct = 100.0 * elapsed / totalBudgetSeconds;
        double remaining = totalBudgetSeconds - elapsed;
        fprintf(stdout, "[progress] %-22s %7.1fs elapsed (%5.1f%%)  %7.1fs remaining\n",
                what, elapsed, pct, remaining < 0 ? 0.0 : remaining);
    };

    // Split the total budget between the layout search and the exact MILP
    // phase. The MILP is the bottleneck, so it gets a fixed fraction of the
    // total (configurable) rather than a hard-coded number of minutes.
    double ipFraction = 0.6;   // fraction of the budget reserved for the MILP phase
    if (const char* f = getenv("HPP_IP_FRACTION")) ipFraction = atof(f);
    if (ipFraction < 0.05) ipFraction = 0.05;
    if (ipFraction > 0.8) ipFraction = 0.8;
    double ipTime = minutes * ipFraction;   // minutes, wall-clock budget of the IP phase

    // How many of the best heuristic candidates to re-sequence with the MILP.
    // Solving all of them would spread the IP budget too thinly over many beams
    // (each beam would get too little solver time to improve anything).
    int ipCandidates = 1;
    if (const char* c = getenv("HPP_IP_CANDIDATES")) ipCandidates = max(1, atoi(c));

    int threads = 4;   // preferred: only use 4 threads (HPP_THREADS can override)
    if (const char* t = getenv("HPP_THREADS")) threads = max(1, atoi(t));
    bool useIP = true;
    int starts = threads;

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
                results[id] = runStart(I, id, seed, perStart, startTime, totalBudgetSeconds);
                lock_guard<mutex> lk(io);
                cout << "=> start " << id << ": cycle " << results[id].e.cycle << " (unreachable "
                     << results[id].e.unreachable << "), " << results[id].items.size() << " punches\n";
            }
        });
    for (auto& th : pool) th.join();
    progress("layout search done");

    // Rank the starts from best to worst.
    vector<int> order(starts);
    for (int i = 0; i < starts; ++i)
        order[i] = i;
    sort(order.begin(), order.end(), [&](int a, int b) { return results[a].e.cost() < results[b].e.cost(); });

    // ---- Final scheduling of the best layouts (MILP when available).
    const int candidateCount = useIP ? min(starts, ipCandidates) : 1;
    const int beamCount = (int)I.beams.size();
    vector<Layout> layouts(candidateCount);
    vector<vector<BeamSchedule>> schedules(candidateCount, vector<BeamSchedule>(beamCount));
    vector<char> candidateValid(candidateCount, 1);
    string errorReason;

    // 1. Layout check + heuristic schedule for every beam (cheap, sequential).
    for (int c = 0; c < candidateCount; ++c) {
        int cur_candidate = order[c];
        layouts[c] = toLayout(I, results[cur_candidate].items);
        if (!layoutValid(I, layouts[c], &errorReason)) {
            cerr << "layout invalid: " << errorReason << "\n";
            candidateValid[c] = 0;
            continue;
        }
        for (int b = 0; b < beamCount && candidateValid[c]; ++b) {
            schedules[c][b] = scheduleHeuristic(I, I.beams[b], layouts[c]);
            if (!schedules[c][b].feasible)
                candidateValid[c] = 0;
        }
    }

#ifdef USE_GUROBI
    // 2. MILP per (candidate, beam) in parallel. Each solve gets a FIXED time
    //    limit and a fixed seed, so the whole phase is deterministic (the result
    //    depends only on the run seed, not on wall-clock scheduling).
    if (useIP) {
        const int taskCount = candidateCount * beamCount;
        const double perTask = ipTime * 60.0 * threads / max(1, taskCount);
        progress("MILP: start");
        atomic<int> nextTask(0);
        vector<thread> workers;
        for (int t = 0; t < threads; ++t)
            workers.emplace_back([&]() {
                while (true) {
                    int task = nextTask++;                      // candidate-major: best layout first
                    if (task >= taskCount) break;
                    int c = task / beamCount, b = task % beamCount;
                    if (!candidateValid[c]) continue;

                    {
                        lock_guard<mutex> lk(io);
                        cout << "Set time limit: " << perTask << endl;
                    }
                    BeamSchedule ip = scheduleIP(I, I.beams[b], layouts[c], schedules[c][b], perTask, 1, 1, seed);
                    if (ip.feasible && ip.cycle < schedules[c][b].cycle) {
                        lock_guard<mutex> lk(io);
                        cerr << "  MILP improved candidate " << c << " beam " << b << ": "
                             << schedules[c][b].cycle << " -> " << ip.cycle << "\n";
                        schedules[c][b] = ip;                   // each task owns its own slot
                    }
                }
            });
        for (auto& w : workers)
            w.join();
        progress("MILP: done");
    }
#endif

    // 3. Validate and pick the best candidate.
    Layout bestLayout;
    vector<BeamSchedule> bestSchedules;
    Items bestItems;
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
            bestItems = results[order[c]].items;
        }
    }
    if (bestTotalTime == LLONG_MAX) {
        cerr << "no feasible solution found (some hole cannot be punched with any layout found)\n";
        return 2;
    }
    csvLog(bestTotalTime);   // record the value after the MILP phase

    // ---- Time filling: if the MILP phase ended (or was skipped) before the
    //      total budget was used up, spend the remaining time on extra
    //      heuristic layout search (anneal + polish), re-scheduling each round
    //      and keeping improvements. A small, fixed evaluation budget per round
    //      keeps the loop running until the wall-clock deadline is reached,
    //      regardless of how fast/slow the evaluations are on this instance.
    {
        const auto totalDeadline = startTime + chrono::milliseconds((long)(minutes * 60000));
        mt19937 extraRng(seed ^ 0x9e3779b9u);   // separate RNG stream for the extra search
        const long evalsPerRound = 200;
        while (chrono::steady_clock::now() < totalDeadline) {
            Eval e;
            Items improved = anneal(I, bestItems, evalsPerRound, extraRng, e);
            improved = polish(I, improved, evalsPerRound, e);

            // Re-schedule the improved layout heuristically and adopt if better.
            Layout L = toLayout(I, improved);
            if (!layoutValid(I, L, &errorReason)) break;
            ll total = 0;
            bool ok = true;
            vector<BeamSchedule> sched(beamCount);
            for (int b = 0; b < beamCount; ++b) {
                sched[b] = scheduleHeuristic(I, I.beams[b], L);
                if (!sched[b].feasible) {
                    ok = false;
                    break;
                }
                total += sched[b].cycle;
            }
            if (!ok) break;

            if (total < bestTotalTime) {
                bestTotalTime = total;
                bestLayout = L;
                bestSchedules = sched;
                bestItems = improved;
                csvLog(total);
                cerr << "  extra search improved to " << total << "\n";
            }
        }
        progress("extra search done");
    }

    // ---- Output (format of toy2_example-output.json; punch x/y are
    //      holder-CENTRED in the output).
    progress("validation + output");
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
