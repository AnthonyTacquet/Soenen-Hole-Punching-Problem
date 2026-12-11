// Press-configuration optimisation: punch layout (patterns + local search) and
// stroke sequencing (heuristic inside the search, MILP for the final answer).
//
// usage: hole_punching <instance.json> <out.json> <minutes> <seed>
#include <atomic>
#include <chrono>
#include <climits>
#include <algorithm>
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <mutex>
#include <unistd.h>
#include <thread>

#include <nlohmann/json.hpp>

#include "placement.h"

#ifdef USE_GUROBI
#include "column_generation.h"
#endif

using namespace std;
using json = nlohmann::json;

namespace {

// ---- memory watchdog: if this process grows beyond HPP_MAX_RSS_MB (default 3000) it reports the phase and exits,
// so that the OS never has to kill something else (CLion) instead.
atomic<const char*> g_phase("start");
long currentRssMB() {
    FILE* f = fopen("/proc/self/status", "r");
    if (!f) return -1;
    char line[256];
    long kb = -1;
    while (fgets(line, sizeof line, f))
        if (sscanf(line, "VmRSS: %ld kB", &kb) == 1) break;
    fclose(f);
    return kb < 0 ? -1 : kb / 1024;
}
void startWatchdog() {
    const char* e = getenv("HPP_MAX_RSS_MB");
    const long limit = e ? atol(e) : 3000;
    thread([limit]() {
        long peak = 0;
        while (true) {
            this_thread::sleep_for(chrono::milliseconds(100));
            long r = currentRssMB();
            if (r > peak) peak = r;
            if (r > limit) {
                fprintf(stderr, "\nMEMORY WATCHDOG: %ld MB > limit %ld MB in phase '%s' - exiting\n", r, limit, g_phase.load());
                fflush(stderr);
                _exit(3);
            }
            if (getenv("HPP_VERBOSE") && (peak == r) && r > 0 && r % 50 == 0)
                fprintf(stderr, "[rss] %ld MB (phase %s)\n", r, g_phase.load());
        }
    }).detach();
}

struct Result {
    Items items;
    Eval e;
};

// One start. `minutes` is a HARD budget for the whole start (every phase respects its deadline):
// patterns+merge <= 25%, annealing until 85%, polish until 100%.
Result runStart(const Instance& I, int id, unsigned seed, double minutes) {
    const auto T0 = chrono::steady_clock::now();
    const auto ms = [&](double frac) {
        return T0 + chrono::milliseconds((long)(minutes * 60000 * frac));
    };
    auto lap = [&](const char* what) {
        if (getenv("HPP_VERBOSE"))
            fprintf(stdout, "\t=> [start %d] %-8s t=%.1fs\n", id, what, chrono::duration<double>(chrono::steady_clock::now() - T0).count());
    };
    mt19937 rng(seed + 7919u * (unsigned)id);
    vector<Cluster> pool;
    Items items;
    // Start 0 seeds its layout with column-generated punch patterns (Gurobi);
    // the other starts use the pattern extraction pipeline. Both layouts go
    // through the same local search afterwards.
    bool cgStart = false;
#ifdef USE_GUROBI
    cgStart = (id == 0 && getenv("HPP_NO_CG") == nullptr);
#endif
    if (cgStart) {
        CGOptions cgo;
        cgo.timeLimitSeconds = max(10.0, minutes * 60.0 * 0.20);
        pool = generatePatternsCG(I, cgo);
        lap("cg");
        items = placeClusters(I, pool, 1, rng);        // clone patterns on both holders
        repairCoverage(I, items, rng);
        lap("place");
    } else {
        // 1. patterns from the beams (different anchoring per start), 2. merge into compact patterns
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
        items = placeClusters(I, pool, (id / 3) % 3, rng);
        repairCoverage(I, items, rng);
        lap("place");
    }
    Result r;
    r.items = anneal(I, items, ms(0.85), rng, r.e);
    lap("anneal");
    r.items = polish(I, r.items, ms(0.93), r.e);
    lap("polish");
    {
        const ll before = r.e.cycle;
        r.items = refineDiameters(I, r.items, ms(1.0), r.e);
        if (getenv("HPP_VERBOSE")) fprintf(stdout, "\t=> [start %d] diameter refinement %lld -> %lld\n", id, (long long)before, (long long)r.e.cycle);
        lap("refine");
    }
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
    if (argc < 5) {
        cerr << "usage: " << argv[0] << " <instance.json> <out.json> <minutes> <seed>\n";
        return 1;
    }
    const auto startTime = chrono::steady_clock::now();
    startWatchdog();
    string inPath = argv[1];
    string outPath = argv[2];
    double minutes = stod(argv[3]);      // TOTAL time budget (layout search + IP phase)
    unsigned seed = (unsigned) stoul(argv[4]);

    double ipTime = min(2.0, 0.2 * minutes);
    int threads = 4;
    bool useIP = true;
    int starts = threads; // 2 * threads;

    Instance I;
    try {
        I = loadInstance(inPath);
    } catch (exception& ex) {
        cerr << "error: " << ex.what() << "\n";
        return 1;
    }
    cout << "instance " << I.name << ": " << I.beams.size() << " beams, " << I.presses.size() << " presses\n";

    g_phase = "layout search";
    // ---- multi-start: patterns -> merge -> place -> local search (each start in a worker thread)
    // the IP phase (only when built with Gurobi) is reserved out of the total time
    double reserve = 0;
#ifdef USE_GUROBI
    if (useIP)
        reserve = ipTime;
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
                if (id >= starts)
                    break;
                results[id] = runStart(I, id, seed, perStart);
                lock_guard<mutex> lk(io);
                cout << "=> start " << id << ": cycle " << results[id].e.cycle << " (unreachable " << results[id].e.unreachable << "), " << results[id].items.size() << " punches\n";
            }
        });
    for (auto& th : pool) th.join();

    vector<int> order(starts);
    for (int i = 0; i < starts; ++i)
        order[i] = i;
    sort(order.begin(), order.end(), [&](int a, int b) { return results[a].e.cost() < results[b].e.cost(); });

    // ---- final scheduling of the best layouts (MILP when available)
    const int nCand = useIP ? min(starts, max(1, threads)) : 1;
    const int nBeams = (int)I.beams.size();
    vector<Layout> lay(nCand);
    vector<vector<BeamSchedule>> sched(nCand, vector<BeamSchedule>(nBeams));
    vector<char> ok(nCand, 1);
    string why;

    g_phase = "heuristic scheduling";
    // 1. layout check + heuristic schedule for every beam (cheap, sequential)
    for (int c = 0; c < nCand; ++c) {
        lay[c] = toLayout(I, results[order[c]].items);
        if (!layoutValid(I, lay[c], &why)) {
            cerr << "layout invalid: " << why << "\n";
            ok[c] = 0;
            continue;
        }
        for (int b = 0; b < nBeams && ok[c]; ++b) {
            sched[c][b] = scheduleHeuristic(I, I.beams[b], lay[c]);
            if (!sched[c][b].feasible)
                ok[c] = 0;
        }
    }

#ifdef USE_GUROBI
    // 2. MILP per (candidate, beam) in parallel
    g_phase = "IP (windows)";
    if (useIP) {
        const int nTasks = nCand * nBeams;
        const double perTask = ipTime * 60.0 * threads / max(1, nTasks);
        const auto ipDeadline = chrono::steady_clock::now() + chrono::milliseconds((long)(ipTime * 60000));
        atomic<int> next(0);
        vector<thread> workers;
        for (int t = 0; t < threads; ++t)
            workers.emplace_back([&]() {
                while (true) {
                    int task = next++;                      // candidate-major: best layout first
                    if (task >= nTasks)
                        break;
                    int c = task / nBeams, b = task % nBeams;
                    if (!ok[c])
                        continue;
                    double left = chrono::duration<double>(ipDeadline - chrono::steady_clock::now()).count();
                    double tl = min(perTask, left);
                    if (tl < 0.2) {
                        cerr << "IP budget used up, keep heuristic" << endl;
                        continue;                 // budget used up: keep heuristics
                    }
                    // 2a. thorough boundary-aware heuristic first: it positions the first
                    // and last stops so that BOTH presses stroke there (the cycle time
                    // starts at the first stroke, so the beam's initial feed is free).
                    auto thoroughDeadline = chrono::steady_clock::now()
                        + chrono::milliseconds((long)max(300.0, 0.35 * tl * 1000.0));
                    BeamSchedule warm = scheduleThorough(I, I.beams[b], lay[c], thoroughDeadline);
                    if (warm.feasible && warm.cycle < sched[c][b].cycle)
                        sched[c][b] = warm;
                    // 2b. the windowed MILP refines the warm start with the time that is left
                    left = chrono::duration<double>(ipDeadline - chrono::steady_clock::now()).count();
                    tl = min(perTask, left);
                    if (tl < 0.2) continue;
                    cout << "Timelimit for current IP is " << tl << " seconds" << endl;
                    IPOptions ipo;
                    ipo.totalTime = tl;            // seconds for this beam (windows share it)
                    ipo.threads = 1;               // parallelism is across (candidate, beam) tasks
                    // tuning without recompiling:  HPP_IP_WINDOW (stops per window), HPP_IP_EDGE_STOPS (max size of the first/last
                    // window), HPP_IP_EDGE_TIME (seconds for them), HPP_IP_EDGE_INNER (no cut within this many stops of the ends)
                    if (const char* e = getenv("HPP_IP_WINDOW")) ipo.windowStops = max(2, atoi(e));
                    if (const char* e = getenv("HPP_IP_EDGE_STOPS")) ipo.maxEdgeStops = max(1, atoi(e));
                    if (const char* e = getenv("HPP_IP_EDGE_TIME")) ipo.edgeTime = max(0.1, atof(e));
                    if (const char* e = getenv("HPP_IP_EDGE_INNER")) ipo.edgeInner = max(0, atoi(e));
                    BeamSchedule ip = scheduleIP(I, I.beams[b], lay[c], sched[c][b], ipo);
                    cerr << "IP cycle: " << ip.cycle << " Heuristic: " << sched[c][b].cycle << endl;
                    if (ip.feasible && ip.cycle < sched[c][b].cycle) {
                        lock_guard<mutex> lk(io);
                        cerr << "  MILP improved candidate " << c << " beam " << b << ": " << sched[c][b].cycle << " -> " << ip.cycle << "\n";
                        sched[c][b] = ip;                   // each task owns its own slot
                    }
                }
            });
        for (auto& w : workers)
            w.join();
    }
#endif

    g_phase = "validate/output";
    // 3. validate and pick the best candidate
    Layout bestLayout;
    vector<BeamSchedule> bestSched;
    ll bestTotal = LLONG_MAX;
    for (int c = 0; c < nCand; ++c) {
        if (!ok[c]) continue;
        ll total = 0;
        for (int b = 0; b < nBeams && ok[c]; ++b) {
            if (!validateSchedule(I, I.beams[b], lay[c], sched[c][b], &why)) {
                cerr << "invalid schedule: " << why << "\n";
                ok[c] = 0;
                break;
            }
            total += sched[c][b].cycle;
        }
        if (!ok[c])
            continue;
        cerr << "  candidate " << c << ": total cycle " << total << "\n";
        if (total < bestTotal) { bestTotal = total; bestLayout = lay[c]; bestSched = sched[c]; }
    }
    if (bestTotal == LLONG_MAX) {
        cerr << "no feasible solution found (some hole cannot be punched with any layout found)\n";
        return 2;
    }
    // ---- output (punch x/y are holder-CENTRED in the output)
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