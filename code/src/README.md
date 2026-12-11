# Solver architecture

The solver has three stages:

## 1. Punch layout (holder configuration)

Two alternative generators produce the *initial* layout, then a local search
refines it:

- **Pattern pipeline** (`pattern.cpp`, `placement.cpp`): sweeps an imaginary
  holder over each beam to extract rigid hole patterns, merges them, packs
  them into the two holders (`placeClusters`), and repairs coverage.
- **Column generation** (`column_generation.cpp`, start 0, disable with
  `HPP_NO_CG=1`): generates dual-priced punch patterns with Gurobi.
  - Master problem: set cover over patterns, every hole must be covered,
    objective = total punches, artificial variables with a huge cost drive
    the dual prices.
  - Pricing problem (one MIP per holder): the reduced cost of a pattern,
    i.e. pick a set of hole positions that share one translation
    (one stroke), respect the holder bounds, the press travel and the
    inter-punch clearance.
  - The patterns are returned as clusters and packed by `placeClusters`.

Both layouts then go through the same local search (`anneal`, `polish`,
`refineDiameters` in `placement.cpp`), scored by the greedy scheduler
(`evaluateLayout`).

## 2. Scheduling (one beam, fixed layout)

- `scheduleHeuristic` (search objective): deadline-driven greedy plus the
  *balanced* scheduler. The balanced scheduler forces both presses to work at
  the two beam ends: strokes that PW can only make before the beam reaches
  PWX are given to PWX, and strokes that PWX can only make after the beam
  left PW are given to PW.
- `scheduleThorough` (final phase): a grid over the balanced scheduler's
  knobs (start/end limits and press balance), bounded by a deadline.
- `scheduleIP` (`ip_solver.cpp`): windowed exact MILP re-optimisation with
  Gurobi. Full stops (both presses stroking) cut the beam into independent
  windows; the first/last windows extend inward (`edgeInner`) so holes can
  move between PW and PWX across the idle parts of the beam.

The cycle time is `S_last + tau - S_first`; the beam feed and holder motion
before the first stroke are free, which is why both presses should stroke at
the first stop and the last stop of a beam.

## 3. Driver (`main.cpp`)

- Multi-start layout search in worker threads; start 0 is the CG-seeded one.
- Final phase: validate the layouts, run `scheduleThorough` per beam, refine
  with the windowed MILP, validate, write the JSON output.

## Files

| File | Role |
| --- | --- |
| `instance.h/.cpp` | problem data and JSON loading |
| `layout.h/.cpp` | punch layout, validity, hole reachability |
| `pattern.h/.cpp` | pattern extraction, dedup, merging |
| `placement.h/.cpp` | packing patterns into holders, local search |
| `schedule.h/.cpp` | greedy + balanced schedulers, timing, validation |
| `ip_solver.cpp` | windowed MILP re-optimisation (Gurobi) |
| `column_generation.h/.cpp` | column generation for punch patterns (Gurobi) |
| `main.cpp` | CLI, threads, deadlines, final scheduling, JSON output |

## Building

Requires Gurobi (set `GUROBI_HOME`) and CMake >= 3.28:

```text
cmake -S . -B build
cmake --build build -j
```

## Running

```text
./Soenen_Hole_Punching_Problem resources/instance0.json solutions/instance0.json <minutes> <seed>
```

Useful environment variables: `HPP_VERBOSE=1` (per-phase statistics),
`HPP_NO_CG=1` (disable the CG start), `HPP_NO_BALANCE=1` (disable the
balanced scheduler), `HPP_IP_EDGE_INNER` / `HPP_IP_EDGE_STOPS` /
`HPP_IP_EDGE_TIME` (IP window tuning).
