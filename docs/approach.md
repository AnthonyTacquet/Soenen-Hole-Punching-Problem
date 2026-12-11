# Graph-colouring + set-cover / flow solver (`GraphColoringSolver`)

A second solver for the hole-punching problem, built around the two ideas from the
assignment: **graph colouring** and **network flow** (with a source and a sink).

## How the problem maps to these paradigms

A **stroke** is one press at one holder offset, punching a set of holes whose relative
positions match a set of punches up to a common translation (diameters equal, total force
<= T). The whole problem is:

1. choose a punch layout (diameters + positions on two holders, clearance `g`, holder
   `W x H`),
2. for each beam, partition its holes into strokes and order the stops.

Both parts are *partitioning problems*: part 1 partitions holes into co-punchable
"patterns", part 2 partitions holes into strokes.

## Layout design — graph colouring

* Two holes **conflict** if they cannot share a stroke (centre distance `< g`, or the
  two punches cannot both fit inside one holder).
* Colouring the **conflict graph** groups holes into colours; every colour class is a
  **clique of the compatibility graph**, i.e. a set of holes that one holder can punch in
  a single stroke. That clique *is* a punch pattern (its relative positions are the punch
  positions).
* Patterns are canonicalised (translation-invariant) and shared across beams; a greedy
  agglomerative merge overlays patterns to share coincident punches, and the merged
  patterns are placed on the two holders (balanced between PW and PWX).
* One punch per diameter per holder is always added first, which guarantees every hole is
  reachable (a single punch of diameter `d` reaches every `d`-hole via the holder y-offset
  and the beam feed).

## Scheduling — minimum set cover (= colouring the complement), solved exactly

* For a fixed layout, every feasible stroke (press, shift) is a candidate that covers a
  set of holes.
* **Minimum set cover / clique cover**: pick the fewest candidate strokes covering every
  hole exactly once. This is the complement of graph colouring and has a natural
  `source -> stroke -> hole -> sink` **min-cost-flow** shape. But the cost of a stroke is a
  *fixed charge* (1 per stroke used, however many holes it punches), which a linear flow
  cannot express — so it is solved exactly as a small integer program with **Gurobi**
  (`y_c` = stroke used, `x_{c,h}` = hole assigned to stroke), with a per-press balance
  constraint so both presses stay busy.
* The chosen strokes are merged into stops (PW + PWX stroke simultaneously), ordered by
  beam position, and timed with `computeTimes`.

## Scheduling refinement — Gurobi MILP

The existing windowed Gurobi MILP (`scheduleIP`) is reused to exactly re-optimise each
beam's schedule; it never returns a worse cycle time than the warm start. The final answer
for each beam is the best of {flow/set-cover, heuristic, Gurobi-refined}.

## Build & run

```sh
cmake --build cmake-build-debug --target GraphColoringSolver -j4
./cmake-build-debug/GraphColoringSolver resources/instance0.json out.json 1 42
```

Output uses the same JSON schema as the other solver (`instance`, `total_time`,
`press_configs`, `beams`).
