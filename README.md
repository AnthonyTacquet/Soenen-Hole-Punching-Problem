# Soenen Hole Punching Problem

A C++14 solver for the **hole punching problem**: given a set of beams with
holes, two punch presses (each with a punch holder), and timing/force
constraints, choose

1. **which punches sit where on each holder** (the *layout*), and
2. **in which order the presses stroke** (the *schedule*),

so that the total time over all beams is minimised.

The layout is found with heuristics (pattern extraction & merging, bin
packing, simulated annealing, deterministic polishing); the exact stroke
sequencing for a fixed layout is solved with a **Gurobi MILP**.

---

## Requirements

| Dependency | Version | Notes |
|---|---|---|
| CMake | ≥ 3.28 | |
| C++ compiler | C++14 | GCC/Clang (Linux, macOS), MSVC (Windows) |
| [Gurobi Optimizer](https://www.gurobi.com/) | 12–14 | with C++ API + a valid license |
| [nlohmann/json](https://github.com/nlohmann/json) | 3.11.3 | fetched automatically by CMake |

The JSON header is downloaded automatically on the first configure, so the
first build needs internet access. Gurobi must be installed separately.

---

## 1. Install Gurobi and set up a license

Download and install Gurobi (with the C++ API). Typical install locations:

| OS | Path |
|---|---|
| Linux | `/opt/gurobi1400/linux64` |
| macOS | `/Library/gurobi1400/macos_universal2` |
| Windows | `C:\gurobi1400\win64` |

Place your `gurobi.lic` in the install directory (or set the
`GRB_LICENSE_FILE` environment variable to its location).

The build system locates Gurobi through the `GUROBI_HOME` (or `GUROBI_DIR`)
variable/environment variable. You can pass it to CMake explicitly, e.g.
`-DGUROBI_HOME=/opt/gurobi1400/linux64`.

---

## 2. Build

The build is identical on all three platforms (plain CMake). Only the Gurobi
path and the compiler differ.

### Linux

```bash
# from the project root
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DGUROBI_HOME=/opt/gurobi1400/linux64
cmake --build build -j
```

### macOS

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DGUROBI_HOME=/Library/gurobi1400/macos_universal2
cmake --build build -j
```

### Windows (Visual Studio / MSVC)

```powershell
# from the project root (Developer PowerShell or "x64 Native Tools" prompt)
cmake -S . -B build -DGUROBI_HOME="C:\gurobi1400\win64"
cmake --build build --config Release
```

> On Windows the executable is placed in `build\Release\Soenen_Hole_Punching_Problem.exe`.
> Make sure the Gurobi `bin` directory is on your `PATH` (or copy the Gurobi
> DLLs next to the executable) so it can find `gurobi140.dll` at runtime.

**Notes**

- The executable is named `Soenen_Hole_Punching_Problem`.
- On Linux/macOS the release flags add `-O3 -march=native` (safe here because
  the binary is built and run on the same machine). On MSVC this is skipped.
- If `GUROBI_HOME` is already set in your environment you can omit the
  `-DGUROBI_HOME=...` argument.

---

## 3. Run

```bash
./build/Soenen_Hole_Punching_Problem <instance.json> <out.json> <minutes> <seed>
```

Example:

```bash
./build/Soenen_Hole_Punching_Problem resources/instance0.json solutions/out.json 5 123
```

| Argument | Meaning |
|---|---|
| `instance.json` | problem instance (see `resources/`) |
| `out.json` | where the solution is written |
| `minutes` | total budget (layout search + MILP), in minutes |
| `seed` | random seed (deterministic reproduction) |

Try it quickly on the tiny toy instances:

```bash
./build/Soenen_Hole_Punching_Problem resources/toy2.json solutions/toy2.json 1 42
```

---

## 4. Environment variables

| Variable | Default | Meaning |
|---|---|---|
| `HPP_THREADS` | 4 | number of worker threads (also the number of independent restarts) |
| `HPP_IP_FRACTION` | 0.6 | fraction of the budget reserved for the MILP phase (clamped to 0.05–0.8) |
| `HPP_IP_CANDIDATES` | 1 | how many best heuristic layouts get re-sequenced with the MILP |
| `HPP_VERBOSE` | unset | set to `1` for per-phase timing |
| `HPP_TRACE` | unset | set to `1` for anneal/scheduler instrumentation |

Example:

```bash
HPP_THREADS=8 HPP_IP_FRACTION=0.5 ./build/Soenen_Hole_Punching_Problem resources/instance0.json out.json 10 123
```

---

## 5. Output

The solver writes a JSON file with the punch configuration and the stroke
schedule for every beam:

```json
{
  "instance": "toy2",
  "total_time": 73019,
  "press_configs": [
    { "press_name": "PW",  "punches": [ { "diameter": 10, "x": -12, "y": 0 } ] }
  ],
  "beams": [
    {
      "beam_time": 39122,
      "strokes": [
        { "start_time": 0, "press": "PW", "beam_x": 0,
          "holder_position": { "x": 0, "y": 0 },
          "hits": [ { "hole_id": 0, "punch_id": 0 } ] }
      ]
    }
  ]
}
```

Punch `x` coordinates are holder-centred (`x - W/2`); simultaneous strokes of
both presses share `start_time` and `beam_x`.

---

## 6. Project structure

```
.
├── CMakeLists.txt            build script
├── FindGUROBI.cmake          CMake module to locate Gurobi
├── code/src/
│   ├── main.cpp              entry point: threading, time budget, output
│   ├── model/                data model + geometry (instance, layout)
│   ├── pattern/              pattern extraction & merging
│   ├── placement/            bin packing + anneal/polish local search
│   └── schedule/             greedy scheduler + Gurobi MILP
├── resources/                problem instances (instance0–4, toy1, toy2)
├── solutions/                example outputs
├── report/                   main.tex (write-up) and ip_model.tex (MILP model)
├── docs/                     code-documentation.html
└── tools/                    validator/ and visualize/ helpers
```

---

## 7. Further documentation

- **How the code works** — see `docs/code-documentation.html` (open in a browser).
- **The MILP model** — see `report/ip_model.tex` (compile with `pdflatex report/ip_model.tex`).
