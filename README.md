# SyntraQ : AI-Driven Urban Traffic Simulation & Optimization Engine

[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus)](https://en.cppreference.com/w/cpp/20)
[![CMake + Ninja](https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-064F8C?logo=cmake)](CMakeLists.txt)
[![CI](https://img.shields.io/badge/CI-Windows%20%7C%20Ubuntu%20%7C%20ASan%2BUBSan-2ea44f?logo=githubactions)](.github/workflows/ci.yml)
[![ONNX Runtime](https://img.shields.io/badge/Inference-ONNX%20Runtime%20v1.31.0-005CED?logo=onnx)](CMakeLists.txt)
[![Tests](https://img.shields.io/badge/Tests-241%20C%2B%2B%20%2B%206%20Python-brightgreen)](tests/CMakeLists.txt)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)

**SyntraQ** is a deterministic **C++20** microscopic urban traffic simulation and optimization testbed combining physics-based car-following kinematics, rule-based and coordinated signal control, congestion-aware dynamic routing, emergency priority corridors, PyTorch/DQN machine learning pipelines, native **ONNX Runtime** C++ inference, and an interactive **Raylib 6.0 + Dear ImGui** inspection interface.

> **Research Scope:** SyntraQ is designed strictly for simulation research, benchmarking, and algorithm evaluation. It is **not** connected to real-world road hardware or traffic sensors and should not be treated as production field-deployment software.

| Interactive Simulation Interface (`1600×900`) | World-Space Visual Debugging Overlays |
| :---: | :---: |
| ![SyntraQ Layout](docs/layout_1600x900.png) | ![Visual Debugging Overlays](docs/ui_debug_overlays.png) |

---

## Key Capabilities

- **Deterministic Fixed-Timestep Engine ($\Delta t = 0.10\,\text{s}$):** Headless `syntraq_core` library sustains **3.4M–5.1M vehicle-updates/sec** (zero per-tick heap churn, $O(1)$ dense graph lookup, spatial lane-bucketing) with bit-identical seed reproducibility.
- **Four Traffic Signal Control Strategies:** Runtime-switchable `FixedTime`, queue-actuated `Adaptive` (gap-out + starvation ceiling), `Coordinated` corridor control (upstream green waves + downstream spillback gating), and `RLController` (Double DQN via ONNX Runtime with zero-crash heuristic fallback).
- **Routing & Emergency Priority Corridors:** `Dijkstra` and `A*` routers (plus lock-free multi-threaded `find_routes_parallel`), `StaticRouting` vs. `TrafficAwareRouting` (queuing delay + congestion + emergency detour penalties), and `120 m` emergency preemption achieving **0.0s** emergency wait times without network gridlock.
- **End-to-End ML & RL Pipeline:** Automated 26-feature dataset extractor with retroactive `+15s / +30s` ground-truth binding, leakage-free run-disjoint preprocessing, PyTorch `TrafficMLP` queue predictor (`R² = 0.892`, `20.3 KB`), `ctypes` C-ABI Gymnasium RL environment (`syntraq_env_capi`), and batched `[N, 12]` C++ ONNX evaluation (**0.47 µs/agent**).
- **Reproducible Experiment Framework & Profiling:** Factorial batch runner (`syntraq_run_reproducible_experiments`) with Student-$t$ 95% confidence intervals, Borda composite rankings, automated dark-themed Matplotlib dashboards, and an ASan + UBSan tested codebase.

---

## System Architecture

```mermaid
flowchart LR
    CLI["syntraq (CLI + Accumulator)"] --> CORE["syntraq_core (C++20 Headless Engine)"]
    CORE -->|Read-Only State| UI["syntraq_renderer (Raylib + Dear ImGui)"]
    UI -->|SimControlAction| CLI
    CORE -->|Batched Inference| ORT["ONNX Runtime C++ (v1.31.0)"]
    PY["Python ML / DQN Training"] -->|Opset 17 .onnx| ORT
    PY -->|ctypes| CAPI["syntraq_env_capi (C ABI)"] --> CORE
    EXP["syntraq_run_reproducible_experiments"] --> CORE
    EXP -->|CSV / JSON| AN["Python Analysis & 95% CI Plots"]
```

For full mathematical formulations, component specifications, data schemas, and engineering trade-offs across all 16 sections, read the **[Complete Technical Documentation](docs/technical_documentation.md)**.

---

## Quick Start

### 1. Build (Windows MSVC / Linux GCC-14)

```powershell
# Windows (Developer Command Prompt for VS 2022/2026)
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build --parallel
```

```bash
# Ubuntu / Linux (GCC-14)
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug \
  -DRAYLIB_SDK_DIR="/path/to/raylib_sdk" \
  -DCMAKE_C_COMPILER=gcc-14 -DCMAKE_CXX_COMPILER=g++-14
cmake --build build --parallel
```

> **Note:** On first configure without a local `external/onnxruntime` folder, CMake fetches prebuilt ONNX Runtime `v1.31.0` binaries automatically from NuGet alongside Dear ImGui and `rlImGui`.

### 2. Run Interactive UI or Headless CLI

```powershell
# Interactive GUI (default 4x3 grid)
.\build\bin\syntraq.exe

# Interactive Emergency Priority showcase with Coordinated Signals & Traffic-Aware Routing
.\build\bin\syntraq.exe --scenario emergency --controller coordinated --routing traffic-aware --debug-overlays

# Headless reproducible run exporting CSV telemetry
.\build\bin\syntraq.exe --headless --duration 120 --seed 42 --scenario high --controller adaptive --csv summary.csv
```

<details>
<summary><strong>Available CLI Flags (<code>syntraq.exe</code>)</strong></summary>

| Flag | Values / Description |
|---|---|
| `--headless`, `-h` | Run without Raylib/ImGui window initialization |
| `--duration`, `-d <sec>` | Simulation duration in seconds |
| `--seed <uint>` | Fixed RNG seed for deterministic vehicle spawning & routes |
| `--scenario`, `-s <name>` | `low`, `med`, `high`, `rush`, `emergency` |
| `--controller`, `-c <type>` | `fixed`, `adaptive`, `rl`, `coordinated` |
| `--routing <mode>` | `static`, `traffic-aware` |
| `--rl-model <path>` / `--no-model` | Custom `.onnx` policy path or safe heuristic fallback |
| `--emergency` / `--no-preemption` / `--no-rerouting` | Dispatch emergency unit or toggle preemption/detour layers |
| `--preemption-dist <m>` | Junction detection radius in metres (default `120.0`) |
| `--csv <path>` / `--csv-timeseries <path>` | Export summary run metrics or per-tick time series |
| `--training-data <path>` | Record 26-feature + lookahead ML dataset during headless runs |
| `--screenshot <path>` / `--debug-overlays` | Capture screenshot or enable technical world overlays on startup |

</details>

---

## Key Empirical Highlights

### Multi-Controller Benchmark (`4×3` Grid, 160 Runs, 95% CI)

| Rank | Controller | Composite Score | Avg Waiting Time (s) | Avg Travel Time (s) | Throughput (veh/h) | Congestion % |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| **1** | **Coordinated** | **1.77** | **`7.32 ± 0.32`** | `43.82 ± 1.22` | `1479.3 ± 278.1` | **`14.0%`** |
| **2** | **Adaptive** | `2.00` | `7.43 ± 0.40` | `43.72 ± 1.22` | **`1492.0 ± 277.8`** | `14.4%` |
| **3** | **FixedTime** | `2.48` | `7.78 ± 0.53` | `42.35 ± 1.39` | `1324.9 ± 243.5` | `15.7%` |
| **4** | **ReinforcementLearning** | `3.75` | `10.72 ± 1.00` | `44.01 ± 1.74` | `1265.7 ± 234.2` | `23.1%` |

- **Why single-junction RL (`#4` network-wide) vs. single-junction win?** On the isolated 4-way intersection under Medium traffic (`10` seeds), the Double DQN cuts wait time by **`-51.1%`** (`6.88 ± 0.86s` vs. `14.08 ± 3.58s`) with **$4.8\times$ lower variance**. On the `4×3` 12-intersection grid without inter-junction coordination features, `Coordinated` leads via green-wave progression and spillback gating.

### Subsystem Highlights
- **Traffic-Aware Routing:** Up to **`-47.6%` wait time** and **`+80.0%` trip completions** under congested corridors ([report](docs/routing_strategy_comparison.md)).
- **Emergency Priority Corridors:** Cuts emergency wait from `5.6s -> 0.0s` (**`-100%`**) and travel time by **`-30.5%`** with zero deadlocks ([report](docs/emergency_priority_comparison.md)).
- **PyTorch Queue Predictor (`TrafficMLP`):** **`R² = 0.892`**, **`RMSE = 2.56 veh`** (`+15s` queue horizon) in just **`20.3 KB`** ([report](docs/mlp_evaluation_report.md)).
- **Engine Performance Profiling (Release ARM64):** **`4.29×–7.77×`** faster end-to-end ticks (`13.33 µs/tick` on 4×3 Rush Hour), **`36.3×`** faster batched ONNX inference (`0.47 µs/agent`), and **`19.0×`** faster parallel 50×50 A* ([report](docs/performance_optimization_report.md)).

![Reproducible Controller Benchmark](docs/experiments/charts/controller_performance_dashboard.png)

---

## Testing & Quality Assurance

SyntraQ runs **241 C++ GoogleTest cases** (across 22 targets) and **6 Python unit tests**, compiled cleanly with warnings treated as errors (`/W4 /WX` on MSVC, `-Wall -Wextra -Wpedantic -Werror` on GCC-14) plus **ASan + UBSan** CI pipelines:

```powershell
# Full C++ test suite
ctest --test-dir build --output-on-failure

# Python Gymnasium & C-ABI verification
python -m unittest tests/test_traffic_signal_env.py
```

---

## Documentation Map

| Document | Contents |
|---|---|
| **[Technical Documentation](docs/technical_documentation.md)** | Full 16-section specification (architecture, physics, graph, signals, routing, metrics, ML/RL, ONNX, benchmarks, reproducibility, limitations) |
| **[Experiment Analysis Report](docs/analysis/experiment_analysis_report.md)** | Multi-controller & routing 160-run statistical comparison (`95% CI`) |
| **[Performance Optimization Report](docs/analysis/performance_optimization_report.md)** | Before/after profiling, memory RSS, batching & AoS vs. SoA ECS evaluation |
| **[ML Data & Features Spec](docs/analysis/data_generation_and_features.md)** | 26-feature schema, `+15s / +30s` FIFO binding, leakage-free splitting |
| **[PyTorch MLP Report](docs/analysis/mlp_evaluation_report.md)** | Classical vs. Neural predictor trade-offs and diagnostic charts |
| **[RL Environment Design](docs/analysis/rl_environment_design.md)** | Single-intersection 12D MDP, safety bounds & C-ABI architecture |
| **[RL Controller Evaluation](docs/analysis/rl_controller_evaluation.md)** | 10-seed Double DQN benchmark and ONNX parity verification |
| **[Adaptive](docs/analysis/adaptive_controller_benchmark.md) / [Coordinated](docs/analysis/network_coordination_comparison.md) / [Routing](docs/analysis/routing_strategy_comparison.md) / [Emergency](docs/analysis/emergency_priority_comparison.md)** | Subsystem-specific comparative studies & dashboards |

---

## Known Limitations

- **No Real-World Hardware / Sensor Bindings:** Research simulator only — no physical signal controller interfaces, live sensor ingestion, or safety-critical certification.
- **JSON Config Parser Stub:** [`Config::from_file`](src/core/config.cpp) currently falls back to default values and prints a notice; customize runs through CLI arguments or `ExperimentConfig`.
- **Single-Intersection RL Scope:** `models/traffic_signal_dqn.onnx` was trained on a single isolated junction under Medium traffic and does not encode neighbor coordination for multi-intersection grids.
- **Microscopic Simplifications:** 1D longitudinal link dynamics without regular-vehicle mid-link lane changing, pedestrian/transit agents, protected left-turn phases, or external OSM/SUMO map imports.

---

## License

This project is licensed under the **GNU General Public License v3.0** — see [LICENSE](LICENSE).
