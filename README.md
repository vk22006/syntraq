# SyntraQ — AI-Driven Urban Traffic Simulation & Optimization Engine

[![Version](https://img.shields.io/badge/Release-v1.0.0-0969da)](CMakeLists.txt)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus)](https://en.cppreference.com/w/cpp/20)
[![Build](https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-064F8C?logo=cmake)](CMakeLists.txt)
[![CI](https://img.shields.io/badge/CI-Linux%20%7C%20Win%20x64%2Fx86%2FARM64%20%7C%20macOS-2ea44f?logo=githubactions)](.github/workflows/ci.yml)
[![Sanitizers](https://img.shields.io/badge/Sanitizers-ASan%20%2B%20UBSan-success)](.github/workflows/ci.yml)
[![Tests](https://img.shields.io/badge/Tests-241%20C%2B%2B%20%2B%206%20Python-brightgreen)](tests/CMakeLists.txt)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](LICENSE)

> **[Live Demo](#-live-demo)** · **[Technical Documentation](docs/technical_documentation.md)** · **[Installation](#-installation)** · **[Benchmarks](#-benchmark-results)** · **[Experiments](#-experiment-results)** · **[Roadmap](#-roadmap)**

**What SyntraQ Is:** A deterministic, headless-capable **C++20** urban traffic simulation and optimization engine with **Raylib 6.0 + Dear ImGui** real-time visualization, **PyTorch** ML/RL training pipelines, and native **ONNX Runtime** C++ inference.

**Why It Is Interesting:** Real urban corridors involve tightly coupled feedback loops—signal phase switches cause platoon shockwaves, queue spillbacks block upstream junctions, static GPS routes pile vehicles into bottlenecks, and emergency vehicles stall at red lights. SyntraQ unifies classical traffic engineering (`FixedTime`, queue-actuated `Adaptive`, coordinated green waves), Double DQN reinforcement learning, dynamic traffic-aware routing, and emergency priority corridors inside one reproducible multi-seed testbed executing at millions of vehicle-updates per second.

**Technologies Used:** `C++20` · `CMake + Ninja` · `Raylib 6.0` · `Dear ImGui` · `PyTorch` · `Gymnasium (ctypes C ABI)` · `ONNX Runtime (C++ API)` · `GoogleTest` · `Pandas / SciPy / Matplotlib` · `GitHub Actions (ASan + UBSan)`

**Key Measurable Results:**
- **Engine Speed:** **`5.13M vehicles/s`** (`13.33 µs/tick` on 4×3 Rush Hour; **`4.29×–7.77×`** faster after profiling) and **`0.47 µs/agent`** batched `[N, 12]` ONNX RL inference (**`36.3×`** speedup).
- **Signal Optimization:** **Coordinated control** ranks **#1** across 160 multi-seed network runs (**`-34.3%`** Rush Hour wait time vs. Fixed-Time); **Double DQN** cuts waiting time **`-51.1%`** with **`4.8×` lower variance** on isolated 4-way intersections.
- **Routing & Emergency Priority:** **Traffic-Aware Routing** reduces waiting time up to **`-47.6%`** (`+80.0%` trip completions); **Emergency Priority** achieves **`0.0s`** emergency wait (**`-100%`**) and **`-30.5%`** faster response without gridlock.
- **Traffic Forecasting:** Compact **`20.3 KB`** `TrafficMLP` achieves **`Test R² = 0.8919`** (`RMSE = 2.56 veh`) predicting `+15s` future queues.

**Run It in 3 Commands:**
```powershell
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build --parallel
.\build\bin\syntraq.exe --scenario emergency --controller coordinated --routing traffic-aware
```

---

## Live Demo

Real-time capture of `syntraq.exe` running the **Emergency Priority + Coordinated Signal + Traffic-Aware Routing** scenario (`1600×900` UI downscaled for README playback):

![SyntraQ Live Simulation Demo](docs/syntraq_demo.gif)

| Standard UI Layout (`1600×900`) | World-Space Visual Debugging Overlays |
| :---: | :---: |
| ![Interactive Layout](docs/layout_1600x900.png) | ![Visual Debugging Overlays](docs/ui_debug_overlays.png) |

---

## Feature Overview

- **Deterministic Fixed-Timestep Simulation ($\Delta t = 0.10\,\text{s}$):** Headless `syntraq_core` library decouples physics from rendering; fixed `std::mt19937` seeds yield bit-identical trajectories across interactive playback, CLI sweeps, and regression tests.
- **Collision-Free Microscopic Kinematics:** Compact `96-byte` `Vehicle` model incorporating car-following safe velocity braking, geometric turn deceleration, red stop-line obedience, and $O(1)$ spatial lane-bucket junction clearance checks.
- **Four Runtime-Switchable Signal Controllers:**
  - `FixedTimeController`: Cyclic green/yellow/all-red baseline schedules.
  - `AdaptiveController`: Rule-based queue extension, early gap-out (`ShortenPhase`), and `20 s` opposing starvation protection.
  - `CoordinatedController` + `NetworkCoordinationManager`: Upstream platoon green-wave extension (`ETA <= 6.0s`) and downstream spillback gating (`Q >= 5` or occupancy `>= 60%`).
  - `RLController`: Native ONNX Double DQN evaluation (`12D -> [Maintain, Switch]`) with zero-crash deterministic heuristic fallback (`--no-model`).
- **Dynamic Routing & Emergency Corridors:** `Dijkstra` and `A*` pathfinding (plus multi-threaded `find_routes_parallel`), topology-versioned caches, `TrafficAwareRoadCost` (distance + congestion + queuing delay), `120 m` emergency preemption, dynamic corridor detouring (`+500` penalty), and emergency multi-lane selection.
- **ML Data, PyTorch Training & Native ONNX Runtime:** 26-feature telemetry pipeline with retroactive `+15s / +30s` FIFO ground-truth binding, leakage-free run-disjoint splitting, PyTorch `TrafficMLP` + Double DQN training, Opset 17 ONNX export, and PIMPL C++ inference wrappers (`TrafficPredictor`, `RLPolicyInference`).
- **Reproducible Experiment & Profiling Harnesses:** Multi-threaded `ExperimentRunner` outputting per-run CSV/JSON and Student-$t$ 95% confidence intervals alongside Release-mode performance microbenchmarks (`syntraq_bench_performance`).

---

## Architecture Diagram

```mermaid
flowchart TB
    subgraph APP["Application & Visualization Layer"]
        CLI["syntraq (CLI + Accumulator Loop)"]
        UI["syntraq_renderer (Raylib 6.0 + Dear ImGui)"]
        CLI -->|Read-Only SimState| UI
        UI -->|SimControlAction| CLI
    end

    subgraph CORE["syntraq_core (Headless C++20 Simulation Library)"]
        SIM["Simulation::tick()"]
        GRAPH["RoadNetwork (Directed Graph + O(1) Caches)"]
        MOV["VehicleMovementSystem (Spatial Lane Buckets)"]
        SIG["Signals (Fixed / Adaptive / RL / Coordinated)"]
        RTE["Routing (Dijkstra / A* / Static / TrafficAware)"]
        EMG["EmergencyPriorityManager"]
        MET["TrafficMetricsCollector & DataCollector"]
        EXP["ExperimentRunner & Batch Grid"]

        SIM --> GRAPH
        SIM --> MOV
        SIM --> SIG
        SIM --> RTE
        SIM --> EMG
        SIM --> MET
        EXP --> SIM
    end

    subgraph AI["Native AI & Offline Python Ecosystem"]
        ORT["ONNX Runtime C++ API (PIMPL Sessions)"]
        CAPI["syntraq_env_capi (Zero-Copy C ABI)"]
        PY["Python Pipeline (PyTorch MLP, Double DQN, SciPy Analysis)"]

        SIG -->|Batched [N, 12] Tensor| ORT
        MET -->|26-Feature CSV| PY
        PY -->|Opset 17 .onnx| ORT
        PY <-->|ctypes| CAPI <--> CORE
    end

    CLI --> SIM
```

Complete component internals, kinematic equations, MDP specifications, and data schemas live in **[docs/technical_documentation.md](docs/technical_documentation.md)**.

---

## Installation

### Option A: Prebuilt Release Binaries (Recommended for End Users)
Automated GitHub Actions **Draft Releases** are generated on every version tag (`v*.*.*`) via [`.github/workflows/release.yml`](.github/workflows/release.yml) for:
- **Windows:** `x64`, `x86`, and `ARM64` (`.zip` archives containing executables, DLLs, `assets/`, `models/`, `configs/`)
- **Linux:** `x64` (`.tar.gz` archive with `libonnxruntime.so`)
- **macOS:** Apple Silicon / Universal (`.tar.gz` archive with `.dylib` runtimes)

Download the archive for your platform from the repository's **Releases** page, extract it, and run `./syntraq` (or `syntraq.exe`).

### Option B: Build from Source

#### Prerequisites
- **Compiler:** MSVC (VS 2022/2026), GCC 14+, or AppleClang (C++20 required)
- **Tools:** CMake $\ge 3.25$, Ninja, Git
- **Optional Python ($\ge 3.10$):** `numpy`, `pandas`, `scipy`, `matplotlib`, `scikit-learn`, `torch`, `onnx`, `onnxruntime`, `gymnasium`
- *Dependencies (`Dear ImGui v1.92.1`, `rlImGui`, `GoogleTest v1.16.0`, and `ONNX Runtime` via NuGet / `Raylib 6.0` fallback) resolve automatically if not pre-installed locally.*

#### Windows (Developer Command Prompt — x64, x86, or ARM64)
```powershell
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
.\build\bin\syntraq.exe
```

#### Linux (Ubuntu / GCC-14)
```bash
sudo apt-get install -y ninja-build unzip gcc-14 g++-14 \
  libgl1-mesa-dev libglu1-mesa-dev libx11-dev libxrandr-dev \
  libxinerama-dev libxcursor-dev libxi-dev libxext-dev libasound2-dev

cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DRAYLIB_SDK_DIR="/path/to/raylib_sdk" \
  -DCMAKE_C_COMPILER=gcc-14 -DCMAKE_CXX_COMPILER=g++-14
cmake --build build --parallel
./build/bin/syntraq
```

#### macOS
```bash
brew install ninja
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DRAYLIB_SDK_DIR="/path/to/raylib_sdk"
cmake --build build --parallel
./build/bin/syntraq
```

<details>
<summary><strong>CLI Flags Reference (<code>syntraq</code>)</strong></summary>

| Flag | Description |
|---|---|
| `--headless`, `-h` | Run without creating a GUI window (for benchmarks & batch sweeps) |
| `--duration`, `-d <sec>` | Target simulated duration in seconds |
| `--seed <uint>` | Fixed RNG seed for reproducible spawns and routing |
| `--scenario`, `-s <preset>` | `low`, `med`, `high`, `rush`, `emergency` |
| `--controller`, `-c <type>` | `fixed`, `adaptive`, `rl`, `coordinated` |
| `--routing <mode>` | `static`, `traffic-aware` |
| `--rl-model <path>` / `--no-model` | Custom `.onnx` DQN path or heuristic fallback mode |
| `--emergency` / `--no-preemption` / `--no-rerouting` | Dispatch emergency vehicle or toggle preemption / detour layers |
| `--preemption-dist <m>` | Detection distance upstream of intersections (default: `120.0`) |
| `--csv <path>` / `--csv-timeseries <path>` | Export run summary or per-tick chronological metrics CSV |
| `--training-data <path>` | Export 26-feature + retroactive `+15s / +30s` training CSV |
| `--screenshot <path>` / `--debug-overlays` | Save PNG snapshot or enable routes/queues/phase/ID overlays on startup |
| `--capture-frames <dir> <count>` | Capture sequential PNG frames from a live render run |

</details>

---

## Experiment Results

Controlled parametric sweeps across **160 runs** (`4 controllers × 4 scenarios × 2 routing strategies × 5 seeds`, `120 s` each) on the default 12-intersection `4×3` grid ([full analysis](docs/experiments/experiment_analysis_report.md)):

| Rank | Controller | Composite Score | Avg Waiting Time (s) | Avg Travel Time (s) | Throughput (veh/h) | Congestion % |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| **1** | **Coordinated** | **1.77** | **`7.32 ± 0.32`** | `43.82 ± 1.22` | `1479.3 ± 278.1` | **`14.0%`** |
| **2** | **Adaptive** | `2.00` | `7.43 ± 0.40` | `43.72 ± 1.22` | **`1492.0 ± 277.8`** | `14.4%` |
| **3** | **FixedTime** | `2.48` | `7.78 ± 0.53` | `42.35 ± 1.39` | `1324.9 ± 243.5` | `15.7%` |
| **4** | **ReinforcementLearning** | `3.75` | `10.72 ± 1.00` | `44.01 ± 1.74` | `1265.7 ± 234.2` | `23.1%` |

### Domain-Specific Subsystem Evaluations

| Experiment | Scope | Key Outcome | Report |
|---|---|---|---|
| **Single-Intersection DQN RL** | Isolated 4-way junction, Medium, 10 seeds | Wait time **`-51.1%`** (`6.88s` vs `14.08s`), **`4.8×`** lower variance | [RL Evaluation](docs/analysis/rl_controller_evaluation.md) |
| **Traffic-Aware vs. Static Routing** | Congested corridors across Med/High/Rush | Up to **`-47.6%`** wait time, **`+80.0%`** completed trips | [Routing Comparison](docs/analysis/routing_strategy_comparison.md) |
| **Network Coordination Corridor** | 3-intersection arterial under Rush Hour | **`-34.3%`** waiting time, **`-14.6%`** travel time vs. Fixed-Time | [Coordination Report](docs/analysis/network_coordination_comparison.md) |
| **Emergency Priority Corridor** | Emergency preemption + detour rerouting | **`0.0s`** emergency wait (**`-100%`**), **`-30.5%`** travel time, zero deadlock | [Emergency Report](docs/analysis/emergency_priority_comparison.md) |
| **Queue Prediction (`TrafficMLP`)** | +15s lookahead, run-disjoint split | **`Test R² = 0.8919`**, `RMSE = 2.56 veh`, `20.3 KB` ONNX footprint | [MLP Report](docs/analysis/mlp_evaluation_report.md) |

![Controller Benchmark Dashboard](docs/experiments/charts/controller_performance_dashboard.png)

---

## Benchmark Results

Profiled under **Release (`MSVC ARM64 /O2 /Ob2 /DNDEBUG`)** via `syntraq_bench_performance` ([full profiling report](docs/analysis/performance_optimization_report.md)):

| Workload / Subsystem | Before | After | Speedup |
|---| :---: | :---: | :---: |
| **W1: 4×3 Rush Hour (Mean Tick / Throughput)** | `74.29 µs` (`0.92M veh/s`) | **`13.33 µs` (`5.13M veh/s`)** | **5.57×** |
| **W2: 10×10 Grid, 500v (Mean / p95 Tick)** | `956.82 µs` / `1,958.36 µs` | **`123.17 µs` / `134.67 µs`** | **7.77× / 14.54×** |
| **W3: 12×12 Stress, 1200v (Mean Tick / RSS)** | `1,304.40 µs` / `13.9 MB` | **`303.73 µs` / `11.4 MB`** | **4.29×** (`-2.5 MB`) |
| **W4: 6×6 Multi-RL ONNX, 300v (Mean / p95)** | `439.29 µs` / `1,357.31 µs` | **`67.66 µs` / `123.08 µs`** | **6.49× / 11.03×** |
| **A* 50×50 Grid (Sequential / Parallel MT)** | `618.24 µs` | **`41.44 µs` / `32.52 µs`** | **14.92× / 19.01×** |
| **StaticRouting 25×25 (Cached O-D Hit)** | `94.41 µs` | **`0.61 µs`** | **154.16×** |
| **ONNX Batch-36 RL Inference (`predictBatchFlat`)** | `617.89 µs` (`17.16 µs/agent`) | **`17.01 µs` (`0.47 µs/agent`)** | **36.32×** |

![Before vs After Optimization Dashboard](docs/analysis/charts/performance_optimization_benchmark.png)

---

## Reproducibility Instructions

All tests, datasets, neural models, multi-seed sweeps, and profiler benchmarks are fully scripted and deterministic:

```bash
# 1. Run full test suite (241 C++ GoogleTest cases + 6 Python unittest cases)
ctest --test-dir build --output-on-failure
python -m unittest tests/test_traffic_signal_env.py

# 2. Reproduce the 160-run multi-controller & routing statistical sweep
./build/bin/syntraq_run_reproducible_experiments \
  --parallel --duration 120 \
  --seeds 42,101,202,303,404 \
  --scenarios low,medium,high,rush \
  --controllers fixed,adaptive,rl,coordinated \
  --routing static,traffic_aware \
  --out-dir data/experiments/reproducible

python scripts/analyze_experiments.py \
  --input data/experiments/reproducible/experiment_runs.csv \
  --summary data/experiments/reproducible/experiment_summary.csv \
  --json data/experiments/reproducible/experiment_results.json \
  --output-dir docs/experiments \
  --charts-dir docs/experiments/charts

# 3. Reproduce ML queue-prediction dataset, training, and ONNX export
./build/bin/syntraq_generate_dataset --runs 5 --duration 120 --interval 1.0 --output data/dataset/raw_traffic_data.csv
python scripts/preprocess_dataset.py --input data/dataset/raw_traffic_data.csv --output-dir data/dataset/processed
python scripts/train_pytorch_mlp.py --epochs 120 --batch-size 32 --lr 0.003
python scripts/export_onnx_model.py

# 4. Reproduce RL DQN training, ONNX export, and Release performance profiling
python scripts/train_rl_agent.py --episodes 50 --duration 180.0 --scenario Medium
python scripts/export_rl_onnx.py
./build-rel/bin/syntraq_bench_performance --label after --csv data/perf_after.csv
python scripts/analyze_performance.py
```

### Continuous Integration Matrix
GitHub Actions ([`.github/workflows/ci.yml`](.github/workflows/ci.yml)) builds and runs the complete test suite across **Linux (GCC-14)**, **Linux ASan + UBSan**, **Windows x64 (MSVC)**, **Windows x86 (MSVC)**, **Windows ARM64 (MSVC)**, and **macOS (AppleClang)**. Tag pushes (`v*.*.*`) automatically trigger [`.github/workflows/release.yml`](.github/workflows/release.yml) to build Release binaries across all platforms and draft GitHub release notes with packaged executables attached.

---

## Limitations

SyntraQ is strictly a simulation and research platform—it has **no real-world field hardware interfaces** and should **not** be deployed to physical traffic signal infrastructure. Specific engineering and modeling boundaries:

- **Single-Intersection RL Scope:** `models/traffic_signal_dqn.onnx` was trained on an isolated 4-way intersection under Medium demand and lacks multi-agent coordination state; unadapted deployment across all 12 intersections of a `4×3` grid ranks below `Coordinated` and `Adaptive` control.
- **JSON Config Stub:** [`Config::from_file`](src/core/config.cpp) currently falls back to default `Config{}` parameters and emits a diagnostic message; configure custom runs via CLI flags or `ExperimentConfig`.
- **Simplified Microscopic Physics:** Regular vehicles advance strictly in 1D along their assigned lane without mid-link lane-changing/overtaking (only emergency units pick clearer lanes upon junction entry); pedestrians, transit stops, and protected left-turn arrow phases are not modeled.
- **Synthetic Grid Topologies:** Built-in road networks are orthogonal synthetic grids without live OpenStreetMap (OSM) or SUMO `.net.xml` map importers.
- **Analytical Default Delay in Routing:** While `TrafficPredictor` (+15s ONNX queue MLP) works in C++ and `TrafficAwareRoadCost` accepts arbitrary `DelayProvider` callbacks, `TrafficAwareRouting` defaults to analytical queuing delay ($T = Q \cdot 2.0\,\text{s} / N_{\text{lanes}}$).

---

## Roadmap

- **Multi-Agent RL (MARL) & Graph Neural Coordination:** Shared-neighbor observations / attention-based MARL policies trained directly on multi-intersection grids across variable demand regimes.
- **Map & Demand Importers:** OpenStreetMap (`.osm`) and SUMO network parsers alongside time-varying empirical Origin-Destination demand matrices.
- **Full JSON Configuration Serialization:** Complete `Config::from_file()` / `ExperimentBatch` JSON loader for declarative scenario manifests.
- **Live Predictor-in-the-Loop Routing:** Optional throttled `TrafficPredictor` ONNX `DelayProvider` integration inside `TrafficAwareRouting`.
- **Richer Microscopic & Multi-Modal Dynamics:** Regular-vehicle discretionary lane changing, protected left-turn phases, and pedestrian/transit priority classes.

---

## Documentation Index

| Document | Scope |
|---|---|
| **[Complete Technical Documentation](docs/technical_documentation.md)** | Full 16-section specification (architecture, physics, signals, routing, ML/RL, ONNX, benchmarks, reproducibility, limitations) |
| **[Experiment Analysis Report](docs/experiments/experiment_analysis_report.md)** | Multi-controller & routing 160-run statistical comparison (`95% CI`) |
| **[Performance Optimization Report](docs/analysis/performance_optimization_report.md)** | Before/after profiling, memory RSS, batching & AoS vs. SoA ECS study |
| **[Data Generation & Features Spec](docs/analysis/data_generation_and_features.md)** | 26-feature schema, `+15s / +30s` FIFO binding, leakage-free splitting |
| **[PyTorch MLP Report](docs/analysis/mlp_evaluation_report.md)** | Classical vs. Neural predictor evaluation |
| **[RL Environment & Controller Reports](docs/analysis/rl_controller_evaluation.md)** | Single-intersection 12D MDP, Double DQN training, ONNX parity |
| **[Subsystem Reports](docs/analysis/adaptive_controller_benchmark.md)** | [Adaptive](docs/analysis/adaptive_controller_benchmark.md) · [Coordinated](docs/analysis/network_coordination_comparison.md) · [Routing](docs/analysis/routing_strategy_comparison.md) · [Emergency](docs/analysis/emergency_priority_comparison.md) |

---

## License

Released under the **GNU General Public License v3.0** — see [LICENSE](LICENSE) for full terms.
