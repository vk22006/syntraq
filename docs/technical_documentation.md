# SyntraQ Technical Documentation

Complete architectural, mathematical, machine learning, and benchmarking reference for **SyntraQ** — a cross-platform C++20 urban traffic simulation and optimization engine with Raylib + Dear ImGui visualization, Python/PyTorch training pipelines, and native ONNX Runtime inference.

> **Research Scope Notice:** SyntraQ is a self-contained discrete-time traffic simulation and algorithmic benchmarking platform intended strictly for research, algorithm prototyping, and educational evaluation. It does **not** interface with physical road hardware, live traffic sensors, or real-world traffic management systems (see [Section 16: Known Limitations & Scope Boundaries](#16-known-limitations--scope-boundaries)).

---

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [Architecture](#2-architecture)
3. [Simulation Model](#3-simulation-model)
4. [Road Graph](#4-road-graph)
5. [Vehicle Model](#5-vehicle-model)
6. [Traffic Signal Model](#6-traffic-signal-model)
7. [Routing](#7-routing)
8. [Metrics](#8-metrics)
9. [Dataset Generation](#9-dataset-generation)
10. [ML Model](#10-ml-model)
11. [RL Formulation](#11-rl-formulation)
12. [ONNX Deployment](#12-onnx-deployment)
13. [Experimental Methodology](#13-experimental-methodology)
14. [Benchmark Methodology](#14-benchmark-methodology)
15. [Reproducibility Instructions](#15-reproducibility-instructions)
16. [Known Limitations & Scope Boundaries](#16-known-limitations--scope-boundaries)

---

## 1. Project Overview

**SyntraQ** models microscopic vehicle kinematics, traffic signal controllers, shortest-path and congestion-aware routing, emergency priority corridors, and native neural network inference inside a deterministic C++20 engine.

### Core Objectives
- **Deterministic Headless Simulation:** Guarantee bit-reproducible runs for identical seeds (`std::mt19937`) across interactive GUI playback, headless CLI execution, parallel experiment sweeps, and GoogleTest regressions.
- **Controlled Algorithmic Benchmarking:** Compare baseline fixed-time signals, deterministic adaptive heuristics, multi-intersection coordinated corridors, reinforcement learning (DQN) policies, and static vs. traffic-aware routing under identical arrival schedules and road topologies.
- **Zero-Python Production Runtime Inference:** Train models offline in Python (`scikit-learn`, `PyTorch`), export to ONNX Opset 17, and execute sub-microsecond/microsecond batched inference natively inside C++ via the **ONNX Runtime C/C++ API**.
- **Interactive Visual Inspection:** Provide a subordinate dark-themed **Raylib 6.0 + Dear ImGui** UI for runtime controller/routing switching, live telemetry, vehicle inspection, and world-space debugging overlays without polluting the core simulation library (`syntraq_core`) with graphics dependencies.

### Executable Targets

| Binary / Library | Source | Purpose |
|---|---|---|
| `syntraq_core` (static lib) | `src/**` (excluding `rendering`, `main`) | Headless simulation engine, world graph, physics, signals, routing, metrics, ONNX AI, experiment runner |
| `syntraq_renderer` (static lib) | `src/rendering/renderer.cpp` | Read-only Raylib 6.0 + Dear ImGui 2D renderer, camera, UI panels, debug overlays |
| `syntraq` | `src/main.cpp` | Primary CLI + interactive GUI executable |
| `syntraq_env_capi` (shared DLL/SO) | `src/ai/env_c_api.cpp` | Zero-copy C ABI exporting `TrafficSignalEnv` to Python via `ctypes` |
| `syntraq_run_reproducible_experiments` | `experiments/run_reproducible_experiments.cpp` | Parametric multi-seed experiment grid runner (CSV & JSON export) |
| `syntraq_experiments` | `experiments/run_experiments.cpp` | Baseline fixed-time experiment runner |
| `syntraq_compare_controllers` | `experiments/compare_controllers.cpp` | Fixed-Time vs. Adaptive controller comparative harness |
| `syntraq_compare_routing` | `experiments/compare_routing.cpp` | Static vs. Traffic-Aware routing benchmark harness |
| `syntraq_compare_network_coordination` | `experiments/compare_network_coordination.cpp` | Corridor coordination vs. isolated control benchmark |
| `syntraq_compare_emergency_priority` | `experiments/compare_emergency_priority.cpp` | Emergency preemption + detour corridor evaluation |
| `syntraq_generate_dataset` | `experiments/generate_dataset.cpp` | Multi-scenario 26-feature ML dataset extractor |
| `syntraq_bench_performance` | `benchmarks/bench_performance.cpp` | Full engine, subsystem, pathfinding, ONNX, memory & ECS microprofiler |
| `syntraq_benchmarks` | `benchmarks/bench_routing.cpp` | Dedicated graph routing scaling benchmark |

---

## 2. Architecture

SyntraQ enforces strict separation between headless simulation state (`syntraq_core`), visualization (`syntraq_renderer`), and offline Python ML/RL/analysis tooling. `syntraq_renderer` never includes mutating simulation logic directly; instead, user interactions return a `SimControlAction` value struct processed by the application loop in `src/main.cpp`.

### System Component Diagram

```mermaid
flowchart TB
    subgraph CPP_RUNTIME["C++20 Runtime Engine"]
        MAIN["syntraq (src/main.cpp)<br/>CLI Parser & Accumulator Loop"]
        RENDERER["syntraq_renderer<br/>Raylib 6.0 + Dear ImGui + rlImGui"]
        CORE["syntraq_core (Headless Static Library)"]
        ORT["ONNX Runtime C/C++ API (v1.31.0)"]
        CAPI["syntraq_env_capi (C ABI Shared Lib)"]

        MAIN -->|dt_real -> Sim::update| CORE
        MAIN -->|Read-only SimState & Network| RENDERER
        RENDERER -->|SimControlAction| MAIN
        CORE -->|PIMPL Sessions| ORT
        CAPI --> CORE
    end

    subgraph CORE_MODULES["Inside syntraq_core"]
        SIM["Simulation Coordinator"]
        WORLD["RoadNetwork (Directed Graph)"]
        VEH["VehicleSpawner & VehicleMovementSystem"]
        SIG["Signals: FixedTime / Adaptive / RL / Coordinated"]
        ROUTE["Routing: Dijkstra / A* / Static / TrafficAware"]
        EMERG["EmergencyPriorityManager"]
        METRICS["TrafficMetricsCollector & TrafficDataCollector"]
        EXP["ExperimentRunner & ExperimentBatch"]

        SIM --> WORLD
        SIM --> VEH
        SIM --> SIG
        SIM --> ROUTE
        SIM --> EMERG
        SIM --> METRICS
        EXP --> SIM
    end

    subgraph PYTHON_PIPELINE["Offline Python ML / RL / Analysis Pipeline"]
        ENV["scripts/traffic_signal_env.py<br/>(Gymnasium Wrapper)"]
        ML["train_prediction_model.py / train_pytorch_mlp.py"]
        RL["train_rl_agent.py (Double DQN)"]
        EXPORT["export_onnx_model.py / export_rl_onnx.py"]
        ANALYSIS["analyze_experiments.py / analyze_performance.py"]

        ENV -->|ctypes| CAPI
        RL --> ENV
        ML --> EXPORT
        RL --> EXPORT
        EXPORT -->|.onnx Opset 17| ORT
        EXP -->|CSV / JSON| ANALYSIS
    end
```

### Interface Examples

| Live Simulation Demo (`v1.0.0`) | World-Space Visual Debugging Overlays (`--debug-overlays`) |
| :---: | :---: |
| ![SyntraQ Demo](syntraq_demo.gif) | ![Visual Debugging Overlays](ui_debug_overlays.png) |

The interactive Raylib + Dear ImGui UI is partitioned into three regions (`1600×900` default layout also captured in [layout_1600x900.png](layout_1600x900.png)):
1. **Left Panel (`SyntraQ Simulation`):** Play/pause (`Space`), single-tick stepping, reset, discrete/continuous speed scaling (`0.1×–10.0×`), traffic density multiplier (`0.1×–5.0×` API range; `0.2×–3.0×` UI slider), ONNX AI enable/disable toggle, emergency dispatch controls, and debug overlay checkboxes (`show_routes`, `show_queues`, `show_intersection_phases`, `show_predicted_congestion`, `show_selected_paths`, IDs, and lane boundaries).
2. **Center Viewport:** 2D road network rendering with zoom (`0.25×–4.0×`), pan, recenter (`R`), click-to-inspect vehicles, signal heads, queue highlights, phase timers, and emergency vehicle strobes.
3. **Right Panel (`SyntraQ Traffic`):** Scenario presets, live fleet metrics, active controller/AI inference telemetry (instantaneous Q-values, latency, decisions/sec), coordinated link states, and selected vehicle route/kinematic inspector.

---

## 3. Simulation Model

The simulation loop is encapsulated in [`Simulation`](../include/syntraq/simulation/simulation.hpp) ([`src/simulation/simulation.cpp`](../src/simulation/simulation.cpp)).

### Fixed-Timestep Accumulator
Real-time playback calls `Simulation::update(float dt_real)` using a deterministic fixed timestep (`cfg_.dt_seconds = 0.1f`, i.e., **10 Hz physics**):
- Elapsed time accumulates as `accumulator_ += dt_real * time_scale_`.
- Up to `kMaxTicksPerUpdate = 100` physics steps execute per frame (`tick()`), preventing spiral-of-death stalls during frame drops.
- Headless batch execution (`Simulation::run_for(duration_s)`) calls `tick()` directly until `state_.elapsed_s >= duration_s`, eliminating wall-clock dependency.

### Per-Tick Execution Sequence (`Simulation::tick()`)

```mermaid
flowchart LR
    T1["1. Scan Vehicles<br/>Compute road_queues_ & road_max_waits_"] --> T2["2. Coordination Exchange<br/>NetworkCoordinationManager feedforward/feedback"]
    T2 --> T3["3. Observe & Dispatch RL<br/>Batched [N, 12] ONNX inference or heuristic fallback"]
    T3 --> T4["4. Advance Signals<br/>Controller::tick(dt) & preemption clearance"]
    T4 --> T5["5. Update Dynamic Costs<br/>TrafficAwareRouting condition vector & generation bump"]
    T5 --> T6["6. Emergency Corridor<br/>Preemption detection (d <= 120m), corridor mask & yielding"]
    T6 --> T7["7. Spawn & Kinematics<br/>VehicleSpawner::try_spawn() -> VehicleMovementSystem::update()"]
    T7 --> T8["8. Despawn & Telemetry<br/>despawn_arrived() -> TrafficMetricsCollector & DataCollector"]
```

### Traffic Scenario Presets
Defined in [`include/syntraq/core/config.hpp`](../include/syntraq/core/config.hpp) via `get_scenario_preset()`:

| Scenario | Preset Name | Default Spawn Interval | Max Active Fleet | Primary Regime |
|---|---| :---: | :---: | :--- |
| `Low` | `Low Traffic` | `4.0 s` | `15` | Free-flow arrivals, minimal queueing |
| `Medium` | `Medium Traffic` | `2.0 s` | `35` | Moderate signal cycle queue formation & dissipation |
| `High` | `High Traffic` | `1.0 s` | `60` | Multi-vehicle queues approaching saturation |
| `RushHour` | `Rush Hour` | `0.5 s` | `100` | Severe demand, cycle-to-cycle spillback |
| `EmergencyPriority` | `Emergency Priority` | `1.0 s` | `50` | Auto-dispatches emergency unit at $t \ge 2.0\,\text{s}$ |
| `Custom` | `Custom` | `2.0 s` | `40` | User-specified parameters |

Applying a density multiplier $m \in [0.1, 5.0]$ via `set_traffic_density(m)` scales `spawn_interval_s = max(0.1, base / m)` and `max_vehicles = max(2, round(base_max * m))`.

---

## 4. Road Graph

Implemented in [`RoadNetwork`](../include/syntraq/world/road_network.hpp), [`Road`](../include/syntraq/world/road.hpp), and [`Intersection`](../include/syntraq/world/intersection.hpp).

### Graph Data Model
- **Nodes (`Intersection`):** Identified by `IntersectionId`, storing 2D screen/world coordinates (`Vec2 position`), optional human-readable name, and pre-maintained adjacency vectors (`incoming_roads`, `outgoing_roads`).
- **Directed Edges (`Road`):** Identified by `RoadId`, uniquely connecting `from -> to` intersections. Bi-directional streets are modeled as two distinct opposing `Road` objects.
  - Physical attributes: `length_m` (metres), `speed_limit_mps` (default `13.89 m/s` $\approx 50\,\text{km/h}$), and `std::vector<Lane>` where each `Lane` has `index` (`0` = leftmost) and `width_m` (`3.5 m` default).
- **$O(1)$ Indexing & Topology Versioning:** `RoadNetwork` stores entities in `std::unordered_map` (preserving pointer stability) paired with dense pointer vectors (`inter_by_id_`, `road_by_id_`, `intersection_ids_`) for zero-hash lookup on hot simulation and routing paths. Every topology mutation increments `topology_version_`, automatically invalidating stale route caches.

### Built-In Topology Factories

| Factory Function | Dimensions | Intersections | Directed Roads | Lanes / Speed Limit | Intended Use |
|---|---| :---: | :---: | :---: | :--- |
| `make_test_map(origin, spacing_px)` | 4×3 urban grid | 12 | 34 | 2 lanes, `50 km/h` (`13.89 m/s`) | Default simulation, visualization, and reproducible evaluation sweeps |
| `make_single_intersection_map()` | Canonical 4-way junction (`arm_length_m = 200 m`) | 5 (1 center + 4 boundary nodes) | 8 (4 incoming + 4 outgoing) | 2 lanes, `50 km/h` | Isolated RL training (`TrafficSignalEnv`) and unit benchmarks |
| `make_grid_network(cols, rows, spacing_m)` | Arbitrary `cols × rows` grid | `cols × rows` | $2(2 \cdot \text{cols}\cdot \text{rows} - \text{cols} - \text{rows})$ | Configurable | Scaling and performance profiling up to `50×50` (2,500 intersections, 9,800 roads) |

---

## 5. Vehicle Model

Vehicles are modeled in [`Vehicle`](../include/syntraq/vehicles/vehicle.hpp) (`sizeof(Vehicle) == 96 bytes`, ~1.5 cache lines) and updated by [`VehicleMovementSystem`](../src/vehicles/vehicle_movement_system.cpp).

### Longitudinal State Representation
Rather than synchronizing 2D floating-point `(x, y)` world coordinates every tick, each vehicle tracks `(current_road, lane_index, progress_m)`, where `progress_m` is longitudinal front-bumper displacement along the directed road in metres. The renderer interpolates 2D pixel poses only for visible frames.

### Vehicle Classes (`VehicleType`)

| Parameter | `VehicleType::Regular` | `VehicleType::Emergency` |
|---|---|---|
| Maximum Speed ($v_{\max}$) | Road limit (`13.89 m/s` = `50 km/h`) | `20.0 m/s` (`~72 km/h`, bypasses road cap) |
| Acceleration ($a$) | `3.0 m/s²` | `4.5 m/s²` |
| Deceleration ($b$) | `5.0 m/s²` | `7.0 m/s²` |
| Time Headway ($\tau$) | `1.2 s` | `0.8 s` |
| Vehicle Length ($L$) | `4.5 m` | `4.5 m` |
| Standstill Min Gap ($g_{\min}$) | `2.5 m` | `2.5 m` |
| Multi-Lane Junction Behavior | Keeps `lane_index` (clamped if road narrows) | Dynamically scans next road's lanes for clear entry |

### Safe Car-Following & Turning Kinematics
Vehicles on each `(RoadId, lane_index)` bucket are processed from **leader to follower** (sorted descending by `progress_m`):
1. **Stop Line & Signal Check:** Stop line is placed `kStopLineOffset = 2.0 m` upstream of `road->length_m`. If `!controller.can_proceed(road_id)` OR `is_lane_entrance_occupied(next_road, target_lane, L + g_min)` within `15.0 m` of the stop line, the stop line becomes a hard zero-speed obstacle (`max_allowed_pos = stop_line_m`).
2. **Turn Speed Limit (`calculate_turn_speed`):** Within `25.0 m` of an intersection, the cosine of the geometric turn angle $\cos\theta = \frac{\mathbf{d}_{\text{in}} \cdot \mathbf{d}_{\text{out}}}{\|\mathbf{d}_{\text{in}}\|\|\mathbf{d}_{\text{out}}\|}$ caps desired entry speed:
   - $\cos\theta > 0.85$ (straight / $< 30^\circ$): road speed limit.
   - $0.15 < \cos\theta \le 0.85$ (moderate turn): $\min(\text{limit}, 7.0\,\text{m/s})$.
   - $\cos\theta \le 0.15$ (sharp $\ge 90^\circ$ turn): $\min(\text{limit}, 4.5\,\text{m/s})$.
   Entry speed respects kinematic deceleration $v_{\text{entry}} = \sqrt{v_{\text{turn}}^2 + 2 b \cdot d_{\text{stop}}}$.
3. **Collision-Free Safe Velocity ($v_{\text{safe}}$):** Against the closest governing obstacle (leading vehicle's rear bumper `lead_v.progress_m - lead_v.length_m - min_gap_m` or the red stop line):
   $$g_{\text{net}} = g_{\text{obs}} - g_{\text{standstill}}$$
   $$v_{\text{safe}} = -b\tau + \sqrt{(b\tau)^2 + v_{\text{obs}}^2 + 2 b \, g_{\text{net}}}$$
   Velocity updates via bounded Euler integration ($v \pm a\Delta t$ / $b\Delta t$), and longitudinal displacement `step = v * dt` is hard-clamped by `max(0.0f, max_allowed_pos - progress_m)` to strictly guarantee non-overlapping bumper positions.
4. **Spatial Lane-Bucket Index:** `VehicleMovementSystem` reuses a persistent flat buffer indexed by `road_id * lane_stride_ + lane_index` and epoch-stamped intra-tick entry tracking (`newly_entered_epoch_`), avoiding heap allocations and $O(N^2)$ scans.

---

## 6. Traffic Signal Model

All signal implementations inherit [`ITrafficSignalController`](../include/syntraq/signals/signal_controller_interface.hpp) and are stored cleanly via the value-semantic wrapper [`TrafficSignalController`](../include/syntraq/signals/traffic_signal_controller.hpp). Intersections with $> 1$ incoming road automatically receive a controller grouped into orthogonal phases (e.g., Phase 0 vs. Phase 1).

### Safety Stage State Machine & Emergency Preemption

```mermaid
stateDiagram-v2
    [*] --> Green
    Green --> Yellow : Phase switch requested\n(t_elapsed >= min_green_s) OR Preemption
    Yellow --> AllRed : t_elapsed >= yellow_s (3.0s)
    AllRed --> Green : t_elapsed >= all_red_s (2.0s)\nAdvance to next_phase (or Preempted Phase)
    Green --> EmergencyHold : Emergency approach already Green\nHold until vehicle exits junction
    EmergencyHold --> Yellow : Preemption cleared
```

Every controller enforces mandatory non-instantaneous clearances: vehicles never observe a sudden Green-to-Red jump without intermediate `Yellow` (`3.0 s` default) and `AllRed` (`2.0 s` default) buffers.

### Implemented Controller Types

| Controller Class | Mode Flag | Decision Policy | Key Parameters |
|---|---|---|---|
| [`FixedTimeController`](../include/syntraq/signals/fixed_time_controller.hpp) | `--controller fixed` | Cycles deterministically through phases on fixed schedules | `default_green_duration_s = 10.0s`, `yellow = 3.0s`, `all_red = 2.0s` |
| [`AdaptiveController`](../include/syntraq/signals/adaptive_controller.hpp) | `--controller adaptive` | Deterministic rule-based queue actuation producing explainable tags: `Hold`, `ExtendGreen`, `ShortenPhase` (early gap-out), `SwitchPhase` | `min_green_s = 4.0s`, `nominal_green_s = 10.0s`, `max_green_s = 30.0s`, `max_wait_threshold_s = 20.0s` |
| [`RLController`](../include/syntraq/signals/rl_controller.hpp) | `--controller rl` | Evaluates 12D intersection state via `RLPolicyInference` (ONNX DQN) every decision interval; falls back deterministically to queue heuristic when `--no-model` or model missing | `min_green_s`, `max_green_s`, `decision_interval_s` |
| [`CoordinatedController`](../include/syntraq/signals/coordinated_controller.hpp) + [`NetworkCoordinationManager`](../include/syntraq/signals/network_coordination_manager.hpp) | `--controller coordinated` | Augments adaptive local actuation with bidirectional neighbor state exchange: **Upstream Green Wave** (`ExtendGreenWave` when upstream platoon ETA $\le 6.0\,\text{s}$) and **Downstream Spillback Gating** (`MitigateSpillback` when downstream queue $\ge 5$ or occupancy $\ge 60\%$). Falls back to local adaptive when isolated | `min_green_s = 4.0s`, `max_green_s = 35.0s`, `progression_window_s = 6.0s`, `spillback_queue_threshold = 5`, `spillback_occupancy_ratio = 0.60` |

### Emergency Signal Preemption (`EmergencyPriorityManager`)
[`EmergencyPriorityManager`](../include/syntraq/vehicles/emergency_priority_manager.hpp) detects approaching emergency units along downstream roads within `emergency_preemption_distance_m = 120.0 m`:
- Issues `request_emergency_preemption(road_id)` to the target intersection controller.
- If the emergency approach is already green, holds that phase; if conflicting, triggers immediate safe `Yellow -> AllRed` clearance before switching green.
- Releases preemption (`clear_emergency_preemption()`) immediately once the vehicle passes the junction, preventing permanent cross-traffic starvation or network gridlock.

---

## 7. Routing

SyntraQ separates graph search algorithms (`IRouter`) from simulation cost policies (`IRouteProvider`).

### Pathfinding Algorithms (`include/syntraq/routing/`)
- **[`DijkstraRouter`](../include/syntraq/routing/dijkstra_router.hpp):** Exact non-negative cost shortest path (`thread_local` epoch-stamped flat `dist[]` / `prev[]` arrays and reusable binary min-heap).
- **[`AStarRouter`](../include/syntraq/routing/astar_router.hpp):** Goal-directed shortest path using Euclidean coordinate distance heuristic (`heuristic.hpp`) for static shortest-path distance queries.
- **[`find_routes_parallel`](../include/syntraq/routing/parallel_routing.hpp):** Deterministic `std::thread` batch pathfinding exploiting thread-local router workspaces and read-only `RoadNetwork` access.

### Cost Formulations & Routing Strategies
1. **`StaticRouting` (`--routing static`):** Uses [`DistanceCost`](../include/syntraq/routing/route_cost.hpp) ($w(e) = L_e$) backed by a generation-versioned (`topology_version_`) thread-safe route cache (`0.61 µs` cache hit latency on `25×25` grids).
2. **`TrafficAwareRouting` (`--routing traffic-aware`):** Uses [`TrafficAwareRoadCost`](../include/syntraq/routing/route_cost.hpp) with periodic epoch-stamped simulation refreshes and generation-based route caching:
   $$\text{Cost}(e) = w_d \cdot L_e + w_c \cdot \Big(Q_e \cdot p_{\text{queue}} + \text{clamp}(\text{Ratio}_e, 0, 1) \cdot p_{\text{jam}}\Big) + w_{\text{delay}} \cdot D(e) + P_{\text{emerg}}(e)$$
   Default parameters (`TrafficAwareCostConfig`):
   - $w_d = w_c = w_{\text{delay}} = 1.0$
   - $p_{\text{queue}} = 25.0\,\text{m/veh}$, $p_{\text{jam}} = 100.0\,\text{m}$
   - Emergency corridor detour penalty $P_{\text{emerg}}(e) = +500.0\,\text{m}$ when active (diverting regular vehicles onto parallel corridors)
   - **Delay term $D(e)$:** Evaluates pluggable `DelayProvider` callback if supplied; otherwise uses explicit `predicted_delay_s` or falls back analytically to queuing service delay $T_{\text{delay}} = \frac{Q_e \cdot 2.0\,\text{s}}{N_{\text{lanes}}}$ converted to equivalent distance cost via `delay_to_cost_factor = 13.89 m/s` (or speed-deficit time delta when traffic moves below road speed limit).

---

## 8. Metrics

Telemetry is aggregated independently of rendering by [`TrafficMetricsCollector`](../include/syntraq/metrics/traffic_metrics.hpp) ([`src/metrics/traffic_metrics.cpp`](../src/metrics/traffic_metrics.cpp)).

### Definitions & Formulas

| Metric | Symbol / Field | Mathematical Definition |
|---|---|---|
| **Queued Vehicle** | `queued_vehicles` | Active vehicle with `state == VehicleState::Stopped || speed_mps < 0.5f` |
| **Congestion Ratio** | `congestion_ratio` | $\frac{N_{\text{queued}}(t)}{\max(1, N_{\text{active}}(t))} \in [0.0, 1.0]$; run summary reports time-mean across ticks |
| **Peak Single-Lane Queue** | `max_queue_length` | $\max_{(r, l)} Q_{r, l}(t)$ via epoch-stamped flat lane counters |
| **Average Speed** | `avg_speed_mps` / `avg_speed_kmh` | Time-mean speed over all sampled active vehicle-ticks ($\text{km/h} = \text{m/s} \times 3.6$) |
| **Average Waiting Time** | `avg_waiting_time_s` | Mean cumulative time vehicles spent stopped or moving $< 0.5\,\text{m/s}$ (computed across completed vehicles, falling back to active fleet if zero completed) |
| **Average Travel Time** | `avg_travel_time_s` | Mean cumulative trip duration since spawn (`travel_time_s`) |
| **Throughput** | `throughput_vph` / `throughput_vps` | Completed vehicle arrivals normalized by elapsed time: $\frac{N_{\text{completed}}}{t_{\text{elapsed}}} \times 3600\,\text{veh/h}$ |
| **Emergency Breakdown** | `emergency_*` / `normal_*` | Separate travel time, wait time, speed, and completion accumulators partitioned by `VehicleType::Emergency` vs. `VehicleType::Regular` |

Both single-row run summaries (`RunResult::export_csv`) and per-tick `MetricSnapshot` chronological logs (`export_timeseries_csv`) are supported.

---

## 9. Dataset Generation

Implemented via `syntraq_generate_dataset` ([`TrafficDataCollector`](../include/syntraq/metrics/traffic_data_collector.hpp)) and [`scripts/preprocess_dataset.py`](../scripts/preprocess_dataset.py). Detailed specifications live in [`docs/analysis/data_generation_and_features.md`](analysis/data_generation_and_features.md).

### Feature Engineering (26 Features)
Every sampled timestamp ($\Delta t_{\text{sample}} = 1.0\,\text{s}$) extracts raw telemetry via `TrafficDataCollector` and maps it through [`TrafficFeatureScaler::getFeatureNames()`](../src/ai/traffic_feature_scaler.cpp) into **22 continuous scaled features** + **4 one-hot scenario indicators** (**26 inputs** total):
- **Demand & Fleet (2):** `vehicle_count`, `spawn_rate_vpm`
- **Queue Dynamics (4):** `queue_vehicle_count`, `max_queue_length`, `avg_queue_per_lane`, `queue_ratio`
- **Kinematics (5):** `avg_speed_mps`, `avg_speed_kmh`, `speed_ratio`, `avg_wait_time_s`, `avg_travel_time_s`
- **Spatial Occupancy (3):** `road_density_vpm`, `road_occupancy_pct`, `critical_occupancy_pct`
- **Signal State (5):** `time_in_phase_s`, `phase_duration_s`, `phase_elapsed_ratio`, `is_all_red`, `green_approaches_count` (`signal_phase_index` is recorded in raw CSV telemetry but excluded from the scaled 22-feature vector)
- **10s Rolling Momentum (3):** `recent_throughput_vph`, `recent_queue_delta`, `recent_speed_delta`
- **One-Hot Scenarios (4):** `scenario_low_traffic`, `scenario_medium_traffic`, `scenario_high_traffic`, `scenario_rush_hour` (`[22:25]`).

### Leakage-Free Future Target Binding & Splitting
- **Retroactive Lookahead FIFO:** Samples at $t$ are queued until $t + 15.0\,\text{s}$ and $t + 30.0\,\text{s}$ to bind true future targets (`target_queue_15s`, `target_queue_30s`, `target_max_queue_*`, `target_congestion_*`). Incomplete tail samples within the last 30s (`has_target_30s = false`) are discarded when `require_30s = true`.
- **Run-Disjoint Stratified Splitting (`preprocess_dataset.py`):** Splitting operates strictly on whole `run_id` trajectories (no sample from any trajectory crosses between Train / Val / Test), stratified equally across the 4 demand scenarios, with `StandardScaler` ($\mu, \sigma$) fit **strictly on Train**.

---

## 10. ML Model

Trained and evaluated by [`scripts/train_prediction_model.py`](../scripts/train_prediction_model.py) and [`scripts/train_pytorch_mlp.py`](../scripts/train_pytorch_mlp.py) on identical run-disjoint partitions (**1,080 Train / 360 Val / 360 Test** across 20 runs) for **`+15s` future queue prediction** (`target_queue_15s`). Full analysis is recorded in [`docs/analysis/mlp_evaluation_report.md`](analysis/mlp_evaluation_report.md).

### PyTorch `TrafficMLP` Architecture
```text
Input (26 floats) -> Linear(26 -> 64) -> ReLU -> Linear(64 -> 32) -> ReLU -> Linear(32 -> 1)
```
- **Trainable Parameters:** `3,841` | **Checkpoint Size:** `20.3 KB`
- **Training Protocol:** `Adam(lr=0.003, weight_decay=1e-4)`, `MSELoss`, `ReduceLROnPlateau(factor=0.5, patience=12)`, batch size `32`, 120 epochs (best validation checkpoint selected at Epoch 15, seed `42`).

### Empirical Model Comparison (`target_queue_15s`)

| Model Architecture | Category | Val MAE | Val RMSE | Val $R^2$ | Test MAE | Test RMSE | Test $R^2$ | Max Error | Model Size |
|---|---| :---: | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **Dummy (Mean)** | Baseline | 6.40 | 8.91 | -0.0004 | 5.94 | 7.80 | -0.0024 | 35.73 | `< 5 KB` |
| **Linear Regression** | Classical | 2.90 | 3.85 | 0.8135 | 2.92 | 3.83 | 0.7585 | 13.46 | `< 5 KB` |
| **Ridge Regression** | Classical | 2.90 | 3.85 | 0.8131 | 2.91 | 3.81 | 0.7612 | 12.93 | `< 5 KB` |
| **Random Forest** | Classical | 2.26 | 3.46 | 0.8494 | 2.15 | 3.09 | 0.8431 | 12.77 | `610 KB` |
| **Gradient Boosting** | Classical | 2.09 | 3.07 | 0.8812 | 1.90 | 2.72 | 0.8779 | 10.80 | `610 KB` |
| **PyTorch `TrafficMLP`** | **Neural Net** | **1.79** | **2.40** | **0.9272** | **1.75** | **2.56** | **0.8919** | **9.57** | **`20.3 KB`** |

![PyTorch MLP Training and Evaluation](analysis/charts/mlp_training_and_evaluation.png)

---

## 11. RL Formulation

Implemented in C++ via [`TrafficSignalEnv`](../include/syntraq/ai/traffic_signal_env.hpp), wrapped cleanly across a zero-copy C ABI (`syntraq_env_capi`), and exposed to Gymnasium via [`scripts/traffic_signal_env.py`](../scripts/traffic_signal_env.py). Full details live in [`docs/analysis/rl_environment_design.md`](analysis/rl_environment_design.md) and [`docs/analysis/rl_controller_evaluation.md`](analysis/rl_controller_evaluation.md).

### Single-Intersection Markov Decision Process (MDP)
- **Step Interval:** $\Delta t_{\text{step}} = 1.0\,\text{s}$ (`10` internal `0.1 s` physics ticks per agent action).
- **Observation Space $\mathcal{S} \in [0.0, 1.0]^{12}$:**
  `[0..1]` normalized queues on Phase 0 (NS) and Phase 1 (EW) ($\min(1, Q/20)$); `[2..3]` normalized moving approaching vehicles ($\min(1, V_{\text{app}}/20)$); `[4..5]` normalized average approach speeds ($v / v_{\text{limit}}$); `[6]` current phase index (`0.0` or `1.0`); `[7]` `time_in_phase / max_green_s`; `[8]` `is_clearing` flag; `[9]` `can_switch` legality (`t_green >= min_green_s`); `[10..11]` normalized average waiting time ($\min(1, W/60\,\text{s})$).
- **Action Space $\mathcal{A} = \{0, 1\}$ (`Discrete(2)`):**
  - `0` (`MaintainPhase`): Keep active green or continue clearance.
  - `1` (`SwitchPhase`): Initiate transition to alternate phase (safely gated by $t_{\text{min\_green}} = 4.0\,\text{s}$, followed by `3.0 s` yellow and `2.0 s` all-red; failsafe `max_green_s = 45.0 s`).
- **Reward Function:**
  $$R_t = -\big(w_q Q_t + w_w W_t + w_c C_t\big) + w_{\text{thr}} \Delta \text{Departures}_t$$
  (Default `EnvConfig`: $w_q = 0.2$, $w_w = 0.05$, $w_c = 1.0$, $w_{\text{thr}} = 1.0$; invalid switch penalty `0.05`).

### Double DQN Policy & Benchmark Contrast
- **Network Architecture ([`scripts/train_rl_agent.py`](../scripts/train_rl_agent.py)):** `12 -> Dense(64) -> ReLU -> Dense(64) -> ReLU -> 2` Q-values.
- **Optimization:** Double DQN target updates ($\gamma = 0.98$, Polyak soft target $\tau = 0.01$, Huber/`SmoothL1Loss`, Adam `lr=1e-3`, replay buffer `30,000`, batch size `64`).

| Scope | Fixed-Time | Adaptive | Trained DQN | Findings |
|---|---|---|---|---|
| **Single 4-Way Intersection** (Medium, $180\,\text{s}$, 10 seeds) | Wait: `14.08 ± 3.58 s`<br/>Avg Q: `6.66 ± 1.66` | Wait: `16.18 ± 4.48 s`<br/>Avg Q: `7.24 ± 1.68` | **Wait: `6.88 ± 0.86 s` (`-51.1%`)**<br/>**Avg Q: `3.32 ± 0.35` (`-50.1%`)** | Outperforms both baselines with **$4.8\times$ lower reward variance** ($\sigma = 21.62$ vs $104.33$) |
| **4×3 Network (12 Intersections)** (Low/Med/High/Rush, $120\,\text{s}$, 5 seeds) | Rank **#3** (`2.48`)<br/>Wait: `7.78 ± 0.53 s` | Rank **#2** (`2.00`)<br/>Wait: `7.43 ± 0.40 s` | Rank **#4** (`3.75`)<br/>Wait: `10.72 ± 1.00 s` | Single-junction Medium-trained DQN exhibits domain shift & lacks coordination on multi-intersection grids across varied densities (`Coordinated` wins at Rank **#1**, `1.77`) |

| DQN Training Curves | Single-Intersection 10-Seed Comparison |
| :---: | :---: |
| ![RL Training Curves](analysis/charts/rl_training_curves.png) | ![Three-Way Comparison](analysis/charts/controller_three_way_comparison.png) |

---

## 12. ONNX Deployment

SyntraQ exports trained PyTorch models to **ONNX Opset 17** with dynamic `batch_size` axis (`dynamo=False`, `do_constant_folding=True`) via [`scripts/export_onnx_model.py`](../scripts/export_onnx_model.py) and [`scripts/export_rl_onnx.py`](../scripts/export_rl_onnx.py).

### C++ Runtime Integration (PIMPL Isolation)
Consumer headers never pull `<onnxruntime_cxx_api.h>` directly; ONNX Runtime types live strictly behind PIMPL structs (`OrtSessionImpl`, `OrtPolicySessionImpl`):

1. **[`TrafficPredictor`](../include/syntraq/ai/traffic_predictor.hpp) + [`TrafficFeatureScaler`](../include/syntraq/ai/traffic_feature_scaler.hpp):**
   - Loads `models/traffic_predictor.onnx` safely (`loadModel` returns `bool`, storing failures in `last_error_`).
   - Standardizes 22 continuous features + 4 one-hot scenario dims matching Python `StandardScaler` statistics (`loadFromJsonFile("metadata.json")` or built-in defaults).
   - Supports synchronous (`predict`, `predictSample`), batch (`predictBatch`), throttled (`shouldRunInference`), and non-blocking `std::future<float>` (`predictAsync`) evaluation (`6.71 µs` single-sample Release ARM64 latency).
2. **[`RLPolicyInference`](../include/syntraq/ai/rl_policy_inference.hpp):**
   - Loads `models/traffic_signal_dqn.onnx` (`input: "observation" [N, 12]`, `output: "q_values" [N, 2]`).
   - `Simulation::tick()` shares one `RLPolicyInference` instance across all RL-controlled intersections, flattens due observations into a contiguous buffer (`[N, 12]`), and executes a **single zero-copy batched tensor call (`predictBatchFlat`)**: **`17.01 µs` total for 36 intersections (`0.47 µs/agent`, > 2.1M decisions/sec)**.
   - **Numerical Parity:** Verified against PyTorch reference vectors in `models/rl_onnx_test_vectors.json` and `data/dataset/inference_validation_samples.json` (max discrepancy `0.000000e-5` for DQN and `< 1e-5` for `TrafficMLP`, tested by `test_rl_policy_inference` and `test_traffic_predictor`).
   - **Zero-Crash Fallback:** Running with `--no-model` or a missing model triggers `RLController`'s deterministic queue-balanced heuristic without exceptions or downtime.

---

## 13. Experimental Methodology

Controlled parametric evaluations are executed via [`ExperimentBatch` / `ExperimentRunner`](../include/syntraq/experiments/experiment_runner.hpp) (`syntraq_run_reproducible_experiments`) and analyzed by [`scripts/analyze_experiments.py`](../scripts/analyze_experiments.py).

### Experimental Controls
- **Factorial Grid Parity:** Every `(controller × routing_mode × scenario × density)` cell executes across the exact same seed set (e.g., `42, 101, 202, 303, 404`), enforcing identical arrival sequences and O-D schedules.
- **Parallel Batch Execution:** `ExperimentRunner` spawns isolated `Simulation` instances per worker thread (`--parallel`) with deterministic per-run results.
- **Statistical Rigor:** `scripts/analyze_experiments.py` computes sample means, standard deviations, and **Student-$t$ 95% confidence intervals** ($t_{0.975, n-1} \cdot \text{SEM}$), alongside a Borda-like **Composite Controller Ranking** across 5 equally weighted criteria (waiting time, travel time, throughput, congestion ratio, and average queue length — `1.0` = best).

### Summary of Empirical Studies

| Study / Scope | Key Results | Detailed Report & Chart |
|---|---|---|
| **Full 4×3 Reproducible Sweep** (`160 runs`: 4 controllers × 4 scenarios × 2 routings × 5 seeds, `120 s`) | Rankings: **#1 Coordinated** (`1.77`, `7.32 ± 0.32s` wait, `14.0%` congestion), **#2 Adaptive** (`2.00`), **#3 FixedTime** (`2.48`), **#4 RL** (`3.75`) | [`experiment_analysis_report.md`](experiments/experiment_analysis_report.md) / [Dashboard](experiments/charts/controller_performance_dashboard.png) |
| **Routing Comparison** (Static vs. Traffic-Aware across Med/High/Rush) | Up to **-47.6% wait time** (`0.93s` vs `1.78s`), **+80.0% completed trips**, `-24.5%` congestion ratio | [`routing_strategy_comparison.md`](analysis/routing_strategy_comparison.md) / [Chart](routing_strategy_comparison.png) |
| **Network Coordination** (3-Intersection Corridor) | Coordinated vs. FixedTime cuts wait **-34.3%** and travel time **-14.6%** under Rush Hour via green-wave & spillback gating | [`network_coordination_comparison.md`](analysis/network_coordination_comparison.md) / [Chart](analysis/charts/network_coordination_comparison.png) |
| **Emergency Priority Corridor** | Emergency wait cut **-100%** (`5.6s -> 0.0s`), travel time **-30.5%** (`34.7s -> 24.1s`), zero deadlocks, `+4.4s` normal traffic detour overhead | [`emergency_priority_comparison.md`](analysis/emergency_priority_comparison.md) / [Chart](analysis/charts/emergency_priority_comparison.png) |

| Multi-Controller Benchmark (`95% CI`) | Routing Mode Interaction |
| :---: | :---: |
| ![Controller Performance Dashboard](experiments/charts/controller_performance_dashboard.png) | ![Routing Mode Comparison](experiments/charts/routing_mode_comparison.png) |

---

## 14. Benchmark Methodology

Performance profiling is isolated in [`benchmarks/bench_performance.cpp`](../benchmarks/bench_performance.cpp) (`syntraq_bench_performance`, compiled under Release optimization `MSVC ARM64 /O2 /Ob2 /DNDEBUG`) and visualized by [`scripts/analyze_performance.py`](../scripts/analyze_performance.py). Full methodology and findings live in [`docs/analysis/performance_optimization_report.md`](analysis/performance_optimization_report.md).

### Profiling Protocol
1. **Profile First:** Measured baseline subsystem timings before editing hot paths (`VehicleMovementSystem` `61.1%`, `TrafficAwareRouting` `23.1%`, unbatched ONNX `617.89 µs` for 36 intersections).
2. **Workload Suite (`W1–W4`):** Mean/p95/p99 tick time, throughput (`vehicles/sec`), working-set/peak RSS (`psapi` on Windows, `/proc/self/status` on Linux), and graph search latency (`25×25`, `50×50`).
3. **Correctness Invariance:** After every optimization, verified bit-exact equality on vehicle counts, cumulative arrivals (`66`, `97`, `310`, `101`), shortest-path hop counts, and ONNX Q-value sums (`6132.4`).
4. **Empirical ECS (AoS vs. SoA) Evaluation:** Microbenchmarking `5,000` vehicles showed compact `96-byte` AoS (`std::vector<Vehicle>`, `8.44 µs/tick`) beat a 6-array SoA layout (`38.11 µs/tick`) due to hardware prefetching on coupled fields, proving ECS migration unwarranted below ~50k sparse entities.

### Selected Optimization Results

| Benchmark Metric | Before | After | Speedup |
|---| :---: | :---: | :---: |
| **W1: 4×3 Rush Hour (Mean Tick / Throughput)** | `74.29 µs` (`0.92M veh/s`) | **`13.33 µs` (`5.13M veh/s`)** | **5.57×** |
| **W2: 10×10 Grid, 500v (Mean / p95 Tick)** | `956.82 µs` / `1958.36 µs` | **`123.17 µs` / `134.67 µs`** | **7.77× / 14.54×** |
| **W3: 12×12 Stress, 1200v (Mean Tick / RSS)** | `1304.40 µs` / `13.9 MB` | **`303.73 µs` / `11.4 MB`** | **4.29×** (`-2.5 MB`) |
| **W4: 6×6 Multi-RL ONNX, 300v (Mean / p95 Tick)** | `439.29 µs` / `1357.31 µs` | **`67.66 µs` / `123.08 µs`** | **6.49× / 11.03×** |
| **A* 50×50 Grid (Single-Thread / `find_routes_parallel` MT)** | `618.24 µs` | **`41.44 µs` / `32.52 µs`** | **14.92× / 19.01×** |
| **StaticRouting 25×25 (Repeated O-D Cache)** | `94.41 µs` | **`0.61 µs`** | **154.16×** |
| **RL ONNX Batch-36 Inference** | `617.89 µs` | **`17.01 µs` (`0.47 µs/agent`)** | **36.32×** |

![Before vs After Performance Dashboard](analysis/charts/performance_optimization_benchmark.png)

---

## 15. Reproducibility Instructions

### 15.1 Prerequisites
- **Compiler:** MSVC (Visual Studio 2022/2026 ARM64 or x64), GCC 14+, or Clang 17+ (C++20 required; builds cleanly under `/W4 /WX` and `-Wall -Wextra -Wpedantic -Werror`).
- **Build Tools:** CMake $\ge 3.25$, Ninja, Git.
- **Dependencies:** Raylib `6.0` (auto-located via `-DRAYLIB_SDK_DIR=...`), Dear ImGui `v1.91.8` & `rlImGui` (fetched automatically via CMake `FetchContent`), ONNX Runtime `v1.31.0` (resolved from `external/onnxruntime`, `-DONNXRUNTIME_DIR=...`, or fetched automatically via NuGet feed).
- **Python Environment ($\ge 3.10$):** `numpy`, `pandas`, `scipy`, `matplotlib`, `scikit-learn`, `torch`, `onnx`, `onnxruntime`, `gymnasium`.

### 15.2 Building from Source

#### Windows (MSVC Developer Command Prompt — ARM64 / x64)
```powershell
# Configure and build (Debug or Release)
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build --parallel

# Optional Release build for benchmarking
cmake -B build-rel -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build-rel --parallel
```

#### Linux (Ubuntu / GCC-14) + Sanitizer Builds
```bash
cmake -B build -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug \
  -DRAYLIB_SDK_DIR="/path/to/raylib_sdk" \
  -DCMAKE_C_COMPILER=gcc-14 \
  -DCMAKE_CXX_COMPILER=g++-14
cmake --build build --parallel

# With AddressSanitizer + UndefinedBehaviorSanitizer
cmake -B build-asan -G Ninja \
  -DCMAKE_BUILD_TYPE=Debug \
  -DENABLE_SANITIZER=ON \
  -DRAYLIB_SDK_DIR="/path/to/raylib_sdk" \
  -DCMAKE_C_COMPILER=gcc-14 \
  -DCMAKE_CXX_COMPILER=g++-14
cmake --build build-asan --parallel
```

### 15.3 Running Verification Suites
```bash
# C++ GoogleTest suite (241 tests across 22 suites)
ctest --test-dir build --output-on-failure

# Linux runtime library path if testing dynamically outside IDE:
# export LD_LIBRARY_PATH="$PWD/build/lib:$PWD/build/bin:$LD_LIBRARY_PATH"
# ASAN_OPTIONS="detect_leaks=0:abort_on_error=1" UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=1" ctest --test-dir build-asan --output-on-failure

# Python unit tests (Gymnasium / C-ABI integration)
python -m unittest tests/test_traffic_signal_env.py
```

### 15.4 Reproducing All Pipelines

```bash
# 1. Interactive GUI / Debug Overlays / Headless CLI
./build/bin/syntraq --controller coordinated --routing traffic-aware --scenario rush
./build/bin/syntraq --headless --duration 120 --seed 42 --scenario high --controller adaptive --csv summary.csv

# 2. ML Dataset Generation, Leakage-Free Preprocessing, Training & ONNX Export
./build/bin/syntraq_generate_dataset --runs 5 --duration 120 --interval 1.0 --output data/dataset/raw_traffic_data.csv
python scripts/preprocess_dataset.py --input data/dataset/raw_traffic_data.csv --output-dir data/dataset/processed
python scripts/train_prediction_model.py --target target_queue_15s --seed 42
python scripts/train_pytorch_mlp.py --epochs 120 --batch-size 32 --lr 0.003
python scripts/export_onnx_model.py

# 3. Single-Intersection DQN Training & ONNX Policy Export
python scripts/train_rl_agent.py --episodes 50 --duration 180.0 --scenario Medium
python scripts/export_rl_onnx.py

# 4. Full Reproducible Experiment Sweep & Statistical Charts
./build/bin/syntraq_run_reproducible_experiments --parallel --duration 120 \
  --seeds 42,101,202,303,404 --scenarios low,medium,high,rush \
  --controllers fixed,adaptive,rl,coordinated --routing static,traffic_aware \
  --out-dir data/experiments/reproducible
python scripts/analyze_experiments.py

# 5. Performance Profiler & Dashboard (Release build recommended)
./build-rel/bin/syntraq_bench_performance --label after --csv data/perf_after.csv
python scripts/analyze_performance.py
```

---

## 16. Known Limitations & Scope Boundaries

SyntraQ is built explicitly as a deterministic research testbed. Users and reviewers should account for the following verified architectural and modeling limitations:

1. **Not Intended or Validated for Real-World Deployment:**
   SyntraQ has **zero integration** with physical field controllers (e.g., NTCIP/SCATS/SCOOT protocols), live camera/loop-detector telemetry streams, hardware fail-safe watchdogs, or safety certification standards. It must **not** be used to control real traffic infrastructure or make operational road-engineering decisions without external validation.
2. **Configuration File Parser Stub (`Config::from_file`):**
   [`src/core/config.cpp`](../src/core/config.cpp) does not yet parse JSON configuration files; calling `Config::from_file(path)` logs `[Config] JSON parsing not yet implemented; using defaults.` and returns default `Config{}`. All runtime overrides are supplied via CLI arguments, UI controls, `ExperimentConfig`, or C++ struct fields.
3. **Single-Intersection RL Policy Generalization Gap:**
   The shipped `models/traffic_signal_dqn.onnx` agent was trained strictly on an isolated 4-way intersection (`make_single_intersection_map`) under Medium traffic without neighbor coordination awareness. While it achieves `-51.1%` waiting time reduction on that single junction, applying the same local policy unadapted to all 12 junctions of a `4×3` grid across Low–Rush Hour demands causes uncoordinated platoon arrivals and ranks 4th (`3.75`) behind `Coordinated` (`1.77`) and `Adaptive` (`2.00`). Multi-agent RL (MARL) or neighbor-augmented state spaces remain future work.
4. **Simplified Microscopic Physics & Multi-Class Absence:**
   - Motion is 1D longitudinal along each directed edge (`progress_m`); **regular vehicles do not perform mid-link lane changes** or overtaking (only `Emergency` units dynamically choose less-occupied target lanes upon junction entry).
   - Fleet heterogeneity is limited to `Regular` cars and `Emergency` vehicles; there are no heavy trucks, transit buses with stops, bicycles, or pedestrian crosswalk interactions.
   - Vehicle routes are assigned once at spawn time (emergency rerouting acts through `TrafficAwareRouting` cost updates for newly spawned/routed trips rather than dynamic mid-trip re-planning on already-en-route regular vehicles).
5. **Two-Phase Signal Abstraction & Synthetic Topologies:**
   - Default intersection controllers group incoming approaches into simplified orthogonal phases (`NS` vs. `EW`) without dedicated protected left-turn arrows or NEMA dual-ring barrier timing.
   - Built-in maps (`make_test_map`, `make_grid_network`) are idealized orthogonal Manhattan grids with constant `50 km/h` speed limits; there is currently no OpenStreetMap (OSM) or SUMO `.net.xml` parser for importing real city road geometry or empirical O-D demand tables.
6. **Offline Predictive Loop Coupling:**
   `TrafficPredictor` (`TrafficMLP` ONNX model) and `RLPolicyInference` are both independently benchmarked and tested in C++, and `TrafficAwareRoadCost` supports external `DelayProvider` callbacks; however, by default `TrafficAwareRouting` computes analytical queuing-theory delays ($T = Q \cdot 2.0 / N_{\text{lanes}}$) rather than invoking the global `TrafficPredictor` ONNX network inside every edge-cost evaluation.
7. **Sanitizer Leak Suppression & Dependency Mirroring:**
   - On Linux CI, `sanitizer-linux` runs with `ASAN_OPTIONS="detect_leaks=0:abort_on_error=1"` because prebuilt third-party ONNX Runtime shared libraries are uninstrumented for LeakSanitizer; AddressSanitizer and UndefinedBehaviorSanitizer checks remain active across all C++ code.
   - Upstream ONNX Runtime `v1.31.0` C/C++ packages are fetched via Microsoft's NuGet package feed (`Microsoft.ML.OnnxRuntime`) when `external/onnxruntime` is absent.
