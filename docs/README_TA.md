<div align="center">
<img src="../assets/syntraq_banner_ta.png" alt="SyntraQ Logo"/>
<h1>சிந்த்ராQ</h1>

**AI அடிப்படையிலான நகர்ப்புற போக்குவரத்து சிமுலேஷன் & மேம்படுத்தல் இயந்திரம்**

[English](../README.md) | தமிழ் | [简体中文](README_ZH.md) | [हिन्दी](README_HI.md) | [Bahasa Indonesia](README_ID.md)

[![Version](https://img.shields.io/badge/Release-v1.0.0-0969da)](../CMakeLists.txt)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus)](https://en.cppreference.com/w/cpp/20)
[![Build](https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-064F8C?logo=cmake)](../CMakeLists.txt)
[![CI](https://img.shields.io/badge/CI-Linux%20%7C%20Win%20x64%2Fx86%2FARM64%20%7C%20macOS-2ea44f?logo=githubactions)](../.github/workflows/ci.yml)
[![Sanitizers](https://img.shields.io/badge/Sanitizers-ASan%20%2B%20UBSan-success)](../.github/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](../LICENSE)
</div>

**சிந்த்ராQ என்றால் என்ன:** **C++20**-இல் உருவாக்கப்பட்ட, துல்லியமான (deterministic) மற்றும் headless முறையில் இயங்கக்கூடிய நகர்ப்புற போக்குவரத்து சிமுலேஷன் (simulation) மற்றும் மேம்படுத்தல் இயந்திரம். இதில் **Raylib 6.0 + Dear ImGui** நேரலை காட்சிப்படுத்தல், **PyTorch** ML/RL பயிற்சிப் பணிப்பாய்வுகள் மற்றும் நேரடி **ONNX Runtime** C++ inference ஆகியவை ஒருங்கிணைக்கப்பட்டுள்ளன.

![SyntraQ Live Simulation Demo](syntraq_demo.gif)

**இது ஏன் சுவாரஸ்யமானது:** உண்மையான நகர்ப்புற சாலைகளில் பல சிக்கல்கள் ஒன்றோடொன்று இணைந்திருக்கும் — சிக்னல் மாற்றங்களால் வாகனக் கூட்டங்களில் திடீர் நெரிசல் அலைகள் உருவாகும், வரிசை நீண்டு முந்தைய சந்திப்புகளை (upstream junctions) அடைக்கும், நிலையான GPS வழிகள் வாகனங்களை ஒரே நெரிசல் பாதையில் தள்ளும், மேலும் அவசர ஊர்திகள் சிவப்பு விளக்குகளில் சிக்கிக்கொள்ளும். சிந்த்ராQ பாரம்பரிய போக்குவரத்து கட்டுப்பாடு (`FixedTime`, queue-actuated `Adaptive`, coordinated green waves), Double DQN reinforcement learning, சூழ்நிலைக்கேற்ற dynamic routing மற்றும் அவசர ஊர்தி முன்னுரிமைப் பாதைகள் ஆகிய அனைத்தையும் நொடிக்கு மில்லியன் கணக்கான வாகன-நிகழ்வுகளைக் கையாளும் ஒரே தளத்தில் ஒன்றிணைக்கிறது.

**பயன்படுத்தப்படும் தொழில்நுட்பங்கள்:** `C++20` · `CMake + Ninja` · `Raylib 6.0` · `Dear ImGui` · `PyTorch` · `Gymnasium (ctypes C ABI)` · `ONNX Runtime (C++ API)` · `GoogleTest` · `Pandas / SciPy / Matplotlib` · `GitHub Actions (ASan + UBSan)`

| நிலையான UI அமைப்பு (`1600×900`) | காட்சிப் பிழைத்திருத்த அடுக்குகள் (Debug Overlays) |
| :---: | :---: |
| ![Interactive Layout](layout_1600x900.png) | ![Visual Debugging Overlays](ui_debug_overlays.png) |

**முக்கிய அளவிடப்பட்ட முடிவுகள்:**
- **இயந்திர வேகம்:** **`5.13M vehicles/s`** (4×3 Rush Hour-இல் `13.33 µs/tick`; மேம்படுத்தலுக்குப் பிறகு **`4.29×–7.77×`** வேகம்) மற்றும் **`0.47 µs/agent`** batched `[N, 12]` ONNX RL inference (**`36.3×`** வேக உயர்வு).
- **சிக்னல் மேம்படுத்தல்:** 160 multi-seed சோதனைகளில் **Coordinated கட்டுப்பாடு** முதலிடம் (**#1**) பிடித்தது (Fixed-Time உடன் ஒப்பிடுகையில் Rush Hour காத்திருப்பு நேரம் **`-34.3%`** குறைவு); தனி 4-வழிச் சந்திப்பில் **Double DQN** காத்திருப்பு நேரத்தை **`-51.1%`** குறைத்து **`4.8×` குறைவான மாறுபாட்டை (variance)** தந்தது.
- **வழித்தடம் & அவசர முன்னுரிமை:** **Traffic-Aware Routing** காத்திருப்பு நேரத்தை **`-47.6%`** வரை குறைத்து பயண நிறைவுகளை **`+80.0%`** அதிகரித்தது; **Emergency Priority** அவசர ஊர்தி காத்திருப்பு நேரத்தை **`0.0s`** (**`-100%`**) ஆக்கி, நெரிசலின்றி **`-30.5%`** விரைவான பயணத்தை உறுதி செய்தது.
- **போக்குவரத்து கணிப்பு:** வெறும் **`20.3 KB`** அளவுள்ள `TrafficMLP` மாதிரி `+15s` எதிர்கால வரிசை நீளத்தை **`Test R² = 0.8919`** (`RMSE = 2.56 veh`) துல்லியத்துடன் கணிக்கிறது.

**3 கட்டளைகளில் இயக்கவும்:**
```powershell
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build --parallel
.\build\bin\syntraq.exe --scenario emergency --controller coordinated --routing traffic-aware
```

---

## சிறப்பம்சங்கள் (Feature Overview)

- **துல்லியமான Fixed-Timestep சிமுலேஷன் ($\Delta t = 0.10\,\text{s}$):** வரைகலை (rendering) சார்பற்ற `syntraq_core` நூலகம்; ஒரே `std::mt19937` seed கொடுத்தால் GUI, CLI மற்றும் regression சோதனைகளில் முற்றிலும் ஒரே மாதிரியான முடிவுகள் கிடைக்கும்.
- **மோதலற்ற நுண்ணிய இயக்கவியல் (Collision-Free Kinematics):** `96-byte` அளவிலான `Vehicle` மாதிரி — safe car-following வேகக் கட்டுப்பாடு, திருப்பங்களில் வேகக் குறைப்பு, சிவப்பு விளக்கு நிறுத்தக் கோடு மற்றும் சந்திப்பு நுழைவுக்கான $O(1)$ spatial lane-bucket சோதனைகள்.
- **நிகழ்நேரத்தில் மாற்றக்கூடிய 4 சிக்னல் கட்டுப்பாட்டாளர்கள்:**
  - `FixedTimeController`: நிலையான நேர அட்டவணையில் இயங்கும் பச்சை/மஞ்சள்/அனைத்து-சிவப்பு சுழற்சி.
  - `AdaptiveController`: வரிசை நீளத்திற்கேற்ப பச்சை நேரத்தை நீட்டித்தல், வாகனங்கள் இல்லாதபோது முன்கூட்டியே முடித்தல் (`ShortenPhase`), மற்றும் `20 s` எதிர்பக்க காத்திருப்புப் பாதுகாப்பு.
  - `CoordinatedController` + `NetworkCoordinationManager`: முந்தைய சந்திப்பிலிருந்து வரும் வாகனக் கூட்டத்திற்கான green-wave நீட்டிப்பு (`ETA <= 6.0s`) மற்றும் அடுத்த சாலையில் வரிசை நிரம்பும்போது தடுப்பு (`Q >= 5` அல்லது occupancy `>= 60%`).
  - `RLController`: ONNX Double DQN inference (`12D -> [Maintain, Switch]`); மாதிரி இல்லாதபோது (`--no-model`) பாதுகாப்பான heuristic முறைக்கு தானாக மாறும்.
- **டைனமிக் வழித்தடம் & அவசர முன்னுரிமைப் பாதைகள்:** `Dijkstra`, `A*` மற்றும் multi-threaded `find_routes_parallel`, `TrafficAwareRoadCost` (தூரம் + நெரிசல் + வரிசை தாமதம்), `120 m` அவசர ஊர்தி கண்டறிதல், மாற்றுப்பாதை திருப்புதல் (`+500` penalty) மற்றும் தடையற்ற வழித் தேர்வு.
- **ML தரவு, PyTorch பயிற்சி & ONNX Runtime:** `+15s / +30s` எதிர்கால இலக்குகளுடன் 26-feature தரவுச் சேகரிப்பு, data leakage இல்லாத run-disjoint பிரிப்பு, PyTorch `TrafficMLP` + Double DQN பயிற்சி, Opset 17 ONNX ஏற்றுமதி மற்றும் PIMPL C++ wrappers (`TrafficPredictor`, `RLPolicyInference`).
- **மீண்டும் உருவாக்கக்கூடிய சோதனை & செயல்திறன் கருவிகள்:** Multi-threaded `ExperimentRunner` (CSV/JSON மற்றும் Student-$t$ 95% confidence intervals) மற்றும் Release செயல்திறன் அளவீடு (`syntraq_bench_performance`).

---

## கட்டமைப்பு வரைபடம் (Architecture Diagram)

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

        SIG -->|"Batched N x 12 Tensor"| ORT
        MET -->|26-Feature CSV| PY
        PY -->|Opset 17 .onnx| ORT
        PY <-->|ctypes| CAPI <--> CORE
    end

    CLI --> SIM
```

முழுமையான கணிதச் சமன்பாடுகள், MDP விவரங்கள் மற்றும் தரவு அமைப்புகள் **[technical_documentation.md](technical_documentation.md)** ஆவணத்தில் உள்ளன.

---

## நிறுவல் (Installation)

### தொகுக்கப்பட்ட மென்பொருள் (Prebuilt Binaries — பரிந்துரைக்கப்படுகிறது)
**[Releases](https://github.com/vk22006/syntraq/releases)** பக்கத்திலிருந்து உங்கள் கணினிக்குரிய தொகுப்பை (**Windows** `x64` / `x86` / `ARM64`, **Linux** `x64`, **macOS**) பதிவிறக்கி extract செய்து `./syntraq` (அல்லது `syntraq.exe`) இயக்கவும். தேவையான runtime நூலகங்கள், `assets/`, `models/`, மற்றும் `configs/` அனைத்தும் உள்ளேயே இணைக்கப்பட்டுள்ளன.

<details>
<summary><strong>மூலக் குறியீட்டிலிருந்து உருவாக்க (Build from Source)</strong> (C++20, CMake ≥ 3.25, Ninja)</summary>

```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
./build/bin/syntraq   # Windows-இல் .\build\bin\syntraq.exe
```

தேவையான துணை நூலகங்கள் (`Dear ImGui`, `rlImGui`, `GoogleTest`, `ONNX Runtime`, மற்றும் `Raylib 6.0` fallback) கணினியில் இல்லையெனில் தானாகவே பதிவிறக்கப்படும். Linux/macOS தொகுப்புகள் மற்றும் ASan/UBSan sanitizer அமைப்புகளுக்கு [Technical Documentation — Section 15](technical_documentation.md#15-reproducibility-instructions) பார்க்கவும்.

</details>

<details>
<summary><strong>CLI கட்டளை விருப்பங்கள் (<code>syntraq</code>)</strong></summary>

| விருப்பம் (Flag) | விளக்கம் |
|---|---|
| `--headless`, `-h` | GUI சாளரம் இல்லாமல் இயக்க (benchmarks & batch சோதனைகளுக்கு) |
| `--duration`, `-d <sec>` | சிமுலேஷன் இயங்க வேண்டிய மொத்த வினாடிகள் |
| `--seed <uint>` | ஒரே மாதிரியான முடிவுகளுக்கான நிலையான RNG seed |
| `--scenario`, `-s <preset>` | `low`, `med`, `high`, `rush`, `emergency` |
| `--controller`, `-c <type>` | `fixed`, `adaptive`, `rl`, `coordinated` |
| `--routing <mode>` | `static`, `traffic-aware` |
| `--rl-model <path>` / `--no-model` | தனிப்பயன் `.onnx` DQN பாதை அல்லது heuristic மாற்று முறை |
| `--emergency` / `--no-preemption` / `--no-rerouting` | அவசர ஊர்தியை அனுப்ப அல்லது preemption / மாற்றுப்பாதையை இயக்க/நிறுத்த |
| `--preemption-dist <m>` | சந்திப்பிற்கு முன் கண்டறியும் தூரம் மீட்டரில் (இயல்புநிலை: `120.0`) |
| `--csv <path>` / `--csv-timeseries <path>` | சுருக்க அறிக்கை அல்லது ஒவ்வொரு tick-க்கான CSV தரவை ஏற்றுமதி செய்ய |
| `--training-data <path>` | 26-feature + `+15s / +30s` பயிற்சி CSV தரவை ஏற்றுமதி செய்ய |
| `--screenshot <path>` / `--debug-overlays` | PNG படம் எடுக்க அல்லது routes/queues/phase/ID overlays உடன் தொடங்க |
| `--capture-frames <dir> <count>` | நேரலை இயக்கத்திலிருந்து தொடர் PNG படங்களைச் சேமிக்க |

</details>

---

## சோதனை முடிவுகள் (Experiment Results)

நிலையான 12-சந்திப்பு `4×3` வரைபடத்தில் **160 சோதனை ஓட்டங்களில்** (`4 controllers × 4 scenarios × 2 routing strategies × 5 seeds`, தலா `120 s`) எடுக்கப்பட்ட முடிவுகள் ([முழு அறிக்கை](experiments/experiment_analysis_report.md)):

| தரம் | கட்டுப்பாட்டாளர் (Controller) | ஒருங்கிணைந்த மதிப்பெண் | சராசரி காத்திருப்பு (s) | சராசரி பயண நேரம் (s) | Throughput (veh/h) | நெரிசல் % |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| **1** | **Coordinated** | **1.77** | **`7.32 ± 0.32`** | `43.82 ± 1.22` | `1479.3 ± 278.1` | **`14.0%`** |
| **2** | **Adaptive** | `2.00` | `7.43 ± 0.40` | `43.72 ± 1.22` | **`1492.0 ± 277.8`** | `14.4%` |
| **3** | **FixedTime** | `2.48` | `7.78 ± 0.53` | `42.35 ± 1.39` | `1324.9 ± 243.5` | `15.7%` |
| **4** | **ReinforcementLearning** | `3.75` | `10.72 ± 1.00` | `44.01 ± 1.74` | `1265.7 ± 234.2` | `23.1%` |

### துணை அமைப்புகளின் மதிப்பீடு

| சோதனை | சூழல் | முக்கிய முடிவு | அறிக்கை |
|---|---|---|---|
| **Single-Intersection DQN RL** | தனி 4-வழிச் சந்திப்பு, Medium, 10 seeds | காத்திருப்பு **`-51.1%`** (`6.88s` vs `14.08s`), **`4.8×`** குறைந்த மாறுபாடு | [RL Evaluation](analysis/rl_controller_evaluation.md) |
| **Traffic-Aware vs. Static Routing** | Med/High/Rush நெரிசல் பாதைகள் | காத்திருப்பு **`-47.6%`** வரை குறைவு, **`+80.0%`** பயண நிறைவு | [Routing Comparison](analysis/routing_strategy_comparison.md) |
| **Network Coordination Corridor** | Rush Hour-இல் 3-சந்திப்புப் பாதை | Fixed-Time உடன் ஒப்பிடுகையில் **`-34.3%`** காத்திருப்பு, **`-14.6%`** பயண நேரம் | [Coordination Report](analysis/network_coordination_comparison.md) |
| **Emergency Priority Corridor** | சிக்னல் முன்னுரிமை + மாற்றுப்பாதை | **`0.0s`** அவசரக் காத்திருப்பு (**`-100%`**), **`-30.5%`** பயண நேரம், deadlock இல்லை | [Emergency Report](analysis/emergency_priority_comparison.md) |
| **Queue Prediction (`TrafficMLP`)** | +15s முன்னறிவிப்பு, run-disjoint split | **`Test R² = 0.8919`**, `RMSE = 2.56 veh`, `20.3 KB` ONNX அளவு | [MLP Report](analysis/mlp_evaluation_report.md) |

![Controller Benchmark Dashboard](experiments/charts/controller_performance_dashboard.png)

---

## செயல்திறன் அளவீடுகள் (Benchmark Results)

**Release (`MSVC ARM64 /O2 /Ob2 /DNDEBUG`)** நிலையில் `syntraq_bench_performance` மூலம் அளவிடப்பட்டது ([முழு அறிக்கை](analysis/performance_optimization_report.md)):

| பணிச்சுமை / துணை அமைப்பு | முன்பு | மேம்படுத்தலுக்குப் பிறகு | வேக உயர்வு |
|---| :---: | :---: | :---: |
| **W1: 4×3 Rush Hour (Mean Tick / Throughput)** | `74.29 µs` (`0.92M veh/s`) | **`13.33 µs` (`5.13M veh/s`)** | **5.57×** |
| **W2: 10×10 Grid, 500v (Mean / p95 Tick)** | `956.82 µs` / `1,958.36 µs` | **`123.17 µs` / `134.67 µs`** | **7.77× / 14.54×** |
| **W3: 12×12 Stress, 1200v (Mean Tick / RSS)** | `1,304.40 µs` / `13.9 MB` | **`303.73 µs` / `11.4 MB`** | **4.29×** (`-2.5 MB`) |
| **W4: 6×6 Multi-RL ONNX, 300v (Mean / p95)** | `439.29 µs` / `1,357.31 µs` | **`67.66 µs` / `123.08 µs`** | **6.49× / 11.03×** |
| **A* 50×50 Grid (Sequential / Parallel MT)** | `618.24 µs` | **`41.44 µs` / `32.52 µs`** | **14.92× / 19.01×** |
| **StaticRouting 25×25 (Cached O-D Hit)** | `94.41 µs` | **`0.61 µs`** | **154.16×** |
| **ONNX Batch-36 RL Inference (`predictBatchFlat`)** | `617.89 µs` (`17.16 µs/agent`) | **`17.01 µs` (`0.47 µs/agent`)** | **36.32×** |

![Before vs After Optimization Dashboard](analysis/charts/performance_optimization_benchmark.png)

---

## சோதனைகளை மீண்டும் உருவாக்குதல் (Reproducibility)

அனைத்து சோதனைகள், தரவுகள், AI மாதிரிகள் மற்றும் செயல்திறன் அளவீடுகள் முழுமையாக script செய்யப்பட்டுள்ளன:

```bash
# 1. முழு சோதனைத் தொகுப்பை இயக்கவும் (241 C++ GoogleTest + 6 Python unittest)
ctest --test-dir build --output-on-failure
python -m unittest tests/test_traffic_signal_env.py

# 2. 160-run சோதனைகளை மீண்டும் இயக்கவும்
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

# 3. ML தரவு உருவாக்கம், பயிற்சி & ONNX ஏற்றுமதி
./build/bin/syntraq_generate_dataset --runs 5 --duration 120 --interval 1.0 --output data/dataset/raw_traffic_data.csv
python scripts/preprocess_dataset.py --input data/dataset/raw_traffic_data.csv --output-dir data/dataset/processed
python scripts/train_pytorch_mlp.py --epochs 120 --batch-size 32 --lr 0.003
python scripts/export_onnx_model.py

# 4. RL DQN பயிற்சி, ONNX ஏற்றுமதி & Release benchmark
python scripts/train_rl_agent.py --episodes 50 --duration 180.0 --scenario Medium
python scripts/export_rl_onnx.py
./build-rel/bin/syntraq_bench_performance --label after --csv data/perf_after.csv
python scripts/analyze_performance.py
```

### Continuous Integration (CI)
GitHub Actions ([`ci.yml`](../.github/workflows/ci.yml)) **Linux (GCC-14)**, **Linux ASan + UBSan**, **Windows x64/x86/ARM64 (MSVC)**, மற்றும் **macOS (AppleClang)** ஆகிய தளங்களில் தானாக build செய்து சோதனைகளை இயக்குகிறது. புதிய tag (`v*.*.*`) சேர்க்கப்படும்போது [`release.yml`](../.github/workflows/release.yml) அனைத்து இயங்குதளங்களுக்கான Release கோப்புகளைத் தானாகவே உருவாக்கும்.

---

## வரம்புகள் (Limitations)

சிந்த்ராQ என்பது ஒரு **ஆராய்ச்சி மற்றும் சிமுலேஷன் தளம் மட்டுமே** — இதில் நிஜ உலக சிக்னல் வன்பொருள் அல்லது சென்சார் இணைப்புகள் இல்லை; நேரடி சாலைக் கட்டுப்பாட்டிற்கு இதைப் பயன்படுத்தக் கூடாது:

- **தனிச் சந்திப்பு RL வரம்பு:** `models/traffic_signal_dqn.onnx` மாதிரி தனி 4-வழிச் சந்திப்பில் Medium போக்குவரத்தில் மட்டுமே பயிற்சி அளிக்கப்பட்டது; 12-சந்திப்பு `4×3` வரைபடத்தில் சந்திப்புகளுக்கு இடையேயான ஒருங்கிணைப்பு இல்லாததால் `Coordinated` மற்றும் `Adaptive` விடப் பின்தங்குகிறது.
- **JSON Config Stub:** [`Config::from_file`](../src/core/config.cpp) தற்போது இயல்புநிலை `Config{}` மதிப்புகளையே பயன்படுத்துகிறது; மாற்றங்களுக்கு CLI flags அல்லது `ExperimentConfig` பயன்படுத்தவும்.
- **எளிமைப்படுத்தப்பட்ட வாகன இயக்கம்:** சாதாரண வாகனங்கள் தங்களுக்கு ஒதுக்கப்பட்ட lane-இல் மட்டுமே நேராகச் செல்லும் (அவசர ஊர்திகள் மட்டுமே சந்திப்பில் காலியான lane-ஐத் தேர்ந்தெடுக்கும்); பாதசாரிகள் மற்றும் தனி இடது-திருப்ப அம்பு சிக்னல்கள் இதில் இல்லை.
- **செயற்கை வரைபட அமைப்பு:** உள்ளமைக்கப்பட்ட சாலைகள் செவ்வக grid வடிவமைப்பைக் கொண்டவை; OpenStreetMap (OSM) அல்லது SUMO கோப்புகளை இறக்குமதி செய்யும் வசதி இன்னும் இல்லை.
- **Routing தாமதக் கணக்கீடு:** `TrafficPredictor` (+15s ONNX MLP) தனியாகச் செயல்பட்டாலும், `TrafficAwareRouting` இயல்புநிலையாக கணித வரிசை தாமதத்தையே ($T = Q \cdot 2.0\,\text{s} / N_{\text{lanes}}$) பயன்படுத்துகிறது.

---

## எதிர்காலத் திட்டம் (Roadmap)

- **Multi-Agent RL (MARL):** அருகிலுள்ள சந்திப்புகளின் தரவுகளைப் பகிர்ந்துகொள்ளும் multi-intersection RL கட்டுப்பாடு.
- **வரைபட இறக்குமதி:** OpenStreetMap (`.osm`) மற்றும் SUMO சாலை அமைப்புகளை இறக்குமதி செய்யும் வசதி.
- **முழு JSON Config ஆதரவு:** `Config::from_file()` வழியாக முழுமையான JSON அமைப்புகளைப் படித்தல்.
- **நேரலை ML Routing இணைப்பு:** `TrafficAwareRouting`-இல் `TrafficPredictor` ONNX மாதிரியை நேரடியாகப் பயன்படுத்துதல்.
- **மேம்பட்ட போக்குவரத்து விதிகள்:** சாதாரண வாகனங்களுக்கான lane மாற்றம், பாதசாரிகள் மற்றும் பொதுப் போக்குவரத்து முன்னுரிமை.

---

## ஆவணங்களின் பட்டியல்

| ஆவணம் | உள்ளடக்கம் |
|---|---|
| **[Complete Technical Documentation](technical_documentation.md)** | 16 பிரிவுகள் கொண்ட முழு தொழில்நுட்ப வழிகாட்டி |
| **[Experiment Analysis Report](experiments/experiment_analysis_report.md)** | 160-run புள்ளிவிவர ஒப்பீடு (`95% CI`) |
| **[Performance Optimization Report](analysis/performance_optimization_report.md)** | செயல்திறன், நினைவகம் & AoS vs. SoA ECS ஆய்வு |
| **[Data Generation & Features Spec](analysis/data_generation_and_features.md)** | 26-feature விவரங்கள் & data-leakage இல்லாத பிரிப்பு |
| **[PyTorch MLP Report](analysis/mlp_evaluation_report.md)** | Classical vs. Neural கணிப்பு மாதிரி மதிப்பீடு |
| **[RL Environment & Controller Reports](analysis/rl_controller_evaluation.md)** | 12D MDP, Double DQN பயிற்சி & ONNX ஒப்பீடு |
| **[Subsystem Reports](analysis/adaptive_controller_benchmark.md)** | [Adaptive](analysis/adaptive_controller_benchmark.md) · [Coordinated](analysis/network_coordination_comparison.md) · [Routing](analysis/routing_strategy_comparison.md) · [Emergency](analysis/emergency_priority_comparison.md) |

---

## பங்களிப்பு (Contributing)

இந்தத் திட்டத்திற்கு அனைத்து வகையான பங்களிப்புகளையும் நாங்கள் வரவேற்கிறோம் — பிழை அறிக்கைகள் மற்றும் ஆவண மேம்பாடுகள் முதல் புதிய கட்டுப்பாட்டு மாதிரிகள், routing வழிமுறைகள் மற்றும் செயல்திறன் மேம்பாடுகள் வரை அனைத்தும் வரவேற்கப்படுகின்றன! தொடங்குவதற்கு [CONTRIBUTING.md](../CONTRIBUTING.md) பார்க்கவும்.

---

## உரிமம் (License)

இந்தத் திட்டம் **MIT** உரிமத்தின் கீழ் வெளியிடப்பட்டுள்ளது — விவரங்களுக்கு [LICENSE](../LICENSE) பார்க்கவும்.
