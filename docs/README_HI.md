<div align="center">
<img src="../assets/syntraq_banner_hi.png" alt="SyntraQ Logo"/>
<h1>सिंट्राQ</h1>

**AI-आधारित शहरी ट्रैफ़िक सिमुलेशन और ऑप्टिमाइज़ेशन इंजन**

[English](../README.md) | [தமிழ்](README_TA.md) | [简体中文](README_ZH.md) | हिन्दी | [Bahasa Indonesia](README_ID.md)

[![Version](https://img.shields.io/badge/Release-v1.0.0-0969da)](../CMakeLists.txt)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus)](https://en.cppreference.com/w/cpp/20)
[![Build](https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-064F8C?logo=cmake)](../CMakeLists.txt)
[![CI](https://img.shields.io/badge/CI-Linux%20%7C%20Win%20x64%2Fx86%2FARM64%20%7C%20macOS-2ea44f?logo=githubactions)](../.github/workflows/ci.yml)
[![Sanitizers](https://img.shields.io/badge/Sanitizers-ASan%20%2B%20UBSan-success)](../.github/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](../LICENSE)
</div>

**सिंट्राQ क्या है:** यह **C++20** में बना एक deterministic और headless-capable शहरी ट्रैफ़िक सिमुलेशन और ऑप्टिमाइज़ेशन इंजन है। इसमें **Raylib 6.0 + Dear ImGui** का रियल-टाइम विज़ुअलाइज़ेशन, **PyTorch** ML/RL ट्रेनिंग पाइपलाइन और नेटिव **ONNX Runtime** C++ इंफ़रेंस शामिल है।

![SyntraQ Live Simulation Demo](syntraq_demo.gif)

**यह दिलचस्प क्यों है:** असली शहरी सड़कों पर हर सिस्टम एक-दूसरे को प्रभावित करता है—सिग्नल बदलने से गाड़ियों की कतारों में शॉकवेव बनती हैं, लंबी कतारें पीछे वाले चौराहों को जाम कर देती हैं, स्टैटिक GPS रूट सभी गाड़ियों को एक ही भीड़भाड़ वाले रास्ते पर भेज देते हैं, और इमरजेंसी गाड़ियाँ लाल बत्ती पर फँस जाती हैं। सिंट्राQ पारंपरिक ट्रैफ़िक कंट्रोल (`FixedTime`, queue-actuated `Adaptive`, coordinated green waves), Double DQN रिइंफ़ोर्समेंट लर्निंग, डायनामिक ट्रैफ़िक-अवेयर राउटिंग और इमरजेंसी प्रायोरिटी कॉरिडोर को एक ऐसे रीप्रोड्यूसिबल प्लेटफ़ॉर्म पर जोड़ता है जो प्रति सेकंड लाखों वाहन-अपडेट प्रोसेस कर सकता है।

**प्रयुक्त तकनीकें:** `C++20` · `CMake + Ninja` · `Raylib 6.0` · `Dear ImGui` · `PyTorch` · `Gymnasium (ctypes C ABI)` · `ONNX Runtime (C++ API)` · `GoogleTest` · `Pandas / SciPy / Matplotlib` · `GitHub Actions (ASan + UBSan)`

| स्टैंडर्ड UI लेआउट (`1600×900`) | वर्ल्ड-स्पेस विज़ुअल डिबगिंग ओवरले |
| :---: | :---: |
| ![Interactive Layout](layout_1600x900.png) | ![Visual Debugging Overlays](ui_debug_overlays.png) |

**मुख्य मापे गए परिणाम:**
- **इंजन स्पीड:** **`5.13M vehicles/s`** (4×3 Rush Hour पर `13.33 µs/tick`; प्रोफ़ाइलिंग के बाद **`4.29×–7.77×`** तेज़) और **`0.47 µs/agent`** बैच्ड `[N, 12]` ONNX RL इंफ़रेंस (**`36.3×`** स्पीडअप)।
- **सिग्नल ऑप्टिमाइज़ेशन:** 160 मल्टी-सीड नेटवर्क रन में **Coordinated कंट्रोल** पहले स्थान (**#1**) पर रहा (Fixed-Time की तुलना में Rush Hour इंतज़ार समय **`-34.3%`** कम); अकेले 4-वे चौराहे पर **Double DQN** ने इंतज़ार समय **`-51.1%`** घटाया और **`4.8×` कम वैरिएंस** दिया।
- **राउटिंग और इमरजेंसी प्रायोरिटी:** **Traffic-Aware Routing** से इंतज़ार समय **`-47.6%`** तक घटा और पूरी होने वाली यात्राएँ **`+80.0%`** बढ़ीं; **Emergency Priority** ने बिना किसी जाम के इमरजेंसी इंतज़ार **`0.0s`** (**`-100%`**) और यात्रा समय **`-30.5%`** तेज़ किया।
- **ट्रैफ़िक फोरकास्टिंग:** मात्र **`20.3 KB`** का `TrafficMLP` मॉडल `+15s` आगे की कतार लंबाई **`Test R² = 0.8919`** (`RMSE = 2.56 veh`) सटीकता के साथ अनुमानित करता है।

**3 कमांड में चलाएँ:**
```powershell
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build --parallel
.\build\bin\syntraq.exe --scenario emergency --controller coordinated --routing traffic-aware
```

---

## मुख्य विशेषताएँ (Feature Overview)

- **Deterministic Fixed-Timestep सिमुलेशन ($\Delta t = 0.10\,\text{s}$):** रेंडरिंग से अलग `syntraq_core` लाइब्रेरी; एक ही `std::mt19937` seed देने पर GUI, CLI और रिग्रेशन टेस्ट में बिल्कुल समान परिणाम मिलते हैं।
- **Collision-Free माइक्रोस्कोपिक भौतिकी:** कॉम्पैक्ट `96-byte` `Vehicle` मॉडल जिसमें safe car-following ब्रेकिंग, मोड़ पर गति नियंत्रण, स्टॉप-लाइन पालन और चौराहे पर $O(1)$ spatial lane-bucket क्लीयरेंस जाँच शामिल है।
- **रनटाइम पर स्विच होने वाले 4 सिग्नल कंट्रोलर:**
  - `FixedTimeController`: तय समय-चक्र के अनुसार ग्रीन/येलो/ऑल-रेड फ़ेज़।
  - `AdaptiveController`: कतार के आधार पर ग्रीन समय बढ़ाना, कतार खाली होने पर जल्दी स्विच (`ShortenPhase`), और `20 s` स्टार्वेशन सुरक्षा।
  - `CoordinatedController` + `NetworkCoordinationManager`: पिछले चौराहे से आ रहे काफिले के लिए green-wave एक्सटेंशन (`ETA <= 6.0s`) और आगे जाम बढ़ने पर स्पिलबैक रोकथाम (`Q >= 5` या occupancy `>= 60%`).
  - `RLController`: नेटिव ONNX Double DQN (`12D -> [Maintain, Switch]`), और मॉडल न होने (`--no-model`) पर बिना क्रैश हुए सुरक्षित heuristic फ़ॉलबैक।
- **डायनामिक राउटिंग और इमरजेंसी कॉरिडोर:** `Dijkstra` व `A*` राउटर (`find_routes_parallel` मल्टी-थ्रेडिंग सहित), टोपोलॉजी-वर्ज़न्ड कैश, `TrafficAwareRoadCost`, `120 m` इमरजेंसी प्रीएम्प्शन, सामान्य गाड़ियों के लिए डायनामिक डायवर्जन (`+500` पेनल्टी) और लेन चयन।
- **ML डेटा, PyTorch ट्रेनिंग और ONNX Runtime:** `+15s / +30s` भविष्य के लक्ष्यों के साथ 26-फ़ीचर डेटासेट, डेटा-लीकेज से मुक्त run-disjoint स्प्लिटिंग, PyTorch `TrafficMLP` व Double DQN ट्रेनिंग, Opset 17 ONNX एक्सपोर्ट और PIMPL C++ रैपर।
- **रीप्रोड्यूसिबल एक्सपेरिमेंट और बेंचमार्क:** मल्टी-थ्रेडेड `ExperimentRunner` (CSV/JSON व Student-$t$ 95% CI) और Release माइक्रोप्रोफ़ाइलर (`syntraq_bench_performance`).

---

## आर्किटेक्चर डायग्राम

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

सभी घटकों, गणितीय समीकरणों और MDP विवरणों के लिए **[technical_documentation.md](technical_documentation.md)** देखें।

---

## इंस्टॉलेशन (Installation)

### प्रीबिल्ट बाइनरीज़ (सुझाया गया विकल्प)
अपने ऑपरेटिंग सिस्टम (**Windows** `x64` / `x86` / `ARM64`, **Linux** `x64`, **macOS**) के लिए **[Releases](https://github.com/vk22006/syntraq/releases)** से आर्काइव डाउनलोड करें, अनज़िप करें और सीधे `./syntraq` (या `syntraq.exe`) चलाएँ। सभी आवश्यक लाइब्रेरीज़, `assets/`, `models/` और `configs/` इसमें पहले से शामिल हैं।

<details>
<summary><strong>सोर्स कोड से बिल्ड करें (Build from Source)</strong> (C++20, CMake ≥ 3.25, Ninja)</summary>

```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
./build/bin/syntraq   # Windows पर .\build\bin\syntraq.exe
```

यदि `Dear ImGui`, `rlImGui`, `GoogleTest`, `ONNX Runtime` या `Raylib 6.0` सिस्टम में पहले से इंस्टॉल नहीं हैं, तो CMake उन्हें स्वतः डाउनलोड/कॉन्फ़िगर कर लेगा। Linux/macOS पैकेज और ASan/UBSan फ़्लैग्स के लिए [Technical Documentation — Section 15](technical_documentation.md#15-reproducibility-instructions) देखें।

</details>

<details>
<summary><strong>CLI फ़्लैग्स संदर्भ (<code>syntraq</code>)</strong></summary>

| फ़्लैग | विवरण |
|---|---|
| `--headless`, `-h` | बिना GUI विंडो के चलाएँ (बेंचमार्क और बैच रन के लिए) |
| `--duration`, `-d <sec>` | सिमुलेशन की अवधि (सेकंड में) |
| `--seed <uint>` | रीप्रोड्यूसिबल परिणामों के लिए निश्चित RNG seed |
| `--scenario`, `-s <preset>` | `low`, `med`, `high`, `rush`, `emergency` |
| `--controller`, `-c <type>` | `fixed`, `adaptive`, `rl`, `coordinated` |
| `--routing <mode>` | `static`, `traffic-aware` |
| `--rl-model <path>` / `--no-model` | कस्टम `.onnx` DQN पथ या heuristic फ़ॉलबैक मोड |
| `--emergency` / `--no-preemption` / `--no-rerouting` | इमरजेंसी वाहन भेजें या प्रीएम्प्शन / डायवर्जन टॉगल करें |
| `--preemption-dist <m>` | चौराहे से पहले डिटेक्शन दूरी मीटर में (डिफ़ॉल्ट: `120.0`) |
| `--csv <path>` / `--csv-timeseries <path>` | समरी या हर टिक का CSV डेटा एक्सपोर्ट करें |
| `--training-data <path>` | 26-फ़ीचर + `+15s / +30s` ट्रेनिंग CSV एक्सपोर्ट करें |
| `--screenshot <path>` / `--debug-overlays` | PNG स्क्रीनशॉट लें या स्टार्टअप पर डिबग ओवरले चालू करें |
| `--capture-frames <dir> <count>` | लाइव रेंडरिंग से लगातार PNG फ़्रेम सेव करें |

</details>

---

## प्रयोग के परिणाम (Experiment Results)

डिफ़ॉल्ट 12-चौराहों वाले `4×3` ग्रिड पर **160 रन** (`4 controllers × 4 scenarios × 2 routing strategies × 5 seeds`, प्रत्येक `120 s`) का मूल्यांकन ([पूरा विश्लेषण](experiments/experiment_analysis_report.md)):

| रैंक | कंट्रोलर | कम्पोज़िट स्कोर | औसत इंतज़ार (s) | औसत यात्रा समय (s) | Throughput (veh/h) | जाम (Congestion) % |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| **1** | **Coordinated** | **1.77** | **`7.32 ± 0.32`** | `43.82 ± 1.22` | `1479.3 ± 278.1` | **`14.0%`** |
| **2** | **Adaptive** | `2.00` | `7.43 ± 0.40` | `43.72 ± 1.22` | **`1492.0 ± 277.8`** | `14.4%` |
| **3** | **FixedTime** | `2.48` | `7.78 ± 0.53` | `42.35 ± 1.39` | `1324.9 ± 243.5` | `15.7%` |
| **4** | **ReinforcementLearning** | `3.75` | `10.72 ± 1.00` | `44.01 ± 1.74` | `1265.7 ± 234.2` | `23.1%` |

### सबसिस्टम-वार मूल्यांकन

| प्रयोग | दायरा | मुख्य निष्कर्ष | रिपोर्ट |
|---|---|---|---|
| **Single-Intersection DQN RL** | अकेला 4-वे चौराहा, Medium, 10 सीड्स | इंतज़ार **`-51.1%`** (`6.88s` बनाम `14.08s`), **`4.8×`** कम वैरिएंस | [RL Evaluation](analysis/rl_controller_evaluation.md) |
| **Traffic-Aware vs. Static Routing** | Med/High/Rush भीड़भाड़ वाले रास्ते | इंतज़ार **`-47.6%`** तक कम, **`+80.0%`** पूरी हुई यात्राएँ | [Routing Comparison](analysis/routing_strategy_comparison.md) |
| **Network Coordination Corridor** | Rush Hour में 3-चौराहा कॉरिडोर | Fixed-Time की तुलना में **`-34.3%`** इंतज़ार, **`-14.6%`** यात्रा समय | [Coordination Report](analysis/network_coordination_comparison.md) |
| **Emergency Priority Corridor** | सिग्नल प्रीएम्प्शन + डायनामिक डायवर्जन | **`0.0s`** इमरजेंसी इंतज़ार (**`-100%`**), **`-30.5%`** यात्रा समय, शून्य जाम | [Emergency Report](analysis/emergency_priority_comparison.md) |
| **Queue Prediction (`TrafficMLP`)** | +15s अनुमान, run-disjoint स्प्लिट | **`Test R² = 0.8919`**, `RMSE = 2.56 veh`, `20.3 KB` ONNX आकार | [MLP Report](analysis/mlp_evaluation_report.md) |

![Controller Benchmark Dashboard](experiments/charts/controller_performance_dashboard.png)

---

## बेंचमार्क परिणाम (Benchmark Results)

**Release (`MSVC ARM64 /O2 /Ob2 /DNDEBUG`)** मोड में `syntraq_bench_performance` द्वारा प्रोफ़ाइल किया गया ([पूरी रिपोर्ट](analysis/performance_optimization_report.md)):

| वर्कलोड / सबसिस्टम | पहले | बाद में | स्पीडअप |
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

## प्रयोगों को दोहराने के निर्देश (Reproducibility)

सभी टेस्ट, डेटासेट, मॉडल ट्रेनिंग और बेंचमार्क पूरी तरह स्क्रिप्टेड हैं:

```bash
# 1. पूरा टेस्ट सूट चलाएँ (241 C++ GoogleTest + 6 Python unittest)
ctest --test-dir build --output-on-failure
python -m unittest tests/test_traffic_signal_env.py

# 2. 160-run मल्टी-कंट्रोलर और राउटिंग बेंचमार्क दोहराएँ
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

# 3. ML डेटासेट, ट्रेनिंग और ONNX एक्सपोर्ट दोहराएँ
./build/bin/syntraq_generate_dataset --runs 5 --duration 120 --interval 1.0 --output data/dataset/raw_traffic_data.csv
python scripts/preprocess_dataset.py --input data/dataset/raw_traffic_data.csv --output-dir data/dataset/processed
python scripts/train_pytorch_mlp.py --epochs 120 --batch-size 32 --lr 0.003
python scripts/export_onnx_model.py

# 4. RL DQN ट्रेनिंग, ONNX एक्सपोर्ट और Release बेंचमार्क चलाएँ
python scripts/train_rl_agent.py --episodes 50 --duration 180.0 --scenario Medium
python scripts/export_rl_onnx.py
./build-rel/bin/syntraq_bench_performance --label after --csv data/perf_after.csv
python scripts/analyze_performance.py
```

### Continuous Integration मैट्रिक्स
GitHub Actions ([`ci.yml`](../.github/workflows/ci.yml)) **Linux (GCC-14)**, **Linux ASan + UBSan**, **Windows x64/x86/ARM64 (MSVC)** और **macOS (AppleClang)** पर लगातार बिल्ड और टेस्ट चलाता है। टैग (`v*.*.*`) पुश करने पर [`release.yml`](../.github/workflows/release.yml) स्वतः सभी प्लेटफ़ॉर्म के लिए Release बाइनरीज़ और ड्राफ़्ट रिलीज़ नोट्स तैयार करता है।

---

## सीमाएँ (Limitations)

सिंट्राQ केवल एक सिमुलेशन और शोध प्लेटफ़ॉर्म है—इसमें असली ट्रैफ़िक हार्डवेयर या लाइव सेंसर के कोई इंटरफ़ेस नहीं हैं और इसे वास्तविक सड़कों पर लागू नहीं किया जाना चाहिए:

- **सिंगल-इंटरसेक्शन RL सीमा:** `models/traffic_signal_dqn.onnx` को केवल एक अलग 4-वे चौराहे पर Medium ट्रैफ़िक में ट्रेन किया गया है; बिना मल्टी-एजेंट समन्वय के 12-चौराहों वाले `4×3` ग्रिड पर यह `Coordinated` और `Adaptive` से पीछे रहता है।
- **JSON Config Stub:** [`Config::from_file`](../src/core/config.cpp) अभी डिफ़ॉल्ट `Config{}` लौटाता है; कस्टम सेटिंग्स के लिए CLI फ़्लैग्स या `ExperimentConfig` उपयोग करें।
- **सरल माइक्रोस्कोपिक नियम:** सामान्य वाहन अपनी ही लेन में आगे बढ़ते हैं (मिड-लिंक लेन बदलाव नहीं करते; केवल इमरजेंसी गाड़ियाँ चौराहे पर खाली लेन चुनती हैं); पैदल यात्री और प्रोटेक्टेड लेफ़्ट-टर्न फ़ेज़ मॉडल नहीं किए गए हैं।
- **सिंथेटिक ग्रिड टोपोलॉजी:** बिल्ट-इन मैप आयताकार ग्रिड हैं; OpenStreetMap (OSM) या SUMO मैप इम्पोर्टर अभी उपलब्ध नहीं है।
- **राउटिंग में एनालिटिकल डिले:** `TrafficPredictor` (+15s ONNX MLP) अलग से कार्य करता है, लेकिन `TrafficAwareRouting` डिफ़ॉल्ट रूप से कतार सिद्धांत ($T = Q \cdot 2.0\,\text{s} / N_{\text{lanes}}$) का उपयोग करता है।

---

## रोडमैप (Roadmap)

- **Multi-Agent RL (MARL):** पड़ोसी चौराहों की जानकारी साझा करने वाले ग्राफ़/अटेंशन-आधारित MARL मॉडल।
- **मैप और डिमांड इम्पोर्टर:** OpenStreetMap (`.osm`) और SUMO पार्सर तथा समय-परिवर्ती Origin-Destination मैट्रिक्स।
- **पूर्ण JSON कॉन्फ़िगरेशन:** डिक्लेरेटिव परिदृश्यों के लिए पूर्ण `Config::from_file()` JSON पार्सर।
- **लाइव ML-राउटिंग इंटीग्रेशन:** `TrafficAwareRouting` के भीतर `TrafficPredictor` ONNX `DelayProvider` का वैकल्पिक उपयोग।
- **विस्तृत वाहन व्यवहार:** सामान्य वाहनों के लिए लेन चेंजिंग, प्रोटेक्टेड लेफ़्ट टर्न और पैदल/पब्लिक ट्रांज़िट वर्ग।

---

## दस्तावेज़ सूची (Documentation Index)

| दस्तावेज़ | विवरण |
|---|---|
| **[Complete Technical Documentation](technical_documentation.md)** | 16 खंडों वाला संपूर्ण तकनीकी संदर्भ |
| **[Experiment Analysis Report](experiments/experiment_analysis_report.md)** | 160-रन सांख्यिकीय तुलना (`95% CI`) |
| **[Performance Optimization Report](analysis/performance_optimization_report.md)** | प्रोफ़ाइलिंग, मेमोरी और AoS बनाम SoA ECS अध्ययन |
| **[Data Generation & Features Spec](analysis/data_generation_and_features.md)** | 26-फ़ीचर स्कीमा और लीकेज-मुक्त स्प्लिटिंग |
| **[PyTorch MLP Report](analysis/mlp_evaluation_report.md)** | क्लासिकल बनाम न्यूरल प्रेडिक्टर मूल्यांकन |
| **[RL Environment & Controller Reports](analysis/rl_controller_evaluation.md)** | 12D MDP, Double DQN और ONNX समतुल्यता |
| **[Subsystem Reports](analysis/adaptive_controller_benchmark.md)** | [Adaptive](analysis/adaptive_controller_benchmark.md) · [Coordinated](analysis/network_coordination_comparison.md) · [Routing](analysis/routing_strategy_comparison.md) · [Emergency](analysis/emergency_priority_comparison.md) |

---

## योगदान (Contributing)

हम इस प्रोजेक्ट में हर तरह के योगदान का स्वागत करते हैं — बग रिपोर्ट और डॉक्यूमेंटेशन से लेकर नए कंट्रोलर्स, राउटिंग रणनीतियों और परफॉर्मेंस सुधारों तक! शुरुआत करने के लिए [CONTRIBUTING.md](../CONTRIBUTING.md) देखें।

---

## लाइसेंस (License)

यह प्रोजेक्ट **MIT** लाइसेंस के अंतर्गत जारी किया गया है — पूर्ण शर्तों के लिए [LICENSE](../LICENSE) देखें।
