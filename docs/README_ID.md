<div align="center">
<img src="../assets/syntraq_banner.png" alt="SyntraQ Logo"/>
<h1>SyntraQ</h1>

**Mesin Simulasi & Optimasi Lalu Lintas Perkotaan Berbasis AI**

[English](../README.md) | [தமிழ்](README_TA.md) | [简体中文](README_ZH.md) | [हिन्दी](README_HI.md) | Bahasa Indonesia

[![Version](https://img.shields.io/badge/Release-v1.0.0-0969da)](../CMakeLists.txt)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus)](https://en.cppreference.com/w/cpp/20)
[![Build](https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-064F8C?logo=cmake)](../CMakeLists.txt)
[![CI](https://img.shields.io/badge/CI-Linux%20%7C%20Win%20x64%2Fx86%2FARM64%20%7C%20macOS-2ea44f?logo=githubactions)](../.github/workflows/ci.yml)
[![Sanitizers](https://img.shields.io/badge/Sanitizers-ASan%20%2B%20UBSan-success)](../.github/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](../LICENSE)
</div>

**Apa itu SyntraQ:** Mesin simulasi dan optimasi lalu lintas perkotaan berbasis **C++20** yang deterministik serta mendukung eksekusi *headless*, dilengkapi visualisasi *real-time* **Raylib 6.0 + Dear ImGui**, pipeline pelatihan ML/RL **PyTorch**, dan inferensi C++ native melalui **ONNX Runtime**.

![SyntraQ Live Simulation Demo](syntraq_demo.gif)

**Mengapa Proyek Ini Menarik:** Lalu lintas perkotaan nyata memiliki dinamika umpan balik yang saling terkait—perubahan fase lampu memicu gelombang kejut antrean, luapan antrean (*spillback*) memblokir persimpangan di belakangnya, rute GPS statis menumpuk kendaraan di titik macet, dan kendaraan darurat sering tertahan di lampu merah. SyntraQ menggabungkan kendali lalu lintas klasik (`FixedTime`, `Adaptive` berbasis antrean, koordinasi *green-wave*), *reinforcement learning* Double DQN, *routing* dinamis sadar kemacetan, serta koridor prioritas darurat dalam satu platform eksperimen yang dapat direproduksi pada kecepatan jutaan pembaruan kendaraan per detik.

**Teknologi yang Digunakan:** `C++20` · `CMake + Ninja` · `Raylib 6.0` · `Dear ImGui` · `PyTorch` · `Gymnasium (ctypes C ABI)` · `ONNX Runtime (C++ API)` · `GoogleTest` · `Pandas / SciPy / Matplotlib` · `GitHub Actions (ASan + UBSan)`

| Tampilan UI Standar (`1600×900`) | Overlay Debugging Visual |
| :---: | :---: |
| ![Interactive Layout](layout_1600x900.png) | ![Visual Debugging Overlays](ui_debug_overlays.png) |

**Hasil Utama yang Terukur:**
- **Kecepatan Mesin:** **`5.13M vehicles/s`** (`13.33 µs/tick` pada skenario Rush Hour 4×3; **`4.29×–7.77×`** lebih cepat setelah optimasi) dan **`0.47 µs/agent`** untuk inferensi RL ONNX *batched* `[N, 12]` (**`36.3×`** lebih cepat).
- **Optimasi Lampu Lalu Lintas:** Kontrol **Coordinated** menempati peringkat **#1** dari 160 simulasi multi-seed (**`-34.3%`** waktu tunggu saat jam sibuk dibanding Fixed-Time); pada persimpangan tunggal 4-arah, **Double DQN** memangkas waktu tunggu **`-51.1%`** dengan varians **`4.8×` lebih rendah**.
- **Routing & Prioritas Darurat:** **Traffic-Aware Routing** mengurangi waktu tunggu hingga **`-47.6%`** (`+80.0%` perjalanan selesai); **Emergency Priority** menekan waktu tunggu kendaraan darurat menjadi **`0.0s`** (**`-100%`**) dan mempercepat respons **`-30.5%`** tanpa memicu kemacetan total (*gridlock*).
- **Prediksi Antrean:** Model ringkas `TrafficMLP` berukuran **`20.3 KB`** mencapai **`Test R² = 0.8919`** (`RMSE = 2.56 veh`) untuk memprediksi panjang antrean `+15s` ke depan.

**Jalankan dalam 3 Perintah:**
```powershell
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build --parallel
.\build\bin\syntraq.exe --scenario emergency --controller coordinated --routing traffic-aware
```

---

## Ringkasan Fitur

- **Simulasi Fixed-Timestep Deterministik ($\Delta t = 0.10\,\text{s}$):** Pustaka inti *headless* `syntraq_core` memisahkan fisika dari *rendering*; seed `std::mt19937` yang sama menghasilkan lintasan yang identik secara bit baik di mode GUI, CLI, maupun pengujian regresi.
- **Kinematika Mikroskopis Bebas Tabrakan:** Struktur `Vehicle` berukuran `96-byte` mencakup model pengereman *car-following*, perlambatan tikungan geometris, kepatuhan garis henti merah, dan pengecekan ruang persimpangan $O(1)$ berbasis *spatial lane-bucket*.
- **Empat Pengendali Sinyal yang Dapat Diganti Saat Runtime:**
  - `FixedTimeController`: Siklus hijau/kuning/merah-semua berjadwal tetap.
  - `AdaptiveController`: Perpanjangan hijau responsif antrean, pemutusan fase dini (`ShortenPhase`), dan batas tunggu anti-starvation `20 s`.
  - `CoordinatedController` + `NetworkCoordinationManager`: Perpanjangan *green-wave* untuk peleton kendaraan dari hulu (`ETA <= 6.0s`) serta pembatasan luapan antrean hilir (`Q >= 5` atau okupansi `>= 60%`).
  - `RLController`: Evaluasi Double DQN melalui ONNX (`12D -> [Maintain, Switch]`) dengan *fallback* heuristik deterministik yang aman (`--no-model`).
- **Routing Dinamis & Koridor Darurat:** Pencarian jalur `Dijkstra` dan `A*` (serta `find_routes_parallel` multi-thread), *cache* berbasis versi topologi, `TrafficAwareRoadCost`, deteksi darurat `120 m` dengan preempsi sinyal, pengalihan rute kendaraan reguler (penalti `+500`), dan pemilihan lajur prioritas.
- **Dataset ML, Pelatihan PyTorch & ONNX Runtime:** Ekstraksi 26 fitur dengan target retrospektif `+15s / +30s`, pembagian data *run-disjoint* bebas kebocoran (*data leakage*), pelatihan `TrafficMLP` & Double DQN, ekspor ONNX Opset 17, dan *wrapper* C++ PIMPL (`TrafficPredictor`, `RLPolicyInference`).
- **Kerangka Eksperimen & Profiling:** `ExperimentRunner` multi-thread menghasilkan CSV/JSON serta interval kepercayaan 95% Student-$t$, dilengkapi *microbenchmark* `syntraq_bench_performance`.

---

## Diagram Arsitektur

```mermaid
flowchart TB
    subgraph APP["Lapisan Aplikasi & Visualisasi"]
        CLI["syntraq (CLI + Accumulator Loop)"]
        UI["syntraq_renderer (Raylib 6.0 + Dear ImGui)"]
        CLI -->|Read-Only SimState| UI
        UI -->|SimControlAction| CLI
    end

    subgraph CORE["syntraq_core (Pustaka Simulasi C++20 Headless)"]
        SIM["Simulation::tick()"]
        GRAPH["RoadNetwork (Graf Berarah + Cache O(1))"]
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

    subgraph AI["AI Native & Ekosistem Python Offline"]
        ORT["ONNX Runtime C++ API (Sesi PIMPL)"]
        CAPI["syntraq_env_capi (Zero-Copy C ABI)"]
        PY["Pipeline Python (PyTorch MLP, Double DQN, Analisis SciPy)"]

        SIG -->|"Batched N x 12 Tensor"| ORT
        MET -->|CSV 26 Fitur| PY
        PY -->|Opset 17 .onnx| ORT
        PY <-->|ctypes| CAPI <--> CORE
    end

    CLI --> SIM
```

Detail matematis, spesifikasi MDP, dan skema data tersedia lengkap di **[technical_documentation.md](technical_documentation.md)**.

---

## Instalasi

### Binary Siap Pakai (Disarankan)
Unduh arsip sesuai platform Anda dari halaman **[Releases](https://github.com/vk22006/syntraq/releases)** (**Windows** `x64` / `x86` / `ARM64`, **Linux** `x64`, **macOS**), ekstrak, lalu jalankan `./syntraq` (atau `syntraq.exe`). Semua pustaka runtime, `assets/`, `models/`, dan `configs/` sudah disertakan.

<details>
<summary><strong>Kompilasi dari Source (Build from Source)</strong> (C++20, CMake ≥ 3.25, Ninja)</summary>

```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
./build/bin/syntraq   # atau .\build\bin\syntraq.exe di Windows
```

Dependensi (`Dear ImGui`, `rlImGui`, `GoogleTest`, `ONNX Runtime`, dan *fallback* `Raylib 6.0`) akan diunduh otomatis jika belum tersedia secara lokal. Lihat [Technical Documentation — Section 15](technical_documentation.md#15-reproducibility-instructions) untuk paket sistem Linux/macOS dan opsi *sanitizer* ASan/UBSan.

</details>

<details>
<summary><strong>Referensi Flag CLI (<code>syntraq</code>)</strong></summary>

| Flag | Deskripsi |
|---|---|
| `--headless`, `-h` | Berjalan tanpa jendela GUI (untuk *benchmark* & eksekusi batch) |
| `--duration`, `-d <sec>` | Durasi simulasi dalam detik |
| `--seed <uint>` | Seed RNG tetap untuk kemunculan kendaraan dan rute yang konsisten |
| `--scenario`, `-s <preset>` | `low`, `med`, `high`, `rush`, `emergency` |
| `--controller`, `-c <type>` | `fixed`, `adaptive`, `rl`, `coordinated` |
| `--routing <mode>` | `static`, `traffic-aware` |
| `--rl-model <path>` / `--no-model` | Path model `.onnx` kustom atau mode heuristik *fallback* |
| `--emergency` / `--no-preemption` / `--no-rerouting` | Munculkan kendaraan darurat atau atur preempsi / pengalihan rute |
| `--preemption-dist <m>` | Jarak deteksi sebelum persimpangan dalam meter (default: `120.0`) |
| `--csv <path>` / `--csv-timeseries <path>` | Ekspor ringkasan atau deret waktu per *tick* ke CSV |
| `--training-data <path>` | Ekspor CSV pelatihan 26 fitur + target `+15s / +30s` |
| `--screenshot <path>` / `--debug-overlays` | Simpan tangkapan layar PNG atau aktifkan overlay saat mulai |
| `--capture-frames <dir> <count>` | Rekam rangkaian frame PNG dari simulasi langsung |

</details>

---

## Hasil Eksperimen

Evaluasi terkontrol pada **160 eksekusi** (`4 controller × 4 skenario × 2 strategi routing × 5 seed`, masing-masing `120 s`) di jaringan `4×3` dengan 12 persimpangan ([laporan lengkap](experiments/experiment_analysis_report.md)):

| Peringkat | Pengendali | Skor Komposit | Rata-rata Tunggu (s) | Rata-rata Perjalanan (s) | Throughput (veh/h) | Kemacetan % |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| **1** | **Coordinated** | **1.77** | **`7.32 ± 0.32`** | `43.82 ± 1.22` | `1479.3 ± 278.1` | **`14.0%`** |
| **2** | **Adaptive** | `2.00` | `7.43 ± 0.40` | `43.72 ± 1.22` | **`1492.0 ± 277.8`** | `14.4%` |
| **3** | **FixedTime** | `2.48` | `7.78 ± 0.53` | `42.35 ± 1.39` | `1324.9 ± 243.5` | `15.7%` |
| **4** | **ReinforcementLearning** | `3.75` | `10.72 ± 1.00` | `44.01 ± 1.74` | `1265.7 ± 234.2` | `23.1%` |

### Evaluasi Per Subsistem

| Eksperimen | Cakupan | Hasil Utama | Laporan |
|---|---|---|---|
| **Single-Intersection DQN RL** | Persimpangan tunggal 4-arah, Medium, 10 seed | Waktu tunggu **`-51.1%`** (`6.88s` vs `14.08s`), varians **`4.8×`** lebih kecil | [RL Evaluation](analysis/rl_controller_evaluation.md) |
| **Traffic-Aware vs. Static Routing** | Koridor padat di Med/High/Rush | Waktu tunggu turun hingga **`-47.6%`**, trip selesai **`+80.0%`** | [Routing Comparison](analysis/routing_strategy_comparison.md) |
| **Network Coordination Corridor** | Arteri 3-persimpangan pada Rush Hour | Waktu tunggu **`-34.3%`**, waktu tempuh **`-14.6%`** vs Fixed-Time | [Coordination Report](analysis/network_coordination_comparison.md) |
| **Emergency Priority Corridor** | Preempsi sinyal + pengalihan rute | Waktu tunggu darurat **`0.0s`** (**`-100%`**), tempuh **`-30.5%`**, bebas *deadlock* | [Emergency Report](analysis/emergency_priority_comparison.md) |
| **Queue Prediction (`TrafficMLP`)** | Prediksi +15s, split *run-disjoint* | **`Test R² = 0.8919`**, `RMSE = 2.56 veh`, ukuran ONNX `20.3 KB` | [MLP Report](analysis/mlp_evaluation_report.md) |

![Controller Benchmark Dashboard](experiments/charts/controller_performance_dashboard.png)

---

## Hasil Benchmark

Diukur dalam mode **Release (`MSVC ARM64 /O2 /Ob2 /DNDEBUG`)** menggunakan `syntraq_bench_performance` ([laporan lengkap](analysis/performance_optimization_report.md)):

| Beban Kerja / Subsistem | Sebelum | Sesudah | Peningkatan |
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

## Panduan Reproduksi Eksperimen

Seluruh pengujian, pembuatan dataset, pelatihan model, dan *benchmark* telah diotomatisasi melalui skrip:

```bash
# 1. Jalankan seluruh suite pengujian (241 C++ GoogleTest + 6 Python unittest)
ctest --test-dir build --output-on-failure
python -m unittest tests/test_traffic_signal_env.py

# 2. Reproduksi eksperimen statistik 160-run multi-controller & routing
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

# 3. Reproduksi dataset ML, pelatihan PyTorch MLP, dan ekspor ONNX
./build/bin/syntraq_generate_dataset --runs 5 --duration 120 --interval 1.0 --output data/dataset/raw_traffic_data.csv
python scripts/preprocess_dataset.py --input data/dataset/raw_traffic_data.csv --output-dir data/dataset/processed
python scripts/train_pytorch_mlp.py --epochs 120 --batch-size 32 --lr 0.003
python scripts/export_onnx_model.py

# 4. Reproduksi pelatihan RL DQN, ekspor ONNX, dan profiling Release
python scripts/train_rl_agent.py --episodes 50 --duration 180.0 --scenario Medium
python scripts/export_rl_onnx.py
./build-rel/bin/syntraq_bench_performance --label after --csv data/perf_after.csv
python scripts/analyze_performance.py
```

### Matriks Continuous Integration
GitHub Actions ([`ci.yml`](../.github/workflows/ci.yml)) membangun dan menguji kode di **Linux (GCC-14)**, **Linux ASan + UBSan**, **Windows x64/x86/ARM64 (MSVC)**, dan **macOS (AppleClang)**. Pembuatan tag versi (`v*.*.*`) memicu [`release.yml`](../.github/workflows/release.yml) untuk mengemas binary rilis semua platform secara otomatis.

---

## Keterbatasan

SyntraQ merupakan **platform riset dan simulasi**—proyek ini tidak memiliki antarmuka ke perangkat keras lampu lalu lintas fisik maupun sensor jalan nyata dan **tidak boleh** digunakan untuk mengendalikan infrastruktur lalu lintas dunia nyata:

- **Cakupan RL Persimpangan Tunggal:** Model `models/traffic_signal_dqn.onnx` dilatih hanya pada persimpangan 4-arah terisolasi dengan kepadatan Medium tanpa koordinasi antar-persimpangan; pada jaringan `4×3` (12 persimpangan), performanya masih di bawah `Coordinated` dan `Adaptive`.
- **Stub Konfigurasi JSON:** [`Config::from_file`](../src/core/config.cpp) saat ini masih mengembalikan parameter default `Config{}`; gunakan flag CLI atau `ExperimentConfig` untuk kustomisasi.
- **Penyederhanaan Fisika Mikroskopis:** Kendaraan reguler bergerak 1D di lajurnya tanpa berpindah lajur di tengah ruas (hanya kendaraan darurat yang memilih lajur lebih kosong saat memasuki persimpangan); pejalan kaki, halte transit, dan fase belok kiri terlindungi belum dimodelkan.
- **Topologi Grid Sintetis:** Peta bawaan berbentuk grid ortogonal sintetis dan belum mendukung impor peta OpenStreetMap (OSM) atau SUMO `.net.xml`.
- **Estimasi Tundaan Analitis Default:** Meskipun `TrafficPredictor` (+15s ONNX MLP) berjalan di C++ dan `TrafficAwareRoadCost` mendukung *callback* `DelayProvider`, `TrafficAwareRouting` secara default memakai estimasi antrean analitis ($T = Q \cdot 2.0\,\text{s} / N_{\text{lanes}}$).

---

## Peta Pengembangan (Roadmap)

- **Multi-Agent RL (MARL) & Koordinasi Graf:** Kebijakan MARL dengan observasi persimpangan tetangga yang dilatih langsung pada jaringan besar dan variasi kepadatan.
- **Impor Peta & Permintaan Nyata:** Dukungan parser OpenStreetMap (`.osm`) dan SUMO beserta matriks *Origin-Destination* dinamis.
- **Serialisasi Config JSON Penuh:** Loader JSON lengkap untuk `Config::from_file()` dan `ExperimentBatch`.
- **Routing Berbasis Prediktor Langsung:** Integrasi opsional `TrafficPredictor` ONNX sebagai `DelayProvider` di dalam `TrafficAwareRouting`.
- **Dinamika Multi-Moda yang Lebih Kaya:** Perpindahan lajur kendaraan reguler, fase belok terlindungi, serta kelas pejalan kaki dan angkutan umum.

---

## Indeks Dokumentasi

| Dokumen | Cakupan |
|---|---|
| **[Dokumentasi Teknis Lengkap](technical_documentation.md)** | Spesifikasi 16 bagian (arsitektur, fisika, sinyal, routing, ML/RL, ONNX, benchmark, reproduksi, keterbatasan) |
| **[Laporan Analisis Eksperimen](experiments/experiment_analysis_report.md)** | Perbandingan statistik 160-run multi-controller & routing (`95% CI`) |
| **[Laporan Optimasi Performa](analysis/performance_optimization_report.md)** | Profiling sebelum/sesudah, penggunaan memori, batching & evaluasi AoS vs. SoA ECS |
| **[Spesifikasi Dataset & Fitur](analysis/data_generation_and_features.md)** | Skema 26 fitur, target `+15s / +30s`, dan pemisahan bebas kebocoran |
| **[Laporan PyTorch MLP](analysis/mlp_evaluation_report.md)** | Evaluasi model prediktor klasik vs. neural network |
| **[Laporan Lingkungan & Kontroler RL](analysis/rl_controller_evaluation.md)** | MDP 12D, pelatihan Double DQN, dan paritas ONNX |
| **[Laporan Subsistem](analysis/adaptive_controller_benchmark.md)** | [Adaptive](analysis/adaptive_controller_benchmark.md) · [Coordinated](analysis/network_coordination_comparison.md) · [Routing](analysis/routing_strategy_comparison.md) · [Emergency](analysis/emergency_priority_comparison.md) |

---

## Berkontribusi (Contributing)

Kami menyambut semua bentuk kontribusi untuk proyek ini — mulai dari laporan bug dan perbaikan dokumentasi hingga kontroler baru, strategi routing, dan peningkatan performa! Lihat [CONTRIBUTING.md](../CONTRIBUTING.md) untuk memulai.

---

## Lisensi

Dirilis di bawah lisensi **MIT** — lihat [LICENSE](../LICENSE) untuk detail lengkap.
