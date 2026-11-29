<div align="center">
<img src="../assets/syntraq_banner.png" alt="SyntraQ Logo"/>
<h1>SyntraQ</h1>

**AI 驱动的城市交通仿真与优化引擎**

[English](../README.md) | [தமிழ்](README_TA.md) | 简体中文 | [हिन्दी](README_HI.md) | [Bahasa Indonesia](README_ID.md)

[![Version](https://img.shields.io/badge/Release-v1.0.0-0969da)](../CMakeLists.txt)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C?logo=cplusplus)](https://en.cppreference.com/w/cpp/20)
[![Build](https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-064F8C?logo=cmake)](../CMakeLists.txt)
[![CI](https://img.shields.io/badge/CI-Linux%20%7C%20Win%20x64%2Fx86%2FARM64%20%7C%20macOS-2ea44f?logo=githubactions)](../.github/workflows/ci.yml)
[![Sanitizers](https://img.shields.io/badge/Sanitizers-ASan%20%2B%20UBSan-success)](../.github/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](../LICENSE)
</div>

**SyntraQ 是什么：** 一个基于 **C++20** 开发的确定性城市交通仿真与优化引擎，支持无头（headless）批处理运行，集成了 **Raylib 6.0 + Dear ImGui** 实时可视化界面、**PyTorch** 机器学习/强化学习训练流水线，以及原生的 **ONNX Runtime** C++ 推理能力。

![SyntraQ Live Simulation Demo](syntraq_demo.gif)

**项目亮点：** 真实的城市道路网络存在复杂的耦合反馈——信号相位切换会引发车流激波，排队溢出（spillback）会锁死上游路口，静态 GPS 路径会把车辆不断导流至拥堵瓶颈，特种急救车辆也常被困在红灯前。SyntraQ 将经典交通信号控制（`FixedTime`、基于排队的 `Adaptive`、区域绿波协调）、Double DQN 强化学习、动态拥堵感知路由以及应急优先走廊统一在一个可严格复现的多随机种子测试平台中，并实现了每秒数百万次车辆更新的吞吐性能。

**技术栈：** `C++20` · `CMake + Ninja` · `Raylib 6.0` · `Dear ImGui` · `PyTorch` · `Gymnasium (ctypes C ABI)` · `ONNX Runtime (C++ API)` · `GoogleTest` · `Pandas / SciPy / Matplotlib` · `GitHub Actions (ASan + UBSan)`

| 标准界面布局 (`1600×900`) | 世界坐标可视化调试叠加层 |
| :---: | :---: |
| ![Interactive Layout](layout_1600x900.png) | ![Visual Debugging Overlays](ui_debug_overlays.png) |

**核心量化成果：**
- **引擎吞吐量：** 最高 **`5.13M vehicles/s`**（4×3 高峰场景下每步仅 **`13.33 µs/tick`**，性能优化后整体提速 **`4.29×–7.77×`**）；`[N, 12]` 批量 ONNX 强化学习推理延迟低至 **`0.47 µs/agent`**（提速 **`36.3×`**）。
- **信号配时优化：** 在 160 次多随机种子路网实验中，**Coordinated（协调控制）** 综合排名 **第 1**（高峰期等待时间比定时控制减少 **`-34.3%`**）；在孤立四岔路口场景下，**Double DQN** 将等待时间缩短 **`-51.1%`**，且方差降低 **`4.8×`**。
- **动态路由与应急优先：** **Traffic-Aware Routing** 最高降低 **`-47.6%`** 等待时间并将通行完成量提升 **`+80.0%`**；**Emergency Priority** 在不引发路网死锁的前提下，将急救车辆信号等待降至 **`0.0s`**（**`-100%`**），总行程提速 **`-30.5%`**。
- **短时排队预测：** 仅 **`20.3 KB`** 的 `TrafficMLP` 模型在未来 `+15s` 排队长度预测上取得 **`Test R² = 0.8919`**（`RMSE = 2.56 veh`）。

**三条命令快速体验：**
```powershell
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build --parallel
.\build\bin\syntraq.exe --scenario emergency --controller coordinated --routing traffic-aware
```

---

## 核心功能概览

- **确定性固定时间步长仿真 ($\Delta t = 0.10\,\text{s}$)：** 无头核心库 `syntraq_core` 将物理仿真与图形渲染彻底解耦；固定 `std::mt19937` 随机种子即可在交互模式、CLI 批处理与回归测试间保证比特级一致的轨迹复现。
- **无碰撞微观车辆动力学：** 紧凑的 `96-byte` `Vehicle` 结构，涵盖跟驰安全制动模型、几何转弯减速、红灯停止线约束，以及 $O(1)$ 空间车道桶（spatial lane-bucket）路口净空检测。
- **四种可运行时热切换的信号控制器：**
  - `FixedTimeController`：固定周期的绿/黄/全红基准配时。
  - `AdaptiveController`：基于实时排队的绿灯延长、空放早断（`ShortenPhase`）及 `20 s` 对向防饥饿上限。
  - `CoordinatedController` + `NetworkCoordinationManager`：上游车队绿波放行延长（`ETA <= 6.0s`）与下游排队溢出截断（`Q >= 5` 或占有率 `>= 60%`）。
  - `RLController`：原生 ONNX Double DQN 决策（`12D -> [Maintain, Switch]`），支持 `--no-model` 无模型启发式安全降级。
- **动态路由与应急优先走廊：** 支持 `Dijkstra`、`A*` 及多线程 `find_routes_parallel`、拓扑版本化缓存、`TrafficAwareRoadCost`（距离 + 拥堵 + 排队延误）、`120 m` 应急车辆检测与信号抢占、常规车流动态绕行（`+500` 惩罚）及应急车辆多车道优选。
- **机器学习、PyTorch 训练与 ONNX 部署：** 26 维特征采集与 `+15s / +30s` 回溯真值绑定、按运行轨迹（run-disjoint）严格隔离的无泄漏数据集划分、PyTorch `TrafficMLP` 与 Double DQN 训练、Opset 17 ONNX 导出，以及基于 PIMPL 封装的 C++ 推理引擎（`TrafficPredictor`、`RLPolicyInference`）。
- **可复现实验与性能剖析框架：** 多线程 `ExperimentRunner` 输出单次及聚合 CSV/JSON 结果（含 Student-$t$ 95% 置信区间），配合 Release 模式性能基准测试套件 `syntraq_bench_performance`。

---

## 系统架构图

```mermaid
flowchart TB
    subgraph APP["应用与可视化层"]
        CLI["syntraq (CLI 与固定步长循环)"]
        UI["syntraq_renderer (Raylib 6.0 + Dear ImGui)"]
        CLI -->|只读 SimState| UI
        UI -->|SimControlAction| CLI
    end

    subgraph CORE["syntraq_core (无头 C++20 仿真核心库)"]
        SIM["Simulation::tick()"]
        GRAPH["RoadNetwork (有向图 + O(1) 索引缓存)"]
        MOV["VehicleMovementSystem (空间车道桶)"]
        SIG["Signals (Fixed / Adaptive / RL / Coordinated)"]
        RTE["Routing (Dijkstra / A* / Static / TrafficAware)"]
        EMG["EmergencyPriorityManager"]
        MET["TrafficMetricsCollector & DataCollector"]
        EXP["ExperimentRunner & 批处理网格"]

        SIM --> GRAPH
        SIM --> MOV
        SIM --> SIG
        SIM --> RTE
        SIM --> EMG
        SIM --> MET
        EXP --> SIM
    end

    subgraph AI["原生 AI 与离线 Python 工具链"]
        ORT["ONNX Runtime C++ API (PIMPL 会话)"]
        CAPI["syntraq_env_capi (零拷贝 C ABI)"]
        PY["Python 流水线 (PyTorch MLP, Double DQN, SciPy 分析)"]

        SIG -->|"Batched N x 12 Tensor"| ORT
        MET -->|26 维特征 CSV| PY
        PY -->|Opset 17 .onnx| ORT
        PY <-->|ctypes| CAPI <--> CORE
    end

    CLI --> SIM
```

完整的模块内部原理、动力学方程、MDP 定义与数据格式请参阅 **[technical_documentation.md](technical_documentation.md)**。

---

## 安装与运行

### 预编译可执行文件（推荐）
直接前往 **[Releases](https://github.com/vk22006/syntraq/releases)** 下载对应平台的压缩包（支持 **Windows** `x64` / `x86` / `ARM64`、**Linux** `x64`、**macOS**），解压后直接运行 `./syntraq`（或 `syntraq.exe`）。压缩包内已完整打包所需动态库、`assets/`、`models/` 与 `configs/`。

<details>
<summary><strong>从源码编译 (Build from Source)</strong>（C++20, CMake ≥ 3.25, Ninja）</summary>

```bash
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
./build/bin/syntraq   # Windows 下为 .\build\bin\syntraq.exe
```

若本地未预装 `Dear ImGui`、`rlImGui`、`GoogleTest`、`ONNX Runtime` 或 `Raylib 6.0`，CMake 会自动拉取或源码编译。Linux/macOS 系统依赖与 ASan/UBSan 选项请参阅 [Technical Documentation — Section 15](technical_documentation.md#15-reproducibility-instructions)。

</details>

<details>
<summary><strong>CLI 命令行参数说明 (<code>syntraq</code>)</strong></summary>

| 参数 | 说明 |
|---|---|
| `--headless`, `-h` | 无头模式运行，不创建图形窗口（适用于基准与批量实验） |
| `--duration`, `-d <sec>` | 仿真运行总时长（秒） |
| `--seed <uint>` | 固定随机种子，确保车辆生成与路径选择完全可复现 |
| `--scenario`, `-s <preset>` | 流量预设：`low`, `med`, `high`, `rush`, `emergency` |
| `--controller`, `-c <type>` | 信号控制器：`fixed`, `adaptive`, `rl`, `coordinated` |
| `--routing <mode>` | 路由模式：`static`, `traffic-aware` |
| `--rl-model <path>` / `--no-model` | 指定自定义 `.onnx` DQN 模型路径或启用启发式回退 |
| `--emergency` / `--no-preemption` / `--no-rerouting` | 生成急救车辆，或开关信号抢占/普通车流绕行 |
| `--preemption-dist <m>` | 路口上游应急检测距离（默认 `120.0` 米） |
| `--csv <path>` / `--csv-timeseries <path>` | 导出单次汇总指标或逐帧时间序列 CSV |
| `--training-data <path>` | 导出 26 维特征及 `+15s / +30s` 预测真值 CSV |
| `--screenshot <path>` / `--debug-overlays` | 截取 PNG 画面或在启动时开启路网调试叠加层 |
| `--capture-frames <dir> <count>` | 连续截取实时渲染 PNG 序列帧 |

</details>

---

## 实验结果

在默认 12 路口 `4×3` 路网中完成 **160 次受控参数扫描**（`4 种控制器 × 4 种流量场景 × 2 种路由策略 × 5 个随机种子`，每次 `120 s`）（[完整分析报告](experiments/experiment_analysis_report.md)）：

| 排名 | 信号控制器 | 综合评分 | 平均等待时间 (s) | 平均行程时间 (s) | 吞吐量 (veh/h) | 拥堵率 % |
| :---: | :--- | :---: | :---: | :---: | :---: | :---: |
| **1** | **Coordinated** | **1.77** | **`7.32 ± 0.32`** | `43.82 ± 1.22` | `1479.3 ± 278.1` | **`14.0%`** |
| **2** | **Adaptive** | `2.00` | `7.43 ± 0.40` | `43.72 ± 1.22` | **`1492.0 ± 277.8`** | `14.4%` |
| **3** | **FixedTime** | `2.48` | `7.78 ± 0.53` | `42.35 ± 1.39` | `1324.9 ± 243.5` | `15.7%` |
| **4** | **ReinforcementLearning** | `3.75` | `10.72 ± 1.00` | `44.01 ± 1.74` | `1265.7 ± 234.2` | `23.1%` |

### 各子系统专题评估

| 实验项目 | 测试范围 | 核心结论 | 详细报告 |
|---|---|---|---|
| **单路口 DQN 强化学习** | 孤立四岔路口，中等流量，10 个种子 | 等待时间 **`-51.1%`**（`6.88s` vs `14.08s`），方差降低 **`4.8×`** | [RL Evaluation](analysis/rl_controller_evaluation.md) |
| **动态拥堵路由 vs. 静态最短路** | 中/高/高峰拥堵路段 | 等待时间最高降 **`-47.6%`**，完成行程数 **`+80.0%`** | [Routing Comparison](analysis/routing_strategy_comparison.md) |
| **区域协调控制走廊** | 高峰期 3 路口主干道 | 较定时控制等待时间 **`-34.3%`**，行程时间 **`-14.6%`** | [Coordination Report](analysis/network_coordination_comparison.md) |
| **应急优先走廊** | 信号抢占 + 社会车辆绕行 | 急救车等待降至 **`0.0s`**（**`-100%`**），行程 **`-30.5%`**，零死锁 | [Emergency Report](analysis/emergency_priority_comparison.md) |
| **排队长度预测 (`TrafficMLP`)** | +15s 预测窗口，无泄漏轨迹划分 | **`Test R² = 0.8919`**，`RMSE = 2.56 veh`，模型仅 **`20.3 KB`** | [MLP Report](analysis/mlp_evaluation_report.md) |

![Controller Benchmark Dashboard](experiments/charts/controller_performance_dashboard.png)

---

## 性能基准测试

基于 **Release (`MSVC ARM64 /O2 /Ob2 /DNDEBUG`)** 编译的 `syntraq_bench_performance` 实测结果（[完整剖析报告](analysis/performance_optimization_report.md)）：

| 负载 / 子系统 | 优化前 | 优化后 | 加速比 |
|---| :---: | :---: | :---: |
| **W1: 4×3 高峰场景（平均步耗时 / 吞吐）** | `74.29 µs` (`0.92M veh/s`) | **`13.33 µs` (`5.13M veh/s`)** | **5.57×** |
| **W2: 10×10 路网, 500 车（平均 / p95）** | `956.82 µs` / `1,958.36 µs` | **`123.17 µs` / `134.67 µs`** | **7.77× / 14.54×** |
| **W3: 12×12 压力测试, 1200 车（耗时 / RSS 内存）** | `1,304.40 µs` / `13.9 MB` | **`303.73 µs` / `11.4 MB`** | **4.29×** (`-2.5 MB`) |
| **W4: 6×6 多路口 RL ONNX, 300 车（平均 / p95）** | `439.29 µs` / `1,357.31 µs` | **`67.66 µs` / `123.08 µs`** | **6.49× / 11.03×** |
| **A* 50×50 网格（单线程 / 多线程并行）** | `618.24 µs` | **`41.44 µs` / `32.52 µs`** | **14.92× / 19.01×** |
| **StaticRouting 25×25（缓存命中）** | `94.41 µs` | **`0.61 µs`** | **154.16×** |
| **ONNX Batch-36 RL 推理 (`predictBatchFlat`)** | `617.89 µs` (`17.16 µs/agent`) | **`17.01 µs` (`0.47 µs/agent`)** | **36.32×** |

![Before vs After Optimization Dashboard](analysis/charts/performance_optimization_benchmark.png)

---

## 实验复现指南

所有测试、数据集生成、模型训练及基准剖析均已完全脚本化：

```bash
# 1. 运行完整测试集（241 个 C++ GoogleTest + 6 个 Python unittest）
ctest --test-dir build --output-on-failure
python -m unittest tests/test_traffic_signal_env.py

# 2. 复现 160 次多控制器与路由对比实验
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

# 3. 复现机器学习数据集生成、PyTorch MLP 训练与 ONNX 导出
./build/bin/syntraq_generate_dataset --runs 5 --duration 120 --interval 1.0 --output data/dataset/raw_traffic_data.csv
python scripts/preprocess_dataset.py --input data/dataset/raw_traffic_data.csv --output-dir data/dataset/processed
python scripts/train_pytorch_mlp.py --epochs 120 --batch-size 32 --lr 0.003
python scripts/export_onnx_model.py

# 4. 复现 DQN 强化学习训练、ONNX 导出与 Release 性能基准
python scripts/train_rl_agent.py --episodes 50 --duration 180.0 --scenario Medium
python scripts/export_rl_onnx.py
./build-rel/bin/syntraq_bench_performance --label after --csv data/perf_after.csv
python scripts/analyze_performance.py
```

### 持续集成矩阵
GitHub Actions（[`ci.yml`](../.github/workflows/ci.yml)）在 **Linux (GCC-14)**、**Linux ASan + UBSan**、**Windows x64/x86/ARM64 (MSVC)** 与 **macOS (AppleClang)** 上运行全量构建与测试；推送版本标签（`v*.*.*`）会自动触发 [`release.yml`](../.github/workflows/release.yml) 构建各平台 Release 可执行文件并生成草稿发布页。

---

## 已知局限性

SyntraQ 定位为**纯研究与算法评估仿真平台**，不具备真实道路信号机硬件接口或实时路侧传感器接入能力，不可用于实际交通设施控制：

- **单路口 RL 泛化边界：** `models/traffic_signal_dqn.onnx` 仅在孤立四岔路口的中等流量下训练，观测空间不包含邻近路口协同信息；直接部署至 12 路口的 `4×3` 路网时表现低于 `Coordinated` 和 `Adaptive`。
- **JSON 配置解析占位：** [`Config::from_file`](../src/core/config.cpp) 目前仅回退到默认 `Config{}`；请通过 CLI 参数或 `ExperimentConfig` 传入自定义配置。
- **微观驾驶行为简化：** 普通车辆沿指定车道进行一维纵向跟驰，不支持路段中途变道/超车（仅应急车辆会在驶入路口时动态选择较空车道）；暂未建模行人、公交停靠站及左转专用保护相位。
- **合成网格路网：** 内置地图均为正交规则网格，尚不支持 OpenStreetMap (OSM) 或 SUMO `.net.xml` 真实路网导入。
- **路由默认解析延误：** `TrafficPredictor`（+15s ONNX MLP）可在 C++ 中独立推理且 `TrafficAwareRoadCost` 支持自定义 `DelayProvider` 回调，但 `TrafficAwareRouting` 默认仍采用解析排队延误模型（$T = Q \cdot 2.0\,\text{s} / N_{\text{lanes}}$）。

---

## 后续路线图 (Roadmap)

- **多智能体强化学习 (MARL) 与图神经网络协调：** 在多路口路网与动态需求下训练共享邻域状态的协同 MARL 策略。
- **真实地图与 OD 需求导入：** 支持 OpenStreetMap (`.osm`)、SUMO 路网解析及随时间变化的经验 Origin-Destination 矩阵。
- **完整 JSON 配置反序列化：** 为 `Config::from_file()` 和 `ExperimentBatch` 提供声明式 JSON 场景加载。
- **预测器闭环路由：** 在 `TrafficAwareRouting` 中集成节流调度的 `TrafficPredictor` ONNX `DelayProvider`。
- **更丰富的多模态微观模型：** 普通车辆自主变道、左转保护相位以及行人/公交优先通行建模。

---

## 文档索引

| 文档 | 内容范围 |
|---|---|
| **[完整技术文档](technical_documentation.md)** | 涵盖架构、物理模型、信号、路由、ML/RL、ONNX、基准、复现与局限性的 16 章节规范 |
| **[实验分析报告](experiments/experiment_analysis_report.md)** | 160 次多控制器与路由统计对比（`95% CI`） |
| **[性能优化报告](analysis/performance_optimization_report.md)** | 优化前后剖析、内存占用、批处理与 AoS vs. SoA ECS 实证 |
| **[数据生成与特征规范](analysis/data_generation_and_features.md)** | 26 维特征定义、`+15s / +30s` FIFO 绑定与防泄漏划分 |
| **[PyTorch MLP 报告](analysis/mlp_evaluation_report.md)** | 经典模型与神经网络预测对比分析 |
| **[RL 环境与控制器评估](analysis/rl_controller_evaluation.md)** | 12 维 MDP、Double DQN 训练及 ONNX 数值一致性验证 |
| **[子系统专题报告](analysis/adaptive_controller_benchmark.md)** | [Adaptive](analysis/adaptive_controller_benchmark.md) · [Coordinated](analysis/network_coordination_comparison.md) · [Routing](analysis/routing_strategy_comparison.md) · [Emergency](analysis/emergency_priority_comparison.md) |

---

## 参与贡献 (Contributing)

我们欢迎对本项目的各种形式贡献 — 无论是问题反馈、文档完善，还是新的信号控制算法、路由策略与性能优化！请参阅 [CONTRIBUTING.md](../CONTRIBUTING.md) 了解如何开始。

---

## 开源协议 (License)

本项目基于 **MIT** 协议开源 — 完整条款请参阅 [LICENSE](../LICENSE)。
