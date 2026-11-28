//
// src/main.cpp
//
// Application entry point.
// Responsibilities: parse argv, build Config, wire Simulation + Renderer,
// run the fixed-timestep simulation + rendering loop, and clean up.
//

#include "syntraq/core/config.hpp"
#include "syntraq/simulation/simulation.hpp"
#include "syntraq/rendering/renderer.hpp"

#include <filesystem>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

int main(int argc, char* argv[]) {
    // ── Load configuration ───────────────────────────────────────────────
    std::string cfgPath = "configs/default_scenario.json";
    std::string screenshot_path;
    std::string capture_frames_dir;
    int         capture_frames_count = 0;
    std::string csv_summary_path;
    std::string csv_timeseries_path;
    std::string csv_training_data_path;
    bool cli_headless = false;
    bool enable_debug_overlays = false;
    int  cli_width  = 0;
    int  cli_height = 0;
    std::optional<float> cli_duration;
    std::optional<uint32_t> cli_seed;
    std::optional<syntraq::TrafficScenario> cli_scenario;
    std::optional<syntraq::SignalControllerType> cli_controller;
    std::optional<syntraq::RoutingStrategyType> cli_routing;
    std::string cli_rl_model;
    bool cli_no_model = false;
    std::optional<bool> cli_preemption;
    std::optional<bool> cli_rerouting;
    std::optional<float> cli_preemption_dist;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--headless" || arg == "-h") {
            cli_headless = true;
        } else if (arg == "--debug-overlays") {
            enable_debug_overlays = true;
        } else if (arg == "--screenshot" && i + 1 < argc) {
            screenshot_path = argv[++i];
        } else if (arg == "--capture-frames" && i + 2 < argc) {
            capture_frames_dir   = argv[++i];
            capture_frames_count = std::stoi(argv[++i]);
        } else if (arg == "--width" && i + 1 < argc) {
            cli_width = std::stoi(argv[++i]);
        } else if (arg == "--height" && i + 1 < argc) {
            cli_height = std::stoi(argv[++i]);
        } else if ((arg == "--duration" || arg == "-d") && i + 1 < argc) {
            cli_duration = std::stof(argv[++i]);
        } else if (arg == "--seed" && i + 1 < argc) {
            cli_seed = static_cast<uint32_t>(std::stoul(argv[++i]));
        } else if ((arg == "--scenario" || arg == "-s") && i + 1 < argc) {
            std::string sc = argv[++i];
            if (sc == "low" || sc == "Low") {
                cli_scenario = syntraq::TrafficScenario::Low;
            } else if (sc == "med" || sc == "medium" || sc == "Medium") {
                cli_scenario = syntraq::TrafficScenario::Medium;
            } else if (sc == "high" || sc == "High") {
                cli_scenario = syntraq::TrafficScenario::High;
            } else if (sc == "rush" || sc == "rushhour" || sc == "RushHour") {
                cli_scenario = syntraq::TrafficScenario::RushHour;
            } else if (sc == "emergency" || sc == "Emergency" || sc == "EmergencyPriority") {
                cli_scenario = syntraq::TrafficScenario::EmergencyPriority;
            }
        } else if (arg == "--emergency") {
            cli_scenario = syntraq::TrafficScenario::EmergencyPriority;
        } else if (arg == "--no-preemption") {
            cli_preemption = false;
        } else if (arg == "--no-rerouting") {
            cli_rerouting = false;
        } else if (arg == "--preemption-dist" && i + 1 < argc) {
            cli_preemption_dist = std::stof(argv[++i]);
        } else if ((arg == "--csv" || arg == "--csv-summary") && i + 1 < argc) {
            csv_summary_path = argv[++i];
        } else if (arg == "--csv-timeseries" && i + 1 < argc) {
            csv_timeseries_path = argv[++i];
        } else if ((arg == "--training-data" || arg == "--export-training-data") && i + 1 < argc) {
            csv_training_data_path = argv[++i];
        } else if ((arg == "--controller" || arg == "-c") && i + 1 < argc) {
            std::string ct = argv[++i];
            if (ct == "adaptive" || ct == "Adaptive") {
                cli_controller = syntraq::SignalControllerType::Adaptive;
            } else if (ct == "fixed" || ct == "Fixed" || ct == "fixedtime" || ct == "FixedTime") {
                cli_controller = syntraq::SignalControllerType::FixedTime;
            } else if (ct == "rl" || ct == "RL" || ct == "reinforcement" || ct == "ReinforcementLearning") {
                cli_controller = syntraq::SignalControllerType::ReinforcementLearning;
            } else if (ct == "coordinated" || ct == "Coordinated" || ct == "coord" || ct == "network") {
                cli_controller = syntraq::SignalControllerType::Coordinated;
            }
        } else if (arg == "--routing" && i + 1 < argc) {
            std::string rt = argv[++i];
            if (rt == "traffic-aware" || rt == "traffic_aware" || rt == "aware" || rt == "dynamic") {
                cli_routing = syntraq::RoutingStrategyType::TrafficAware;
            } else if (rt == "static" || rt == "distance") {
                cli_routing = syntraq::RoutingStrategyType::Static;
            }
        } else if (arg == "--rl-model" && i + 1 < argc) {
            cli_rl_model = argv[++i];
        } else if (arg == "--no-model" || arg == "--no-rl-model") {
            cli_no_model = true;
        } else if (arg.rfind(".json") != std::string::npos) {
            cfgPath = arg;
        }
    }

    syntraq::Config cfg = syntraq::Config::from_file(cfgPath);
    if (cli_headless) {
        cfg.headless = true;
    }
    if (cli_width > 0) {
        cfg.window_width = cli_width;
    }
    if (cli_height > 0) {
        cfg.window_height = cli_height;
    }
    if (cli_duration.has_value()) {
        cfg.sim_duration_s = *cli_duration;
    }
    if (cli_seed.has_value()) {
        cfg.seed = *cli_seed;
    }
    if (cli_scenario.has_value()) {
        cfg.scenario = *cli_scenario;
    }
    if (cli_preemption.has_value()) {
        cfg.enable_emergency_priority = *cli_preemption;
    }
    if (cli_rerouting.has_value()) {
        cfg.enable_emergency_rerouting = *cli_rerouting;
    }
    if (cli_preemption_dist.has_value()) {
        cfg.emergency_preemption_distance_m = *cli_preemption_dist;
    }
    if (cli_controller.has_value()) {
        cfg.signal_controller_type = *cli_controller;
    }
    if (cli_routing.has_value()) {
        cfg.routing_strategy = *cli_routing;
    }
    if (!cli_rl_model.empty()) {
        cfg.rl_model_path = cli_rl_model;
    }
    if (cli_no_model) {
        cfg.enable_rl_model = false;
    }

    // ── Headless mode ────────────────────────────────────────────────────
    if (cfg.headless) {
        syntraq::Simulation sim{ cfg };
        if (!csv_training_data_path.empty()) {
            sim.enable_data_collection(true, 1.0f);
        }
        sim.run_for(cfg.sim_duration_s);
        const auto res = sim.get_run_result();

        std::cout << "\n======================================================\n"
                  << " [SyntraQ] Simulation Run Complete\n"
                  << "======================================================\n"
                  << " Scenario         : " << res.scenario_name << "\n"
                  << " Random Seed      : " << res.seed << "\n"
                  << " Duration         : " << res.duration_s << " s (" << res.total_ticks << " ticks)\n"
                  << " Total Spawned    : " << res.total_spawned << "\n"
                  << " Total Completed  : " << res.total_completed << "\n"
                  << " Active Remaining : " << res.active_remaining << "\n"
                  << " Avg Speed        : " << res.avg_speed_mps << " m/s (" << res.avg_speed_kmh << " km/h)\n"
                  << " Avg Waiting Time : " << res.avg_waiting_time_s << " s\n"
                  << " Avg Travel Time  : " << res.avg_travel_time_s << " s\n"
                  << " Max Queue Length : " << res.max_queue_length << " vehicles\n"
                  << " Avg Queue Length : " << res.avg_queue_length << " vehicles\n"
                  << " Throughput       : " << res.throughput_vph << " veh/h (" << res.throughput_vps << " veh/s)\n"
                  << " Congestion Ratio : " << (res.congestion_ratio * 100.0f) << "%\n";
        if (res.emergency_completed > 0) {
            std::cout << " Emergency Completed : " << res.emergency_completed << " trips\n"
                      << " Emerg Avg Travel Time: " << res.emergency_avg_travel_time_s << " s\n"
                      << " Emerg Avg Wait Time  : " << res.emergency_avg_waiting_time_s << " s\n"
                      << " Emerg Avg Speed      : " << res.emergency_avg_speed_mps << " m/s (" << (res.emergency_avg_speed_mps * 3.6f) << " km/h)\n"
                      << " Normal Avg Travel Time : " << res.normal_avg_travel_time_s << " s\n"
                      << " Normal Avg Wait Time   : " << res.normal_avg_waiting_time_s << " s\n"
                      << " Normal Avg Speed       : " << res.normal_avg_speed_mps << " m/s (" << (res.normal_avg_speed_mps * 3.6f) << " km/h)\n";
        }
        std::cout << "======================================================\n\n";

        if (!csv_summary_path.empty()) {
            if (sim.export_summary_csv(csv_summary_path)) {
                std::cout << "[SyntraQ] Summary metrics exported to: " << csv_summary_path << "\n";
            } else {
                std::cerr << "[SyntraQ] Failed to export summary CSV to: " << csv_summary_path << "\n";
            }
        }

        if (!csv_timeseries_path.empty()) {
            if (sim.export_timeseries_csv(csv_timeseries_path)) {
                std::cout << "[SyntraQ] Time-series metrics exported to: " << csv_timeseries_path << "\n";
            } else {
                std::cerr << "[SyntraQ] Failed to export time-series CSV to: " << csv_timeseries_path << "\n";
            }
        }

        if (!csv_training_data_path.empty()) {
            sim.data_collector().finalize();
            if (sim.export_training_data_csv(csv_training_data_path)) {
                std::cout << "[SyntraQ] Training dataset exported to: " << csv_training_data_path << "\n";
            } else {
                std::cerr << "[SyntraQ] Failed to export training data to: " << csv_training_data_path << "\n";
            }
        }

        return 0;
    }

    // ── Windowed mode ────────────────────────────────────────────────────
    syntraq::Simulation sim{ cfg };
    syntraq::Renderer   renderer{ cfg };

    if (enable_debug_overlays) {
        renderer.debug_flags().show_intersection_ids = true;
        renderer.debug_flags().show_road_ids         = true;
        renderer.debug_flags().show_lane_boundaries  = true;
        renderer.debug_flags().show_vehicle_vectors  = true;
    }

    if (!capture_frames_dir.empty()) {
        std::filesystem::create_directories(capture_frames_dir);
    }

    int frame_count = 0;
    int captured_frames = 0;
    while (!renderer.should_close()) {
        const float dt_real = !capture_frames_dir.empty() ? 0.2f : renderer.frame_time();
        sim.update(dt_real);

        const auto action = renderer.render_frame(sim.state(),
                                                  sim.network(),
                                                  sim.vehicles(),
                                                  sim.time_scale(),
                                                  &sim.signal_controllers(),
                                                  sim.signal_controller_type(),
                                                  sim.routing_strategy_type(),
                                                  &sim.emergency_manager().status(),
                                                  sim.is_ai_model_enabled(),
                                                  sim.traffic_density(),
                                                  sim.traffic_aware_router().get(),
                                                  &sim.road_queues());

        if (action.request_pause_toggle) {
            sim.set_paused(!sim.is_paused());
        }
        if (action.request_reset) {
            sim.reset();
        }
        if (action.request_step) {
            sim.tick();
        }
        if (action.request_speed_scale.has_value()) {
            sim.set_time_scale(*action.request_speed_scale);
        }
        if (action.request_scenario.has_value()) {
            sim.set_scenario(*action.request_scenario);
        }
        if (action.request_traffic_density.has_value()) {
            sim.set_traffic_density(*action.request_traffic_density);
        }
        if (action.request_controller_type.has_value()) {
            sim.set_signal_controller_type(*action.request_controller_type);
        }
        if (action.request_routing_strategy.has_value()) {
            sim.set_routing_strategy_type(*action.request_routing_strategy);
        }
        if (action.request_ai_enabled.has_value()) {
            sim.set_ai_model_enabled(*action.request_ai_enabled);
        }
        if (action.request_trigger_emergency) {
            sim.trigger_emergency_vehicle();
        }
        if (action.request_emergency_priority_toggle.has_value()) {
            sim.set_emergency_priority_enabled(*action.request_emergency_priority_toggle);
        }
        if (action.request_emergency_rerouting_toggle.has_value()) {
            sim.set_emergency_rerouting_enabled(*action.request_emergency_rerouting_toggle);
        }

        frame_count++;
        if (!capture_frames_dir.empty() && capture_frames_count > 0 && sim.state().elapsed_s >= 4.0f) {
            std::ostringstream fname;
            fname << capture_frames_dir << "/frame_" << std::setw(4) << std::setfill('0') << captured_frames << ".png";
            renderer.take_screenshot(fname.str());
            captured_frames++;
            if (captured_frames >= capture_frames_count) {
                break;
            }
        }
        if (!screenshot_path.empty() && (sim.state().active_vehicles >= 10 || frame_count >= 600)) {
            renderer.take_screenshot(screenshot_path);
            break;
        }
    }

    if (!csv_summary_path.empty()) {
        static_cast<void>(sim.export_summary_csv(csv_summary_path));
    }
    if (!csv_timeseries_path.empty()) {
        static_cast<void>(sim.export_timeseries_csv(csv_timeseries_path));
    }

    return 0;
}
