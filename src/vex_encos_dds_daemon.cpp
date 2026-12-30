#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>

#include "vex_encos/dds_bridge.hpp"
#include "vex_encos/encos_runtime.hpp"

namespace {

std::atomic<bool> g_stop_requested{false};

void SignalHandler(int /*signum*/) {
    g_stop_requested.store(true, std::memory_order_release);
}

void InstallSignalHandlers() {
    struct sigaction sa {};
    sa.sa_handler = &SignalHandler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    ::sigaction(SIGINT, &sa, nullptr);
    ::sigaction(SIGTERM, &sa, nullptr);
}

void PrintUsage(const char* prog) {
    std::cout
        << "Usage: " << prog << " --control-json <path> [options]\n\n"
        << "Standalone ROS2-free 500 Hz RT Encos-to-CycloneDDS daemon.\n"
        << "Uses ONLY open-source Encos, joint_sdk, Eclipse CycloneDDS, and BSD-3-Clause unitree_hg IDL.\n\n"
        << "Options:\n"
        << "  --control-json <path>           Path to Encos control.json (required)\n"
        << "  --backend encos|mujoco          Hardware (default encos) or local simulation\n"
        << "  --sim-socket <path>             H180 MuJoCo SOCK_SEQPACKET endpoint\n"
        << "  --profile h180                  H180 policy joint order and IMU bus 0\n"
        << "  --ethercat-interface <iface>    NIC placeholder or Fake name (default: enp86s0)\n"
        << "  --adapter <type>                Adapter placeholder (default: Ethercat), Fake for offline\n"
        << "  --dds-interface <iface>         CycloneDDS network interface (default: lo)\n"
        << "  --domain-id <uint32>            CycloneDDS domain ID (default: 0)\n"
        << "  --damping-kd <float>            Safe damping Kd gain (default: 0.5)\n"
        << "  --cmd-timeout-ms <int>          Stale cmd_seq watchdog timeout in ms (default: 150)\n"
        << "  --imu-slave <int>               IMU adapter slave index (default: 0)\n"
        << "  --imu-bus <int>                 IMU CAN bus index (default: 7, H180: 0)\n"
        << "  --imu-idx <int>                 IMU device index (default: 0)\n"
        << "  --imu-pitch-offset-deg <deg>    Optional IMU local +Y mounting pitch offset in deg (default: 0.0)\n"
        << "  --sdk-log-dir <path>            Optional Encos Zstd CSV log output directory\n"
        << "  --rate-hz <float>               Control loop rate in Hz (default: 500.0)\n"
        << "  --status-max-life-cycle <int>   Motor status watchdog life cycle count (default: 10)\n"
        << "  --plugin-path <path>            Optional override for Encos plugin directory\n"
        << "  --no-mlock                      Disable mlockall (sets ENCOS_MEMORY_LOCK=none for Fake/tests)\n"
        << "  --fake-imu                      Synthesize upright identity IMU (for offline Fake adapter runs)\n"
        << "  -h, --help                      Show this help message\n";
}

struct DaemonCliOptions {
    vex_encos::RuntimeConfig runtime;
    vex_encos::DdsBridgeConfig dds;
    bool show_help{false};
};

std::string RequireValue(int argc, char** argv, int& i, std::string_view flag) {
    if (i + 1 >= argc) {
        throw std::invalid_argument(std::string("Missing value for ") + std::string(flag));
    }
    return std::string(argv[++i]);
}

DaemonCliOptions ParseArgs(int argc, char** argv) {
    DaemonCliOptions opts;
    std::optional<int> imu_bus_override;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg(argv[i]);
        if (arg == "-h" || arg == "--help") {
            opts.show_help = true;
            return opts;
        } else if (arg == "--control-json") {
            opts.runtime.control_json_path = RequireValue(argc, argv, i, arg);
        } else if (arg == "--backend") {
            const auto mode = RequireValue(argc, argv, i, arg);
            if (mode != "encos" && mode != "mujoco") throw std::invalid_argument("Unknown backend");
            opts.runtime.mujoco = mode == "mujoco";
        } else if (arg == "--sim-socket") {
            opts.runtime.sim_socket = RequireValue(argc, argv, i, arg);
        } else if (arg == "--profile") {
            if (RequireValue(argc, argv, i, arg) != "h180") {
                throw std::invalid_argument("Expected --profile h180");
            }
            opts.runtime.UseH180Profile();
        } else if (arg == "--ethercat-interface") {
            opts.runtime.ethercat_interface = RequireValue(argc, argv, i, arg);
        } else if (arg == "--adapter") {
            opts.runtime.adapter_type = RequireValue(argc, argv, i, arg);
        } else if (arg == "--dds-interface") {
            opts.dds.interface_name = RequireValue(argc, argv, i, arg);
        } else if (arg == "--domain-id") {
            const unsigned long v = std::stoul(RequireValue(argc, argv, i, arg));
            opts.dds.domain_id = static_cast<uint32_t>(v);
        } else if (arg == "--damping-kd") {
            opts.runtime.damping_kd = std::stof(RequireValue(argc, argv, i, arg));
        } else if (arg == "--cmd-timeout-ms") {
            opts.runtime.cmd_timeout_ms = std::stoi(RequireValue(argc, argv, i, arg));
        } else if (arg == "--imu-slave") {
            opts.runtime.imu_slave_idx = std::stoi(RequireValue(argc, argv, i, arg));
        } else if (arg == "--imu-bus") {
            imu_bus_override = std::stoi(RequireValue(argc, argv, i, arg));
        } else if (arg == "--imu-idx") {
            opts.runtime.imu_idx = std::stoi(RequireValue(argc, argv, i, arg));
        } else if (arg == "--imu-pitch-offset-deg") {
            opts.runtime.imu_pitch_offset_deg = std::stod(RequireValue(argc, argv, i, arg));
        } else if (arg == "--sdk-log-dir") {
            opts.runtime.sdk_log_dir = RequireValue(argc, argv, i, arg);
        } else if (arg == "--rate-hz") {
            opts.runtime.rate_hz = std::stod(RequireValue(argc, argv, i, arg));
        } else if (arg == "--status-max-life-cycle") {
            opts.runtime.status_max_life_cycle = std::stoi(RequireValue(argc, argv, i, arg));
        } else if (arg == "--plugin-path") {
            opts.runtime.plugin_path = RequireValue(argc, argv, i, arg);
        } else if (arg == "--no-mlock") {
            opts.runtime.no_mlock = true;
        } else if (arg == "--fake-imu") {
            opts.runtime.imu_mode = vex_encos::ImuMode::FakeIdentity;
        } else {
            throw std::invalid_argument(std::string("Unknown argument: ") + std::string(arg));
        }
    }

    if (imu_bus_override) {
        opts.runtime.imu_bus_idx = *imu_bus_override;
    }
    if (opts.runtime.control_json_path.empty()) {
        throw std::invalid_argument("--control-json is required");
    }
    return opts;
}

}  // namespace

int main(int argc, char** argv) {
    DaemonCliOptions opts;
    try {
        opts = ParseArgs(argc, argv);
        if (opts.show_help) {
            PrintUsage(argv[0]);
            return 0;
        }
    } catch (const std::exception& ex) {
        std::cerr << "[vex_encos_dds_daemon] Argument error: " << ex.what() << "\n\n";
        PrintUsage(argv[0]);
        return 2;
    }

    InstallSignalHandlers();

    try {
        vex_encos::EncosRuntime runtime(opts.runtime);
        runtime.Init();
        runtime.Activate();

        opts.dds.num_joints = runtime.NumJoints();
        vex_encos::CycloneDdsBridge dds_bridge(opts.dds);

        dds_bridge.SetLowCmdCallback([&runtime](const vex_encos::LowCmdTarget& cmd) {
            runtime.SubmitCommand(cmd);
        });

        runtime.SetStateCallback([&dds_bridge](const vex_encos::LowStateSnapshot& snapshot) {
            dds_bridge.PublishLowState(snapshot);
        });

        // Publish initial activated Damping state immediately before starting the 500 Hz loop.
        dds_bridge.PublishLowState(runtime.GetLatestState());
        runtime.Start();

        std::cout << "[vex_encos_dds_daemon] Running: joints=" << runtime.NumJoints()
                  << " adapter=" << runtime.GetAdapterType()
                  << " hw_iface=" << runtime.GetAdapterName()
                  << " dds_iface=" << opts.dds.interface_name
                  << " domain_id=" << opts.dds.domain_id
                  << " rate_hz=" << opts.runtime.rate_hz
                  << " damping_kd=" << opts.runtime.damping_kd
                  << " cmd_timeout_ms=" << opts.runtime.cmd_timeout_ms
                  << " imu_bus=" << opts.runtime.imu_bus_idx
                  << " imu_mode="
                  << (opts.runtime.mujoco ? "MuJoCo" : opts.runtime.imu_mode == vex_encos::ImuMode::Hardware ? "Hardware" : "FakeIdentity")
                  << " initial_state=" << vex_encos::RuntimeStateName(runtime.GetState())
                  << std::endl;

        vex_encos::RuntimeState last_reported_state = runtime.GetState();
        auto next_stats = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (!g_stop_requested.load(std::memory_order_acquire)) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            const vex_encos::RuntimeState cur = runtime.GetState();
            if (opts.runtime.mujoco && std::chrono::steady_clock::now() >= next_stats) {
                std::cout << "[MuJoCo] state=" << vex_encos::RuntimeStateName(cur)
                          << " cycles=" << runtime.GetCycleCount()
                          << " tx=" << dds_bridge.GetPublishedStateCount()
                          << " rx=" << dds_bridge.GetReceivedCmdCount()
                          << " crc_err=" << dds_bridge.GetCrcErrorCount() << std::endl;
                next_stats = std::chrono::steady_clock::now() + std::chrono::seconds(5);
            }
            if (cur != last_reported_state) {
                std::cout << "[vex_encos_dds_daemon] State transition: "
                          << vex_encos::RuntimeStateName(last_reported_state) << " -> "
                          << vex_encos::RuntimeStateName(cur);
                if (cur == vex_encos::RuntimeState::Fault) {
                    std::cout << " (" << runtime.GetFaultReason() << ")";
                }
                std::cout << " (cycles=" << runtime.GetCycleCount()
                          << ", tx=" << dds_bridge.GetPublishedStateCount()
                          << ", rx=" << dds_bridge.GetReceivedCmdCount()
                          << ", crc_err=" << dds_bridge.GetCrcErrorCount() << ")" << std::endl;
                last_reported_state = cur;
            }
        }

        std::cout << "[vex_encos_dds_daemon] Shutdown requested; entering safe stop..."
                  << std::endl;
        dds_bridge.SetLowCmdCallback(nullptr);
        runtime.SetStateCallback(nullptr);
        runtime.Shutdown();
        std::cout << "[vex_encos_dds_daemon] Clean shutdown complete." << std::endl;
        return 0;
    } catch (const std::exception& ex) {
        std::cerr << "[vex_encos_dds_daemon] Fatal error: " << ex.what() << std::endl;
        return 1;
    }
}
