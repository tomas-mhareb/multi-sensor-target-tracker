/// Entry point for the tracking engine.
///
/// Replays a run's measurement stream through the filter and writes the resulting
/// track stream. File replay is the canonical interface (ADR-005); the UDP transport
/// added at V0.9 carries the identical schema, so nothing below the reader changes.
///
/// Usage:
///   tracker --run <run-dir> [--q <m^2/s^3>] [--velocity-sigma <m/s>] [--out <path>]
///   tracker --version
///
/// The run directory is read as a self-describing unit: measurements.jsonl for input
/// and run_summary.json for sensor geometry. tracks.jsonl is written beside them.

#include "mstt/core/Frames.hpp"
#include "mstt/core/Types.hpp"
#include "mstt/io/MeasurementReader.hpp"
#include "mstt/io/RunSummary.hpp"
#include "mstt/io/TrackWriter.hpp"
#include "mstt/tracking/SingleTargetTracker.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <exception>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <string>
#include <vector>

namespace {

constexpr const char* kVersion = MSTT_VERSION;

void print_version() {
    std::cout << "mstt tracking engine " << kVersion << "\n"
              << "  state dimension : " << mstt::core::kStateDim << "\n"
              << "  frame           : East-North, angles CCW from +x, radians\n"
              << "  filter          : linear Kalman, converted radar measurements\n";
}

void print_usage(std::ostream& stream) {
    stream << "Usage:\n"
           << "  tracker --run <run-dir> [--q <m^2/s^3>] [--velocity-sigma <m/s>] "
              "[--out <path>]\n"
           << "  tracker --version\n\n"
           << "Reads <run-dir>/measurements.jsonl and <run-dir>/run_summary.json, and\n"
           << "writes <run-dir>/tracks.jsonl unless --out names another path.\n";
}

struct Options {
    std::string run_dir;
    std::string out_path;
    mstt::tracking::TrackerConfig tracker;
};

/// Parse one numeric option, rejecting trailing junk.
///
/// std::stod stops at the first character it cannot use, so "0.5x" and even "x" would
/// otherwise be accepted as 0.5 and 0. A mistyped tuning parameter silently becoming a
/// different number is exactly the kind of error that makes a recorded result
/// unreproducible.
double parse_number(const std::string& flag, const char* text) {
    std::size_t consumed = 0;
    const std::string value(text);
    double parsed = 0.0;
    try {
        parsed = std::stod(value, &consumed);
    } catch (const std::exception&) {
        throw std::invalid_argument(flag + " expects a number, got '" + value + "'");
    }
    if (consumed != value.size()) {
        throw std::invalid_argument(flag + " expects a number, got '" + value + "'");
    }
    return parsed;
}

Options parse_arguments(int argc, char** argv) {
    Options options;

    for (int i = 1; i < argc; ++i) {
        const std::string flag(argv[i]);
        const auto require_value = [&](const char* name) -> const char* {
            if (i + 1 >= argc) {
                throw std::invalid_argument(std::string(name) + " requires a value");
            }
            return argv[++i];
        };

        if (flag == "--run") {
            options.run_dir = require_value("--run");
        } else if (flag == "--out") {
            options.out_path = require_value("--out");
        } else if (flag == "--q") {
            options.tracker.process_noise_intensity_mps3 = parse_number(flag, require_value("--q"));
        } else if (flag == "--velocity-sigma") {
            options.tracker.initial_velocity_sigma_mps =
                parse_number(flag, require_value("--velocity-sigma"));
        } else {
            throw std::invalid_argument("unrecognized argument '" + flag + "'");
        }
    }

    if (options.run_dir.empty()) {
        throw std::invalid_argument("--run is required");
    }
    if (options.out_path.empty()) {
        options.out_path = options.run_dir + "/tracks.jsonl";
    }
    return options;
}

int run(const Options& options) {
    const std::string measurements_path = options.run_dir + "/measurements.jsonl";
    const std::string summary_path = options.run_dir + "/run_summary.json";

    mstt::tracking::SingleTargetTracker tracker(options.tracker,
                                                mstt::io::read_sensor_positions(summary_path));
    mstt::io::MeasurementReader reader(measurements_path);
    mstt::io::TrackWriter writer(options.out_path);

    // Wall-clock timing of the update cycle only: reading, parsing and writing are
    // excluded, because a socket transport at V0.9 replaces them and SYS-007 is about
    // the filter's cycle. Simulation time and wall-clock time stay strictly separate
    // (docs/conventions.md section 4).
    std::vector<double> cycle_us;
    double nis_total = 0.0;
    long long nis_samples = 0;

    while (const auto measurement = reader.next()) {
        const auto started = std::chrono::steady_clock::now();
        const mstt::io::TrackRecord record = tracker.process(*measurement);
        const auto finished = std::chrono::steady_clock::now();

        cycle_us.push_back(std::chrono::duration<double, std::micro>(finished - started).count());
        if (record.kind == "update") {
            nis_total += record.nis;
            ++nis_samples;
        }
        writer.write(record);
    }

    if (cycle_us.empty()) {
        std::cerr << "no measurements read from " << measurements_path << "\n";
        return 1;
    }

    std::sort(cycle_us.begin(), cycle_us.end());
    const double mean_us = std::accumulate(cycle_us.begin(), cycle_us.end(), 0.0) /
                           static_cast<double>(cycle_us.size());

    std::cout << "measurements read : " << reader.count() << "\n"
              << "track records     : " << writer.count() << "\n"
              << "mean NIS          : " << std::fixed << std::setprecision(4)
              << (nis_samples > 0 ? nis_total / static_cast<double>(nis_samples) : 0.0) << " over "
              << nis_samples << " updates\n"
              << "cycle time        : mean " << std::setprecision(2) << mean_us << " us, median "
              << cycle_us[cycle_us.size() / 2] << " us, max " << cycle_us.back() << " us\n"
              << "                    (single target; SYS-007 is specified for ten and is "
                 "not measured here)\n"
              << "written           : " << options.out_path << "\n";

    if (tracker.ambiguous_measurements() > 0) {
        // Loud, and on stderr, because the resulting track is not a valid measurement
        // of filter performance and a quiet note would be read as a success.
        std::cerr << "\nWARNING: " << tracker.ambiguous_measurements()
                  << " measurement(s) arrived at a timestamp already seen from the same "
                     "sensor.\n"
                  << "This input requires data association, which arrives at V0.5. Every such\n"
                  << "measurement was folded into the track regardless of whether it belongs "
                     "to it,\n"
                  << "so this run's accuracy figures are not valid. Use a clutter-free "
                     "scenario\n"
                  << "such as config/scenarios/G_single_clean.yaml.\n";
        return 2;
    }

    return 0;
}

} // namespace

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "--version") == 0) {
        print_version();
        return 0;
    }
    if (argc == 1 ||
        (argc > 1 && (std::strcmp(argv[1], "--help") == 0 || std::strcmp(argv[1], "-h") == 0))) {
        print_usage(std::cout);
        return argc == 1 ? 1 : 0;
    }

    try {
        return run(parse_arguments(argc, argv));
    } catch (const std::invalid_argument& error) {
        std::cerr << "mstt: " << error.what() << "\n\n";
        print_usage(std::cerr);
        return 1;
    } catch (const std::exception& error) {
        std::cerr << "mstt: " << error.what() << "\n";
        return 1;
    }
}
