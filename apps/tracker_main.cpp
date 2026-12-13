/// Entry point for the tracking engine.
///
/// Replays a run's measurement stream through the filter and writes the resulting
/// track stream. File replay is the canonical interface (ADR-005); the UDP transport
/// added at V0.9 carries the identical schema, so nothing below the reader changes.
///
/// Usage:
///   tracker --run <run-dir> [--q <m^2/s^3>] [--velocity-sigma <m/s>] [--gate <p>]
///           [--out <path>] [--log <path>] [--log-level <severity>]
///   tracker --version
///
/// The run directory is read as a self-describing unit: measurements.jsonl for input
/// and run_summary.json for sensor geometry. tracks.jsonl and run.log are written
/// beside them.

#include "mstt/core/Frames.hpp"
#include "mstt/core/Types.hpp"
#include "mstt/io/MeasurementReader.hpp"
#include "mstt/io/RunSummary.hpp"
#include "mstt/io/TrackWriter.hpp"
#include "mstt/logging/Logger.hpp"
#include "mstt/tracking/MultiTargetTracker.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <exception>
#include <fstream>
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
              "[--gate <p>]\n"
           << "          [--out <path>] [--log <path>] [--log-level <severity>]\n"
           << "  tracker --version\n\n"
           << "Reads <run-dir>/measurements.jsonl and <run-dir>/run_summary.json, and\n"
           << "writes <run-dir>/tracks.jsonl unless --out names another path.\n\n"
           << "Structured log records go to <run-dir>/run.log unless --log names another\n"
           << "path. --log-level is one of trace, debug, info, warning, error; it\n"
           << "defaults to info. Timestamps in the log are simulation time, never the\n"
           << "wall clock, so a run's log reproduces byte for byte (SYS-003).\n";
}

struct Options {
    std::string run_dir;
    std::string out_path;
    std::string log_path;
    /// Info by default: lifecycle events but not per-scan or per-measurement detail.
    /// Debug and trace are proportional to the scan and measurement counts, so making
    /// either the default would write a log larger than the measurement stream.
    mstt::logging::Severity log_level = mstt::logging::Severity::Info;
    mstt::tracking::MultiTargetTrackerConfig tracker;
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
        } else if (flag == "--log") {
            options.log_path = require_value("--log");
        } else if (flag == "--log-level") {
            options.log_level = mstt::logging::severity_from_string(require_value("--log-level"));
        } else if (flag == "--q") {
            options.tracker.process_noise_intensity_mps3 = parse_number(flag, require_value("--q"));
        } else if (flag == "--gate") {
            options.tracker.gate_probability = parse_number(flag, require_value("--gate"));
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
    if (options.log_path.empty()) {
        options.log_path = options.run_dir + "/run.log";
    }
    return options;
}

int run(const Options& options) {
    const std::string measurements_path = options.run_dir + "/measurements.jsonl";
    const std::string summary_path = options.run_dir + "/run_summary.json";

    mstt::tracking::MultiTargetTracker tracker(options.tracker,
                                               mstt::io::read_sensor_positions(summary_path));
    mstt::io::MeasurementReader reader(measurements_path);
    mstt::io::TrackWriter writer(options.out_path);

    // Opened before any work so that a failure to create the log is reported before a
    // run begins rather than after it has already produced tracks nobody can explain.
    std::ofstream log_file(options.log_path);
    if (!log_file) {
        throw std::runtime_error("cannot create log at " + options.log_path);
    }
    mstt::logging::Logger logger(log_file, options.log_level);

    // t_s = 0 for the run's own records: the first scan's timestamp is not known until
    // it has been read, and the run does begin at simulation time zero by the
    // convention of section 4. Configuration is recorded because a log that cannot say
    // what the tracker was tuned to cannot explain what it did.
    logger.log(0.0, mstt::logging::Severity::Info, "app",
               "run started: " + options.run_dir +
                   ", q=" + std::to_string(options.tracker.process_noise_intensity_mps3) +
                   " m^2/s^3, gate p=" + std::to_string(options.tracker.gate_probability) +
                   ", velocity sigma=" +
                   std::to_string(options.tracker.initial_velocity_sigma_mps) + " m/s");

    // Wall-clock timing of the update cycle only: reading, parsing and writing are
    // excluded, because a socket transport at V0.9 replaces them and SYS-007 is about
    // the filter's cycle. Simulation time and wall-clock time stay strictly separate
    // (docs/conventions.md section 4).
    std::vector<double> cycle_us;
    double nis_total = 0.0;
    long long nis_samples = 0;
    double last_scan_t_s = 0.0;

    // The unit of work is a scan, not a measurement: association is a decision about
    // a set of measurements taken together. A scan is accumulated from the stream and
    // dispatched when the timestamp or the sensor changes, so the reader stays
    // streaming and a run's measurements are never all held in memory at once.
    std::vector<mstt::io::Measurement> scan;
    const auto dispatch = [&]() {
        if (scan.empty()) {
            return;
        }
        last_scan_t_s = scan.front().t_s;
        const auto started = std::chrono::steady_clock::now();
        const std::vector<mstt::io::TrackRecord> records = tracker.process_scan(scan);
        const auto finished = std::chrono::steady_clock::now();

        // Timed per scan, which is what SYS-007 specifies: one update cycle for ten
        // simultaneous targets. Dividing by the measurement count would report the
        // cost of a track rather than of a cycle, and association is quadratic in the
        // scan's size, so the two diverge exactly where it matters.
        cycle_us.push_back(std::chrono::duration<double, std::micro>(finished - started).count());
        for (const mstt::io::TrackRecord& record : records) {
            if (record.kind == "update") {
                nis_total += record.nis;
                ++nis_samples;
            }
            writer.write(record);
        }
        scan.clear();
    };

    while (const auto measurement = reader.next()) {
        const bool continues_scan = !scan.empty() && scan.front().t_s == measurement->t_s &&
                                    scan.front().sensor_id == measurement->sensor_id;
        if (!continues_scan) {
            dispatch();
        }
        scan.push_back(*measurement);
    }
    dispatch();

    if (cycle_us.empty()) {
        logger.log(0.0, mstt::logging::Severity::Error, "app",
                   "no measurements read from " + measurements_path);
        std::cerr << "no measurements read from " << measurements_path << "\n";
        return 1;
    }

    logger.log(last_scan_t_s, mstt::logging::Severity::Info, "app",
               "run finished: " + std::to_string(reader.count()) + " measurements over " +
                   std::to_string(cycle_us.size()) + " scans, " +
                   std::to_string(tracker.tracks_initiated()) + " tracks initiated, " +
                   std::to_string(tracker.track_count()) + " held");

    std::sort(cycle_us.begin(), cycle_us.end());
    const double mean_us = std::accumulate(cycle_us.begin(), cycle_us.end(), 0.0) /
                           static_cast<double>(cycle_us.size());

    std::cout << "measurements read : " << reader.count() << "\n"
              << "track records     : " << writer.count() << "\n"
              << "mean NIS          : " << std::fixed << std::setprecision(4)
              << (nis_samples > 0 ? nis_total / static_cast<double>(nis_samples) : 0.0) << " over "
              << nis_samples << " updates\n"
              << "scans             : " << cycle_us.size() << "\n"
              << "tracks            : " << tracker.track_count() << " held, "
              << tracker.tracks_initiated() << " initiated\n"
              << "cycle time        : mean " << std::setprecision(2) << mean_us << " us, median "
              << cycle_us[cycle_us.size() / 2] << " us, max " << cycle_us.back() << " us per scan\n"
              << "written           : " << options.out_path << "\n"
              << "log               : " << options.log_path << " ("
              << mstt::logging::to_string(logger.threshold()) << " and above, " << logger.emitted()
              << " emitted, " << logger.suppressed() << " suppressed)\n";

    if (tracker.measurements_unassociated() > static_cast<long long>(tracker.track_count())) {
        logger.log(last_scan_t_s, mstt::logging::Severity::Warning, "app",
                   std::to_string(tracker.measurements_unassociated()) +
                       " measurements associated with no existing track, against " +
                       std::to_string(tracker.track_count()) +
                       " tracks held; accuracy figures for this run are not valid");
        // Loud, and on stderr, because the resulting tracks are not a valid
        // measurement of filter performance and a quiet note would read as success.
        //
        // On a clean scenario the only unassociated measurements are the ones that
        // initiated each track, so this count equals the track count exactly. Any
        // excess means measurements arrived belonging to no track: clutter, or a
        // track whose gate had drifted off its target. V0.5 initiates a track for
        // each and never deletes it, so the run is outside the tool's validity.
        std::cerr << "\nWARNING: " << tracker.measurements_unassociated()
                  << " measurement(s) were associated with no existing track, against "
                  << tracker.track_count() << " track(s) held.\n"
                  << "Each initiated a track that V0.5 will never delete. Track management "
                     "is V0.6\n"
                  << "(SYS-008), so a cluttered scenario's accuracy figures are not valid "
                     "here. Use\n"
                  << "a clutter-free scenario such as config/scenarios/D_crossing.yaml.\n";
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
