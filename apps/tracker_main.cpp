/// Entry point for the tracking engine.
///
/// Replays a run's measurement stream through the filter and writes the resulting
/// track stream. File replay is the canonical interface (ADR-005); the UDP transport
/// added at V0.9 carries the identical schema, so nothing below the reader changes.
///
/// Usage:
///   tracker --run <run-dir> [--q <m^2/s^3>] [--velocity-sigma <m/s>] [--gate <p>]
///           [--confirm-hits <M>] [--confirm-window <N>] [--delete-misses <K>]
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
#include "mstt/io/RunTiming.hpp"
#include "mstt/io/TrackWriter.hpp"
#include "mstt/io/TrackerConfigWriter.hpp"
#include "mstt/io/UdpMeasurementReceiver.hpp"
#include "mstt/logging/Logger.hpp"
#include "mstt/tracking/MultiTargetTracker.hpp"

#include <chrono>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace {

constexpr const char* kVersion = MSTT_VERSION;

void print_version() {
    std::cout << "mstt tracking engine " << kVersion << "\n"
              << "  state dimension : " << mstt::core::kStateDim << "\n"
              << "  frame           : East-North, angles CCW from +x, radians\n"
              << "  filter          : linear Kalman on converted radar measurements,\n"
              << "                    extended Kalman on camera pixel columns\n"
              << "  association     : gated global nearest neighbour, NIS + ln|S|\n"
              << "  track lifecycle : tentative, confirmed at M of N, deleted after K misses\n";
}

void print_usage(std::ostream& stream) {
    stream << "Usage:\n"
           << "  tracker --run <run-dir> [--q <m^2/s^3>] [--velocity-sigma <m/s>] "
              "[--gate <p>]\n"
           << "          [--confirm-hits <M>] [--confirm-window <N>] "
              "[--delete-misses <K>]\n"
           << "          [--out <path>] [--log <path>] [--log-level <severity>]\n"
           << "          [--udp <port> [--udp-idle-timeout <s>] [--udp-receive-buffer <bytes>]]\n"
           << "  tracker --version\n\n"
           << "Reads <run-dir>/measurements.jsonl and <run-dir>/run_summary.json, and\n"
           << "writes <run-dir>/tracks.jsonl unless --out names another path.\n\n"
           << "Structured log records go to <run-dir>/run.log unless --log names another\n"
           << "path. --log-level is one of trace, debug, info, warning, error; it\n"
           << "defaults to info. Timestamps in the log are simulation time, never the\n"
           << "wall clock, so a run's log reproduces byte for byte (SYS-003).\n\n"
           << "--confirm-hits (M), --confirm-window (N) and --delete-misses (K) are the\n"
           << "track lifecycle of SYS-008: a track confirms on M detections within its\n"
           << "first N scans and is deleted after K consecutive scans with none. They\n"
           << "default to 3, 5 and 4.\n\n"
           << "--udp receives the measurements on 127.0.0.1:<port> instead of reading\n"
           << "measurements.jsonl (ADR-005); 0 picks a free port. The tracker prints\n"
           << "'listening on udp 127.0.0.1:<port>' once bound, and stops at the sender's\n"
           << "end-of-stream datagram or after --udp-idle-timeout seconds without one\n"
           << "(default 10). Late and malformed datagrams are dropped and counted.\n"
           << "--udp-receive-buffer requests a kernel buffer (default 4 MiB); the system\n"
           << "may grant less, and the tracker prints what it got. A tracker slower than\n"
           << "its feed fills that buffer, and the kernel then drops datagrams.\n"
           << "run_summary.json is still read from <run-dir>.\n";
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
    /// Receive over UDP on this loopback port instead of reading measurements.jsonl.
    std::optional<std::uint16_t> udp_port;
    double udp_idle_timeout_s = 10.0;
    int udp_receive_buffer_bytes = mstt::io::UdpReceiverConfig{}.receive_buffer_bytes;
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

/// Parse one integer option, rejecting trailing junk and anything out of range.
///
/// Separate from parse_number rather than rounding its result: --confirm-hits 2.5 is
/// not a value the lifecycle can honour, and silently taking it as 2 or 3 would make
/// a recorded result depend on a rounding rule nobody wrote down.
int parse_integer(const std::string& flag, const char* text) {
    std::size_t consumed = 0;
    const std::string value(text);
    long parsed = 0;
    try {
        parsed = std::stol(value, &consumed);
    } catch (const std::exception&) {
        throw std::invalid_argument(flag + " expects a whole number, got '" + value + "'");
    }
    if (consumed != value.size() || parsed < std::numeric_limits<int>::min() ||
        parsed > std::numeric_limits<int>::max()) {
        throw std::invalid_argument(flag + " expects a whole number, got '" + value + "'");
    }
    return static_cast<int>(parsed);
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
        } else if (flag == "--confirm-hits") {
            options.tracker.lifecycle.confirm_hits =
                parse_integer(flag, require_value("--confirm-hits"));
        } else if (flag == "--confirm-window") {
            options.tracker.lifecycle.confirm_window_scans =
                parse_integer(flag, require_value("--confirm-window"));
        } else if (flag == "--delete-misses") {
            options.tracker.lifecycle.delete_misses =
                parse_integer(flag, require_value("--delete-misses"));
        } else if (flag == "--gate") {
            options.tracker.gate_probability = parse_number(flag, require_value("--gate"));
        } else if (flag == "--udp") {
            const int port = parse_integer(flag, require_value("--udp"));
            if (port < 0 || port > std::numeric_limits<std::uint16_t>::max()) {
                throw std::invalid_argument("--udp expects a port from 0 to 65535");
            }
            options.udp_port = static_cast<std::uint16_t>(port);
        } else if (flag == "--udp-receive-buffer") {
            options.udp_receive_buffer_bytes =
                parse_integer(flag, require_value("--udp-receive-buffer"));
            if (options.udp_receive_buffer_bytes <= 0) {
                throw std::invalid_argument("--udp-receive-buffer expects a positive size");
            }
        } else if (flag == "--udp-idle-timeout") {
            options.udp_idle_timeout_s = parse_number(flag, require_value("--udp-idle-timeout"));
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

    // The log is opened first, and before the tracker, for two reasons: a failure to
    // create it should be reported before a run begins rather than after it has
    // produced tracks nobody can explain, and the tracker is handed the logger at
    // construction so that nothing it does -- including rejecting its own
    // configuration -- happens unobserved.
    std::ofstream log_file(options.log_path);
    if (!log_file) {
        throw std::runtime_error("cannot create log at " + options.log_path);
    }
    mstt::logging::Logger logger(log_file, options.log_level);

    mstt::tracking::MultiTargetTracker tracker(options.tracker,
                                               mstt::io::read_sensor_positions(summary_path),
                                               mstt::io::read_cameras(summary_path), &logger);
    // The transport adapter of ADR-005: everything below reads through `source` and
    // cannot tell which one it is.
    std::unique_ptr<mstt::io::MeasurementSource> source;
    const mstt::io::UdpMeasurementReceiver* udp = nullptr;
    std::string source_name = measurements_path;
    if (options.udp_port) {
        auto receiver =
            std::make_unique<mstt::io::UdpMeasurementReceiver>(mstt::io::UdpReceiverConfig{
                *options.udp_port, options.udp_idle_timeout_s, options.udp_receive_buffer_bytes});
        udp = receiver.get();
        source_name = "udp " + receiver->address();
        source = std::move(receiver);
    } else {
        source = std::make_unique<mstt::io::MeasurementReader>(measurements_path);
    }
    mstt::io::MeasurementSource& reader = *source;
    mstt::io::TrackWriter writer(options.out_path);

    // Written before the run rather than after, so that a run interrupted part way
    // still leaves behind what it was tuned with. The tracker's own constructor has
    // already rejected an unusable lifecycle by this point, so the file never records
    // a configuration the engine refused.
    const std::string config_path = options.run_dir + "/tracker_config.json";
    mstt::io::write_tracker_config(config_path, options.tracker);

    // t_s = 0 for the run's own records: the first scan's timestamp is not known until
    // it has been read, and the run does begin at simulation time zero by the
    // convention of section 4. Configuration is recorded because a log that cannot say
    // what the tracker was tuned to cannot explain what it did.
    logger.log(
        0.0, mstt::logging::Severity::Info, "app",
        "run started: " + options.run_dir +
            ", q=" + std::to_string(options.tracker.process_noise_intensity_mps3) +
            " m^2/s^3, gate p=" + std::to_string(options.tracker.gate_probability) +
            ", velocity sigma=" + std::to_string(options.tracker.initial_velocity_sigma_mps) +
            " m/s, M/N/K=" + std::to_string(options.tracker.lifecycle.confirm_hits) + "/" +
            std::to_string(options.tracker.lifecycle.confirm_window_scans) + "/" +
            std::to_string(options.tracker.lifecycle.delete_misses));

    // Wall-clock timing of the update cycle only: reading, parsing and writing are
    // excluded, because a socket transport at V0.9 replaces them and SYS-007 is about
    // the filter's cycle. Simulation time and wall-clock time stay strictly separate
    // (docs/conventions.md section 4).
    std::vector<double> cycle_us;
    // Per sensor, because a radar's NIS has two degrees of freedom and a camera's one
    // (V0.9): a pooled mean has an expectation that depends on the mix of sensors and
    // describes neither. On I_radar_camera it read 1.48.
    std::map<std::string, std::pair<double, long long>> nis_by_sensor;
    double last_scan_t_s = 0.0;
    std::optional<double> first_scan_t_s;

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
        if (!first_scan_t_s.has_value()) {
            first_scan_t_s = last_scan_t_s;
        }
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
                auto& [total, samples] = nis_by_sensor[record.sensor_id];
                total += record.nis;
                ++samples;
            }
            writer.write(record);
        }
        scan.clear();
    };

    if (udp != nullptr) {
        // Flushed, because a sender started by a script waits for this line before
        // sending anything: a datagram sent to a port nobody has bound yet is gone.
        std::cout << "listening on " << source_name << " (receive buffer "
                  << udp->receive_buffer_bytes() << " bytes)\n"
                  << std::flush;
    }

    // Whole-run timing for timing.json (V1.0): wall-clock and processor time from here
    // to the end of the stream, reading, parsing and writing included, so the share of
    // a core the tracker needs is the share the whole program needs. Never logged:
    // run.log reproduces byte for byte (SYS-003), and these change on every run.
    const auto run_started = std::chrono::steady_clock::now();
    const std::clock_t cpu_started = std::clock();

    while (const auto measurement = reader.next()) {
        const bool continues_scan = !scan.empty() && scan.front().t_s == measurement->t_s &&
                                    scan.front().sensor_id == measurement->sensor_id;
        if (!continues_scan) {
            dispatch();
        }
        scan.push_back(*measurement);
    }
    dispatch();
    const std::clock_t cpu_finished = std::clock();
    const auto run_finished = std::chrono::steady_clock::now();

    if (cycle_us.empty()) {
        logger.log(0.0, mstt::logging::Severity::Error, "app",
                   "no measurements read from " +
                       std::string(udp != nullptr ? "udp" : measurements_path));
        std::cerr << "no measurements read from " << source_name << "\n";
        return 1;
    }

    logger.log(last_scan_t_s, mstt::logging::Severity::Info, "app",
               "run finished: " + std::to_string(reader.count()) + " measurements over " +
                   std::to_string(cycle_us.size()) + " scans, " +
                   std::to_string(tracker.tracks_initiated()) + " tracks initiated, " +
                   std::to_string(tracker.tracks_confirmed()) + " confirmed, " +
                   std::to_string(tracker.tracks_deleted()) + " deleted, " +
                   std::to_string(tracker.track_count()) + " held");

    if (udp != nullptr) {
        // The port is left out of the log: the operating system chose it, and a log that
        // changed with it would not reproduce byte for byte (SYS-003). stdout has it.
        const auto& counters = udp->counters();
        logger.log(last_scan_t_s, mstt::logging::Severity::Info, "udp",
                   std::to_string(counters.datagrams) + " datagrams, " +
                       std::to_string(counters.accepted) + " accepted; end marker " +
                       (counters.end_marker_received
                            ? "received, sender reported " + std::to_string(counters.records_sent) +
                                  " sent"
                            : "never received"));
        const auto warn = [&](const long long count, const std::string& what) {
            if (count > 0) {
                logger.log(last_scan_t_s, mstt::logging::Severity::Warning, "udp",
                           std::to_string(count) + " " + what);
            }
        };
        warn(counters.late, "datagram(s) dropped as late, each earlier than a record "
                            "already processed");
        warn(counters.malformed, "datagram(s) dropped as malformed, not a measurement record");
        warn(counters.lost(), "datagram(s) lost, sent but never received");
        if (!counters.end_marker_received) {
            logger.log(last_scan_t_s, mstt::logging::Severity::Warning, "udp",
                       "stream ended by the idle timeout; losses cannot be counted");
        }
    }

    mstt::io::RunTiming timing;
    timing.cycle = mstt::io::summarise_cycle_times(cycle_us);
    timing.wall_s = std::chrono::duration<double>(run_finished - run_started).count();
    timing.simulated_s = last_scan_t_s - first_scan_t_s.value_or(last_scan_t_s);
    constexpr auto kClockUnavailable = static_cast<std::clock_t>(-1);
    if (cpu_started != kClockUnavailable && cpu_finished != kClockUnavailable) {
        timing.process_cpu_s =
            static_cast<double>(cpu_finished - cpu_started) / static_cast<double>(CLOCKS_PER_SEC);
    }
    const std::string timing_path = options.run_dir + "/timing.json";
    const auto processor_line = [](const mstt::io::RunTiming& t) {
        std::ostringstream line;
        line << std::fixed << std::setprecision(4);
        if (t.process_cpu_s.has_value()) {
            line << *t.process_cpu_s << " s processor over ";
        } else {
            line << "processor time unavailable; ";
        }
        line << t.wall_s << " s wall, for " << std::setprecision(1) << t.simulated_s
             << " s simulated";
        if (const auto share = t.real_time_core_share()) {
            line << ": " << std::setprecision(3) << 100.0 * *share << "% of one core in real time";
        }
        return line.str();
    };
    mstt::io::write_run_timing(timing_path, timing);

    std::cout << "measurements read : " << reader.count() << "\n"
              << "track records     : " << writer.count() << "\n";
    for (const auto& [sensor_id, sums] : nis_by_sensor) {
        std::cout << "mean NIS          : " << std::fixed << std::setprecision(4)
                  << sums.first / static_cast<double>(sums.second) << " over " << sums.second
                  << " updates from " << sensor_id << "\n";
    }
    if (tracker.camera_updates() > 0 || tracker.camera_measurements_unassociated() > 0) {
        std::cout << "camera            : " << tracker.camera_updates() << " updates, "
                  << tracker.camera_measurements_unassociated()
                  << " measurements discarded (a camera never initiates a track)\n";
    }
    if (udp != nullptr) {
        const auto& counters = udp->counters();
        std::cout << "udp               : " << counters.accepted << " accepted of "
                  << counters.datagrams << " datagrams; " << counters.late << " late, "
                  << counters.malformed << " malformed, "
                  << (counters.lost() >= 0 ? std::to_string(counters.lost())
                                           : std::string("unknown"))
                  << " lost"
                  << (counters.end_marker_received ? "" : " (no end marker: idle timeout)") << "\n";
    }
    std::cout << "scans             : " << cycle_us.size() << "\n"
              << "tracks            : " << tracker.confirmed_track_count() << " confirmed of "
              << tracker.track_count() << " held; " << tracker.tracks_initiated() << " initiated, "
              << tracker.tracks_confirmed() << " confirmed, " << tracker.tracks_deleted()
              << " deleted (" << tracker.tracks_deleted_unconfirmed() << " never confirmed)\n"
              << "cycle time        : mean " << std::setprecision(2) << timing.cycle.mean_us
              << " us, median " << timing.cycle.median_us << " us, p95 " << timing.cycle.p95_us
              << " us, max " << timing.cycle.max_us << " us per scan\n"
              << "processor         : " << processor_line(timing) << "\n"
              << "written           : " << options.out_path << ", " << config_path << ", "
              << timing_path << "\n"
              << "log               : " << options.log_path << " ("
              << mstt::logging::to_string(logger.threshold()) << " and above, " << logger.emitted()
              << " emitted, " << logger.suppressed() << " suppressed)\n";

    if (tracker.tracks_confirmed() == 0) {
        // The V0.5 warning this replaces fired when more measurements went unassociated
        // than there were tracks, and refused cluttered scenarios outright. That test
        // has stopped meaning anything: unassociated measurements are now the expected
        // input rather than a sign of invalidity, since every false alarm initiates a
        // tentative track that the lifecycle then discards. Keeping it would have
        // rejected F_false_alarms, which is the scenario V0.6 exists to handle.
        //
        // What is still worth refusing is a run that confirmed nothing. The tracker
        // completed, tracks.jsonl exists and holds tentative rows, and every accuracy
        // figure computed from it would be a figure about candidates the tracker never
        // believed. Loud, and on stderr, because a quiet note would read as success.
        const std::string reason =
            "no track ever confirmed: " + std::to_string(tracker.tracks_initiated()) +
            " initiated, all discarded";
        logger.log(last_scan_t_s, mstt::logging::Severity::Warning, "app", reason);
        std::cerr << "\nWARNING: " << reason << ".\n"
                  << "Every row in " << options.out_path
                  << " belongs to a track the tracker never\n"
                     "believed, so no accuracy figure from this run means anything. Either the\n"
                     "scenario holds no target the sensor can see, or the lifecycle is too strict\n"
                     "for it: try a longer --confirm-window, a smaller --confirm-hits, or a wider\n"
                     "--gate, and read "
                  << options.log_path << " for the reason each track was deleted.\n";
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
