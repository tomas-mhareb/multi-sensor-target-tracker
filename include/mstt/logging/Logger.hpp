#pragma once

#include <iosfwd>
#include <string>
#include <string_view>

/// Structured logging (V0.6, SYS-009).
///
/// **Why a tracker needs this and a print statement will not do.** By V0.6 the engine
/// makes decisions no output file records: a measurement fell outside every gate, a
/// track was confirmed on its third of five scans, a track was deleted after four
/// consecutive misses. `tracks.jsonl` holds estimates, not reasons. When a run ends
/// with six tracks for one target, the estimates say *that* it happened and nothing
/// says *why*. A log of decisions, each naming its component and its track, is what
/// turns that from a debugging session into a query.
///
/// **Records are structured, not formatted.** One JSON object per line, with a fixed
/// field order, for the same reason `measurements.jsonl` is (ADR-012): a line that is
/// parsed rather than read with the eye can be counted, filtered and asserted on.
/// SYS-009's acceptance test is an inspection, but a test can only assert on a format
/// that machines can read.
///
/// **The timestamp is simulation time, never the wall clock.** SYS-003 requires a run
/// to reproduce byte for byte from its seed, and a wall clock breaks that on the
/// second run of the same scenario. Simulation time is also the timestamp that can be
/// lined up against `truth.csv` and `tracks.jsonl`, which is the only comparison
/// anyone reading the log actually wants to make. There is deliberately no option for
/// a wall clock: offering one would make the default correct and the alternative
/// quietly non-reproducible.
namespace mstt::logging {

/// Ordered from most to least verbose. The order is the filter: a record is emitted
/// when its severity is at least the configured threshold.
enum class Severity {
    Trace,   ///< Per-measurement detail. Volume is proportional to the measurement count.
    Debug,   ///< Per-scan detail: association outcomes, gate rejections.
    Info,    ///< Lifecycle events: a track confirmed, a track deleted, a run started.
    Warning, ///< The run continues but a result may not mean what it appears to.
    Error    ///< The run cannot continue correctly.
};

/// Lowercase name as written to the log and accepted on the command line.
[[nodiscard]] std::string_view to_string(Severity severity);

/// Parse a severity by its lowercase name.
///
/// @throws std::invalid_argument naming the value and listing the accepted names. A
///         mistyped `--log-level` must not silently fall back to a default, because
///         the symptom would be a missing log rather than an error.
[[nodiscard]] Severity severity_from_string(std::string_view name);

/// Absence of a track identifier.
///
/// Zero, because track ids are assigned from 1 upward, so no real track can collide
/// with it. A record carrying this is written without a `track_id` field at all --
/// absent rather than zero, so a consumer filtering by track never has to know that
/// zero is special.
inline constexpr int kNoTrackId = 0;

/// One log record. The four fields SYS-009 names, plus the message.
struct Record {
    double t_s = 0.0;
    Severity severity = Severity::Info;
    /// Which part of the engine spoke: "tracker", "lifecycle", "app". Short and
    /// stable, so the log can be filtered by it.
    std::string component;
    std::string message;
    /// The track this record concerns, or kNoTrackId for one that concerns none.
    int track_id = kNoTrackId;
};

/// Writes records to a stream, filtered by severity.
///
/// Takes an `std::ostream&` rather than a path so that a test can read what was
/// written without touching the filesystem, and so the application can point the same
/// logger at a file, at stderr, or at both by wiring streams rather than by growing
/// options here.
class Logger {
public:
    /// Decimal places for the timestamp. Three is one more than the 0.1 s simulation
    /// timestep needs, and matching `truth.csv` exactly is not required here because
    /// nothing joins on a log timestamp -- it is read, not keyed.
    static constexpr int kTimePrecision = 3;

    Logger(std::ostream& sink, Severity threshold);

    /// Emit a record, or count it as suppressed if it falls below the threshold.
    void log(const Record& record);

    /// Convenience form. Builds no std::string for the component or message beyond
    /// what the Record needs.
    void log(double t_s, Severity severity, std::string_view component, std::string_view message,
             int track_id = kNoTrackId);

    /// Whether a record of this severity would be emitted.
    ///
    /// Exists so a caller can skip *building* a message it is about to throw away.
    /// At Trace the tracker would otherwise format a string per measurement per scan
    /// on every run, including the runs where tracing is off.
    [[nodiscard]] bool enabled(Severity severity) const noexcept { return severity >= threshold_; }

    [[nodiscard]] Severity threshold() const noexcept { return threshold_; }

    [[nodiscard]] long long emitted() const noexcept { return emitted_; }

    /// Records rejected by the threshold. Counted rather than discarded silently: a
    /// log that is empty because nothing happened and one that is empty because the
    /// threshold hid everything look identical otherwise.
    [[nodiscard]] long long suppressed() const noexcept { return suppressed_; }

private:
    std::ostream* sink_;
    Severity threshold_;
    long long emitted_ = 0;
    long long suppressed_ = 0;
};

} // namespace mstt::logging
