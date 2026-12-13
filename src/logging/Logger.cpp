#include "mstt/logging/Logger.hpp"

#include <cmath>
#include <nlohmann/json.hpp>
#include <ostream>
#include <stdexcept>
#include <string>

namespace mstt::logging {
namespace {

/// Round to a fixed number of decimal places before serialization.
///
/// Same reasoning as io::TrackWriter: the library prints the shortest representation
/// that round-trips, so controlling the output means controlling the value.
double rounded(double value, int places) {
    const double scale = std::pow(10.0, places);
    return std::round(value * scale) / scale;
}

} // namespace

std::string_view to_string(Severity severity) {
    switch (severity) {
    case Severity::Trace:
        return "trace";
    case Severity::Debug:
        return "debug";
    case Severity::Info:
        return "info";
    case Severity::Warning:
        return "warning";
    case Severity::Error:
        return "error";
    }
    // Not reachable for any value of the enumeration. Reached only if a severity is
    // cast from an out-of-range integer, which is a defect in the caller rather than
    // a condition to recover from -- but returning a name keeps the log parseable
    // instead of writing an empty field.
    return "unknown";
}

Severity severity_from_string(std::string_view name) {
    if (name == "trace") {
        return Severity::Trace;
    }
    if (name == "debug") {
        return Severity::Debug;
    }
    if (name == "info") {
        return Severity::Info;
    }
    if (name == "warning") {
        return Severity::Warning;
    }
    if (name == "error") {
        return Severity::Error;
    }
    throw std::invalid_argument("unknown log severity '" + std::string(name) +
                                "'; expected one of trace, debug, info, warning, error");
}

Logger::Logger(std::ostream& sink, Severity threshold) : sink_(&sink), threshold_(threshold) {}

void Logger::log(const Record& record) {
    if (!enabled(record.severity)) {
        ++suppressed_;
        return;
    }

    // ordered_json for the reason ADR-012 gives: the field order is part of what makes
    // the file readable, and alphabetical order would put the message before the
    // severity and the timestamp in the middle.
    nlohmann::ordered_json line;
    line["t_s"] = rounded(record.t_s, kTimePrecision);
    line["severity"] = to_string(record.severity);
    line["component"] = record.component;
    if (record.track_id != kNoTrackId) {
        // Absent rather than zero. A consumer filtering by track id should not have to
        // know that one particular value means "no track".
        line["track_id"] = record.track_id;
    }
    line["message"] = record.message;

    *sink_ << line.dump() << "\n";
    ++emitted_;
}

void Logger::log(double t_s, Severity severity, std::string_view component,
                 std::string_view message, int track_id) {
    // Checked before the Record is built: constructing it copies the component and the
    // message into std::strings, which is the cost this overload exists to let callers
    // avoid.
    if (!enabled(severity)) {
        ++suppressed_;
        return;
    }
    Record record;
    record.t_s = t_s;
    record.severity = severity;
    record.component = std::string(component);
    record.message = std::string(message);
    record.track_id = track_id;
    log(record);
}

} // namespace mstt::logging
