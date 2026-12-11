#include "mstt/io/MeasurementReader.hpp"

#include <nlohmann/json.hpp>
#include <stdexcept>
#include <string>

namespace mstt::io {
namespace {

/// Prefix every diagnostic with the exact file and line, so a malformed stream names
/// its own defect. The alternative -- "invalid measurement" -- sends the reader back
/// to grep through a file of several thousand lines.
std::string where(const std::string& path, long long line_number) {
    return path + ":" + std::to_string(line_number) + ": ";
}

} // namespace

MeasurementReader::MeasurementReader(const std::string& path) : path_(path), file_(path) {
    if (!file_.is_open()) {
        throw std::runtime_error("cannot open measurement stream at " + path);
    }
}

std::optional<Measurement> MeasurementReader::next() {
    std::string line;
    while (std::getline(file_, line)) {
        ++line_number_;
        if (line.empty() || line == "\r") {
            continue;
        }

        // ordered_json, not json. nlohmann's default json type stores objects in a
        // std::map, so it hands keys back in alphabetical order. The schema states
        // that `values` is ordered as the covariance rows are ordered, and a radar
        // writes {"range_m": ..., "bearing_rad": ...} -- which sorts to bearing
        // first. Parsing with the default type would therefore pair 4 m^2 of range
        // variance with a bearing in radians on every single measurement, producing a
        // perfectly valid covariance that is simply about the wrong quantities. The
        // filter would run and the track would be nonsense. ordered_json preserves
        // insertion order, and the order is checked again downstream.
        nlohmann::ordered_json record;
        try {
            record = nlohmann::ordered_json::parse(line);
        } catch (const nlohmann::json::parse_error& error) {
            throw std::runtime_error(where(path_, line_number_) + "invalid JSON: " + error.what());
        }

        for (const char* field :
             {"meas_id", "t_s", "sensor_id", "sensor_type", "frame", "values", "covariance"}) {
            if (!record.contains(field)) {
                throw std::runtime_error(where(path_, line_number_) + "missing field '" + field +
                                         "'");
            }
        }

        Measurement measurement;
        measurement.meas_id = record.at("meas_id").get<long long>();
        measurement.t_s = record.at("t_s").get<double>();
        measurement.sensor_id = record.at("sensor_id").get<std::string>();
        measurement.sensor_type = record.at("sensor_type").get<std::string>();
        measurement.frame = record.at("frame").get<std::string>();

        // The names are read in the order they appear and checked against the
        // model's expectation by the measurement model, not inferred here.
        const nlohmann::ordered_json& values = record.at("values");
        if (!values.is_object() || values.empty()) {
            throw std::runtime_error(where(path_, line_number_) +
                                     "'values' must be a non-empty object");
        }
        for (const auto& [name, value] : values.items()) {
            measurement.value_names.push_back(name);
            measurement.values.push_back(value.get<double>());
        }

        const nlohmann::ordered_json& covariance = record.at("covariance");
        const auto dim = measurement.values.size();
        if (!covariance.is_array() || covariance.size() != dim) {
            throw std::runtime_error(where(path_, line_number_) + "'covariance' must have " +
                                     std::to_string(dim) + " rows to match " + std::to_string(dim) +
                                     " value(s)");
        }
        measurement.covariance.resize(static_cast<Eigen::Index>(dim),
                                      static_cast<Eigen::Index>(dim));
        for (std::size_t i = 0; i < dim; ++i) {
            if (!covariance[i].is_array() || covariance[i].size() != dim) {
                throw std::runtime_error(where(path_, line_number_) + "'covariance' row " +
                                         std::to_string(i) + " must have " + std::to_string(dim) +
                                         " entries");
            }
            for (std::size_t j = 0; j < dim; ++j) {
                measurement.covariance(static_cast<Eigen::Index>(i), static_cast<Eigen::Index>(j)) =
                    covariance[i][j].get<double>();
            }
        }

        if (seen_any_ && measurement.t_s < previous_t_s_) {
            throw std::runtime_error(
                where(path_, line_number_) + "timestamp " + std::to_string(measurement.t_s) +
                " is earlier than the previous record's " + std::to_string(previous_t_s_) +
                "; t_s is the ordering authority");
        }
        previous_t_s_ = measurement.t_s;
        seen_any_ = true;
        ++count_;

        return measurement;
    }

    return std::nullopt;
}

} // namespace mstt::io
