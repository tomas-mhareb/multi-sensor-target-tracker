#include "mstt/io/RunSummary.hpp"

#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace mstt::io {

std::map<std::string, core::CartesianPoint> read_sensor_positions(const std::string& path) {
    std::ifstream file(path);
    if (!file.is_open()) {
        throw std::runtime_error("cannot open run summary at " + path);
    }

    nlohmann::json summary;
    try {
        file >> summary;
    } catch (const nlohmann::json::parse_error& error) {
        throw std::runtime_error(path + ": invalid JSON: " + error.what());
    }

    if (!summary.contains("sensor_positions")) {
        throw std::runtime_error(path + ": missing 'sensor_positions'");
    }

    std::map<std::string, core::CartesianPoint> positions;
    for (const auto& [sensor_id, position] : summary.at("sensor_positions").items()) {
        if (!position.is_array() || position.size() != 2) {
            // Built once, on the way to an exception; the temporaries cost nothing.
            // NOLINTNEXTLINE(performance-inefficient-string-concatenation)
            throw std::runtime_error(path + ": sensor '" + sensor_id +
                                     "' position must be a pair [x_m, y_m]");
        }
        positions[sensor_id] =
            core::CartesianPoint{position[0].get<double>(), position[1].get<double>()};
    }

    if (positions.empty()) {
        throw std::runtime_error(path + ": 'sensor_positions' is empty");
    }
    return positions;
}

} // namespace mstt::io
