#include "mstt/io/RunSummary.hpp"

#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace mstt::io {

namespace {

nlohmann::json load_summary(const std::string& path) {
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
    return summary;
}

} // namespace

std::map<std::string, core::CartesianPoint> read_sensor_positions(const std::string& path) {
    const nlohmann::json summary = load_summary(path);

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

std::map<std::string, sensors::PinholeCamera> read_cameras(const std::string& path) {
    const nlohmann::json summary = load_summary(path);
    std::map<std::string, sensors::PinholeCamera> cameras;
    if (!summary.contains("cameras")) {
        return cameras;
    }
    for (const auto& [sensor_id, entry] : summary.at("cameras").items()) {
        // Every failure below names the camera, so a malformed summary says which
        // entry to fix rather than only that one exists. Built only on the way to an
        // exception.
        const auto where = [&path, &id = sensor_id]() {
            std::string text = path;
            text += ": camera '";
            text += id;
            text += "': ";
            return text;
        };
        try {
            const nlohmann::json& position = entry.at("position_m");
            if (!position.is_array() || position.size() != 2) {
                throw std::runtime_error("position_m must be a pair [x_m, y_m]");
            }
            cameras.emplace(sensor_id,
                            sensors::PinholeCamera(core::CartesianPoint{position[0].get<double>(),
                                                                        position[1].get<double>()},
                                                   entry.at("boresight_rad").get<double>(),
                                                   entry.at("focal_length_px").get<double>(),
                                                   entry.at("principal_point_px").get<double>(),
                                                   entry.at("image_width_px").get<double>()));
        } catch (const nlohmann::json::exception& error) {
            throw std::runtime_error(where() + error.what());
        } catch (const std::exception& error) {
            throw std::runtime_error(where() + error.what());
        }
    }
    return cameras;
}

} // namespace mstt::io
