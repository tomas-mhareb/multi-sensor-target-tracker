#include "mstt/io/TrackerConfigWriter.hpp"

#include <fstream>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace mstt::io {

void write_tracker_config(const std::string& path,
                          const tracking::MultiTargetTrackerConfig& config) {
    // ordered_json, and the same two-space indentation run_summary.json uses: this is
    // a file meant to be read by a person looking for how a run was tuned, not a
    // stream.
    nlohmann::ordered_json document;
    document["process_noise_intensity_mps3"] = config.process_noise_intensity_mps3;
    document["initial_velocity_sigma_mps"] = config.initial_velocity_sigma_mps;
    document["gate_probability"] = config.gate_probability;
    document["confirm_hits"] = config.lifecycle.confirm_hits;
    document["confirm_window_scans"] = config.lifecycle.confirm_window_scans;
    document["delete_misses"] = config.lifecycle.delete_misses;
    document["max_tracks"] = config.max_tracks;

    std::ofstream file(path);
    if (!file.is_open()) {
        throw std::runtime_error("cannot create tracker configuration at " + path);
    }
    file << document.dump(2) << "\n";
    if (!file) {
        throw std::runtime_error("failed writing tracker configuration at " + path);
    }
}

} // namespace mstt::io
