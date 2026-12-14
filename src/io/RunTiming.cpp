#include "mstt/io/RunTiming.hpp"

#include <algorithm>
#include <fstream>
#include <nlohmann/json.hpp>
#include <numeric>
#include <stdexcept>

namespace mstt::io {

double nearest_rank_percentile(const std::vector<double>& sorted, unsigned percent) {
    if (sorted.empty()) {
        throw std::invalid_argument("a percentile of no samples is undefined");
    }
    if (percent < 1 || percent > 100) {
        throw std::invalid_argument("percent must be in [1, 100]");
    }
    // rank = ceil(percent * n / 100), in integers, and at least 1.
    const std::size_t rank = ((percent * sorted.size()) + 99) / 100;
    return sorted[rank - 1];
}

CycleTimeSummary summarise_cycle_times(std::vector<double> cycle_us) {
    if (cycle_us.empty()) {
        throw std::invalid_argument("no scans were timed");
    }
    std::sort(cycle_us.begin(), cycle_us.end());
    CycleTimeSummary summary;
    summary.scans = cycle_us.size();
    summary.mean_us = std::accumulate(cycle_us.begin(), cycle_us.end(), 0.0) /
                      static_cast<double>(cycle_us.size());
    summary.median_us = nearest_rank_percentile(cycle_us, 50);
    summary.p95_us = nearest_rank_percentile(cycle_us, 95);
    summary.max_us = cycle_us.back();
    return summary;
}

std::optional<double> RunTiming::real_time_core_share() const {
    if (!process_cpu_s.has_value() || simulated_s <= 0.0) {
        return std::nullopt;
    }
    return *process_cpu_s / simulated_s;
}

void write_run_timing(const std::string& path, const RunTiming& timing) {
    nlohmann::ordered_json document;
    document["scans"] = timing.cycle.scans;
    document["cycle_us"] = {{"mean", timing.cycle.mean_us},
                            {"median", timing.cycle.median_us},
                            {"p95", timing.cycle.p95_us},
                            {"max", timing.cycle.max_us}};
    document["wall_s"] = timing.wall_s;
    document["simulated_s"] = timing.simulated_s;
    const auto optional_number = [](const std::optional<double>& value) {
        return value.has_value() ? nlohmann::ordered_json(*value) : nlohmann::ordered_json();
    };
    document["process_cpu_s"] = optional_number(timing.process_cpu_s);
    document["real_time_core_share"] = optional_number(timing.real_time_core_share());

    std::ofstream file(path);
    if (!file.is_open()) {
        throw std::runtime_error("cannot create timing report at " + path);
    }
    file << document.dump(2) << "\n";
    if (!file) {
        throw std::runtime_error("failed writing timing report at " + path);
    }
}

} // namespace mstt::io
