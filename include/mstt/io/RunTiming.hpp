#pragma once

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

/// How long a tracker run took, written to the run's timing.json (V1.0,
/// docs/conventions.md section 6.8).
///
/// Kept out of metrics.json and tracks.jsonl on purpose: those are reproduced exactly
/// from a seed, and these numbers change on every run. Mixing them would make every
/// output file unrepeatable to measure one that cannot be.
namespace mstt::io {

/// The update cycle's wall-clock time over a run's scans (SYS-007's figure).
struct CycleTimeSummary {
    std::size_t scans = 0;
    double mean_us = 0.0;
    double median_us = 0.0;
    double p95_us = 0.0;
    double max_us = 0.0;
};

/// The nearest-rank percentile of samples sorted ascending: the smallest sample with
/// at least `percent`% of the samples at or below it.
///
/// Integer percent, so the rank ceil(percent * n / 100) is computed exactly. In
/// floating point, 0.07 * 100 is 7.000000000000001, whose ceiling steps one sample too
/// far; 10 of the 99 whole percentiles do this for some n up to 500 (checked
/// 2026-12-14; 50 and 95, the two reported, happen not to).
///
/// @throws std::invalid_argument if `sorted` is empty or `percent` is not in [1, 100].
[[nodiscard]] double nearest_rank_percentile(const std::vector<double>& sorted, unsigned percent);

/// Mean, median (nearest-rank 50th), 95th percentile and maximum of per-scan times.
///
/// @throws std::invalid_argument if `cycle_us` is empty: a run with no scan has no
///         cycle time, and reporting zeros would read as an infinitely fast tracker.
[[nodiscard]] CycleTimeSummary summarise_cycle_times(std::vector<double> cycle_us);

/// One run's timing.
struct RunTiming {
    CycleTimeSummary cycle;
    /// Processor time the process used from the start of tracking to the end of the
    /// stream, reading, parsing and writing included; empty when the platform cannot
    /// report it (std::clock returning -1).
    std::optional<double> process_cpu_s;
    /// Wall-clock time from the start of tracking to the end, I/O and any wait for a
    /// socket included.
    double wall_s = 0.0;
    /// Simulated time the run covered: last scan's time minus the first's.
    double simulated_s = 0.0;

    /// Share of one processor core needed to keep up in real time: processor time over
    /// simulated time. Empty when either is unknown or the run covered no time.
    [[nodiscard]] std::optional<double> real_time_core_share() const;
};

/// Write `timing` as JSON to `path`.
///
/// @throws std::runtime_error if the file cannot be written.
void write_run_timing(const std::string& path, const RunTiming& timing);

} // namespace mstt::io
