// Timing summary and timing.json (V1.0): the percentile is exact, and the file says
// "unknown" rather than zero when the platform cannot measure processor time.

#include "mstt/io/RunTiming.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace {

std::vector<double> one_to(int n) {
    std::vector<double> values(static_cast<std::size_t>(n));
    std::iota(values.begin(), values.end(), 1.0);
    return values;
}

} // namespace

TEST(RunTiming, NearestRankPercentileIsTheSmallestSampleWithThatShareAtOrBelow) {
    const std::vector<double> twenty = one_to(20);
    EXPECT_EQ(mstt::io::nearest_rank_percentile(twenty, 95), 19.0);
    EXPECT_EQ(mstt::io::nearest_rank_percentile(twenty, 50), 10.0);
    EXPECT_EQ(mstt::io::nearest_rank_percentile(twenty, 100), 20.0);
    EXPECT_EQ(mstt::io::nearest_rank_percentile(twenty, 1), 1.0);
    // 95% of 21 is 19.95, so the rank is 20: the 95th percentile is not the maximum.
    EXPECT_EQ(mstt::io::nearest_rank_percentile(one_to(21), 95), 20.0);
    EXPECT_EQ(mstt::io::nearest_rank_percentile({7.0}, 95), 7.0);
}

TEST(RunTiming, PercentileRanksAreExactWhereFloatingPointWouldStepTooFar) {
    // 0.07 * 100 in double is 7.000000000000001, whose ceiling would be rank 8.
    EXPECT_EQ(mstt::io::nearest_rank_percentile(one_to(100), 7), 7.0);
}

TEST(RunTiming, PercentileRefusesNoSamplesAndPercentsOutsideOneToHundred) {
    EXPECT_THROW((void)mstt::io::nearest_rank_percentile({}, 50), std::invalid_argument);
    EXPECT_THROW((void)mstt::io::nearest_rank_percentile({1.0}, 0), std::invalid_argument);
    EXPECT_THROW((void)mstt::io::nearest_rank_percentile({1.0}, 101), std::invalid_argument);
}

TEST(RunTiming, SummarySortsItsOwnCopy) {
    const auto summary = mstt::io::summarise_cycle_times({40.0, 10.0, 30.0, 20.0});
    EXPECT_EQ(summary.scans, 4U);
    EXPECT_DOUBLE_EQ(summary.mean_us, 25.0);
    EXPECT_EQ(summary.median_us, 20.0);
    EXPECT_EQ(summary.p95_us, 40.0);
    EXPECT_EQ(summary.max_us, 40.0);
    EXPECT_THROW((void)mstt::io::summarise_cycle_times({}), std::invalid_argument);
}

TEST(RunTiming, TheNinetyFifthPercentileIsNotTheMaximumOnceThereAreTwentyOneScans) {
    // Four samples cannot tell the two apart (rank ceil(3.8) = 4); 21 can, and a slow
    // outlier scan must not become the p95.
    std::vector<double> times = one_to(21);
    std::reverse(times.begin(), times.end());
    times.front() = 500.0;
    const auto summary = mstt::io::summarise_cycle_times(times);
    EXPECT_EQ(summary.p95_us, 20.0);
    EXPECT_EQ(summary.max_us, 500.0);
    EXPECT_EQ(summary.median_us, 11.0);
}

TEST(RunTiming, CoreShareIsProcessorTimeOverSimulatedTimeAndOnlyWhenBothAreKnown) {
    mstt::io::RunTiming timing;
    timing.simulated_s = 100.0;
    EXPECT_FALSE(timing.real_time_core_share().has_value());
    timing.process_cpu_s = 0.5;
    EXPECT_DOUBLE_EQ(*timing.real_time_core_share(), 0.005);
    timing.simulated_s = 0.0;
    EXPECT_FALSE(timing.real_time_core_share().has_value());
}

TEST(RunTiming, TheFileRecordsEveryFigureAndUnknownAsNull) {
    mstt::io::RunTiming timing;
    timing.cycle = mstt::io::summarise_cycle_times({1.0, 2.0, 3.0});
    timing.wall_s = 0.25;
    timing.simulated_s = 60.0;
    const auto path = std::filesystem::temp_directory_path() / "mstt_test_timing.json";

    mstt::io::write_run_timing(path.string(), timing);
    std::ifstream file(path);
    const nlohmann::json unknown = nlohmann::json::parse(file);
    EXPECT_EQ(unknown.at("scans"), 3);
    EXPECT_EQ(unknown.at("cycle_us").at("p95"), 3.0);
    EXPECT_EQ(unknown.at("simulated_s"), 60.0);
    EXPECT_TRUE(unknown.at("process_cpu_s").is_null());
    EXPECT_TRUE(unknown.at("real_time_core_share").is_null());

    timing.process_cpu_s = 0.3;
    mstt::io::write_run_timing(path.string(), timing);
    std::ifstream again(path);
    const nlohmann::json known = nlohmann::json::parse(again);
    EXPECT_DOUBLE_EQ(known.at("real_time_core_share").get<double>(), 0.005);
    std::filesystem::remove(path);
}

TEST(RunTiming, AnUnwritablePathIsAnError) {
    EXPECT_THROW(mstt::io::write_run_timing("/nonexistent-dir/timing.json", {}),
                 std::runtime_error);
}
