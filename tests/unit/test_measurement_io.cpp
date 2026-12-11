/// Tests for the measurement stream reader, the track writer, and the V0.3 cycle.
///
/// The reader is the engine's only input, so these tests spend most of their effort on
/// what it does with input that is wrong rather than with input that is right. A
/// tracker that quietly skipped records it could not parse would report a confident
/// track built from an unknown subset of the data, and nothing in its output would say
/// so.

#include "mstt/core/Frames.hpp"
#include "mstt/io/MeasurementReader.hpp"
#include "mstt/io/RunSummary.hpp"
#include "mstt/io/TrackWriter.hpp"
#include "mstt/tracking/SingleTargetTracker.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <unistd.h>

namespace {

using mstt::core::CartesianPoint;
using mstt::io::Measurement;
using mstt::io::MeasurementReader;
using mstt::io::read_sensor_positions;
using mstt::io::TrackRecord;
using mstt::io::TrackWriter;
using mstt::tracking::SingleTargetTracker;
using mstt::tracking::TrackerConfig;

/// A scratch file that removes itself, so a failing test cannot leave litter that a
/// later run then reads.
class TempFile {
public:
    explicit TempFile(const std::string& name, const std::string& contents = "") {
        path_ = (std::filesystem::temp_directory_path() /
                 ("mstt_test_" + std::to_string(::getpid()) + "_" + name))
                    .string();
        if (!contents.empty()) {
            std::ofstream file(path_);
            file << contents;
        }
    }

    ~TempFile() { std::filesystem::remove(path_); }

    TempFile(const TempFile&) = delete;
    TempFile& operator=(const TempFile&) = delete;
    TempFile(TempFile&&) = delete;
    TempFile& operator=(TempFile&&) = delete;

    [[nodiscard]] const std::string& path() const noexcept { return path_; }

private:
    std::string path_;
};

/// A radar measurement line, with range before bearing as the schema requires.
std::string radar_line(long long meas_id, double t_s, double range_m, double bearing_rad) {
    return "{\"meas_id\": " + std::to_string(meas_id) + ", \"t_s\": " + std::to_string(t_s) +
           ", \"sensor_id\": \"radar_0\", \"sensor_type\": \"radar\", \"frame\": \"polar\", "
           "\"values\": {\"range_m\": " +
           std::to_string(range_m) + ", \"bearing_rad\": " + std::to_string(bearing_rad) +
           "}, \"covariance\": [[4.0, 0.0], [0.0, 0.00030461742]]}\n";
}

Measurement make_measurement(long long meas_id, double t_s, double range_m, double bearing_rad,
                             const std::string& sensor_type = "radar",
                             const std::string& frame = "polar",
                             std::vector<std::string> names = {"range_m", "bearing_rad"}) {
    Measurement measurement;
    measurement.meas_id = meas_id;
    measurement.t_s = t_s;
    measurement.sensor_id = "radar_0";
    measurement.sensor_type = sensor_type;
    measurement.frame = frame;
    measurement.value_names = std::move(names);
    measurement.values = {range_m, bearing_rad};
    measurement.covariance = Eigen::Matrix2d::Zero();
    measurement.covariance(0, 0) = 4.0;
    measurement.covariance(1, 1) = 0.00030461742;
    return measurement;
}

std::map<std::string, CartesianPoint> radar_at_origin() {
    return {{"radar_0", CartesianPoint{0.0, 0.0}}};
}

} // namespace

// ------------------------------------------------------------------- reader

TEST(MeasurementReader, ReadsAWellFormedRecord) {
    const TempFile file("read_ok.jsonl", radar_line(42, 1.2, 223.4521, 1.101234));
    MeasurementReader reader(file.path());

    const auto measurement = reader.next();

    ASSERT_TRUE(measurement.has_value());
    EXPECT_EQ(measurement->meas_id, 42);
    EXPECT_NEAR(measurement->t_s, 1.2, 1e-9);
    EXPECT_EQ(measurement->sensor_id, "radar_0");
    EXPECT_EQ(measurement->sensor_type, "radar");
    EXPECT_EQ(measurement->frame, "polar");
    EXPECT_EQ(measurement->dimension(), 2U);
    EXPECT_NEAR(measurement->covariance(0, 0), 4.0, 1e-12);
    EXPECT_EQ(reader.count(), 1);
}

TEST(MeasurementReader, PreservesTheOrderOfValues) {
    // The most important test in this file.
    //
    // nlohmann's default json type stores objects in a std::map and hands keys back
    // alphabetically, which would turn {"range_m", "bearing_rad"} into
    // {"bearing_rad", "range_m"} -- pairing 4 m^2 of range variance with a bearing in
    // radians on every measurement. The result is a perfectly valid covariance about
    // the wrong quantities, the filter runs, and the track is nonsense. The reader
    // parses with an order-preserving type specifically to prevent this.
    const TempFile file("order.jsonl", radar_line(0, 0.0, 400.0, 1.5));
    MeasurementReader reader(file.path());

    const auto measurement = reader.next();

    ASSERT_TRUE(measurement.has_value());
    ASSERT_EQ(measurement->value_names.size(), 2U);
    EXPECT_EQ(measurement->value_names[0], "range_m");
    EXPECT_EQ(measurement->value_names[1], "bearing_rad");
    EXPECT_NEAR(measurement->values[0], 400.0, 1e-6);
    EXPECT_NEAR(measurement->values[1], 1.5, 1e-6);
}

TEST(MeasurementReader, StreamsEveryRecordAndThenReportsEndOfStream) {
    const TempFile file("stream.jsonl", radar_line(0, 0.0, 400.0, 1.5) +
                                            radar_line(1, 0.1, 401.0, 1.51) +
                                            radar_line(2, 0.2, 402.0, 1.52));
    MeasurementReader reader(file.path());

    int seen = 0;
    while (reader.next().has_value()) {
        ++seen;
    }

    EXPECT_EQ(seen, 3);
    EXPECT_EQ(reader.count(), 3);
    EXPECT_FALSE(reader.next().has_value()) << "end of stream must be idempotent";
}

TEST(MeasurementReader, SkipsBlankLinesWithoutCountingThem) {
    const TempFile file("blanks.jsonl",
                        radar_line(0, 0.0, 400.0, 1.5) + "\n" + radar_line(1, 0.1, 401.0, 1.51));
    MeasurementReader reader(file.path());

    while (reader.next().has_value()) {
    }

    EXPECT_EQ(reader.count(), 2);
}

TEST(MeasurementReader, RejectsAMissingFile) {
    EXPECT_THROW(MeasurementReader("/nonexistent/measurements.jsonl"), std::runtime_error);
}

TEST(MeasurementReader, RejectsMalformedJson) {
    const TempFile file("bad.jsonl", "{\"meas_id\": 0, \"t_s\":\n");
    MeasurementReader reader(file.path());

    EXPECT_THROW(static_cast<void>(reader.next()), std::runtime_error);
}

TEST(MeasurementReader, RejectsAMissingField) {
    const TempFile file("missing.jsonl",
                        "{\"meas_id\": 0, \"t_s\": 0.0, \"sensor_id\": \"radar_0\", "
                        "\"sensor_type\": \"radar\", \"frame\": \"polar\", "
                        "\"values\": {\"range_m\": 400.0}}\n");
    MeasurementReader reader(file.path());

    EXPECT_THROW(static_cast<void>(reader.next()), std::runtime_error);
}

TEST(MeasurementReader, RejectsACovarianceThatDoesNotMatchTheValueCount) {
    // A 3x3 covariance beside two values is not a dimension mismatch the filter would
    // notice; Eigen would happily take the top-left block.
    const TempFile file("shape.jsonl",
                        "{\"meas_id\": 0, \"t_s\": 0.0, \"sensor_id\": \"radar_0\", "
                        "\"sensor_type\": \"radar\", \"frame\": \"polar\", "
                        "\"values\": {\"range_m\": 400.0, \"bearing_rad\": 1.5}, "
                        "\"covariance\": [[4.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]}\n");
    MeasurementReader reader(file.path());

    EXPECT_THROW(static_cast<void>(reader.next()), std::runtime_error);
}

TEST(MeasurementReader, RejectsATimestampThatGoesBackwards) {
    // docs/conventions.md section 4 names t_s the ordering authority, never file
    // position. An out-of-order record would hand a negative interval to predict, and
    // the error would surface far from its cause.
    const TempFile file("order_t.jsonl",
                        radar_line(0, 1.0, 400.0, 1.5) + radar_line(1, 0.5, 401.0, 1.51));
    MeasurementReader reader(file.path());

    ASSERT_TRUE(reader.next().has_value());
    EXPECT_THROW(static_cast<void>(reader.next()), std::runtime_error);
}

TEST(MeasurementReader, AcceptsRepeatedTimestamps) {
    // Two sensors reporting the same instant is normal from V0.9. Only a decrease is
    // an error.
    const TempFile file("same_t.jsonl",
                        radar_line(0, 1.0, 400.0, 1.5) + radar_line(1, 1.0, 401.0, 1.51));
    MeasurementReader reader(file.path());

    EXPECT_TRUE(reader.next().has_value());
    EXPECT_TRUE(reader.next().has_value());
}

// -------------------------------------------------------------- run summary

TEST(RunSummary, ReadsSensorPositions) {
    const TempFile file("summary.json", "{\"scenario_name\": \"X\", \"sensor_positions\": "
                                        "{\"radar_0\": [10.0, -20.0], \"camera_0\": [0.0, 5.0]}}");

    const auto positions = read_sensor_positions(file.path());

    ASSERT_EQ(positions.size(), 2U);
    EXPECT_DOUBLE_EQ(positions.at("radar_0").x_m, 10.0);
    EXPECT_DOUBLE_EQ(positions.at("radar_0").y_m, -20.0);
    EXPECT_DOUBLE_EQ(positions.at("camera_0").y_m, 5.0);
}

TEST(RunSummary, RejectsAMissingSensorPositionsField) {
    // Not defaulted to the origin: that would place every measurement in the wrong
    // part of the world and hide the missing field behind a plausible track.
    const TempFile file("nopos.json", "{\"scenario_name\": \"X\"}");

    EXPECT_THROW(static_cast<void>(read_sensor_positions(file.path())), std::runtime_error);
}

TEST(RunSummary, RejectsAMalformedPosition) {
    const TempFile file("badpos.json", "{\"sensor_positions\": {\"radar_0\": [1.0]}}");

    EXPECT_THROW(static_cast<void>(read_sensor_positions(file.path())), std::runtime_error);
}

// ------------------------------------------------------------------- writer

TEST(TrackWriter, WritesOneLinePerRecordAtTheDocumentedPrecision) {
    const TempFile file("tracks.jsonl");
    {
        TrackWriter writer(file.path());
        TrackRecord record;
        record.kind = "update";
        record.t_s = 1.2;
        record.track_id = 7;
        record.meas_id = 42;
        record.sensor_id = "radar_0";
        record.state << 1.23456789, -2.0, 8.0, 4.0;
        record.covariance = mstt::core::StateMatrix::Identity();
        record.nis = 1.5;
        writer.write(record);
        EXPECT_EQ(writer.count(), 1);
    }

    std::ifstream written(file.path());
    std::string line;
    ASSERT_TRUE(std::getline(written, line));

    // Field order follows the schema rather than the alphabet, so the file is readable
    // and any consumer assuming insertion order is not surprised.
    EXPECT_NE(line.find("\"kind\":\"update\""), std::string::npos) << line;
    EXPECT_LT(line.find("\"t_s\""), line.find("\"track_id\"")) << line;
    // Rounded to six decimals: 1.23456789 becomes 1.234568.
    EXPECT_NE(line.find("1.234568"), std::string::npos) << line;
    EXPECT_EQ(line.find("1.23456789"), std::string::npos) << "state was not rounded: " << line;
    EXPECT_FALSE(std::getline(written, line)) << "a second line was written";
}

TEST(TrackWriter, RejectsAnUnwritablePath) {
    EXPECT_THROW(TrackWriter("/nonexistent/directory/tracks.jsonl"), std::runtime_error);
}

// ------------------------------------------------------------------ tracker

TEST(SingleTargetTracker, InitiatesOnTheFirstMeasurementAndUpdatesThereafter) {
    SingleTargetTracker tracker(TrackerConfig{}, radar_at_origin());
    EXPECT_FALSE(tracker.has_track());

    const TrackRecord first = tracker.process(make_measurement(0, 0.0, 447.2136, 2.6779));
    EXPECT_EQ(first.kind, "init");
    EXPECT_EQ(first.track_id, 1);
    EXPECT_TRUE(tracker.has_track());
    // Velocity is unknown at initiation, so it is seeded at zero with a wide prior
    // rather than guessed from a single point.
    EXPECT_DOUBLE_EQ(first.state(mstt::core::kIdxVx), 0.0);
    EXPECT_NEAR(first.covariance(mstt::core::kIdxVx, mstt::core::kIdxVx),
                TrackerConfig{}.initial_velocity_sigma_mps *
                    TrackerConfig{}.initial_velocity_sigma_mps,
                1e-9);

    const TrackRecord second = tracker.process(make_measurement(1, 0.1, 446.5, 2.6785));
    EXPECT_EQ(second.kind, "update");
    EXPECT_EQ(second.track_id, 1) << "one track, so the id must not change";
    EXPECT_GT(second.nis, 0.0);
}

TEST(SingleTargetTracker, ReducesPositionUncertaintyOverASequence) {
    SingleTargetTracker tracker(TrackerConfig{}, radar_at_origin());
    const TrackRecord first = tracker.process(make_measurement(0, 0.0, 447.2136, 2.6779));

    TrackRecord last = first;
    for (int step = 1; step < 100; ++step) {
        // A straight-line pass, generated analytically so the test needs no RNG.
        const double t_s = static_cast<double>(step) * 0.1;
        const double x_m = -400.0 + 8.0 * t_s;
        const double y_m = 200.0 + 4.0 * t_s;
        last = tracker.process(
            make_measurement(step, t_s, std::hypot(x_m, y_m), std::atan2(y_m, x_m)));
    }

    EXPECT_LT(last.covariance.trace(), 0.05 * first.covariance.trace());
    EXPECT_NEAR(last.state(mstt::core::kIdxVx), 8.0, 0.5);
    EXPECT_NEAR(last.state(mstt::core::kIdxVy), 4.0, 0.5);
    EXPECT_EQ(tracker.ambiguous_measurements(), 0);
}

TEST(SingleTargetTracker, CountsRepeatedTimestampsFromOneSensor) {
    // The one symptom of missing association this class can see. Non-zero means the
    // input needed a decision about which return belongs to the track and got none, so
    // the run's accuracy figures are not valid.
    SingleTargetTracker tracker(TrackerConfig{}, radar_at_origin());

    static_cast<void>(tracker.process(make_measurement(0, 0.0, 447.0, 2.6779)));
    static_cast<void>(tracker.process(make_measurement(1, 0.1, 446.0, 2.6785)));
    static_cast<void>(tracker.process(make_measurement(2, 0.1, 900.0, 0.5)));

    EXPECT_EQ(tracker.ambiguous_measurements(), 1);
}

TEST(SingleTargetTracker, RejectsANonRadarMeasurement) {
    // A bearing-only camera measurement cannot be converted at all (ADR-004).
    SingleTargetTracker tracker(TrackerConfig{}, radar_at_origin());

    EXPECT_THROW(
        static_cast<void>(tracker.process(make_measurement(0, 0.0, 400.0, 1.5, "camera", "image"))),
        std::invalid_argument);
}

TEST(SingleTargetTracker, RejectsAMeasurementAlreadyInACartesianFrame) {
    SingleTargetTracker tracker(TrackerConfig{}, radar_at_origin());

    EXPECT_THROW(static_cast<void>(
                     tracker.process(make_measurement(0, 0.0, 400.0, 1.5, "radar", "cartesian"))),
                 std::invalid_argument);
}

TEST(SingleTargetTracker, RejectsValuesInTheWrongOrder) {
    // The second half of the guard the reader's order-preserving parse provides. A
    // swapped pair yields a covariance that is still valid and simply about the wrong
    // quantities, so it must be rejected rather than detected later by its effects.
    SingleTargetTracker tracker(TrackerConfig{}, radar_at_origin());

    EXPECT_THROW(static_cast<void>(tracker.process(make_measurement(
                     0, 0.0, 1.5, 400.0, "radar", "polar", {"bearing_rad", "range_m"}))),
                 std::invalid_argument);
}

TEST(SingleTargetTracker, RejectsAMeasurementFromAnUnknownSensor) {
    SingleTargetTracker tracker(TrackerConfig{}, {{"radar_1", CartesianPoint{0.0, 0.0}}});

    EXPECT_THROW(static_cast<void>(tracker.process(make_measurement(0, 0.0, 400.0, 1.5))),
                 std::invalid_argument);
}

TEST(SingleTargetTracker, AppliesTheSensorOffsetToTheInitialPosition) {
    SingleTargetTracker tracker(TrackerConfig{}, {{"radar_0", CartesianPoint{-250.0, 75.0}}});

    const TrackRecord record = tracker.process(make_measurement(0, 0.0, 100.0, 0.0));

    EXPECT_NEAR(record.state(mstt::core::kIdxX), -150.0, 1e-9);
    EXPECT_NEAR(record.state(mstt::core::kIdxY), 75.0, 1e-9);
}
