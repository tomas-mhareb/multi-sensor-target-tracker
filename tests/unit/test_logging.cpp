#include "mstt/logging/Logger.hpp"

#include <gtest/gtest.h>

#include <sstream>
#include <string>
#include <vector>

// SYS-009 is verified by inspection, but an inspection of a format only means
// something if the format is machine-readable. These tests assert the four fields the
// requirement names, the threshold that filters them, and the two properties that are
// easy to break later: the field order, and the absence of a wall clock.

namespace {

using mstt::logging::kNoTrackId;
using mstt::logging::Logger;
using mstt::logging::Record;
using mstt::logging::Severity;
using mstt::logging::severity_from_string;
using mstt::logging::to_string;

std::vector<std::string> lines_of(const std::ostringstream& sink) {
    std::vector<std::string> lines;
    std::istringstream stream(sink.str());
    std::string line;
    while (std::getline(stream, line)) {
        lines.push_back(line);
    }
    return lines;
}

TEST(Severity, OrdersFromMostToLeastVerbose) {
    // The ordering is the filter. If these ever stopped comparing this way, every
    // threshold in the system would silently invert.
    EXPECT_LT(Severity::Trace, Severity::Debug);
    EXPECT_LT(Severity::Debug, Severity::Info);
    EXPECT_LT(Severity::Info, Severity::Warning);
    EXPECT_LT(Severity::Warning, Severity::Error);
}

TEST(Severity, RoundTripsThroughItsName) {
    const std::vector<Severity> all{Severity::Trace, Severity::Debug, Severity::Info,
                                    Severity::Warning, Severity::Error};
    for (const Severity severity : all) {
        EXPECT_EQ(severity_from_string(to_string(severity)), severity);
    }
}

TEST(Severity, RejectsAnUnknownNameRatherThanDefaulting) {
    // A mistyped --log-level that fell back to a default would present as a missing
    // log, which is the hardest kind of configuration error to notice.
    EXPECT_THROW(static_cast<void>(severity_from_string("verbose")), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(severity_from_string("INFO")), std::invalid_argument);
    EXPECT_THROW(static_cast<void>(severity_from_string("")), std::invalid_argument);
}

TEST(Logger, WritesTheFourFieldsSys009Names) {
    std::ostringstream sink;
    Logger logger(sink, Severity::Trace);
    logger.log(12.5, Severity::Info, "lifecycle", "track confirmed", 7);

    const auto lines = lines_of(sink);
    ASSERT_EQ(lines.size(), 1U);
    EXPECT_NE(lines[0].find("\"t_s\":12.5"), std::string::npos) << lines[0];
    EXPECT_NE(lines[0].find("\"severity\":\"info\""), std::string::npos) << lines[0];
    EXPECT_NE(lines[0].find("\"component\":\"lifecycle\""), std::string::npos) << lines[0];
    EXPECT_NE(lines[0].find("\"track_id\":7"), std::string::npos) << lines[0];
    EXPECT_NE(lines[0].find("\"message\":\"track confirmed\""), std::string::npos) << lines[0];
}

TEST(Logger, WritesFieldsInTheDocumentedOrder) {
    std::ostringstream sink;
    Logger logger(sink, Severity::Trace);
    logger.log(1.0, Severity::Warning, "tracker", "nothing associated", 3);

    const auto lines = lines_of(sink);
    ASSERT_EQ(lines.size(), 1U);
    EXPECT_EQ(lines[0], R"({"t_s":1.0,"severity":"warning","component":"tracker","track_id":3,)"
                        R"("message":"nothing associated"})");
}

TEST(Logger, OmitsTheTrackIdEntirelyWhenThereIsNone) {
    // Absent, not zero. A consumer filtering by track id must not have to know that
    // one value is a sentinel.
    std::ostringstream sink;
    Logger logger(sink, Severity::Trace);
    logger.log(0.0, Severity::Info, "app", "run started", kNoTrackId);

    const auto lines = lines_of(sink);
    ASSERT_EQ(lines.size(), 1U);
    EXPECT_EQ(lines[0].find("track_id"), std::string::npos) << lines[0];
}

TEST(Logger, DefaultsToNoTrackId) {
    std::ostringstream sink;
    Logger logger(sink, Severity::Trace);
    logger.log(0.0, Severity::Info, "app", "run started");

    const auto lines = lines_of(sink);
    ASSERT_EQ(lines.size(), 1U);
    EXPECT_EQ(lines[0].find("track_id"), std::string::npos) << lines[0];
}

TEST(Logger, SuppressesRecordsBelowTheThreshold) {
    std::ostringstream sink;
    Logger logger(sink, Severity::Warning);
    logger.log(0.0, Severity::Trace, "tracker", "per measurement");
    logger.log(0.1, Severity::Debug, "tracker", "per scan");
    logger.log(0.2, Severity::Info, "lifecycle", "confirmed");
    logger.log(0.3, Severity::Warning, "tracker", "unassociated");
    logger.log(0.4, Severity::Error, "app", "ceiling reached");

    EXPECT_EQ(logger.emitted(), 2);
    EXPECT_EQ(logger.suppressed(), 3);
    EXPECT_EQ(lines_of(sink).size(), 2U);
}

TEST(Logger, EmitsEverythingAtTrace) {
    std::ostringstream sink;
    Logger logger(sink, Severity::Trace);
    logger.log(0.0, Severity::Trace, "tracker", "a");
    logger.log(0.1, Severity::Error, "tracker", "b");

    EXPECT_EQ(logger.emitted(), 2);
    EXPECT_EQ(logger.suppressed(), 0);
}

TEST(Logger, CountsSuppressedRecordsRatherThanDiscardingThemSilently) {
    // An empty log because nothing happened and an empty log because the threshold
    // hid everything are indistinguishable without this counter.
    std::ostringstream sink;
    Logger logger(sink, Severity::Error);
    for (int i = 0; i < 100; ++i) {
        logger.log(static_cast<double>(i), Severity::Debug, "tracker", "noise");
    }
    EXPECT_EQ(logger.emitted(), 0);
    EXPECT_EQ(logger.suppressed(), 100);
    EXPECT_TRUE(sink.str().empty());
}

TEST(Logger, ReportsWhetherASeverityWouldBeEmitted) {
    std::ostringstream sink;
    const Logger logger(sink, Severity::Info);
    EXPECT_FALSE(logger.enabled(Severity::Trace));
    EXPECT_FALSE(logger.enabled(Severity::Debug));
    EXPECT_TRUE(logger.enabled(Severity::Info));
    EXPECT_TRUE(logger.enabled(Severity::Warning));
    EXPECT_TRUE(logger.enabled(Severity::Error));
    EXPECT_EQ(logger.threshold(), Severity::Info);
}

TEST(Logger, SuppressedRecordsAreCountedByBothOverloads) {
    std::ostringstream sink;
    Logger logger(sink, Severity::Error);

    Record record;
    record.t_s = 1.0;
    record.severity = Severity::Info;
    record.component = "lifecycle";
    record.message = "via the struct";
    logger.log(record);

    logger.log(2.0, Severity::Info, "lifecycle", "via the convenience form");

    // Exactly two, not four: the convenience overload must not count a record once on
    // its own and again by delegating.
    EXPECT_EQ(logger.suppressed(), 2);
    EXPECT_EQ(logger.emitted(), 0);
}

TEST(Logger, CountsAnEmittedRecordExactlyOnceThroughEitherOverload) {
    std::ostringstream sink;
    Logger logger(sink, Severity::Trace);

    Record record;
    record.t_s = 1.0;
    record.severity = Severity::Info;
    record.component = "lifecycle";
    record.message = "via the struct";
    logger.log(record);
    logger.log(2.0, Severity::Info, "lifecycle", "via the convenience form");

    EXPECT_EQ(logger.emitted(), 2);
    EXPECT_EQ(lines_of(sink).size(), 2U);
}

TEST(Logger, EscapesCharactersThatWouldBreakTheLine) {
    // A message is assembled from values the engine does not control -- a sensor id
    // read from a file, for instance. One quote in it would turn one record into
    // unparseable text, and a newline would turn one record into two.
    std::ostringstream sink;
    Logger logger(sink, Severity::Trace);
    logger.log(0.0, Severity::Warning, "io", "sensor \"radar\t0\"\nmissing");

    const auto lines = lines_of(sink);
    ASSERT_EQ(lines.size(), 1U) << "an embedded newline must not split a record";
    EXPECT_NE(lines[0].find("\\\"radar\\t0\\\""), std::string::npos) << lines[0];
    EXPECT_NE(lines[0].find("\\n"), std::string::npos) << lines[0];
}

TEST(Logger, RoundsTheTimestampSoRunsCompareByteForByte) {
    std::ostringstream sink;
    Logger logger(sink, Severity::Trace);
    // 0.1 + 0.2 is not 0.3 in binary floating point. SYS-003 compares output byte for
    // byte, so the value is rounded at the boundary rather than printed in full.
    logger.log(0.1 + 0.2, Severity::Info, "app", "rounded");

    const auto lines = lines_of(sink);
    ASSERT_EQ(lines.size(), 1U);
    EXPECT_NE(lines[0].find("\"t_s\":0.3"), std::string::npos) << lines[0];
    EXPECT_EQ(lines[0].find("0.30000000000000004"), std::string::npos) << lines[0];
}

TEST(Logger, RecordsSimulationTimeAndNeverAWallClock) {
    // The same record logged twice must be byte-identical. If a wall clock were ever
    // added to the format, this is the test that would fail.
    std::ostringstream first;
    std::ostringstream second;
    Logger logger_a(first, Severity::Trace);
    Logger logger_b(second, Severity::Trace);

    logger_a.log(42.0, Severity::Info, "lifecycle", "track deleted", 5);
    logger_b.log(42.0, Severity::Info, "lifecycle", "track deleted", 5);

    EXPECT_EQ(first.str(), second.str());
}

TEST(Logger, StartsWithNothingEmittedOrSuppressed) {
    std::ostringstream sink;
    const Logger logger(sink, Severity::Info);
    EXPECT_EQ(logger.emitted(), 0);
    EXPECT_EQ(logger.suppressed(), 0);
    EXPECT_TRUE(sink.str().empty());
}

} // namespace
