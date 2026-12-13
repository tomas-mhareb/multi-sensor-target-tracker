#pragma once

#include "mstt/core/Types.hpp"

#include <fstream>
#include <string>

/// Writer for the track stream defined in docs/conventions.md section 6.4.
namespace mstt::io {

/// One line of tracker output: the estimate after processing one measurement.
/// `meas_id` for a record that incorporates no measurement.
///
/// Negative, because measurement ids are assigned from 0 upward, so no real
/// measurement can collide with it. Unlike the log's absent `track_id`, this field is
/// always present: `meas_id` is a documented column of the schema and a consumer
/// reading it positionally would break on an omission.
inline constexpr long long kNoMeasId = -1;

struct TrackRecord {
    /// "init" for the measurement that started the track, "update" for one that
    /// refined it, "delete" for the scan on which the track's life ended (V0.6).
    ///
    /// The distinction matters to anything scoring the run: an init row carries no
    /// innovation, so its NIS is not a sample of the chi-squared distribution and
    /// including it would bias the SYS-006 statistic. A delete row carries neither an
    /// innovation nor a measurement, and exists so that a track which simply stops
    /// appearing can be told apart from one the tracker decided to end -- which is the
    /// difference SYS-012's track-continuity metric is made of.
    std::string kind;

    /// Where the track stood after this scan: "tentative", "confirmed" or "deleted"
    /// (V0.6). Always written, so a scorer can restrict itself to confirmed tracks
    /// without re-deriving the lifecycle from the record sequence.
    std::string status;
    double t_s = 0.0;
    /// Assigned by the tracker. Never equal to a target_id by assumption -- see
    /// docs/conventions.md section 5.
    int track_id = 0;
    /// The measurement this estimate incorporates, or kNoMeasId on a delete row. Lets
    /// a run be scored without re-deriving which measurement went where.
    long long meas_id = 0;
    std::string sensor_id;
    core::StateVector state = core::StateVector::Zero();
    core::StateMatrix covariance = core::StateMatrix::Zero();
    /// nu' S^-1 nu for an update row; zero and meaningless for an init row.
    double nis = 0.0;
};

class TrackWriter {
public:
    /// Decimal places for state values. Matches truth.csv, so a position estimate and
    /// the truth it is compared against are recorded at the same resolution -- 1 um,
    /// which is eight orders of magnitude below the metre-level errors being measured.
    static constexpr int kStatePrecision = 6;

    /// Decimal places for covariance entries.
    ///
    /// Fewer than the 12 used for measurement covariances, deliberately. A measurement
    /// covariance holds a bearing variance around 3e-4 rad^2 and needs the places; a
    /// track covariance spans roughly 1e-2 to 4e2 m^2 over a run, where 9 decimals
    /// still keeps seven significant figures at the small end while 12 would record
    /// bits that differ between platforms and break the byte comparison of SYS-003.
    static constexpr int kCovariancePrecision = 9;

    /// @throws std::runtime_error if the file cannot be created.
    explicit TrackWriter(const std::string& path);

    void write(const TrackRecord& record);

    [[nodiscard]] long long count() const noexcept { return count_; }

private:
    std::ofstream file_;
    std::string path_;
    long long count_ = 0;
};

} // namespace mstt::io
